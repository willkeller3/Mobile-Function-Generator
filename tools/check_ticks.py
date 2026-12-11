import time

import numpy as np
import pyvisa
import serial

SCOPE_IP = "192.168.50.20"
ARDUINO_PORT = "/dev/cu.usbmodem11201"
CHANNEL = "CH2"
WINDOW_S = 0.02
RECORD_LENGTH = 200000
EXPECTED_HZ = 100000


def open_scope(ip):
    rm = pyvisa.ResourceManager("@py")
    try:
        scope = rm.open_resource(f"TCPIP::{ip}::INSTR")
        scope.timeout = 5000
        scope.query("*IDN?")
    except Exception:
        scope = rm.open_resource(f"TCPIP::{ip}::4000::SOCKET")
        scope.read_termination = "\n"
        scope.write_termination = "\n"
    scope.timeout = 60000
    return scope


def send(ard, command):
    ard.reset_input_buffer()
    ard.write((command + "\n").encode())
    deadline = time.time() + 2
    while time.time() < deadline:
        line = ard.readline().decode().strip()
        if line.startswith(("OK", "ERR")):
            return line
    return "NO REPLY"


scope = open_scope(SCOPE_IP)
ard = serial.Serial(ARDUINO_PORT, 115200, timeout=2)
time.sleep(2)
print("Arduino:", send(ard, "SET SINE 1000 4 0"))

scope.write("*CLS")
scope.write(f"DISplay:GLObal:{CHANNEL}:STATE 1")
scope.write(f"{CHANNEL}:COUPling DC")
scope.write(f"{CHANNEL}:SCAle 1")
scope.write(f"{CHANNEL}:POSition -2")
scope.write(f"HORizontal:RECOrdlength {RECORD_LENGTH}")
scope.write(f"HORizontal:SCAle {WINDOW_S / 10:.6g}")
scope.write(f"TRIGger:A:EDGE:SOUrce {CHANNEL}")
scope.write("TRIGger:A:EDGE:SLOpe FALL")
scope.write(f"TRIGger:A:LEVel:{CHANNEL} 1.65")
scope.write("TRIGger:A:MODe AUTO")
scope.write("ACQuire:MODe SAMple")
scope.write("ACQuire:STOPAfter SEQuence")
scope.write(f"DATa:SOUrce {CHANNEL}")
scope.write("DATa:ENCdg ASCii")
scope.write("DATa:STARt 1")
scope.write(f"DATa:STOP {RECORD_LENGTH}")

scope.write("ACQuire:STATE 1")
scope.query("*OPC?")
raw = np.array(scope.query_ascii_values("CURVe?"))
xinc = float(scope.query("WFMOutpre:XINcr?"))
ymult = float(scope.query("WFMOutpre:YMUlt?"))
yoff = float(scope.query("WFMOutpre:YOFf?"))
yzero = float(scope.query("WFMOutpre:YZEro?"))
v = (raw - yoff) * ymult + yzero
t = np.arange(len(v)) * xinc

print(f"Points: {len(v)}   sample interval: {xinc * 1e9:.1f} ns   window: {t[-1] * 1e3:.3f} ms")
print(f"Voltage range: {v.min():.2f} to {v.max():.2f} V")

high = v > 1.65
falls = np.where(high[:-1] & ~high[1:])[0]
edges = t[falls]
gaps = np.diff(edges)

if len(edges) < 3:
    print("Too few edges found. Check the probe is on A1 and CH2 shows the pulses.")
else:
    period = np.polyfit(np.arange(len(edges)), edges, 1)[0]
    rate = 1 / period
    print(f"Ticks counted: {len(edges)}")
    print(f"Tick rate: {rate:.2f} Hz  ({100 * (rate - EXPECTED_HZ) / EXPECTED_HZ:+.4f}% from {EXPECTED_HZ} Hz)")
    print(f"Gap between ticks: min {gaps.min() * 1e6:.2f} us, mean {gaps.mean() * 1e6:.3f} us, max {gaps.max() * 1e6:.2f} us")
    late = gaps > 15e-6
    print(f"Gaps over 15 us (missed ticks): {late.sum()}")
    if late.any():
        print("  at ms:", np.round(edges[:-1][late] * 1e3, 3)[:20])

print("Scope messages:", scope.query("ALLEV?").strip())
print("Arduino:", send(ard, "POTS"))
ard.close()
scope.close()