import csv
import sys
import time
from datetime import datetime

import numpy as np
import pyvisa
import serial

SCOPE_IP = "192.168.50.20"
ARDUINO_PORT = "/dev/cu.usbmodem11201"
CHANNEL = "CH1"
SETTLE_S = 0.3
SCOPE_GAIN = 0.9973


def build_test_points():
    points = []
    for f in [10, 100, 1000, 2000, 5000, 10000]:
        points.append(("SINE", f, 4.0, 0.0))
    for vpp in [0.5, 1.0, 2.0, 3.0, 4.0, 5.0]:
        points.append(("SINE", 1000, vpp, 0.0))
    for off in [-2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0]:
        points.append(("SINE", 1000, 1.0, off))
    for wave in ["SAW", "TRIANGLE", "SQUARE"]:
        for f in [100, 1000, 5000, 10000]:
            points.append((wave, f, 4.0, 0.0))
    return points


def build_response_points():
    points = []
    for wave in ["SINE", "SAW", "TRIANGLE", "SQUARE"]:
        for f in [100, 1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000, 9000, 10000]:
            points.append((wave, f, 4.0, 0.0))
    return points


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
    scope.timeout = 30000
    return scope


def open_arduino(port):
    ard = serial.Serial(port, 115200, timeout=2)
    time.sleep(2)
    ard.reset_input_buffer()
    return ard


def send(ard, command):
    ard.reset_input_buffer()
    ard.write((command + "\n").encode())
    deadline = time.time() + 2
    while time.time() < deadline:
        line = ard.readline().decode().strip()
        if line.startswith(("OK", "ERR")):
            return line
    return "NO REPLY"


def report_errors(scope, label):
    events = scope.query("ALLEV?").strip()
    if "No events" not in events:
        print(f"Scope messages after {label}: {events}")


def init_scope(scope):
    scope.write("*CLS")
    scope.write(f"{CHANNEL}:COUPling DC")
    scope.write(f"{CHANNEL}:BANdwidth 20.0E6")
    scope.write(f"{CHANNEL}:POSition 0")
    scope.write(f"TRIGger:A:EDGE:SOUrce {CHANNEL}")
    scope.write("TRIGger:A:EDGE:SLOpe RISe")
    scope.write("TRIGger:A:MODe AUTO")
    scope.write("ACQuire:MODe SAMple")
    scope.write("ACQuire:STOPAfter SEQuence")
    scope.write(f"DATa:SOUrce {CHANNEL}")
    scope.write("DATa:ENCdg RIBinary")
    scope.write("WFMOutpre:BYT_Nr 1")
    scope.write("DATa:STARt 1")
    report_errors(scope, "setup")


def setup_capture(scope, f, vpp, off):
    cycles = 50
    scope.write(f"HORizontal:SCAle {cycles / (10 * f):.6g}")
    volts_per_div = max(0.05, (vpp / 2 + abs(off)) / 3.5)
    scope.write(f"{CHANNEL}:SCAle {volts_per_div:.4g}")
    scope.write(f"TRIGger:A:LEVel:{CHANNEL} {off:.4g}")


def capture(scope):
    scope.write("ACQuire:STATE 1")
    scope.query("*OPC?")
    length = int(float(scope.query("HORizontal:RECOrdlength?")))
    scope.write(f"DATa:STOP {length}")
    raw = scope.query_binary_values("CURVe?", datatype="b", is_big_endian=True,
                                    container=np.array).astype(np.int8)
    xinc = float(scope.query("WFMOutpre:XINcr?"))
    ymult = float(scope.query("WFMOutpre:YMUlt?"))
    yoff = float(scope.query("WFMOutpre:YOFf?"))
    yzero = float(scope.query("WFMOutpre:YZEro?"))
    volts = ((raw - yoff) * ymult + yzero) / SCOPE_GAIN
    t = np.arange(len(volts)) * xinc
    return t, volts, raw, (xinc, ymult, yoff, yzero)


def fft_freq(t, v):
    dt = t[1] - t[0]
    x = (v - np.mean(v)) * np.hanning(len(v))
    n = 8 * len(x)
    spec = np.abs(np.fft.rfft(x, n))
    k = np.argmax(spec[1:]) + 1
    step = 1 / (n * dt)
    lo, hi = (k - 1) * step, (k + 1) * step
    tt = t - t[0]

    def mag(f):
        return np.abs(np.sum(x * np.exp(-2j * np.pi * f * tt)))

    g = (np.sqrt(5) - 1) / 2
    a, b = hi - g * (hi - lo), lo + g * (hi - lo)
    ma, mb = mag(a), mag(b)
    for _ in range(50):
        if ma > mb:
            hi, b, mb = b, a, ma
            a = hi - g * (hi - lo)
            ma = mag(a)
        else:
            lo, a, ma = a, b, mb
            b = lo + g * (hi - lo)
            mb = mag(b)
    return (lo + hi) / 2


def crossing_freq(t, v):
    lo, hi = np.percentile(v, [0.5, 99.5])
    level = (hi + lo) / 2
    hyst = max(0.01, 0.1 * (hi - lo))
    times = []
    armed = False
    for i in range(1, len(v)):
        if v[i] < level - hyst:
            armed = True
        elif armed and v[i - 1] < level <= v[i]:
            frac = (level - v[i - 1]) / (v[i] - v[i - 1])
            times.append(t[i - 1] + frac * (t[i] - t[i - 1]))
            armed = False
    if len(times) < 3:
        return np.nan
    return 1 / np.polyfit(np.arange(len(times)), times, 1)[0]


def analyze(t, v, wave):
    freq = fft_freq(t, v)
    cycles = int((t[-1] - t[0]) * freq)
    whole = t < t[0] + cycles / freq
    vw, tw = v[whole], t[whole]
    lo, hi = np.percentile(vw, [0.5, 99.5])

    vpp_fit = np.nan
    if wave == "SINE":
        w = 2 * np.pi * freq * tw
        basis = np.column_stack([np.sin(w), np.cos(w), np.ones_like(w)])
        a, b, _ = np.linalg.lstsq(basis, vw, rcond=None)[0]
        vpp_fit = 2 * np.hypot(a, b)

    return {"freq": freq, "freq_cross": crossing_freq(t, v), "vpp": hi - lo,
            "offset": np.mean(vw), "vpp_fit": vpp_fit,
            "points": len(v), "xinc": t[1] - t[0], "cycles": (t[-1] - t[0]) * freq}


def main():
    scope = open_scope(SCOPE_IP)
    print("Scope:  ", scope.query("*IDN?").strip())
    ard = open_arduino(ARDUINO_PORT)
    init_scope(scope)

    response = len(sys.argv) > 1 and sys.argv[1] == "response"
    points = build_response_points() if response else build_test_points()
    prefix = "response" if response else "sweep"
    filename = f"{prefix}_{datetime.now():%Y%m%d_%H%M%S}.csv"
    header = ["wave", "freq_set", "vpp_set", "offset_set",
              "freq_meas", "freq_cross", "vpp_meas", "vpp_fit", "offset_meas",
              "points", "xinc", "cycles"]
    raw = {}

    with open(filename, "w", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(header)

        for i, (wave, f, vpp, off) in enumerate(points):
            reply = send(ard, f"SET {wave} {f} {vpp} {off}")
            if not reply.startswith("OK"):
                print(f"{wave} {f} Hz: Arduino replied {reply}, skipping")
                continue

            setup_capture(scope, f, vpp, off)
            time.sleep(SETTLE_S)
            t, v, codes, scale = capture(scope)
            m = analyze(t, v, wave)
            raw[f"p{i:02d}_{wave}_{f}_{vpp}_{off}"] = codes
            raw[f"p{i:02d}_scale"] = np.array(scale)

            writer.writerow([wave, f, vpp, off,
                             m["freq"], m["freq_cross"], m["vpp"], m["vpp_fit"], m["offset"],
                             m["points"], m["xinc"], m["cycles"]])
            fh.flush()

            f_err = 100 * (m["freq"] - f) / f
            c_err = 100 * (m["freq_cross"] - f) / f
            print(f"{wave:8s} {f:>6} Hz {vpp:4.1f} Vpp {off:+5.1f} V  ->  "
                  f"FFT {f_err:+7.4f}%  cross {c_err:+7.4f}%  "
                  f"{m['vpp']:6.3f} Vpp  {m['offset']:+6.3f} V  "
                  f"[{m['points']} pts, {m['xinc'] * 1e6:.3f} us, {m['cycles']:.1f} cyc]")

    report_errors(scope, "sweep")
    print("Arduino:", send(ard, "OFF"))
    print("Arduino:", send(ard, "POTS"))
    np.savez_compressed(filename.replace(".csv", "_raw.npz"), **raw)
    print(f"Saved {filename} and {filename.replace('.csv', '_raw.npz')}")
    ard.close()
    scope.close()


if __name__ == "__main__":
    main()