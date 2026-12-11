import time

import pyvisa
import serial

SCOPE_IP = "192.168.50.20"
ARDUINO_PORT = "/dev/cu.usbmodem11201"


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
    scope.timeout = 10000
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

scope = open_scope(SCOPE_IP)
print("Scope:  ", scope.query("*IDN?").strip())

ard = open_arduino(ARDUINO_PORT)
print("Arduino:", send(ard, "SET SINE 1000 4 0"))

input("Check the scope shows a 1 kHz, 4 Vpp sine, then press Enter...")
print("Arduino:", send(ard, "OFF"))
print("Arduino:", send(ard, "POTS"))

ard.close()
scope.close()
