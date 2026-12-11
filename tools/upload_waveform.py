"""Upload one period of an arbitrary waveform to the function generator's Default slot.

    python upload_waveform.py ecg --name ECG              built-in synthetic ECG
    python upload_waveform.py heartbeat.csv --name HEART  one period from a CSV (last column used)
    add --plot to preview before sending, --linear for waveforms with sharp edges
"""
import argparse
import time

import numpy as np
import serial

ARDUINO_PORT = "/dev/cu.usbmodem11201"
TABLE_SIZE = 1024
PER_LINE = 16


def demo_ecg(n=4096):
    t = np.linspace(0, 1, n, endpoint=False)
    # (amplitude, center, width) for the P, Q, R, S and T waves of one heartbeat
    waves = [(0.10, 0.18, 0.025), (-0.12, 0.37, 0.010), (1.00, 0.40, 0.012),
             (-0.25, 0.43, 0.010), (0.30, 0.68, 0.045)]
    return sum(a * np.exp(-0.5 * ((t - mu) / s) ** 2) for a, mu, s in waves)


def load_csv(path):
    data = np.genfromtxt(path, delimiter=",")
    if data.ndim > 1:
        data = data[:, -1]
    return data[~np.isnan(data)]


def resample(x, n, linear):
    if linear:
        src = np.linspace(0, 1, len(x), endpoint=False)
        return np.interp(np.linspace(0, 1, n, endpoint=False), src, x, period=1)
    spec = np.fft.rfft(x)
    out = np.zeros(n // 2 + 1, dtype=complex)
    k = min(len(spec), len(out))
    out[:k] = spec[:k]
    return np.fft.irfft(out, n) * n / len(x)


def to_codes(y):
    lo, hi = y.min(), y.max()
    if hi - lo < 1e-12:
        raise ValueError("Waveform is flat")
    y = (y - (hi + lo) / 2) / ((hi - lo) / 2)
    return np.round(y * 32767).astype(int)


def send(ard, command):
    ard.reset_input_buffer()
    ard.write((command + "\n").encode())
    deadline = time.time() + 2
    while time.time() < deadline:
        line = ard.readline().decode().strip()
        if line.startswith(("OK", "ERR")):
            return line
    return "NO REPLY"


def upload(port, codes, name):
    ard = serial.Serial(port, 115200, timeout=2)
    time.sleep(2)
    ard.reset_input_buffer()

    reply = send(ard, "ARB BEGIN")
    if not reply.startswith("OK"):
        raise RuntimeError(f"ARB BEGIN failed: {reply}")

    for start in range(0, TABLE_SIZE, PER_LINE):
        chunk = " ".join(str(v) for v in codes[start:start + PER_LINE])
        reply = send(ard, f"ARB D {start} {chunk}")
        if not reply.startswith("OK"):
            raise RuntimeError(f"Upload failed at sample {start}: {reply}")

    checksum = int(np.sum(codes.astype(np.int64) & 0xFFFF)) & 0xFFFF
    print(send(ard, f"ARB END {checksum}"))
    if name:
        print(send(ard, f"ARB NAME {name[:8]}"))
    ard.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("source", help='"ecg" for the built-in demo, or a CSV with one period of samples')
    parser.add_argument("--name", default="", help="label shown on the display (up to 8 characters)")
    parser.add_argument("--port", default=ARDUINO_PORT)
    parser.add_argument("--linear", action="store_true", help="linear resampling (keeps sharp edges)")
    parser.add_argument("--plot", action="store_true", help="preview before uploading")
    args = parser.parse_args()

    raw = demo_ecg() if args.source.lower() == "ecg" else load_csv(args.source)
    codes = to_codes(resample(raw, TABLE_SIZE, args.linear))
    print(f"{len(raw)} input samples -> {TABLE_SIZE}-point table, range {codes.min()} to {codes.max()}")

    if args.plot:
        import matplotlib.pyplot as plt
        plt.plot(np.arange(TABLE_SIZE) / TABLE_SIZE, codes / 32767)
        plt.xlabel("Fraction of one period")
        plt.ylabel("Normalized amplitude")
        plt.title(args.name or args.source)
        plt.show()

    upload(args.port, codes, args.name)


if __name__ == "__main__":
    main()