import csv
import sys

import numpy as np

RAW_FILE = "response_20261129_005309_raw.npz"
OUT_FILE = "waveforms_1kHz.csv"
FREQ = "1000"
WINDOW_S = 3e-3
POINTS = 3000
SCOPE_GAIN = 0.9973

raw_file = sys.argv[1] if len(sys.argv) > 1 else RAW_FILE
raw = np.load(raw_file)
t_out = np.linspace(0, WINDOW_S, POINTS)
columns = {"t_ms": t_out * 1e3}

for wave in ["SINE", "SAW", "TRIANGLE", "SQUARE"]:
    key = next(k for k in raw.files if k.split("_")[1:3] == [wave, FREQ])
    xinc, ymult, yoff, yzero = raw[key.split("_")[0] + "_scale"]
    v = ((raw[key].astype(float) - yoff) * ymult + yzero) / SCOPE_GAIN
    t = np.arange(len(v)) * xinc
    columns[wave.lower()] = np.interp(t_out, t, v)

with open(OUT_FILE, "w", newline="") as fh:
    writer = csv.writer(fh)
    writer.writerow(columns.keys())
    writer.writerows(zip(*columns.values()))

print(f"Saved {OUT_FILE}")
