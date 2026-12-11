# Handheld Function Generator

Arduino Nano 33 BLE function generator for ECE 539 at WPI, by Chaz Aguiar and Will Keller. It makes sine, triangle, square and sawtooth waves, plus your own uploaded waveform, from 1 Hz to 10 kHz with up to 5 Vpp and ±2.5 V offset.

## Setup

1. Install the Arduino IDE.
2. In Boards Manager, install **Arduino Mbed OS Nano Boards**.
3. In Library Manager, install **Adafruit GFX Library** and **Adafruit ST7735 and ST7789 Library**.
4. Open `firmware/function_generator/function_generator.ino`, select **Arduino Nano 33 BLE**, and upload.

## Using it

1. Power the board over USB. The output starts at 0 V.
2. Turn the frequency knob to highlight a waveform, then press **Select** to start it.
3. Use the three knobs to set frequency, amplitude and DC offset.
4. Press **Back** to return to the selection screen. The output keeps playing until you select a different waveform.

## Uploading your own waveform

Close the Arduino Serial Monitor, then run:

```bash
pip install -r tools/requirements.txt
python tools/upload_waveform.py ecg --name ECG        # built-in ECG example
python tools/upload_waveform.py mywave.csv --name MINE # one period of samples in a CSV
```

Add `--port <your port>` if the board isn't found. The waveform replaces the sawtooth slot until the board is reset.

## More

See `docs/report.pdf` for the full design, testing and results.