#!/usr/bin/env python3
"""
capture_serial.py -- save the ESP32's 50 Hz CSV logger to a file.

    python scripts/capture_serial.py COM5                      # Windows
    python scripts/capture_serial.py /dev/ttyUSB0 --tag run03  # Linux/macOS

Writes hardware/tests/serial/<date>_<time>_<tag>.csv containing ONLY logger
lines (9 integer fields) under the fixed header. Debug lines from the firmware
('[fs] ...', '[drv] ...') are echoed to the screen but not saved.
Stop with Ctrl+C. Needs: pip install pyserial
Close the Arduino / PlatformIO serial monitor first: one program per COM port.
"""
import argparse, datetime as dt, sys
from pathlib import Path
import serial

HEADER = "t_ms,mode,thr,str,dutyL,dutyR,rack_cmd,grip_cmd,quiet_ms"

ap = argparse.ArgumentParser()
ap.add_argument("port"); ap.add_argument("--baud", type=int, default=115200)
ap.add_argument("--tag", default="session"); ap.add_argument("--out", default="hardware/tests/serial")
a = ap.parse_args()
out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
path = out / f"{dt.datetime.now():%Y%m%d_%H%M%S}_{a.tag}.csv"

n = 0
with serial.Serial(a.port, a.baud, timeout=1) as s, open(path, "w", newline="") as f:
    f.write(HEADER + "\n")
    print(f"logging to {path}  (Ctrl+C to stop)")
    try:
        while True:
            line = s.readline().decode("ascii", errors="ignore").strip()
            if not line:
                continue
            parts = line.split(",")
            if len(parts) == 9 and all(p.lstrip("-").isdigit() for p in parts):
                f.write(line + "\n"); n += 1
                if n % 250 == 0:
                    f.flush(); print(f"  {n} rows ({n/50:.0f} s)", end="\r")
            elif line != HEADER:
                print("\n" + line)
    except KeyboardInterrupt:
        pass
print(f"\nsaved {n} rows to {path}")
