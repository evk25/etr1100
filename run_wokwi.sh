#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"

echo "Uploading main.py and src/*.py to Wokwi (localhost:4000)..."
.venv/bin/mpremote connect port:rfc2217://localhost:4000 \
  exec "import os
try:
    os.mkdir('src')
except OSError:
    pass" + \
  fs cp main.py : + \
  fs cp src/*.py :src/

echo "Soft-rebooting ESP32 to start main.py..."
.venv/bin/python -c '
import serial, time
s = serial.serial_for_url("rfc2217://localhost:4000", baudrate=115200, timeout=0.5)
s.write(b"\x04")
time.sleep(0.5)
s.close()
'

echo "Done! main.py is now running in the Wokwi Serial Monitor."
