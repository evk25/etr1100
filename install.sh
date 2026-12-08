#!/usr/bin/env bash
set -euo pipefail

FIRMWARE_BIN="ESP32_GENERIC-20231227-v1.22.0.bin"
FIRMWARE_DIR="bin"
FIRMWARE_PATH="${FIRMWARE_DIR}/${FIRMWARE_BIN}"
FIRMWARE_URL="https://micropython.org/resources/firmware/${FIRMWARE_BIN}"

echo "==> Setting up Python virtual environment with uv..."
if [ ! -d ".venv" ]; then
    uv venv
fi
uv pip install -r requirements.txt

echo "==> Checking MicroPython ESP32 firmware (${FIRMWARE_PATH})..."
mkdir -p "${FIRMWARE_DIR}"
if [ ! -f "${FIRMWARE_PATH}" ]; then
    curl -fL -o "${FIRMWARE_PATH}" "${FIRMWARE_URL}"
    echo "Downloaded ${FIRMWARE_PATH}"
else
    echo "${FIRMWARE_PATH} already exists, skipping download."
fi

echo ""
echo "Setup complete!"
echo "Next steps:"
echo "  1. Start Wokwi Simulator in VS Code (F1 -> Wokwi: Start Simulator) and wait for >>>"
echo "  2. Deploy firmware to Wokwi:     ./run_wokwi.sh"
echo "  3. Start 3D visualizer & bridge: .venv/bin/python sim/server.py"
echo "  4. Open http://localhost:8080"
