# Case 2: A Reliable Robot Controller (Motors, Sensors, and Power)

**ETR 1100 Innovation Track — Team 2**  
*Evan Kaba, Marko Jovanovic, Logan Holloway, Gianna Mattia*

---

## Documentation Map
- **[README.md](README.md)** — Hardware pinout, commands, and quickstart setup (this file)
- **[simulator.md](simulator.md)** — 3D Three.js visualizer, URDF/STL conventions, YAML scenes, voltage-scaled physics, and sensor noise/dropout models
- **[ARCH.md](ARCH.md)** — System architecture and serial bridge contract
- **[education.md](education.md)** — Codebase walkthrough, robotics control techniques, and guide to extending the robot

---

## Overview
This MicroPython firmware and Wokwi physical schematic ([diagram.json](diagram.json)) implements the ESP32 **Desk Companion Robot with Wheels** using **2× N20 DC gear motors (DRV8833 PWM)**, a **3-channel IR reflectance array**, an **HC-SR04 ultrasonic sensor**, a **piezo buzzer**, **discrete buttons**, an **RGB top-plate status LED**, and a **1S LiPo resistor voltage divider** (**no OLED, no IMU**):

1. **N20 DC Gear Motors (DRV8833 PWM)**: Driven via [src/motor.py](src/motor.py) (`DCMotor` on GPIO `13/14` and `19/18`). In Wokwi (which has no native DRV8833/N20 part), 4 channel LEDs show `AIN1/AIN2` and `BIN1/BIN2` PWM outputs, while the separate 3D visualizer ([simulator.md](simulator.md)) renders full wheel rotation and chassis motion.
2. **3-Channel IR Line Array**: Driven via [src/line_array.py](src/line_array.py) (`GPIO 35` Left, `GPIO 32` Center, `GPIO 39` Right — compatible with Pololu QTR-3A `#2456` or low-cost 3-ch TCRT5000 modules) for autonomous `LINEFOLLOW` and desk-edge `ROAM` / `LINE` stops.
3. **Pet / Touch & Discrete Buttons**: `PET / TOUCH` translucent top-plate button (`GPIO 4`), `START` button (`GPIO 27`), and hardware-interrupt instructor `E-STOP` (`GPIO 26`).
4. **Battery Monitoring & Safety**: Reads 1S 803040 LiPo voltage (`3.30V–4.20V`) via ADC `GPIO 34` (`10kΩ / 6.8kΩ` divider in Wokwi). Halts active motion and blocks new runs below `3.50V`.
5. **Ultrasonic Obstacle Safety**: HC-SR04 (`GPIO 5` TRIG, `GPIO 17` ECHO) enforces an immediate `< 15 cm` safety stop with clear `ROBOT` vs `PROGRAM` fault diagnostics via the RGB LED, buzzer (`volume: 0.5`), and Serial.

---

## Physical Hardware Pinout ([diagram.json](diagram.json))
| Component | Pin(s) | Purpose |
| :--- | :--- | :--- |
| **ESP32 DevKit C v4** | — | Main controller (MicroPython v1.22.0) |
| **Left / Right N20 Motors (DRV8833)** | GPIO `13/14` (L), `19/18` (R) | `AIN1/AIN2` & `BIN1/BIN2` PWM motor control |
| **HC-SR04 Ultrasonic** | GPIO `5` (TRIG), `17` (ECHO) | Obstacle avoidance & safety stop (`< 15 cm`) |
| **3-Ch IR Line Array (L / C / R)** | GPIO `35` (L), `32` (C), `39` (R) | Line following (`LINEFOLLOW`) & desk-edge stop (`0` = white, `1` = black) |
| **1S Battery Voltage Divider** | GPIO `34` (ADC1) | `10kΩ / 6.8kΩ` divider (`3.30V` CRIT, `3.50V` LOW, `4.20V` FULL) |
| **START Button** | GPIO `27` (key `1`) | Starts autonomous desk companion roam |
| **PET / TOUCH Top-Plate Button** | GPIO `4` (Pull-Up, key `t`) | Triggers happy companion chirp & blue glow |
| **E-STOP Button** | GPIO `26` (Pull-Up, IRQ, key `e`) | Immediate hardware-interrupt safety stop |
| **RGB Top-Plate LED / Buzzer** | GPIO `12, 25, 33` / GPIO `15` | Status (Green=Ready, Yellow=Move, Blue=Pet, Red=Fault) & audio (`volume: 0.5`) |

---

## Battery Reporting Format
```text
BATT:<voltage>V (<percent>%) [<OK|LOW|CRIT>]
```
- `OK`: `>= 3.50V`
- `LOW`: `< 3.50V` (blocks new runs, halts active runs)
- `CRIT`: `< 3.30V` (`0%`)

---

## Accepted Serial Commands
Send commands via the VS Code Wokwi Serial Monitor or the 3D visualizer's `Console` window:

| Command | Description |
| :--- | :--- |
| `HELP` | List all accepted commands |
| `STATUS` | Report battery, ultrasonic distance, 3-ch IR `[L,C,R]`, pet button, and E-Stop state |
| `BATTERY` | Report battery voltage, percentage, and health state |
| `CHARGE` | Reset simulated battery drain back to `4.20V (100%)` |
| `TURN <deg>` | Differential N20 turn (e.g., `TURN 90`, `TURN -90`, calibrated `478 ms / 90°` at `3.7V`) |
| `FORWARD <ms>` | Drive straight for `<ms>` ms with all safety monitors active |
| `LINE [timeout_ms]` | Drive forward until center IR sensor triggers (default `4000` ms) |
| `LINEFOLLOW [timeout_ms]` | Autonomous 3-ch IR line following (default `15000` ms) |
| `ROAM [cycles]` | Autonomous desk companion roam with obstacle/line avoidance (default `3` cycles) |
| `PET` | Trigger happy pet reaction (blue glow + chirp) |
| `TEST_TURN [n] [deg]` | Run `n` consecutive turn trials (default `10` × `90°`) and report `±5°` pass rate |
| `STOP` | Trigger immediate software stop |

---

## Setup & Running

### 1. First-Time Environment Setup
Creates the `uv` virtual environment (`.venv`), installs `mpremote`, `pyserial`, `pytest`, `aiohttp`, and `PyYAML`, and downloads the ESP32 MicroPython firmware (`bin/ESP32_GENERIC-20231227-v1.22.0.bin`):
```bash
./install.sh
```

### 2. Running Wokwi + 3D Visualizer (2 Terminals + VS Code)
> **Why `./run_wokwi.sh` exists:** Unlike the Wokwi web simulator (which auto-bundles Python files into virtual flash), the VS Code Wokwi extension boots only the raw MicroPython firmware binary (`boot.py` only). [run_wokwi.sh](run_wokwi.sh) copies `main.py` and `src/*.py` over `localhost:4000` and triggers a soft reboot (`Ctrl+D`).

1. **VS Code:** Press `F1` → **Wokwi: Start Simulator** and wait ~2–3 s for `>>>`.
2. **Terminal 1 (Deploy Firmware):**
   ```bash
   ./run_wokwi.sh
   ```
   *(Do **not** click Reload in Wokwi afterward, as that wipes virtual flash. If `sim/server.py` is already running, stop it with `Ctrl+C` before re-running `./run_wokwi.sh`.)*
3. **Terminal 2 (3D Visualizer & Bridge):**
   ```bash
   .venv/bin/python sim/server.py
   ```
   *(Pass `--standalone` for Direct Input mode without Wokwi.)*
4. **Browser:** Open **`http://localhost:8080`** and see [simulator.md](simulator.md) for all 3D controls, YAML scenes, and URDF/STL instructions.

### 3. Automated Unit Tests
```bash
.venv/bin/pytest -q
```
