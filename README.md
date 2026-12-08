# Case 2: A Reliable Robot Controller (Motors, Sensors, and Power)

**ETR 1100 Innovation Track — Team 2**  
*Evan Kaba, Marko Jovanovic, Logan Holloway, Gianna Mattia*

---

## Overview
This MicroPython firmware and Wokwi circuit ([diagram.json](diagram.json)) adapts the ESP32 **Desk Companion Robot with Wheels** (inspired by TechTalkies' *95_Chatbot_on_wheels* / *ESP32 Desk Companion Robot*) with **N20 DC gear motors (DRV8833 PWM)**, **line follower**, **HC-SR04 ultrasonic sensor**, **buzzer**, **discrete buttons**, and an **RGB status/fault LED** (**no OLED, no IMU**), plus **simulation-only Wokwi visualizers** for both wheels, heading angle, and live battery voltage:

1. **N20 DC Gear Motors (DRV8833 PWM) + Sim Visualizers**: Driven via [src/motor.py](src/motor.py) (`DCMotor` on GPIO `13/14` and `19/18`). In Wokwi, 4 indicator LEDs visualize Left/Right Forward/Reverse PWM signals, two `wokwi-stepper-motor` + `wokwi-a4988` wheels (`LEFT WHEEL` / `RIGHT WHEEL`, driven via discrete digital STEP pulses on GPIO `21` and DIR on GPIO `22`/`2`) physically spin and stop, and a `wokwi-servo` ([src/servo.py](src/servo.py), GPIO `23`) sweeps and stops in real time during turns (`0°–180°`, centered at `90°`).
2. **Pet / Touch & Discrete Buttons**: Includes a `PET / TOUCH` button (GPIO `4`) for happy companion chirps, a `START` button (GPIO `27`) to launch autonomous desk roaming, and an instructor `E-STOP` button (GPIO `26`, hardware IRQ).
3. **Battery Monitoring, Simulated Drain & Reporting**: Reads simulated 1S 803040 LiPo voltage (`3.3V–4.2V`) via ADC GPIO `34` (1:2 divider). Starts at full `4.20V` (`"value": "651"`), gradually drains (`0.08V/s`) while motors run, and displays live voltage on a **simulation-only** 4-digit 7-segment display ([src/tm1637.py](src/tm1637.py), GPIO `16`/`0`). Blocks operation and alerts below `3.50V`, while continuing to accept Serial commands like `CHARGE`.
4. **Line & Ultrasonic Safety**: Uses the HC-SR04 ultrasonic sensor (`< 15 cm`) and line follower (GPIO `32`, paired with a purple indicator LED in Wokwi) for obstacle avoidance, desk-edge/line stops, immediate motor halt on any fault, and clear `ROBOT` vs `PROGRAM` diagnostics via the RGB LED, buzzer (`volume: 0.5`), and Serial.

---

## Hardware Pinout ([diagram.json](diagram.json))
| Component | Pin(s) | Purpose |
| :--- | :--- | :--- |
| **ESP32 DevKit C v4** | — | Main controller (MicroPython v1.22.0) |
| **Left / Right N20 Motors (DRV8833)** | GPIO `13/14` (L), `19/18` (R) | `AIN1/AIN2` & `BIN1/BIN2` PWM motor control (visualized by 4 LEDs) |
| **Left / Right Wheel Visualizers (A4988 + Stepper)** | GPIO `21` (STEP), `22`/`2` (DIR) | Spinning wheel motors (`LEFT WHEEL` / `RIGHT WHEEL`) in Wokwi (sim only) |
| **Heading Indicator Servo** | GPIO `23` (PWM) | Visualizes turn motion & stops in Wokwi (`0°–180°`, centered at `90°`, sim only) |
| **4-Digit 7-Segment Battery Display (TM1637)** | GPIO `16` (CLK), `0` (DIO) | Live voltage readout (` 4:20` = `4.20V`) in Wokwi (**sim only**) |
| **HC-SR04 Ultrasonic** | GPIO `5` (TRIG), `17` (ECHO) | Obstacle avoidance & safety stop (`< 15 cm`) |
| **Line Follower (Slide Switch + Purple LED)** | GPIO `32` | Digital line / desk-edge detection (`0` = safe, `1` = line, lights purple LED) |
| **Battery Monitor (Potentiometer)** | GPIO `34` (ADC) | 1:2 divider simulation (`3.3V–4.2V` 1S LiPo; starts at full `4.20V` and drains while motors run) |
| **START Button** | GPIO `27` (key `1`) | Starts autonomous desk companion roam |
| **PET / TOUCH Button** | GPIO `4` (Pull-Up, key `t`) | Triggers happy companion chirp & blue LED |
| **E-STOP Button** | GPIO `26` (Pull-Up, IRQ, key `e`) | Immediate instructor safety stop |
| **RGB Status/Fault LED / Buzzer** | GPIO `12, 25, 33` / GPIO `15` | Multi-color status (Green=OK, Blue=Pet, Yellow=Move, Red=Fault) & audio feedback (`volume: 0.5`) |

---

## Battery Reporting Format
Reported over Serial (`BATTERY` / `STATUS` commands and run logs):
```text
BATT:<voltage>V (<percent>%) [<OK|LOW|CRIT>]
```
- `OK`: `>= 3.50V`
- `LOW`: `< 3.50V` (blocks new runs, halts active runs)
- `CRIT`: `< 3.30V` (`0%`)

---

## Accepted Serial Commands
Send newline-terminated commands via the Wokwi Serial Monitor:

| Command | Description |
| :--- | :--- |
| `HELP` | List all accepted commands |
| `STATUS` | Report battery, ultrasonic distance, line sensor, pet button, and E-Stop state |
| `BATTERY` | Report battery voltage, percentage, and health state |
| `CHARGE` | Reset simulated motor battery drain back to full (`100%`) |
| `TURN <deg>` | Differential N20 turn (e.g., `TURN 90`, `TURN -90`) with live servo heading sweep |
| `FORWARD <ms>` | Drive straight for `<ms>` milliseconds with all safety monitors active |
| `LINE [timeout_ms]` | Drive forward until line sensor triggers (default `4000` ms) |
| `ROAM [cycles]` | Autonomous desk companion roam with obstacle/line avoidance (default `3` cycles) |
| `PET` | Trigger happy pet reaction (blue LED + chirp) |
| `TEST_TURN [n] [deg]` | Run `n` consecutive turn trials (default `10` × `90°`) and report `±5°` pass rate |
| `STOP` | Trigger immediate software stop |

---

## Setup & Running

### 1. First-Time Environment Setup
Run the install script to create the `uv` virtual environment (`.venv`), install `mpremote` / `pyserial` / `pytest`, and download the ESP32 MicroPython firmware (`bin/ESP32_GENERIC-20231227-v1.22.0.bin`):
```bash
./install.sh
```

*(Manual alternative: `uv venv && source .venv/bin/activate && uv pip install -r requirements.txt` and place `ESP32_GENERIC-20231227-v1.22.0.bin` in `bin/` matching [wokwi.toml](wokwi.toml).)*

### 2. Running in Wokwi (VS Code)

#### Why `./run_wokwi.sh` Exists
Unlike the **Wokwi web simulator** (which automatically bundles your project's Python files into the simulated ESP32 filesystem), the **VS Code Wokwi extension** only boots the raw MicroPython firmware binary (`bin/ESP32_GENERIC-20231227-v1.22.0.bin`) with a blank flash filesystem containing only `boot.py`.

[run_wokwi.sh](run_wokwi.sh) bridges this gap automatically by:
1. Copying `main.py` and `src/` onto the running Wokwi ESP32 over the RFC2217 serial port (`localhost:4000`, configured in [wokwi.toml](wokwi.toml)) using `.venv/bin/mpremote`.
2. Sending a MicroPython soft reboot (`Ctrl+D`) over the same port so `main.py` starts immediately without resetting the virtual flash.

#### Step-by-Step
1. Open this folder in VS Code with the **Wokwi Simulator** extension installed.
2. Start the simulator: press `F1` → **Wokwi: Start Simulator**.
3. **Wait ~2–3 seconds** until the Wokwi Serial Monitor finishes `Performing initial setup` and shows the `>>>` prompt.
4. In a terminal inside the repo directory, run:
   ```bash
   ./run_wokwi.sh
   ```
   > **Important:** Do **not** click the Reload/Restart button in the Wokwi pane after running `./run_wokwi.sh` — reloading Wokwi wipes the virtual flash back to the blank firmware binary (erasing `main.py` and `src/`). Whenever you edit Python code, just re-run `./run_wokwi.sh` (or press `Ctrl+D` in the Wokwi Serial Monitor to soft-reboot without wiping flash). Only reload Wokwi when you edit `diagram.json`, then wait for `>>>` and re-run `./run_wokwi.sh`.

### 3. Testing in Wokwi
1. **Battery starts full (`4.20V`) & drains live:** `BATTERY SIM` (`batt_pot`) defaults to `"value": "651"` (`4.20V / 100%`), so the robot boots straight into green `READY` and displays ` 4:20` on the simulation-only 4-digit 7-segment display (`BATT VOLTAGE (SIM ONLY)`). As the motors run, voltage gradually drains (`0.08V/s`) and updates live; send `CHARGE` (works even while in `LOW BATT` fault) to reset drain back to `100%`, or turn the `BATTERY SIM` knob down manually to test `LOW BATT` (`< 3.5V`).
2. **Test turns & movement:** Send `FORWARD 1000`, `TURN 90`, or `TURN -90` in the Wokwi Serial Monitor (or press **START** / key `1` for `ROAM`). Watch both **LEFT WHEEL** and **RIGHT WHEEL** spin and stop, the **HEADING INDICATOR** servo sweep during turns, and the 4 N20 motor LEDs illuminate.
3. **Test safety interlocks:**
   - **Obstacle:** Click the **HC-SR04** sensor and set distance `< 15 cm` (set `> 15 cm` to drive forward freely). During `FORWARD`/`LINE`, both wheels stop immediately on obstacle detection; during `ROAM`, it stops and then turns `90°` to avoid it.
   - **Line / Edge:** Toggle the **LINE FOLLOWER** slide switch (lights the purple indicator LED) while running `LINE` or `ROAM`.
   - **E-STOP:** Press the red **E-STOP** button (key `e`) mid-turn or mid-drive to immediately halt motors, wheels, and servo.
   - **PET / TOUCH:** Press the blue **PET / TOUCH** button (key `t`) or send `PET`.
   - **Low Battery:** Let the battery drain below `3.50V` or turn `BATTERY SIM` down below ~55% to trigger `LOW BATT`, then send `CHARGE` to recover.

### 4. Automated Unit Tests
Run the mocked MicroPython firmware test suite locally:
```bash
.venv/bin/pytest -q
```
