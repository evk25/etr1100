# Architecture: Minimalist 3D URDF Robot Visualizer & Closed-Loop Wokwi Sandbox

**ETR 1100 Innovation Track — Team 2**

---

## 1. Objective & System Overview

Provide an interactive, minimalist **3D web-based visualizer and physics sandbox** driven in real time by our existing Wokwi ESP32 MicroPython firmware (`micropython-20231227-v1.22.0`).

* **Imperative Wokwi Workflow:** You continue issuing commands (`TURN 90`, `FORWARD 10000`, `LINEFOLLOW`, `ROAM`, `TEST_TURN`, `STOP`, `CHARGE`) directly in VS Code's Wokwi Serial Monitor.
* **Minimal Firmware Footprint:** No custom C/WASM chips or build toolchains. A lightweight, non-intrusive serial bridge (`@T` telemetry out / `@S` virtual sensors in) streams over Wokwi's existing `rfc2217://localhost:4000` port while leaving physical GPIO operation intact.
* **Decoupled Runtime:** Run `./run_wokwi.sh` in one terminal (or VS Code Wokwi console) and `.venv/bin/python sim/server.py` in a second terminal. Includes a **Direct Input** fallback mode if Wokwi is not connected. See [simulator.md](simulator.md) for full UI, physics, and noise/dropout details.

---

## 2. System Architecture & Data Pipeline

```text
┌──────────────────────────────────────────────────────────┐
│                  VS Code + Wokwi Simulator               │
│                                                          │
│  Wokwi Serial Monitor ◄──UART0──► ESP32 (MicroPython)    │
│  (TURN 90, LINEFOLLOW,            • N20 PWM (DRV8833)    │
│   FORWARD, ROAM, STOP)            • 3-Ch IR Line Array   │
│                                   • HC-SR04 + Safety     │
└─────────────────────────────┬────────────────────────────┘
                              │ rfc2217://localhost:4000
                              │ (@T telemetry / @S sensors)
                              ▼
┌──────────────────────────────────────────────────────────┐
│        Decoupled Python Server (`sim/server.py`)         │
│  • Serves 3D Web UI, URDF/STL assets & YAML scenes       │
│  • Auto-reconnecting RFC2217 <-> WebSocket (/ws) bridge  │
└─────────────────────────────┬────────────────────────────┘
                              │ ws://localhost:8080/ws
                              ▼
┌──────────────────────────────────────────────────────────┐
│       Minimalist 3D Visualizer (`sim/web/`, Three.js)    │
│  • URDF Robot Model (STL-ready) + Spinning Wheels        │
│  • Translucent RGB Top Plate (clickable PET/TOUCH)       │
│  • Voltage-Scaled N20 Kinematics + Soft Wall Sliding     │
│  • 3-Ray Ultrasonic Raycaster + 3-Ch IR Line Sampler     │
│  • Toggleable Debug Overlays, Sensor Noise & WebAudio    │
└──────────────────────────────────────────────────────────┘
```

---

## 3. Hardware Pinout & BOM Notes

| Subsystem | ESP32 GPIO | Signal | Notes |
| --- | --- | --- | --- |
| **Left N20 Motor (DRV8833)** | `GPIO 13` (AIN1), `14` (AIN2) | PWM Out | 3.7 V nominal 1S LiPo (unregulated speed scales with $V_{\text{batt}}$) |
| **Right N20 Motor (DRV8833)** | `GPIO 19` (BIN1), `18` (BIN2) | PWM Out | Differential drive (`wheel_diameter = 0.074 m` / ~2.9 in, `wheelbase = 0.116 m`) |
| **Status RGB Top Plate** | `GPIO 12` (R), `25` (G), `33` (B) | Digital Out | Drives translucent top plate glow (Green=Ready, Yellow=Move, Blue=Pet, Red=Fault) |
| **Ultrasonic (HC-SR04)** | `GPIO 5` (TRIG), `17` (ECHO) | Pulse | `< 15 cm` immediate safety stop |
| **3-Ch IR Line Array** | `GPIO 35` (L), `32` (C), `39` (R) | Digital/ADC1 In | Pololu QTR-3A (`#2456`) or low-cost ~$2 3-ch TCRT5000 module |
| **Battery Monitor** | `GPIO 34` | Analog ADC1 | 1:2 divider (`3.30 V` CRIT, `3.50 V` LOW, `4.20 V` FULL) |
| **Buttons** | `GPIO 27` (Start), `26` (E-Stop), `4` (Top-Plate Pet) | Digital In | Top-plate click in 3D triggers `PET / TOUCH` |
| **Buzzer** | `GPIO 15` | PWM Out | Mirrored via WebAudio oscillator in browser |

---

## 4. Serial Bridge Protocol (`UART0` / `rfc2217://localhost:4000`)

* **ESP32 $\rightarrow$ Visualizer (on change & ~15 Hz while moving; silent while idle):**
  ```text
  @T <l_norm> <r_norm> <r> <g> <b> <beep_seq> <state>
  ```
  * `l_norm`, `r_norm` $\in [-1.0, 1.0]$ (normalized PWM duty from DRV8833).
  * `r, g, b` $\in \{0, 1\}$.
  * `beep_seq`: monotonically incrementing integer triggering WebAudio beeps.
  * `state`: `READY`, `TURN`, `FORWARD`, `LINE`, `LINEFOLLOW`, `ROAM`, `PET`, `FAULT`.
* **Visualizer $\rightarrow$ ESP32 (~20 Hz, RS/US binary-framed with no newline so it never collides with typed console commands; gated until `main.py` is running):**
  ```text
  \x1e@S <dist_cm> <ir_l> <ir_c> <ir_r> <batt_v>\x1f
  ```
  * Interactive HUD clicks (`PET`, `STOP`, `START`, `CHARGE`) send standard imperative commands directly over the serial stream.

---

## 5. URDF & Future STL Naming Conventions (`robot/desk_companion.urdf`)

All dimensions are in **meters** (Z-up, X-forward, Y-left standard ROS/URDF frame). When exporting CAD `.stl` parts, place them in `robot/meshes/` and swap the primitive `<geometry>` in `robot/desk_companion.urdf` for `<mesh filename="meshes/<name>.stl" scale="0.001 0.001 0.001"/>`:

| URDF Link / Joint | Role | Future STL Filename |
| --- | --- | --- |
| `base_link` | Cylindrical lower chassis + electronics deck + caster nub | `meshes/base_chassis.stl` |
| `top_plate_link` (`top_plate_joint`, fixed) | Translucent color-changing RGB top plate (clickable PET button) | `meshes/top_plate.stl` |
| `left_wheel_link` (`left_wheel_joint`, continuous, axis `0 1 0`) | Left large wheel (`d = 0.074 m`) | `meshes/wheel.stl` |
| `right_wheel_link` (`right_wheel_joint`, continuous, axis `0 1 0`) | Right large wheel (`d = 0.074 m`) | `meshes/wheel.stl` |
| `ultrasonic_link` (`ultrasonic_joint`, fixed) | Front T-bracket + HC-SR04 twin transducers (raycast origin) | `meshes/ultrasonic_mount.stl` |
| `line_array_link` (`line_array_joint`, fixed) | Under-front 3-ch IR bar (`ir_left_link`, `ir_center_link`, `ir_right_link`) | `meshes/line_array.stl` |

---

## 6. Physics & Virtual Sensor Model (`sim/web/physics.js`)

1. **Voltage-Scaled Differential-Drive Kinematics:**
   * Wheel radius $r = 0.037\text{ m}$ (~2.9 in diameter), wheelbase $L = 0.116\text{ m}$.
   * Nominal speed at $V_{\text{nom}} = 3.7\text{ V}$: $v_{\text{nom}} = 0.30\text{ m/s}$ (unregulated DRV8833 + N20).
   * Effective wheel speed scales linearly with live battery voltage above motor deadband ($V_0 = 1.2\text{ V}$):
     $$v_{L,R} = u_{L,R} \cdot v_{\text{nom}} \cdot \max\!\left(0,\; \frac{V_{\text{batt}} - V_0}{V_{\text{nom}} - V_0}\right)$$
   * Wheel joint rotation: $\Delta\phi_{L,R} = \frac{v_{L,R}\,\Delta t}{r}$.
2. **Soft Wall Collisions:** Circular footprint ($R = 0.075\text{ m}$) projected smoothly out of wall segments and oriented obstacle boxes so the chassis slides cleanly without sticking.
3. **3-Ray Ultrasonic Raycaster:** Casts 3 rays ($-10^\circ, 0^\circ, +10^\circ$) from `ultrasonic_link` against all YAML walls and obstacles (`2–400 cm`).
4. **3-Channel IR Reflectance Sampler:** Samples `ir_left_link`, `ir_center_link`, `ir_right_link` world positions against YAML tape polylines (`dist <= width / 2` $\Rightarrow 1$).
5. **Toggleable Sensor & Motor Noise Injection:** Adds realistic ±4% L/R N20 speed mismatch, Gaussian ultrasonic jitter ($\sigma = 0.8\text{ cm}$), and slight IR edge jitter.

---

## 7. Primitive YAML Scene Schema (`scenes/*.yaml`)

```yaml
name: "Line Track & Walls"
arena:
  width: 1.6          # meters (X)
  depth: 1.2          # meters (Y)
  wall_height: 0.12   # meters (Z)
robot_start:
  x: -0.40
  y: -0.25
  yaw_deg: 0
walls:
  - { start: [-0.8, -0.6], end: [0.8, -0.6] }
obstacles:
  - { id: "box1", x: 0.30, y: 0.05, width: 0.16, depth: 0.16, height: 0.10, yaw_deg: 0 }
lines:
  - id: "track"
    closed: true
    width: 0.025      # 25 mm black electrical tape
    points: [[-0.40, -0.25], [0.35, -0.25], [0.50, 0.0], [0.35, 0.25], [-0.40, 0.25], [-0.55, 0.0]]
```

---

## 8. Running the Full Stack (2 Terminals + VS Code)

1. **VS Code:** `F1` → **Wokwi: Start Simulator** (wait for `>>>`).
2. **Terminal 1 (Deploy Firmware):** `./run_wokwi.sh`
3. **Terminal 2 (3D Visualizer & Bridge):** `.venv/bin/python sim/server.py` → open `http://localhost:8080`.
4. **Control:** Type `TURN 90`, `FORWARD 2000`, `LINEFOLLOW`, `ROAM`, `STOP`, or `CHARGE` in the VS Code Wokwi Serial Monitor.
