# 3D Robot Simulator & Closed-Loop Wokwi Visualizer

**ETR 1100 Innovation Track — Team 2**

This document covers the minimalist 3D Three.js visualizer, URDF robot model, primitive YAML scene system, voltage-scaled N20 physics, sensor noise & dropout models, and the decoupled Python bridge to Wokwi.

---

## 1. Launching the Simulator

### Wokwi Backend (Closed-Loop with ESP32 MicroPython)
1. In **VS Code**, open this repo and run `F1` → **Wokwi: Start Simulator**. Wait ~2–3 s for `>>>` in the Wokwi Serial Monitor.
2. In **Terminal 1**, upload `main.py` + `src/` and soft-reboot the ESP32:
   ```bash
   ./run_wokwi.sh
   ```
3. In **Terminal 2**, start the decoupled Python web server and RFC2217 bridge:
   ```bash
   .venv/bin/python sim/server.py
   ```
4. Open **`http://localhost:8080`** in your browser.
5. Type imperative commands in VS Code's Wokwi Serial Monitor (or the separate `Console` window below `Robot Inspector`):
   - `TURN 90`, `TURN -90`, `FORWARD 2000`, `LINE`, `LINEFOLLOW`, `ROAM`, `PET`, `TEST_TURN`, `STOP`, `CHARGE`, `STATUS`.

### Direct Input Mode (Standalone, No Wokwi Required)
Run `.venv/bin/python sim/server.py --standalone` (or click **`Direct Input`** in the top bar) to drive with `WASD` / Arrow keys or quick command chips (`TURN 90`, `FWD`, `FOLLOW`, `STOP`). Forward motion is automatically blocked with a `FAULT` alert whenever an obstacle is detected within `< 15 cm`.

---

## 2. Interface & Controls

* **Top Bar:** Header title (`ETR1100 B26 Group 2`), scene selector (`scenes/*.yaml`), `Reset`, plain connection status (`wokwi connected` / `wokwi disconnected` / `direct input`), backend toggle (`Wokwi Backend` / `Direct Input`), and `−` button to hide all inspector panels for pure 3D fullscreen.
* **Camera Presets (Top-Left Square Buttons):**
  * `3D` — Free perspective orbit (`OrbitControls`)
  * `TOP` — Overhead top-down view (ideal for checking `90°` turns and line-following alignment)
  * `TRK` — Follows the robot automatically while allowing orbit/zoom
  * `FPV` — First-person camera mounted on the robot (`68°` FOV; hides the floating state badge)
* **Direct 3D Interactions:**
  * **Click translucent RGB top plate:** Triggers immediate `E-STOP` (red glow + error buzz).
  * **Shift + Drag** (or toggle **Drag Obs**): Move obstacle boxes live on the floor during a run.
* **Inspector Overlays & Toggles:**
  * `Ultrasonic` (**on by default**; 3-ray cone + hit dot, turns red `< 15 cm`), `IR Rays` (3 downward rays + hit dots), `Heading` (forward arrow), `Velocity` (linear velocity vector), `State Tag` (**on by default**; floating 3D label, hidden in `FPV`), `WebAudio` (distinct ascending chime for `PET`, descending double buzz for `FAULT`/`E-STOP`/obstacle block, triangle tone for confirmations), `Noise` (sensor & motor noise + dropouts), `Drag Obs`.
* **Telemetry Plot (Bottom-Left, Collapsed by Default):**
  * 10-second rolling plot of **Ultrasonic Distance (`0–100 cm`, cyan)** with a dashed red **`15 cm` stop line** and **Robot Speed (`0–40 cm/s`, amber)**.
* **Console Window:** Automatically appears as a separate window below `Robot Inspector` when using `Wokwi Backend`.

---

## 3. Physics & Power Model ([`sim/web/physics.js`](sim/web/physics.js))

### Differential-Drive Kinematics (Real-World Units)
* **Wheel diameter:** `0.074 m` (~2.9 in, radius $r = 0.037\text{ m}$)
* **Wheelbase:** $L = 0.116\text{ m}$
* **Collision footprint:** Circular radius $R = 0.075\text{ m}$ with smooth penetration projection against walls and oriented obstacle boxes (soft wall sliding).
* **Voltage-Dependent N20 Speed (Unregulated DRV8833 + 1S LiPo):**
  * Nominal max linear speed at $V_{\text{nom}} = 3.7\text{ V}$: $v_{\text{nom}} = 0.30\text{ m/s}$.
  * Motor deadband: $V_0 = 1.2\text{ V}$.
  * Effective speed scales with live battery voltage:
    $$v_{L,R} = u_{L,R} \cdot v_{\text{nom}} \cdot \max\!\left(0,\; \frac{V_{\text{batt}} - V_0}{V_{\text{nom}} - V_0}\right)$$
  * Wheel angular rotation: $\Delta\phi_{L,R} = \frac{v_{L,R,\text{rim}}\,\Delta t}{r}$.

### Rubber-on-Desk Wheel Slippage Model
* **Friction Coefficient:** $\mu = 0.65$ (rubber tire on smooth laminate desk), $g = 9.81\text{ m/s}^2$, drive-wheel normal load share $k_{\text{load}} = 0.30$.
* **Traction-Limited Longitudinal Acceleration & Braking:** Ground wheel velocity $v_{L,R,\text{actual}}$ is slew-limited by $a_{\max} = \mu g k_{\text{load}} \approx 1.91\text{ m/s}^2$, producing realistic startup wheelspin and braking coast instead of instantaneous velocity jumps.
* **Lateral Turning Scrub:** Tight differential pivots lose ~5% angular velocity due to lateral tire scrub: $\omega = \frac{v_R - v_L}{L}\cdot\bigl(1 - 0.14(1 - \mu)\bigr)$.
* **Surface Traction Noise (`Noise` ON):** Effective friction varies per tick as $\mu_{\text{eff}} = \text{clamp}\bigl(\mu(1 + \mathcal{N}(0, 0.08)),\; 0.35,\; 0.90\bigr)$ to simulate dusty or slick desk spots.

### Battery Drain & Current Draw
* **Drain Rate Switch (`Demo` | `Real`):**
  * `Demo` (default): `(|uL| + |uR|) * 0.04 V/s` (~`0.08 V/s` full throttle; drains `4.20 V → 3.50 V` in ~9 s for quick demos).
  * `Real`: `(|uL| + |uR|) * 0.00005 V/s + 0.00002 V/s` idle (~2–2.5 hr realistic runtime on a 1S 1000 mAh 803040 LiPo).
* **Voltage Sim Slider:** Drag to override battery voltage (`2.50 V – 4.20 V`); click `Auto` to unlock back to dynamic drain, or `Chg` / `CHARGE` to reset to `4.20 V`.
* **Live Current Draw (`mA`):** Estimates `110 mA` ESP32 + sensor idle draw plus `~140 mA` per N20 motor at full duty scaled by voltage (`~110–390 mA`).

---

## 4. Sensor Models & Noise Injection

When **`Noise`** is enabled in the inspector, all four noise/dropout terms activate:

| Subsystem | Clean Model | Noise & Dropout Model (`Noise` ON) |
| --- | --- | --- |
| **Ultrasonic (HC-SR04)** | 3-ray cone (`-10°`, `0°`, `+10°`) from `ultrasonic_link`, min hit clamped to `2–400 cm` | Additive Gaussian jitter $\mathcal{N}(0,\; \sigma = 0.8\text{ cm})$ **+ 3% reading dropout** (simulated echo timeout → `400.0 cm`) |
| **3-Ch IR Line Array** | Exact point-to-polyline distance at `ir_left_link`, `ir_center_link`, `ir_right_link` (`dist <= width / 2` → `1`) | Spatial sample jitter $\mathcal{N}(0,\; \sigma = 1.5\text{ mm})$ in $(x, y)$ **+ 2% per-channel dropout** (glare/bounce miss → `0`) |
| **N20 Motors** | Symmetric L/R speed | Static uniform L/R speed bias in `[-4%, +4%]` (re-rolled on enable) + per-tick multiplicative jitter $\mathcal{N}(1.0,\; \sigma = 0.5\%)$ |
| **Current Sensor** | Deterministic `110–390 mA` model | Additive Gaussian jitter $\mathcal{N}(0,\; \sigma = 4\text{ mA})$ |

---

## 5. URDF & Future STL Swap ([`robot/desk_companion.urdf`](robot/desk_companion.urdf))

All links follow ROS Z-up, X-forward, Y-left conventions in meters. To replace primitive shapes with your final CAD `.stl` exports, drop them into `robot/meshes/` and uncomment the `<mesh filename="meshes/<name>.stl" scale="0.001 0.001 0.001"/>` tags in [`robot/desk_companion.urdf`](robot/desk_companion.urdf):

| URDF Link | Joint | STL Path |
| --- | --- | --- |
| `base_link` | root | `meshes/base_chassis.stl` |
| `top_plate_link` | `top_plate_joint` (`fixed`) | `meshes/top_plate.stl` |
| `left_wheel_link` | `left_wheel_joint` (`continuous`, Y-axis) | `meshes/wheel.stl` |
| `right_wheel_link` | `right_wheel_joint` (`continuous`, Y-axis) | `meshes/wheel.stl` |
| `ultrasonic_link` | `ultrasonic_joint` (`fixed`) | `meshes/ultrasonic_mount.stl` |
| `line_array_link` | `line_array_joint` (`fixed`) | `meshes/line_array.stl` |

---

## 6. Primitive YAML Scenes (`scenes/*.yaml`)

Included presets:
* [`scenes/line_track.yaml`](scenes/line_track.yaml) — Closed 22-point stadium tape loop (`28 mm` wide) + perimeter walls + movable center obstacle.
* [`scenes/desk_roam.yaml`](scenes/desk_roam.yaml) — Rectangular desk-edge tape boundary + 2 interior obstacle boxes.
* [`scenes/corridor_test.yaml`](scenes/corridor_test.yaml) — L-shaped corridor walls + `90°` reference tape for turn & obstacle-stop validation.

Add any new `.yaml` file to `scenes/` and it appears automatically in the top-bar dropdown.

---

## 7. Serial Bridge Protocol ([`sim/server.py`](sim/server.py) ↔ [`main.py`](main.py))

* **ESP32 → Bridge (`@T`, emitted on change & ~15 Hz while moving):**
  ```text
  @T <l_norm> <r_norm> <r> <g> <b> <beep_seq> <state>
  ```
* **Bridge → ESP32 (`\x1e@S ...\x1f`, 20 Hz, RS/US binary-framed with no newline):**
  ```text
  \x1e@S <dist_cm> <ir_l> <ir_c> <ir_r> <batt_v>\x1f
  ```
  `main.py` demuxes incoming characters non-blockingly so 20 Hz sensor frames never collide with commands you type in the Wokwi Serial Monitor.
