# Engineering & Education Guide — Desk Companion Robot

**ETR 1100 Innovation Track — Team 2**

This guide explains how the codebase is structured, how the robot behaves, which robotics and embedded-systems techniques are in use (and their real-world trade-offs), and how to extend the hardware, firmware, and 3D simulator for future iterations.

---

## 1. Codebase Structure

The repository is intentionally split into **four decoupled layers** so that the ESP32 firmware has zero dependency on the 3D simulator and runs identically on real hardware:

```text
etr1100/
├── main.py                  # ESP32 MicroPython state machine, motion primitives, safety & CLI
├── src/                     # Hardware Abstraction Layer (HAL) drivers for ESP32 peripherals
│   ├── motor.py             #   DRV8833 dual-pin PWM N20 motor driver
│   ├── line_array.py        #   3-channel IR reflectance array (GPIO 35, 32, 39) + sim override
│   ├── hcsr04.py            #   HC-SR04 ultrasonic pulse-echo distance driver (GPIO 5, 17)
│   ├── led.py               #   Common-cathode RGB status LED (GPIO 12, 25, 33)
│   ├── button.py            #   Debounced push-button input (START GPIO 27)
│   └── buzzer.py            #   PWM piezo tone driver (GPIO 15)
├── diagram.json             # Wokwi physical schematic (real hardware components only)
├── wokwi.toml               # Wokwi firmware binary + RFC2217 port (4000)
├── run_wokwi.sh             # Uploads main.py + src/*.py to Wokwi & soft-reboots (Ctrl+D)
├── sim/
│   ├── server.py            # Decoupled Python HTTP/WebSocket server + RFC2217 serial bridge
│   └── web/
│       ├── index.html       #   WPILib Glass / ImGui-style debug UI layout
│       ├── style.css        #   Utilitarian dark tool-window styling
│       ├── physics.js       #   Voltage-scaled N20 kinematics, collisions, sensors, noise/dropouts
│       ├── urdf_robot.js    #   Lightweight Three.js URDF + STL mesh loader
│       └── app.js           #   3D arena renderer, camera presets, overlays, telemetry plot, WebAudio
├── robot/
│   ├── desk_companion.urdf  # Standard ROS URDF defining real-world links, joints & sensor frames
│   └── meshes/              # Drop-in directory for future CAD .stl exports
├── scenes/                  # Primitive YAML arenas (walls, obstacles, 25–28 mm black tape tracks)
│   ├── line_track.yaml
│   ├── desk_roam.yaml
│   └── corridor_test.yaml
└── tests/
    └── test_circuit.py      # Pytest suite with mocked MicroPython hardware, URDF & YAML checks
```

---

## 2. Robot Behavior & State Machine

The robot operates as a **reactive, safety-first state machine** centered in [`main.py`](main.py):

```text
                     ┌──────────────────────────────┐
          boot /     │            READY             │  RGB: Green
          CHARGE     │  Motors OFF, polling inputs  │
                     └──────┬────────┬────────┬─────┘
                            │        │        │
        TURN / FORWARD /    │        │ PET    │ E-STOP / LOW BATT (<3.5V)
        LINE / LINEFOLLOW / │        │ button │ / OBSTACLE (<15cm)
        ROAM / START        ▼        ▼        ▼
                   ┌────────────┐ ┌─────┐ ┌───────┐
                   │   MOVING   │ │ PET │ │ FAULT │
                   │ RGB:Yellow │ │Blue │ │  Red  │
                   └─────┬──────┘ └─────┘ └───────┘
                         │  any safety fault       ▲
                         └─────────────────────────┘
```

### Core Features
1. **Safety Interlocks (Highest Priority):**
   - **Hardware E-Stop (`GPIO 26`, IRQ):** Immediately cuts both DRV8833 motor channels to `0` duty inside an interrupt handler (`trigger_estop`), latching `emergency_stop = True`.
   - **Battery Protection (`GPIO 34`, ADC):** Blocks new motion and aborts active motion below `3.50 V` (`LOW`) or `3.30 V` (`CRIT`), reporting `BATT:<v>V (<pct>%) [<state>]`.
   - **Obstacle Avoidance (`GPIO 5/17`, HC-SR04):** Halts forward motion immediately when an object is `< 15 cm` ahead.
   - **Fault Attribution:** Distinguishes `[FAULT][ROBOT]` (physical/safety faults: `ESTOP`, `LOW BATT`, `OBSTACLE`) from `[FAULT][PROGRAM]` (invalid command, `NO LINE` timeout, software `STOP`).
2. **Autonomous & Imperative Modes:**
   - `TURN <deg>` / `FORWARD <ms>`: Timed differential maneuvers with live safety monitoring.
   - `LINE [timeout_ms]`: Drives forward until the center IR sensor detects a boundary/desk-edge line.
   - `LINEFOLLOW [timeout_ms]`: Continuously tracks a black tape path using the 3-channel IR array (`L, C, R`).
   - `ROAM [cycles]` (or physical `START` button): Desk companion mode — drives forward, halts and pivots `90°` around obstacles or desk edges, and reacts happily if petted.
   - `PET` (or the physical `PET / TOUCH` button on `GPIO 4`): Stops motors, glows blue, and plays a happy chime. *(In the 3D simulator, clicking the translucent top plate triggers `E-STOP` for quick instructor access.)*
   - `TEST_TURN [n] [deg]`: Runs repeated turn trials to evaluate `±5°` repeatability.

---

## 3. Robotics & Embedded Techniques in Use

### A. Open-Loop Timed Dead Reckoning (`TURN`, `FORWARD`)
Because the current BOM uses **unencoded N20 DC gearmotors** with no IMU, `TURN <deg>` and `FORWARD <ms>` rely on **open-loop dead reckoning**: driving motors at a fixed PWM duty for a pre-calibrated duration (`MS_PER_90_DEG = 478 ms` at `TURN_DUTY = 650` and `3.7 V` nominal).

* **Engineering Trade-off (Why Battery Sag Matters):** An unregulated DRV8833 H-bridge feeds battery voltage straight to the N20 motors. As a 1S LiPo sags from `4.20 V` down to `3.50 V`, motor speed drops by ~28%, causing timed turns to slightly over-rotate when freshly charged and under-rotate near cutoff. Likewise, ±4% manufacturing mismatch between two N20 gearboxes causes straight runs to curve slightly. The 3D simulator models both effects explicitly so you can observe why closed-loop feedback is valuable in future revisions.

### B. 3-Channel Finite-State (Bang-Bang / Multi-Zone) Line Following
Instead of a continuous PID loop (which requires analog reflectance or 5+ sensors), `LINEFOLLOW` uses a **discrete 3-bit finite-state controller** over `(ir_L, ir_C, ir_R)` tuned for `2.9"` wheels and `28 mm` tape (`base_duty = 440`):

| `(L, C, R)` | Interpretation | Left Duty | Right Duty | Behavior |
| :---: | :--- | :---: | :---: | :--- |
| `(0, 1, 0)` | Centered | `1.00 × base` | `1.00 × base` | Straight |
| `(1, 1, 0)` | Drifting right | `0.50 × base` | `1.00 × base` | Gentle left arc |
| `(1, 0, 0)` | Far right | `0.05 × base` | `1.00 × base` | Pivot left (no reverse overshoot) |
| `(0, 1, 1)` | Drifting left | `1.00 × base` | `0.50 × base` | Gentle right arc |
| `(0, 0, 1)` | Far left | `1.00 × base` | `0.05 × base` | Pivot right |
| `(1, 1, 1)` | Wide tape / junction | `0.65 × base` | `0.65 × base` | Slow straight |
| `(0, 0, 0)` | Line lost | `-0.45 / +0.55` | `+0.55 / -0.45` | Search spin toward `last_dir` (fault after `2.5 s`) |

* **Why `+0.05` instead of reverse `-0.35` on `(1,0,0)`?** Reversing the inner wheel during a single-sensor hit creates high angular acceleration that overshoots a `28 mm` tape under serial/sensor latency. A gentle `+0.05` pivot keeps the center sensor smoothly re-entering the tape without hunting.

### C. Differential-Drive Kinematics & Soft Collision Resolution
In [`sim/web/physics.js`](sim/web/physics.js), the 2D chassis pose $(x, y, \theta)$ integrates at 60 FPS using standard unicycle/differential-drive kinematics:

$$v = \frac{v_R + v_L}{2}, \qquad \omega = \frac{v_R - v_L}{L}, \qquad \Delta\phi_{L,R} = \frac{v_{L,R}\,\Delta t}{r}$$

with $r = 0.037\text{ m}$, $L = 0.116\text{ m}$, and voltage-scaled speed:

$$v_{L,R,\text{cmd}} = u_{L,R} \cdot v_{\text{nom}} \cdot \max\!\left(0,\; \frac{V_{\text{batt}} - 1.2}{3.7 - 1.2}\right)$$

* **Rubber-on-Desk Wheel Slippage ($\mu = 0.65$):** Real tires cannot accelerate or brake instantaneously. Ground velocity is traction-limited to $a_{\max} = \mu g k_{\text{load}} \approx 1.91\text{ m/s}^2$ ($k_{\text{load}} = 0.30$), producing brief startup wheelspin, realistic braking distance on `E-STOP` / obstacle stops, and ~5% lateral tire scrub during tight pivots ($\omega_{\text{eff}} = \omega \cdot (1 - 0.14(1 - \mu))$). When **Noise** is enabled, $\mu_{\text{eff}}$ also varies by $\pm 8\%$ Gaussian noise to mimic dusty/slick patches on a desk.

Wall and obstacle collisions model the robot as a circle ($R = 0.075\text{ m}$) projected smoothly along contact normals (closest point on line segments and oriented bounding boxes) so the chassis slides realistically along walls instead of freezing or tunneling.

### D. Hardware Interrupts (IRQ) vs. Cooperative Polling
* **Asynchronous Hardware IRQ:** `estop_pin.irq(trigger=Pin.IRQ_FALLING, handler=trigger_estop)` runs immediately when `GPIO 26` falls, stopping PWM outputs even if `main.py` is mid-`sleep()`.
* **Cooperative 10 ms Control Loop:** Motion loops (`turn_degrees`, `move_forward`, `line_follow`) tick every `LOOP_TICK_MS = 10 ms`, interleaving safety checks, serial command/sensor demuxing, and telemetry without blocking.

### E. Non-Blocking Framed Serial Demultiplexing (`UART0`)
Both human-typed Wokwi commands and 20 Hz closed-loop simulator sensor updates share `UART0`. To prevent interleaving corruption:
* `sim/server.py` gates `@S` transmission until `main.py` is confirmed running (preventing REPL echo spam) and wraps sensor packets in ASCII Record/Unit Separators (`\x1e@S ...\x1f`, no newline).
* `poll_serial_command()` in `main.py` reads 1 byte at a time using `uselect.poll()`, routing `\x1e...\x1f` packets silently to `apply_sim_frame()` while accumulating normal user keystrokes (and Backspace) into `_cmd_buf` until Enter.

### F. Virtual Raycasting & Stochastic Sensor Noise / Dropout Modeling
* **Ultrasonic:** 3-ray fan (`-10°`, `0°`, `+10°`) intersected with all wall and obstacle edges, returning the minimum distance (`2–400 cm`).
* **Noise & Dropouts (`Noise` toggle):** Injects Box-Muller Gaussian jitter ($\sigma_{\text{US}} = 0.8\text{ cm}$, $\sigma_{\text{IR}} = 1.5\text{ mm}$, $\sigma_{\text{motor}} = 0.5\%$), static ±4% L/R motor bias, **3% ultrasonic echo dropouts** (timeout → `400 cm`), and **2% per-channel IR glare dropouts** (`0`), letting you stress-test control robustness before building physical hardware.

### G. URDF Kinematics & Coordinate Frames
[`robot/desk_companion.urdf`](robot/desk_companion.urdf) uses standard ROS coordinates (**X-forward, Y-left, Z-up**, meters). [`sim/web/urdf_robot.js`](sim/web/urdf_robot.js) applies a single root rotation (`urdfRoot.rotation.x = -Math.PI / 2`) to map cleanly into Three.js's Y-up scene without manual sign flips, while driving `left_wheel_joint` and `right_wheel_joint` directly from $\phi_L, \phi_R$.

---

## 4. How to Modify & Extend the Codebase

### Add a New Imperative Command
1. Implement your behavior function in [`main.py`](main.py) (follow the `move_forward` pattern: check `read_battery()` and `estop_pin`, loop at `LOOP_TICK_MS`, call `process_live_serial()`, `check_safety_monitors()`, and `emit_telemetry()`, and finish with `stop_motors()`).
2. Add an `elif cmd == "MY_CMD":` branch in `handle_command()` and document it in `print_help()`.
3. Add a unit test in [`tests/test_circuit.py`](tests/test_circuit.py) and run `.venv/bin/pytest -q`.

### Upgrade to Closed-Loop PID Control (Future Hardware)
* **Analog PID Line Following (Pololu QTR-3A on ADC1 `35, 32, 39`):**
  1. Replace `Pin.IN` in [`src/line_array.py`](src/line_array.py) with `ADC(Pin(p))` (`ATTN_11DB`) returning normalized reflectance `0.0–1.0`.
  2. Compute weighted line position error $e = \frac{-1 \cdot s_L + 0 \cdot s_C + 1 \cdot s_R}{s_L + s_C + s_R + \epsilon}$.
  3. Compute correction $u = K_p e + K_i \sum e\,\Delta t + K_d \frac{e - e_{\text{prev}}}{\Delta t}$ and drive `set_motors(base + u, base - u)`.
* **Closed-Loop `TURN <deg>` (Adding Wheel Encoders or an MPU6050 Gyro):**
  1. Add a driver in `src/` (e.g., `src/encoder.py` using `Pin.irq` pulse counters, or `src/imu.py` over I2C).
  2. In `turn_degrees()`, replace `while elapsed_ms < target_ms:` with `while abs(target_deg - measured_deg) > 1.5:` using proportional deceleration (`duty = clamp(Kp * err, min_duty, max_duty)`) so battery voltage sag no longer affects turn accuracy.

### Swap In Your Final CAD `.stl` Models
1. Export each rigid part from CAD in **millimeters** (standard STL units) with origins matching the link frames in [`robot/desk_companion.urdf`](robot/desk_companion.urdf).
2. Place them in `robot/meshes/` (`base_chassis.stl`, `top_plate.stl`, `wheel.stl`, `ultrasonic_mount.stl`, `line_array.stl`).
3. In [`robot/desk_companion.urdf`](robot/desk_companion.urdf), replace the primitive `<box>`/`<cylinder>` block with the commented `<mesh filename="meshes/<part>.stl" scale="0.001 0.001 0.001"/>` line. `sim/web/urdf_robot.js` loads `.stl` meshes automatically via Three.js `STLLoader`.

### Create a New YAML Arena Scene
1. Copy [`scenes/line_track.yaml`](scenes/line_track.yaml) to `scenes/my_scene.yaml`.
2. Edit `arena` (`width`, `depth`, `wall_height` in meters), `robot_start` (`x`, `y`, `yaw_deg`), `walls` (`start`, `end`), `obstacles` (`id`, `x`, `y`, `width`, `depth`, `height`, `yaw_deg`), and `lines` (`closed`, `width`, `points`).
3. Refresh `http://localhost:8080` — `sim/server.py` automatically discovers every `.yaml` file in `scenes/` and adds it to the top-bar dropdown.

### Add a New Physical Sensor to Wokwi & Tests
1. Wire the part in [`diagram.json`](diagram.json) using free ESP32 GPIOs (currently free: `GPIO 16, 21, 22, 23, 36`).
2. Add its MicroPython driver in `src/` and instantiate it in [`main.py`](main.py).
3. Add pin-mapping and behavior assertions in [`tests/test_circuit.py`](tests/test_circuit.py) and run `.venv/bin/pytest -q`.
