# Case 2: A Reliable Robot Controller — Handoff README

**ETR 1100 Innovation Track (B26) — Team 2** | Evan Kaba, Marko Jovanovic, Logan Holloway, Gianna Mattia  
**Live 3D Demo:** [evankaba.com/etr1100](https://evankaba.com/etr1100/) | **Deep Docs:** [ARCH.md](ARCH.md) · [simulator.md](simulator.md) · [education.md](education.md)

---

## 1. Problem, Solution & Business Case
- **Client & Problem:** A Worcester community organization teaching grades 6–8 students with a small team and tight budget had an inconsistent, bulky robot—students couldn't tell code bugs from hardware faults, pulling instructors away to troubleshoot.
- **Value Proposition:** A low-cost (**~$35–$55 BOM**, **$50 target retail** / under $100 kit), predictable ESP32 robot controller that eliminates troubleshooting friction with deterministic motion, clear `ROBOT` vs. `PROGRAM` fault feedback, automatic safety stops, and a 3D-printable chassis.
- **Hardware Architecture ([diagram.json](diagram.json)):** ESP32 DevKitC v4 (MicroPython v1.22), dual N20 DC gear motors via DRV8833 PWM (`GPIO 13/14, 19/18`), 3-ch IR line array (`GPIO 35/32/39`), HC-SR04 ultrasonic (`GPIO 5/17`, `< 15 cm` safety stop), 1S LiPo voltage divider (`GPIO 34`, `3.30V` CRIT / `3.50V` LOW / `4.20V` FULL), piezo buzzer (`GPIO 15`), RGB status LED (`GPIO 12/25/33`), `START` (`GPIO 27`), `PET` (`GPIO 4`), and hardware-interrupt `E-STOP` (`GPIO 26`).

## 2. Validation Results & Version 2 Changes
| Test / Metric | Result | Takeaway / V2 Change |
| :--- | :--- | :--- |
| **Turn Repeatability (`TEST_TURN 10 90`)** | **10 / 10 (100%)** within `±5°` in Wokwi | Verified consistent repeatable turning across consecutive trials. |
| **User Testing (3 adults new to robotics)** | All 3 asked for clearer, grouped inputs | **V2 Change:** Consolidated & labeled all controls in one panel, added one-click top-plate `E-STOP`, default Ultrasonic/State overlays, obstacle forward-block, FPV camera, and distinct Pet vs. Error audio cues. |

## 3. System Interface (Battery & Serial Commands)
- **Battery Format:** `BATT:<voltage>V (<percent>%) [<OK|LOW|CRIT>]` — halts motion and blocks new runs below `3.50V`.
- **Accepted Commands:** `HELP`, `STATUS`, `BATTERY`, `CHARGE`, `TURN <deg>`, `FORWARD <ms>`, `LINE [ms]`, `LINEFOLLOW [ms]`, `ROAM [cycles]`, `PET`, `TEST_TURN [n] [deg]`, `STOP` (plus `ESTOP` / `RESET` in the 3D simulator).

## 4. Repository Map & Quickstart
| Path | Purpose |
| :--- | :--- |
| [main.py](main.py), [src/](src/), [diagram.json](diagram.json) | ESP32 MicroPython controller firmware & Wokwi circuit schematic |
| [sim/server.py](sim/server.py), [sim/web/](sim/web/) | 3D Three.js visualizer (Direct Input + Wokwi WebSocket bridge) |
| [robot/desk_companion.urdf](robot/desk_companion.urdf), [scenes/](scenes/) | Robot URDF geometry & YAML test arenas (`desk_roam`, `line_track`, `corridor_test`) |
| [tests/test_circuit.py](tests/test_circuit.py) | Automated unit tests for circuit, safety stops, battery, and commands |

```bash
./install.sh                                      # 1. Create .venv, install deps, fetch MicroPython bin
.venv/bin/pytest -q                               # 2. Run automated unit tests
.venv/bin/python sim/server.py --standalone       # 3. Launch 3D sim standalone at http://localhost:8080
```
*For full Wokwi hardware-in-the-loop:* Start **Wokwi: Start Simulator** in VS Code (`F1`), run `./run_wokwi.sh` (do not click Reload afterward), then run `.venv/bin/python sim/server.py` and open `http://localhost:8080`.

## 5. Handoff & Next Steps
1. **Physical Prototype:** 3D-print the chassis, wire/integrate off-the-shelf electronics, and validate physical durability, battery life, and safety stops.
2. **Phased Adoption:** **Phase 1** Educator Instruction (staff run full curriculum) → **Phase 2** Pilot (~20 students, 10 robots) → **Phase 3** Full Adoption (200 students, 4 classes), supported by low-cost 3D-printed spare parts and modular curriculum updates.

---
**AI Disclosure:** Applied AI coding assistants (Claude / Gemini / Antigravity) were used to assist with MicroPython firmware scaffolding, Three.js 3D simulator development, debugging, unit testing, and documentation drafting. All engineering architecture decisions, hardware/BOM selections, validation tests, and final code were reviewed, verified, and understood by Team 2.
