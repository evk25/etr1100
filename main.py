"""
Desk Companion Robot with Wheels + Case 2 Safety & Diagnostics
Adapted from TechTalkies (95_Chatbot_on_wheels / ESP32 Desk Companion Robot)
with Line Sensor + HC-SR04 Ultrasonic Sensor + N20 DC Motors (DRV8833 PWM).
No OLED, No IMU.

Hardware:
- 2x N20 DC Gear Motors via DRV8833 H-Bridge (Left: GPIO 13/14, Right: GPIO 19/18)
- HC-SR04 Ultrasonic Sensor (TRIG: GPIO 5, ECHO: GPIO 17)
- 3-Channel IR Line Array (L: GPIO 35, C: GPIO 32, R: GPIO 39)
- Discrete Buttons: START (GPIO 27), PET/TOUCH (GPIO 4), E-STOP (GPIO 26)
- Common-Cathode RGB Status/Fault LED (R: GPIO 12, G: GPIO 25, B: GPIO 33) + Buzzer (GPIO 15)
- Battery Monitor ADC via Resistor Voltage Divider (GPIO 34)
"""

import sys
from machine import Pin, ADC
from utime import sleep
try:
    from utime import ticks_ms, ticks_diff
except ImportError:
    ticks_ms = None
    ticks_diff = None
from src.led import RGBLED
from src.button import Button
from src.buzzer import Buzzer
from src.motor import DCMotor
from src.hcsr04 import HCSR04
from src.line_array import LineArray

try:
    import uselect
    _spoll = uselect.poll()
    _spoll.register(sys.stdin, uselect.POLLIN)
except Exception:
    _spoll = None


# --- HARDWARE CONFIGURATION ---
status_led = RGBLED(12, 25, 33)                 # RGB Status/Fault LED (R, G, B)
start_btn = Button(27)                          # Discrete START Button
estop_pin = Pin(26, Pin.IN, Pin.PULL_UP)        # Discrete Instructor E-Stop (active LOW)
touch_pin = Pin(4, Pin.IN, Pin.PULL_UP)         # Discrete PET / TOUCH Button (active LOW)
my_buzz = Buzzer(15)                            # Buzzer

# N20 DC Gear Motors via DRV8833 (IN1, IN2 PWM pins)
left_motor = DCMotor(13, 14)
right_motor = DCMotor(19, 18)

# 3-Channel IR Line Array (L: GPIO 35, C: GPIO 32, R: GPIO 39; 0 = Safe Desk, 1 = Black Line)
line_array = LineArray(35, 32, 39)
line_sensor = line_array.center
LINE_DETECTED = 1

# Ultrasonic Obstacle Sensor (HC-SR04)
ultrasonic = HCSR04(trigger_pin=5, echo_pin=17)
OBSTACLE_STOP_CM = 15

# Battery Monitor via 1:2 Voltage Divider on ADC GPIO 34 (1S 803040 LiPo: 3.3V - 4.2V)
battery_adc = ADC(Pin(34))
battery_adc.atten(ADC.ATTN_11DB)
FULL_BATTERY_V = 4.2
CRIT_BATTERY_V = 3.3
LOW_BATTERY_V = 3.5
BATTERY_DRAIN_PER_SEC = 0.08                    # Simulated voltage drop per second of motor runtime
battery_drain_v = 0.0

# --- MOTION & SAFETY CONSTANTS ---
DEFAULT_DRIVE_DUTY = 700                        # PWM duty (0-1023) for N20 motors
TURN_DUTY = 420                                 # ~41% PWM for smooth, controllable turns
MS_PER_90_DEG = 778                             # Calibrated turn duration for 90 deg at 3.7V nominal
MS_PER_DEGREE = MS_PER_90_DEG / 90.0
LOOP_TICK_MS = 10                               # Sensor polling interval during motion
DEFAULT_LINE_TIMEOUT_MS = 4000

emergency_stop = False

# --- TELEMETRY & VIRTUAL SIM OVERRIDE STATE ---
_sim_dist_cm = None
_sim_batt_v = None
_sim_active = False

_motor_l_norm = 0.0
_motor_r_norm = 0.0
_rgb_state = (0, 0, 0)
_beep_seq = 0
_robot_state = "READY"
_roam_active = False
_telemetry_tick = 0
_last_telemetry_sig = None

_orig_beep_once = my_buzz.beep_once


def _tracked_beep_once():
    global _beep_seq
    _beep_seq += 1
    emit_telemetry(force=True)
    _orig_beep_once()


my_buzz.beep_once = _tracked_beep_once


def set_led(r, g, b):
    global _rgb_state
    rn = 1 if r else 0
    gn = 1 if g else 0
    bn = 1 if b else 0
    status_led.set_color(rn, gn, bn)
    _rgb_state = (rn, gn, bn)


def set_motors(left_duty, right_duty):
    global _motor_l_norm, _motor_r_norm
    if left_duty > 0:
        duty_l = min(1023, int(left_duty))
        left_motor.forward(duty_l)
        _motor_l_norm = duty_l / 1023.0
    elif left_duty < 0:
        duty_l = min(1023, int(-left_duty))
        left_motor.reverse(duty_l)
        _motor_l_norm = -(duty_l / 1023.0)
    else:
        left_motor.stop()
        _motor_l_norm = 0.0

    if right_duty > 0:
        duty_r = min(1023, int(right_duty))
        right_motor.forward(duty_r)
        _motor_r_norm = duty_r / 1023.0
    elif right_duty < 0:
        duty_r = min(1023, int(-right_duty))
        right_motor.reverse(duty_r)
        _motor_r_norm = -(duty_r / 1023.0)
    else:
        right_motor.stop()
        _motor_r_norm = 0.0


def emit_telemetry(force=False):
    """Emits @T telemetry frame on change or every ~6 ticks (~15 Hz) while moving."""
    global _telemetry_tick, _last_telemetry_sig
    l_val = round(_motor_l_norm, 2)
    r_val = round(_motor_r_norm, 2)
    if abs(l_val) < 0.005:
        l_val = 0.0
    if abs(r_val) < 0.005:
        r_val = 0.0
    sig = (l_val, r_val, _rgb_state[0], _rgb_state[1], _rgb_state[2], _beep_seq, _robot_state)
    moving = (_motor_l_norm != 0.0) or (_motor_r_norm != 0.0)
    changed = (sig != _last_telemetry_sig)

    if force or changed:
        _last_telemetry_sig = sig
        _telemetry_tick = 0
        ts_suffix = f" {ticks_ms()}" if ticks_ms is not None else ""
        print(
            f"@T {l_val:.2f} {r_val:.2f} "
            + f"{_rgb_state[0]} {_rgb_state[1]} {_rgb_state[2]} "
            + f"{_beep_seq} {_robot_state}{ts_suffix}"
        )
    elif moving:
        _telemetry_tick += 1
        if _telemetry_tick >= 6:
            _telemetry_tick = 0
            ts_suffix = f" {ticks_ms()}" if ticks_ms is not None else ""
            print(
                f"@T {l_val:.2f} {r_val:.2f} "
                + f"{_rgb_state[0]} {_rgb_state[1]} {_rgb_state[2]} "
                + f"{_beep_seq} {_robot_state}{ts_suffix}"
            )


def apply_sim_frame(parts):
    """Silently parses @S <dist_cm> <ir_l> <ir_c> <ir_r> <batt_v> and updates virtual sensors."""
    global _sim_dist_cm, _sim_batt_v, _sim_active
    if len(parts) < 6:
        return
    try:
        dist_token = parts[1].upper()
        if dist_token in ("NONE", "OOR", "INF", "NAN"):
            dist_val = None
        else:
            dist_val = float(parts[1])
            if dist_val < 0:
                dist_val = None
        ir_l = 1 if int(float(parts[2])) else 0
        ir_c = 1 if int(float(parts[3])) else 0
        ir_r = 1 if int(float(parts[4])) else 0
        batt_token = parts[5].upper()
        if batt_token in ("NONE", "NAN"):
            batt_val = None
        else:
            batt_val = round(max(0.0, float(parts[5])), 2)
    except (ValueError, IndexError):
        return

    _sim_dist_cm = dist_val
    _sim_batt_v = batt_val
    _sim_active = True
    line_array.set_override(ir_l, ir_c, ir_r)


def clear_sim_overrides():
    """Clears virtual sensor overrides and restores physical hardware readings."""
    global _sim_dist_cm, _sim_batt_v, _sim_active
    _sim_dist_cm = None
    _sim_batt_v = None
    _sim_active = False
    line_array.clear_override()


def trigger_estop(pin):
    """Hardware interrupt handler: stops motors and latches E-Stop immediately."""
    global emergency_stop, _motor_l_norm, _motor_r_norm
    emergency_stop = True
    left_motor.stop()
    right_motor.stop()
    _motor_l_norm = 0.0
    _motor_r_norm = 0.0


estop_pin.irq(trigger=Pin.IRQ_FALLING, handler=trigger_estop)


def stop_motors():
    global _motor_l_norm, _motor_r_norm
    left_motor.stop()
    right_motor.stop()
    _motor_l_norm = 0.0
    _motor_r_norm = 0.0


# --- DIAGNOSTICS & TELEMETRY ---
def read_battery():
    """Returns (voltage_v, percentage, state_str) for a 1S LiPo via 1:2 divider."""
    if _sim_active and _sim_batt_v is not None:
        batt_v = round(max(0.0, _sim_batt_v), 2)
    else:
        raw = battery_adc.read()
        pin_v = (raw / 4095.0) * 3.3
        batt_v = round(max(0.0, (pin_v * 2.0) - battery_drain_v), 2)
    pct = int(((batt_v - CRIT_BATTERY_V) / (FULL_BATTERY_V - CRIT_BATTERY_V)) * 100)
    pct = max(0, min(100, pct))
    if batt_v < CRIT_BATTERY_V:
        state = "CRIT"
    elif batt_v < LOW_BATTERY_V:
        state = "LOW"
    else:
        state = "OK"
    return batt_v, pct, state


def drain_battery(duration_ms):
    global battery_drain_v
    battery_drain_v += (duration_ms / 1000.0) * BATTERY_DRAIN_PER_SEC


def format_battery_report():
    batt_v, pct, state = read_battery()
    return f"BATT:{batt_v:.2f}V ({pct}%) [{state}]"


def alert_fault(reason, detail="", source="ROBOT"):
    """Immediately stops motors, then triggers red RGB LED, buzzer, and serial fault alert."""
    global _robot_state
    stop_motors()
    set_led(1, 0, 0)
    _robot_state = "FAULT"
    emit_telemetry(force=True)
    print(f"[FAULT][{source}] {reason} | {detail}")
    for _ in range(3):
        my_buzz.beep_once()
        sleep(0.12)


def read_obstacle_cm():
    """Safely reads ultrasonic distance; returns None if out of range or sensor error."""
    if _sim_active:
        return _sim_dist_cm
    try:
        return ultrasonic.distance_cm()
    except OSError:
        return None


def react_to_pet():
    """Desk companion happy reaction when petted/touched."""
    global _robot_state
    stop_motors()
    set_led(0, 0, 1)
    _robot_state = "PET"
    emit_telemetry(force=True)
    print("[COMPANION] Pet detected! Happy chirp :)")
    my_buzz.beep_once()
    sleep(0.08)
    my_buzz.beep_once()


def check_safety_monitors(tick_count, check_obstacle=True):
    """Checks E-Stop, Battery, and Ultrasonic Obstacle safety interlocks."""
    if emergency_stop or estop_pin.value() == 0:
        return ("ESTOP", "Instructor Stop")

    if tick_count % 10 == 0:
        batt_v, pct, state = read_battery()
        if state != "OK":
            return ("LOW_BATT", f"Batt {batt_v}V {pct}%")

    if check_obstacle and tick_count % 5 == 0:
        dist = read_obstacle_cm()
        if dist is not None and dist < OBSTACLE_STOP_CM:
            return ("OBSTACLE", f"Blocked at {dist}cm")

    return None


def process_live_serial():
    """Processes pending @S frames or STOP/ESTOP/PET/CHARGE commands during motion."""
    global battery_drain_v, _sim_batt_v, emergency_stop
    for _ in range(16):
        line = poll_serial_command()
        if line is None:
            break
        stripped = line.strip()
        if not stripped:
            continue
        parts = stripped.split()
        if parts[0] == "@S":
            apply_sim_frame(parts)
            continue
        cmd = parts[0].upper()
        if cmd in ("STOP", "ESTOP", "RESET"):
            if cmd == "ESTOP":
                emergency_stop = True
                stop_motors()
            elif cmd == "RESET" and estop_pin.value() != 0:
                emergency_stop = False
                stop_motors()
            return cmd
        if cmd == "PET":
            return "PET"
        if cmd == "CHARGE":
            battery_drain_v = 0.0
            if _sim_active and _sim_batt_v is not None:
                _sim_batt_v = FULL_BATTERY_V
            print(f"[INFO] Battery recharged | {format_battery_report()}")
    return None


# --- MOTION PRIMITIVES (N20 PWM TIMED CONTROL) ---
def turn_degrees(target_deg, duty=TURN_DUTY):
    """
    Timed differential turn for N20 DC gear motors via DRV8833.
    Positive degrees = turn right (CW), Negative degrees = turn left (CCW).
    Returns (status_str, achieved_deg, elapsed_ms).
    """
    global emergency_stop, _robot_state
    if emergency_stop or estop_pin.value() == 0:
        alert_fault("E-STOP ACTIVE", "Send RESET to clear", source="ROBOT")
        return ("ESTOP", 0.0, 0)

    set_led(1, 1, 0)
    if not _roam_active:
        _robot_state = "TURN"

    batt_v, pct, state = read_battery()
    if state != "OK":
        alert_fault("LOW BATT", f"{batt_v}V ({pct}%)", source="ROBOT")
        return ("LOW_BATT", 0.0, 0)

    # Compensate open-loop turn duration for live 1S LiPo voltage (nominal 3.7V, deadband 1.2V)
    v_scale = max(0.25, (batt_v - 1.2) / (3.7 - 1.2))
    target_ms = int(round((abs(target_deg) * MS_PER_DEGREE) / v_scale))
    if target_ms <= 0:
        if not _roam_active:
            set_led(0, 1, 0)
            _robot_state = "READY"
            emit_telemetry()
        return ("REACHED", 0.0, 0)

    direction_right = target_deg >= 0
    my_buzz.beep_once()
    print(f"[RUN] TURN {target_deg:+.1f} deg ({target_ms}ms, duty={duty}) | {format_battery_report()}")

    if direction_right:
        set_motors(duty, -duty)
    else:
        set_motors(-duty, duty)

    start_ms = ticks_ms() if ticks_ms is not None else None
    elapsed_ms = 0
    tick = 0
    while elapsed_ms < target_ms:
        serial_ev = process_live_serial()
        if serial_ev in ("STOP", "ESTOP", "RESET"):
            if serial_ev == "RESET":
                stop_motors()
                set_led(0, 1, 0)
                _robot_state = "READY"
                emit_telemetry(force=True)
                achieved = ((elapsed_ms * v_scale) / MS_PER_DEGREE) * (1 if direction_right else -1)
                return ("STOPPED", round(achieved, 2), elapsed_ms)
            reason = "E-STOP" if serial_ev == "ESTOP" else "CMD STOP"
            src = "ROBOT" if serial_ev == "ESTOP" else "PROGRAM"
            alert_fault(reason, "Emergency Stop" if serial_ev == "ESTOP" else "Software Stop", source=src)
            achieved = ((elapsed_ms * v_scale) / MS_PER_DEGREE) * (1 if direction_right else -1)
            return ("ESTOP" if serial_ev == "ESTOP" else "STOPPED", round(achieved, 2), elapsed_ms)
        if serial_ev == "PET" or touch_pin.value() == 0:
            react_to_pet()
            achieved = ((elapsed_ms * v_scale) / MS_PER_DEGREE) * (1 if direction_right else -1)
            return ("PETTED", round(achieved, 2), elapsed_ms)

        fault = check_safety_monitors(tick, check_obstacle=False)
        if fault is not None:
            status, detail = fault
            alert_fault(status, detail, source="ROBOT")
            achieved = ((elapsed_ms * v_scale) / MS_PER_DEGREE) * (1 if direction_right else -1)
            return (status, round(achieved, 2), elapsed_ms)

        emit_telemetry()
        rem_ms = target_ms - elapsed_ms
        step_ms = LOOP_TICK_MS if rem_ms > LOOP_TICK_MS else rem_ms
        sleep(step_ms / 1000.0)
        if start_ms is not None:
            new_elapsed = ticks_diff(ticks_ms(), start_ms)
            dt_ms = max(0, new_elapsed - elapsed_ms)
            elapsed_ms = new_elapsed
        else:
            dt_ms = step_ms
            elapsed_ms += step_ms
        tick += 1
        drain_battery(dt_ms)

    stop_motors()
    if not _roam_active:
        set_led(0, 1, 0)
        _robot_state = "READY"
    emit_telemetry()
    achieved = ((elapsed_ms * v_scale) / MS_PER_DEGREE) * (1 if direction_right else -1)
    my_buzz.beep_once()
    print(f"[DONE] TURN REACHED | target={target_deg:.1f} actual={achieved:.2f} elapsed={elapsed_ms}ms")
    return ("REACHED", round(achieved, 2), elapsed_ms)


def move_forward(duration_ms=DEFAULT_LINE_TIMEOUT_MS, duty=DEFAULT_DRIVE_DUTY, stop_on_line=True):
    """
    Drives both N20 motors forward with E-Stop, Battery, Ultrasonic, Touch, and Line checks.
    """
    global emergency_stop, _robot_state
    if emergency_stop or estop_pin.value() == 0:
        alert_fault("E-STOP ACTIVE", "Send RESET to clear", source="ROBOT")
        return ("ESTOP", 0)

    set_led(1, 1, 0)
    if not _roam_active:
        _robot_state = "LINE" if stop_on_line else "FORWARD"

    batt_v, pct, state = read_battery()
    if state != "OK":
        alert_fault("LOW BATT", f"{batt_v}V ({pct}%)", source="ROBOT")
        return ("LOW_BATT", 0)

    if duration_ms <= 0:
        if not _roam_active:
            set_led(0, 1, 0)
            _robot_state = "READY"
            emit_telemetry()
        return ("COMPLETED", 0)

    my_buzz.beep_once()
    print(f"[RUN] FORWARD {duration_ms}ms duty={duty} stop_on_line={stop_on_line} | {format_battery_report()}")

    set_motors(duty, duty)

    start_ms = ticks_ms() if ticks_ms is not None else None
    elapsed_ms = 0
    tick = 0
    status = "COMPLETED"

    while elapsed_ms < duration_ms:
        serial_ev = process_live_serial()
        if serial_ev in ("STOP", "ESTOP", "RESET"):
            if serial_ev == "RESET":
                stop_motors()
                set_led(0, 1, 0)
                _robot_state = "READY"
                emit_telemetry(force=True)
                return ("STOPPED", elapsed_ms)
            reason = "E-STOP" if serial_ev == "ESTOP" else "CMD STOP"
            src = "ROBOT" if serial_ev == "ESTOP" else "PROGRAM"
            alert_fault(reason, "Emergency Stop" if serial_ev == "ESTOP" else "Software Stop", source=src)
            return ("ESTOP" if serial_ev == "ESTOP" else "STOPPED", elapsed_ms)
        if serial_ev == "PET":
            react_to_pet()
            return ("PETTED", elapsed_ms)

        fault = check_safety_monitors(tick, check_obstacle=True)
        if fault is not None:
            status, detail = fault
            alert_fault(status, detail, source="ROBOT")
            return (status, elapsed_ms)

        if touch_pin.value() == 0:
            react_to_pet()
            return ("PETTED", elapsed_ms)

        if stop_on_line and line_array.center_value() == LINE_DETECTED:
            status = "REACHED"
            break

        emit_telemetry()
        rem_ms = duration_ms - elapsed_ms
        step_ms = LOOP_TICK_MS if rem_ms > LOOP_TICK_MS else rem_ms
        sleep(step_ms / 1000.0)
        if start_ms is not None:
            new_elapsed = ticks_diff(ticks_ms(), start_ms)
            dt_ms = max(0, new_elapsed - elapsed_ms)
            elapsed_ms = new_elapsed
        else:
            dt_ms = step_ms
            elapsed_ms += step_ms
        tick += 1
        drain_battery(dt_ms)

    stop_motors()
    if stop_on_line and status != "REACHED":
        status = "NO_LINE"
        if not _roam_active:
            alert_fault("NO LINE", f"Ran {elapsed_ms}ms", source="PROGRAM")
        else:
            emit_telemetry()
    else:
        if not _roam_active:
            set_led(0, 1, 0)
            _robot_state = "READY"
        emit_telemetry()
        my_buzz.beep_once()
        print(f"[DONE] FORWARD {status} | elapsed={elapsed_ms}ms")

    return (status, elapsed_ms)


def line_follow(timeout_ms=15000, base_duty=440):
    """
    Closed-loop 3-channel IR line following with live @S sensor updates and safety checks.
    Tuned for 2.9-inch wheels + unregulated 1S LiPo N20 speed scaling.
    Returns (status_str, elapsed_ms).
    """
    global emergency_stop, _robot_state
    if emergency_stop or estop_pin.value() == 0:
        alert_fault("E-STOP ACTIVE", "Send RESET to clear", source="ROBOT")
        return ("ESTOP", 0)

    set_led(1, 1, 0)
    _robot_state = "LINEFOLLOW"

    batt_v, pct, state = read_battery()
    if state != "OK":
        alert_fault("LOW BATT", f"{batt_v}V ({pct}%)", source="ROBOT")
        return ("LOW_BATT", 0)

    my_buzz.beep_once()
    print(f"[RUN] LINEFOLLOW {timeout_ms}ms base_duty={base_duty} | {format_battery_report()}")

    start_ms = ticks_ms() if ticks_ms is not None else None
    elapsed_ms = 0
    tick = 0
    lost_ms = 0
    last_dir = -1

    while elapsed_ms < timeout_ms:
        serial_ev = process_live_serial()
        if serial_ev in ("STOP", "ESTOP", "RESET"):
            if serial_ev == "RESET":
                stop_motors()
                set_led(0, 1, 0)
                _robot_state = "READY"
                emit_telemetry(force=True)
                return ("STOPPED", elapsed_ms)
            reason = "E-STOP" if serial_ev == "ESTOP" else "CMD STOP"
            src = "ROBOT" if serial_ev == "ESTOP" else "PROGRAM"
            alert_fault(reason, "Emergency Stop" if serial_ev == "ESTOP" else "Software Stop", source=src)
            return ("ESTOP" if serial_ev == "ESTOP" else "STOPPED", elapsed_ms)
        if serial_ev == "PET":
            react_to_pet()
            return ("PETTED", elapsed_ms)

        fault = check_safety_monitors(tick, check_obstacle=True)
        if fault is not None:
            status, detail = fault
            alert_fault(status, detail, source="ROBOT")
            return (status, elapsed_ms)

        if touch_pin.value() == 0:
            react_to_pet()
            return ("PETTED", elapsed_ms)

        l_ir, c_ir, r_ir = line_array.read()
        pattern = (l_ir, c_ir, r_ir)
        line_lost_this_tick = False

        if pattern == (0, 1, 0):
            left_d, right_d = base_duty, base_duty
            lost_ms = 0
        elif pattern == (1, 1, 0):
            left_d, right_d = int(base_duty * 0.50), base_duty
            last_dir = -1
            lost_ms = 0
        elif pattern == (1, 0, 0):
            left_d, right_d = int(base_duty * 0.05), base_duty
            last_dir = -1
            lost_ms = 0
        elif pattern == (0, 1, 1):
            left_d, right_d = base_duty, int(base_duty * 0.50)
            last_dir = 1
            lost_ms = 0
        elif pattern == (0, 0, 1):
            left_d, right_d = base_duty, int(base_duty * 0.05)
            last_dir = 1
            lost_ms = 0
        elif pattern == (1, 1, 1) or pattern == (1, 0, 1):
            left_d, right_d = int(base_duty * 0.65), int(base_duty * 0.65)
            lost_ms = 0
        else:
            line_lost_this_tick = True
            if lost_ms > 2500:
                alert_fault("NO LINE", f"Lost line >2500ms (elapsed={elapsed_ms}ms)", source="PROGRAM")
                return ("NO_LINE", elapsed_ms)
            if last_dir < 0:
                left_d, right_d = -int(base_duty * 0.45), int(base_duty * 0.55)
            else:
                left_d, right_d = int(base_duty * 0.55), -int(base_duty * 0.45)

        set_motors(left_d, right_d)
        emit_telemetry()
        rem_ms = timeout_ms - elapsed_ms
        step_ms = LOOP_TICK_MS if rem_ms > LOOP_TICK_MS else rem_ms
        sleep(step_ms / 1000.0)
        if start_ms is not None:
            new_elapsed = ticks_diff(ticks_ms(), start_ms)
            dt_ms = max(0, new_elapsed - elapsed_ms)
            elapsed_ms = new_elapsed
        else:
            dt_ms = step_ms
            elapsed_ms += step_ms
        if line_lost_this_tick:
            lost_ms += dt_ms
        tick += 1
        drain_battery(dt_ms)

    stop_motors()
    set_led(0, 1, 0)
    _robot_state = "READY"
    emit_telemetry()
    my_buzz.beep_once()
    print(f"[DONE] LINEFOLLOW COMPLETED | elapsed={elapsed_ms}ms")
    return ("COMPLETED", elapsed_ms)


def roam(cycles=3, chunk_ms=1000):
    """
    Desk Companion autonomous roaming mode:
    Drives forward, avoids ultrasonic obstacles and line/desk edges by turning,
    and stops happily if petted.
    """
    global _roam_active, _robot_state
    print(f"[COMPANION] Starting desk roam for {cycles} cycles...")
    _roam_active = True
    _robot_state = "ROAM"
    try:
        for _ in range(cycles):
            status, _ = move_forward(duration_ms=chunk_ms, stop_on_line=True)
            if status in ("ESTOP", "LOW_BATT", "PETTED", "STOPPED"):
                return status
            if status in ("OBSTACLE", "REACHED"):
                print(f"[COMPANION] {status} detected -> turning 90 deg to avoid.")
                _robot_state = "ROAM"
                set_led(1, 1, 0)
                turn_status, _, _ = turn_degrees(90.0)
                if turn_status != "REACHED":
                    return turn_status
            else:
                _robot_state = "ROAM"
                set_led(1, 1, 0)
                turn_status, _, _ = turn_degrees(45.0)
                if turn_status != "REACHED":
                    return turn_status
        print("[COMPANION] Roam complete.")
        set_led(0, 1, 0)
        _robot_state = "READY"
        emit_telemetry()
        return "COMPLETED"
    finally:
        _roam_active = False


def run_turn_validation(trials=10, target_deg=90.0):
    """Runs N consecutive turn tests and reports how many landed within +/- 5 deg."""
    print(f"[TEST] Starting {trials}-trial turn validation (target={target_deg} deg, pass<=5.0 deg)")
    passed = 0
    for i in range(1, trials + 1):
        status, measured, _ = turn_degrees(target_deg)
        err = abs(measured - target_deg)
        ok = (status == "REACHED") and (err <= 5.0)
        if ok:
            passed += 1
        print(f"  Trial {i}/{trials}: status={status} measured={measured:.2f} err={err:.2f} -> {'PASS' if ok else 'FAIL'}")
        if status != "REACHED":
            print(f"[TEST] Aborted ({status}).")
            break
        sleep(0.3)
    print(f"[TEST] Result: {passed}/{trials} turns within +/-5 deg")


# --- SERIAL COMMAND INTERFACE ---
def print_help():
    print("Accepted Commands:")
    print("  HELP                     - Show this command list")
    print("  STATUS                   - Report battery, sensors, and system state")
    print("  BATTERY                  - Report battery voltage, %, and health")
    print("  CHARGE                   - Reset simulated battery drain back to 100%")
    print("  TURN <deg>               - Differential N20 turn (e.g. TURN 90, TURN -90)")
    print("  FORWARD <ms>             - Drive straight for N ms with safety checks")
    print("  LINE [timeout_ms]        - Drive forward until line sensor triggers")
    print("  LINEFOLLOW [timeout_ms]  - Follow black line with 3-ch IR array")
    print("  ROAM [cycles]            - Desk companion roam with obstacle/line avoidance")
    print("  PET                      - Trigger happy pet reaction")
    print("  TEST_TURN [n] [deg]      - Run N-trial turn repeatability test (default 10x90)")
    print("  STOP                     - Trigger immediate safety stop")


def print_status():
    batt_v, pct, state = read_battery()
    dist = read_obstacle_cm()
    dist_str = f"{dist}cm" if dist is not None else "OOR"
    estop_str = "ACTIVE" if (emergency_stop or estop_pin.value() == 0) else "OK"
    ir_l, ir_c, ir_r = line_array.read()
    print(
        f"STATUS | BATT:{batt_v:.2f}V({pct}%)[{state}] | "
        + f"DIST:{dist_str} | IR:[{ir_l},{ir_c},{ir_r}] | LINE:{ir_c} | "
        + f"PET:{1 if touch_pin.value() == 0 else 0} | ESTOP:{estop_str}"
    )


def handle_command(raw_line):
    global battery_drain_v, _sim_batt_v, emergency_stop, _robot_state
    stripped = raw_line.strip()
    if not stripped:
        return
    parts = stripped.split()
    if parts[0] == "@S":
        apply_sim_frame(parts)
        return
    cmd = parts[0].upper()

    if cmd == "HELP":
        print_help()
    elif cmd == "STATUS":
        print_status()
    elif cmd == "BATTERY":
        print(format_battery_report())
    elif cmd == "CHARGE":
        battery_drain_v = 0.0
        if _sim_active and _sim_batt_v is not None:
            _sim_batt_v = FULL_BATTERY_V
        print(f"[INFO] Battery recharged | {format_battery_report()}")
    elif cmd == "PET":
        react_to_pet()
    elif cmd == "START":
        if emergency_stop or estop_pin.value() == 0:
            alert_fault("E-STOP ACTIVE", "Send RESET to clear", source="ROBOT")
        else:
            roam(cycles=2)
    elif cmd == "ROAM":
        try:
            cycles = int(parts[1]) if len(parts) > 1 else 3
            roam(cycles=cycles)
        except ValueError:
            print("[FAULT][PROGRAM] INVALID CMD: cycles must be an integer")
    elif cmd == "TURN":
        if len(parts) < 2:
            print("[FAULT][PROGRAM] INVALID CMD: Usage TURN <degrees>")
            return
        try:
            deg = float(parts[1])
            turn_degrees(deg)
        except ValueError:
            print("[FAULT][PROGRAM] INVALID CMD: degrees must be a number")
    elif cmd == "FORWARD":
        if len(parts) < 2:
            print("[FAULT][PROGRAM] INVALID CMD: Usage FORWARD <ms>")
            return
        try:
            ms = int(parts[1])
            move_forward(duration_ms=ms, stop_on_line=False)
        except ValueError:
            print("[FAULT][PROGRAM] INVALID CMD: ms must be an integer")
    elif cmd == "LINE":
        try:
            ms = int(parts[1]) if len(parts) > 1 else DEFAULT_LINE_TIMEOUT_MS
            move_forward(duration_ms=ms, stop_on_line=True)
        except ValueError:
            print("[FAULT][PROGRAM] INVALID CMD: timeout_ms must be an integer")
    elif cmd == "LINEFOLLOW":
        try:
            ms = int(parts[1]) if len(parts) > 1 else 15000
            line_follow(timeout_ms=ms)
        except ValueError:
            print("[FAULT][PROGRAM] INVALID CMD: timeout_ms must be an integer")
    elif cmd == "TEST_TURN":
        try:
            n = int(parts[1]) if len(parts) > 1 else 10
            deg = float(parts[2]) if len(parts) > 2 else 90.0
            run_turn_validation(trials=n, target_deg=deg)
        except ValueError:
            print("[FAULT][PROGRAM] INVALID CMD: Usage TEST_TURN [trials] [degrees]")
    elif cmd == "STOP":
        alert_fault("CMD STOP", "Software Stop", source="PROGRAM")
    elif cmd == "ESTOP":
        emergency_stop = True
        alert_fault("E-STOP", "Emergency Stop Latched (send RESET to clear)", source="ROBOT")
    elif cmd == "RESET":
        if estop_pin.value() == 0:
            alert_fault("E-STOP HELD", "Release physical E-Stop first", source="ROBOT")
        else:
            emergency_stop = False
            stop_motors()
            set_led(0, 1, 0)
            _robot_state = "READY"
            emit_telemetry(force=True)
            print("[INFO] E-STOP reset -> READY")
    else:
        print(f"[FAULT][PROGRAM] UNKNOWN CMD '{cmd}'. Type HELP for commands.")


_cmd_buf = []
_sim_buf = []
_in_sim_frame = False


def poll_serial_command():
    """Non-blocking character demuxer: silently consumes \\x1e@S ...\\x1f frames while preserving user keystrokes."""
    global _in_sim_frame
    if _spoll is None:
        return None
    for _ in range(128):
        if not _spoll.poll(0):
            break
        ch = sys.stdin.read(1)
        if not ch:
            break
        if ch == "\x1e":
            _in_sim_frame = True
            _sim_buf[:] = []
        elif ch == "\x1f":
            if _in_sim_frame:
                frame = "".join(_sim_buf).strip()
                _sim_buf[:] = []
                _in_sim_frame = False
                if frame.startswith("@S"):
                    apply_sim_frame(frame.split())
        elif _in_sim_frame:
            if len(_sim_buf) < 64:
                _sim_buf.append(ch)
        elif ch in ("\r", "\n"):
            if _cmd_buf:
                line = "".join(_cmd_buf)
                _cmd_buf[:] = []
                return line
        elif ch in ("\x08", "\x7f"):
            if _cmd_buf:
                _cmd_buf.pop()
        else:
            if len(_cmd_buf) < 128:
                _cmd_buf.append(ch)
    return None


# --- STARTUP & MAIN LOOP ---
print("=== Desk Companion Robot (N20 PWM + 3-Ch IR + Ultrasonic, No OLED/IMU) ===")
print_status()
print_help()

while True:
    if not emergency_stop and estop_pin.value() != 0:
        set_led(0, 1, 0)
        stop_motors()
        _robot_state = "READY"
        emit_telemetry()

    batt_v, pct, state = read_battery()
    if state != "OK":
        alert_fault("LOW BATT", f"{batt_v}V ({pct}%)", source="ROBOT")
        for _ in range(100):
            cmd_line = poll_serial_command()
            if read_battery()[2] == "OK":
                break
            if cmd_line is not None:
                stripped = cmd_line.strip()
                if stripped.startswith("@S"):
                    handle_command(cmd_line)
                    if read_battery()[2] == "OK":
                        break
                elif stripped:
                    handle_command(cmd_line)
                    break
            sleep(0.02)
        continue

    estop_alerted = False
    while True:
        if emergency_stop or estop_pin.value() == 0:
            stop_motors()
            if not estop_alerted:
                alert_fault("E-STOP HELD", "Release E-Stop or send RESET", source="ROBOT")
                estop_alerted = True
            # Still poll serial so RESET / STATUS / HELP can clear E-STOP
            for _ in range(16):
                cmd_line = poll_serial_command()
                if cmd_line is None:
                    break
                stripped = cmd_line.strip()
                if not stripped:
                    continue
                handle_command(cmd_line)
                if not emergency_stop and estop_pin.value() != 0:
                    estop_alerted = False
                    break
            if not emergency_stop and estop_pin.value() != 0:
                break
            sleep(0.05)
            continue
        estop_alerted = False

        if touch_pin.value() == 0:
            react_to_pet()
            sleep(1.5)
            break

        handled_cmd = False
        for _ in range(16):
            cmd_line = poll_serial_command()
            if cmd_line is None:
                break
            stripped = cmd_line.strip()
            if not stripped:
                continue
            if stripped.startswith("@S"):
                handle_command(cmd_line)
                continue
            handle_command(cmd_line)
            handled_cmd = True
            break

        if handled_cmd:
            if _robot_state in ("FAULT", "PET"):
                sleep(0.8)
            break

        if start_btn.is_pressed():
            roam(cycles=2)
            sleep(0.5)
            break

        sleep(0.02)
