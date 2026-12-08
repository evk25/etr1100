"""
Desk Companion Robot with Wheels + Case 2 Safety & Diagnostics
Adapted from TechTalkies (95_Chatbot_on_wheels / ESP32 Desk Companion Robot)
with Line Sensor + HC-SR04 Ultrasonic Sensor + N20 DC Motors (DRV8833 PWM).
No OLED, No IMU.

Hardware:
- 2x N20 DC Gear Motors via DRV8833 H-Bridge (Left: GPIO 13/14, Right: GPIO 19/18)
- HC-SR04 Ultrasonic Sensor (TRIG: GPIO 5, ECHO: GPIO 17)
- Digital Line Sensor (GPIO 32)
- Discrete Buttons: START (GPIO 27), PET/TOUCH (GPIO 4), E-STOP (GPIO 26)
- Common-Cathode RGB Status/Fault LED (R: GPIO 12, G: GPIO 25, B: GPIO 33) + Buzzer (GPIO 15)
- Battery Monitor ADC (GPIO 34)
"""

import sys
from machine import Pin, ADC
from utime import sleep
from src.led import RGBLED
from src.button import Button
from src.buzzer import Buzzer
from src.motor import DCMotor
from src.hcsr04 import HCSR04
from src.servo import HeadingServo
from src.tm1637 import TM1637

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

# N20 DC Gear Motors via DRV8833 (IN1, IN2 PWM pins) + Wokwi wheel visualizer STEP/DIR pins
left_motor = DCMotor(13, 14, step_pin=21, dir_pin=22)
right_motor = DCMotor(19, 18, step_pin=21, dir_pin=2)

# Visual Heading Indicator Servo (GPIO 23, 0-180 deg, centered at 90 deg)
heading_servo = HeadingServo(23, initial_angle=90.0)

# Simulation-only 4-digit 7-segment battery voltage display (CLK=16, DIO=0)
batt_display = TM1637(clk_pin=16, dio_pin=0)

# Line Sensor (Digital OUT on GPIO 32: 0 = Safe Desk, 1 = Black Line / Edge)
line_sensor = Pin(32, Pin.IN)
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
TURN_DUTY = 650
MS_PER_90_DEG = 450                             # Calibrated turn duration for 90 deg
MS_PER_DEGREE = MS_PER_90_DEG / 90.0
LOOP_TICK_MS = 10                               # Sensor polling interval during motion
DEFAULT_LINE_TIMEOUT_MS = 4000

emergency_stop = False


def trigger_estop(pin):
    """Hardware interrupt handler: stops motors and latches E-Stop immediately."""
    global emergency_stop
    emergency_stop = True
    left_motor.stop()
    right_motor.stop()


estop_pin.irq(trigger=Pin.IRQ_FALLING, handler=trigger_estop)


def stop_motors():
    left_motor.stop()
    right_motor.stop()


# --- DIAGNOSTICS & TELEMETRY ---
def read_battery():
    """Returns (voltage_v, percentage, state_str) for a 1S LiPo via 1:2 divider."""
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


def update_battery_display():
    batt_v, _, _ = read_battery()
    batt_display.show_voltage(batt_v)


def drain_battery(duration_ms):
    global battery_drain_v
    battery_drain_v += (duration_ms / 1000.0) * BATTERY_DRAIN_PER_SEC


def format_battery_report():
    batt_v, pct, state = read_battery()
    return f"BATT:{batt_v:.2f}V ({pct}%) [{state}]"


def alert_fault(reason, detail="", source="ROBOT"):
    """Immediately stops motors, then triggers red RGB LED, buzzer, and serial fault alert."""
    stop_motors()
    status_led.red()
    print(f"[FAULT][{source}] {reason} | {detail}")
    for _ in range(3):
        my_buzz.beep_once()
        sleep(0.12)


def read_obstacle_cm():
    """Safely reads ultrasonic distance; returns None if out of range or sensor error."""
    try:
        return ultrasonic.distance_cm()
    except OSError:
        return None


def react_to_pet():
    """Desk companion happy reaction when petted/touched."""
    stop_motors()
    status_led.blue()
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


# --- MOTION PRIMITIVES (N20 PWM TIMED CONTROL) ---
def turn_degrees(target_deg, duty=TURN_DUTY):
    """
    Timed differential turn for N20 DC gear motors via DRV8833.
    Positive degrees = turn right (CW), Negative degrees = turn left (CCW).
    Returns (status_str, achieved_deg, elapsed_ms).
    """
    global emergency_stop
    emergency_stop = False
    status_led.yellow()

    batt_v, pct, state = read_battery()
    if state != "OK":
        alert_fault("LOW BATT", f"{batt_v}V ({pct}%)", source="ROBOT")
        return ("LOW_BATT", 0.0, 0)

    if estop_pin.value() == 0:
        alert_fault("E-STOP HELD", "Release E-Stop", source="ROBOT")
        return ("ESTOP", 0.0, 0)

    target_ms = int(round(abs(target_deg) * MS_PER_DEGREE))
    if target_ms <= 0:
        return ("REACHED", 0.0, 0)

    direction_right = target_deg >= 0
    my_buzz.beep_once()
    print(f"[RUN] TURN {target_deg:+.1f} deg ({target_ms}ms, duty={duty}) | {format_battery_report()}")

    if direction_right:
        left_motor.forward(duty)
        right_motor.reverse(duty)
    else:
        left_motor.reverse(duty)
        right_motor.forward(duty)

    start_angle = heading_servo.angle
    if direction_right and start_angle >= 175.0:
        start_angle = 0.0
        heading_servo.set_angle(start_angle)
    elif not direction_right and start_angle <= 5.0:
        start_angle = 180.0
        heading_servo.set_angle(start_angle)

    elapsed_ms = 0
    tick = 0
    while elapsed_ms < target_ms:
        fault = check_safety_monitors(tick, check_obstacle=False)
        if fault is not None:
            status, detail = fault
            alert_fault(status, detail, source="ROBOT")
            achieved = (elapsed_ms / MS_PER_DEGREE) * (1 if direction_right else -1)
            return (status, round(achieved, 2), elapsed_ms)

        left_motor.pulse_step(steps=2)
        sleep(LOOP_TICK_MS / 1000.0)
        elapsed_ms += LOOP_TICK_MS
        tick += 1
        drain_battery(LOOP_TICK_MS)
        progress = min(1.0, elapsed_ms / target_ms)
        heading_servo.set_angle(start_angle + progress * target_deg)
        if tick % 10 == 0:
            update_battery_display()

    stop_motors()
    update_battery_display()
    status_led.green()
    achieved = (elapsed_ms / MS_PER_DEGREE) * (1 if direction_right else -1)
    my_buzz.beep_once()
    print(f"[DONE] TURN REACHED | target={target_deg:.1f} actual={achieved:.2f} elapsed={elapsed_ms}ms")
    return ("REACHED", round(achieved, 2), elapsed_ms)


def move_forward(duration_ms=DEFAULT_LINE_TIMEOUT_MS, duty=DEFAULT_DRIVE_DUTY, stop_on_line=True):
    """
    Drives both N20 motors forward with E-Stop, Battery, Ultrasonic, Touch, and Line checks.
    """
    global emergency_stop
    emergency_stop = False
    status_led.yellow()

    batt_v, pct, state = read_battery()
    if state != "OK":
        alert_fault("LOW BATT", f"{batt_v}V ({pct}%)", source="ROBOT")
        return ("LOW_BATT", 0)

    if estop_pin.value() == 0:
        alert_fault("E-STOP HELD", "Release E-Stop", source="ROBOT")
        return ("ESTOP", 0)

    my_buzz.beep_once()
    print(f"[RUN] FORWARD {duration_ms}ms duty={duty} stop_on_line={stop_on_line} | {format_battery_report()}")

    left_motor.forward(duty)
    right_motor.forward(duty)

    elapsed_ms = 0
    tick = 0
    status = "COMPLETED"

    while elapsed_ms < duration_ms:
        fault = check_safety_monitors(tick, check_obstacle=True)
        if fault is not None:
            status, detail = fault
            alert_fault(status, detail, source="ROBOT")
            return (status, elapsed_ms)

        if touch_pin.value() == 0:
            react_to_pet()
            return ("PETTED", elapsed_ms)

        if stop_on_line and line_sensor.value() == LINE_DETECTED:
            status = "REACHED"
            break

        left_motor.pulse_step(steps=2)
        sleep(LOOP_TICK_MS / 1000.0)
        elapsed_ms += LOOP_TICK_MS
        tick += 1
        drain_battery(LOOP_TICK_MS)
        if tick % 10 == 0:
            update_battery_display()

    stop_motors()
    update_battery_display()
    if stop_on_line and status != "REACHED":
        status = "NO_LINE"
        alert_fault("NO LINE", f"Ran {elapsed_ms}ms", source="PROGRAM")
    else:
        my_buzz.beep_once()
        print(f"[DONE] FORWARD {status} | elapsed={elapsed_ms}ms")

    return (status, elapsed_ms)


def roam(cycles=3, chunk_ms=1000):
    """
    Desk Companion autonomous roaming mode:
    Drives forward, avoids ultrasonic obstacles and line/desk edges by turning,
    and stops happily if petted.
    """
    print(f"[COMPANION] Starting desk roam for {cycles} cycles...")
    for _ in range(cycles):
        status, _ = move_forward(duration_ms=chunk_ms, stop_on_line=True)
        if status in ("ESTOP", "LOW_BATT", "PETTED"):
            return status
        if status in ("OBSTACLE", "REACHED"):
            print(f"[COMPANION] {status} detected -> turning 90 deg to avoid.")
            turn_status, _, _ = turn_degrees(90.0)
            if turn_status != "REACHED":
                return turn_status
        else:
            turn_status, _, _ = turn_degrees(45.0)
            if turn_status != "REACHED":
                return turn_status
    print("[COMPANION] Roam complete.")
    return "COMPLETED"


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
        if status in ("ESTOP", "LOW_BATT"):
            print("[TEST] Aborted due to safety/hardware fault.")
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
    print("  ROAM [cycles]            - Desk companion roam with obstacle/line avoidance")
    print("  PET                      - Trigger happy pet reaction")
    print("  TEST_TURN [n] [deg]      - Run N-trial turn repeatability test (default 10x90)")
    print("  STOP                     - Trigger immediate safety stop")


def print_status():
    batt_v, pct, state = read_battery()
    dist = read_obstacle_cm()
    dist_str = f"{dist}cm" if dist is not None else "OOR"
    estop_str = "ACTIVE" if (emergency_stop or estop_pin.value() == 0) else "OK"
    print(
        f"STATUS | BATT:{batt_v:.2f}V({pct}%)[{state}] | "
        + f"DIST:{dist_str} | LINE:{line_sensor.value()} | "
        + f"PET:{1 if touch_pin.value() == 0 else 0} | ESTOP:{estop_str}"
    )


def handle_command(raw_line):
    parts = raw_line.strip().split()
    if not parts:
        return
    cmd = parts[0].upper()

    if cmd == "HELP":
        print_help()
    elif cmd == "STATUS":
        print_status()
    elif cmd == "BATTERY":
        update_battery_display()
        print(format_battery_report())
    elif cmd == "CHARGE":
        global battery_drain_v
        battery_drain_v = 0.0
        update_battery_display()
        print(f"[INFO] Battery recharged | {format_battery_report()}")
    elif cmd == "PET":
        react_to_pet()
    elif cmd == "ROAM":
        cycles = int(parts[1]) if len(parts) > 1 else 3
        roam(cycles=cycles)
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
        ms = int(parts[1]) if len(parts) > 1 else DEFAULT_LINE_TIMEOUT_MS
        move_forward(duration_ms=ms, stop_on_line=True)
    elif cmd == "TEST_TURN":
        n = int(parts[1]) if len(parts) > 1 else 10
        deg = float(parts[2]) if len(parts) > 2 else 90.0
        run_turn_validation(trials=n, target_deg=deg)
    elif cmd == "STOP":
        alert_fault("CMD STOP", "Software Stop", source="PROGRAM")
    else:
        print(f"[FAULT][PROGRAM] UNKNOWN CMD '{cmd}'. Type HELP for commands.")


def poll_serial_command():
    if _spoll is None:
        return None
    if _spoll.poll(0):
        return sys.stdin.readline()
    return None


# --- STARTUP & MAIN LOOP ---
print("=== Desk Companion Robot (N20 PWM + Line + Ultrasonic, No OLED/IMU) ===")
update_battery_display()
print_status()
print_help()

while True:
    emergency_stop = False
    status_led.green()
    stop_motors()

    batt_v, pct, state = read_battery()
    batt_display.show_voltage(batt_v)
    if state != "OK":
        alert_fault("LOW BATT", f"{batt_v}V ({pct}%)", source="ROBOT")
        for _ in range(100):
            cmd_line = poll_serial_command()
            if cmd_line is not None:
                handle_command(cmd_line)
                break
            sleep(0.02)
        continue

    idle_tick = 0
    while True:
        if idle_tick % 10 == 0:
            update_battery_display()
        idle_tick += 1
        if emergency_stop or estop_pin.value() == 0:
            alert_fault("E-STOP HELD", "Release E-Stop", source="ROBOT")
            sleep(1)
            break

        if touch_pin.value() == 0:
            react_to_pet()
            sleep(1.5)
            break

        cmd_line = poll_serial_command()
        if cmd_line is not None:
            handle_command(cmd_line)
            sleep(1)
            break

        if start_btn.is_pressed():
            roam(cycles=2)
            sleep(1.0)
            break

        sleep(0.02)
