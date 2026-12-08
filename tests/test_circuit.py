import json
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
DIAGRAM_PATH = ROOT / "diagram.json"
MAIN_PATH = ROOT / "main.py"

if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


@pytest.fixture
def diagram():
    with DIAGRAM_PATH.open() as f:
        return json.load(f)


_STATE = {
    "adc_raw": 2350,          # ~3.79V (1S LiPo OK)
    "estop_val": 1,
    "touch_val": 1,
    "line_val": 0,
    "pulse_us": 2000,
    "led_on": False,
    "rgb": (0, 0, 0),
    "beeps": 0,
    "pwm_duties": {},
}


def _install_micropython_mocks():
    if "machine" in sys.modules:
        return

    utime = types.ModuleType("utime")
    utime.sleep = lambda s: None
    utime.sleep_us = lambda s: None
    sys.modules["utime"] = utime
    sys.modules["time"] = utime

    machine = types.ModuleType("machine")

    class Pin:
        IN = 0
        OUT = 1
        PULL_UP = 2
        IRQ_FALLING = 3

        def __init__(self, pin, mode=0, pull=None):
            self.pin = pin
            self._val = 1 if pull == Pin.PULL_UP else 0

        def value(self, v=None):
            if v is not None:
                self._val = v
                if self.pin == 12:
                    _STATE["led_on"] = bool(v)
                    _STATE["rgb"] = (int(bool(v)), _STATE["rgb"][1], _STATE["rgb"][2])
                elif self.pin == 25:
                    _STATE["rgb"] = (_STATE["rgb"][0], int(bool(v)), _STATE["rgb"][2])
                elif self.pin == 33:
                    _STATE["rgb"] = (_STATE["rgb"][0], _STATE["rgb"][1], int(bool(v)))
                return v
            if self.pin == 26:
                return _STATE["estop_val"]
            if self.pin == 4:
                return _STATE["touch_val"]
            if self.pin == 32:
                return _STATE["line_val"]
            return self._val

        def irq(self, **kwargs):
            pass

    class ADC:
        ATTN_11DB = 0

        def __init__(self, pin):
            pass

        def atten(self, a):
            pass

        def read(self):
            return _STATE["adc_raw"]

    class PWM:
        def __init__(self, pin):
            self.pin_num = getattr(pin, "pin", pin)

        def freq(self, f):
            pass

        def duty(self, d):
            _STATE["pwm_duties"][self.pin_num] = d
            if self.pin_num == 15 and d > 0:
                _STATE["beeps"] += 1

    machine.Pin = Pin
    machine.ADC = ADC
    machine.PWM = PWM
    machine.time_pulse_us = lambda *args: _STATE["pulse_us"]
    sys.modules["machine"] = machine

    _install_micropython_mocks.src_code = (
        MAIN_PATH.read_text().split("# --- STARTUP & MAIN LOOP ---")[0]
    )


@pytest.fixture
def firmware_env():
    """Loads main.py functions with mocked MicroPython hardware peripherals."""
    _install_micropython_mocks()
    _STATE.update({
        "adc_raw": 2350,          # ~3.79V (1S LiPo OK)
        "estop_val": 1,           # 1 = released, 0 = pressed (active LOW)
        "touch_val": 1,           # 1 = released, 0 = petted (active LOW)
        "line_val": 0,            # 0 = white, 1 = black line
        "pulse_us": 2000,         # ~34 cm (clear)
        "led_on": False,
        "rgb": (0, 0, 0),
        "beeps": 0,
        "pwm_duties": {},
    })

    ns = {}
    exec(_install_micropython_mocks.src_code, ns)
    return ns, _STATE


# --- CIRCUIT / DIAGRAM.JSON TESTS ---

def test_diagram_has_n20_pwm_companion_parts_without_oled_or_imu(diagram):
    part_ids = {p["id"]: p["type"] for p in diagram["parts"]}
    expected = {
        "esp": "board-esp32-devkit-c-v4",
        "rgb_led": "wokwi-rgb-led",
        "btn1": "wokwi-pushbutton",
        "btn_estop": "wokwi-pushbutton",
        "btn_touch": "wokwi-pushbutton",
        "line_sw_l": "wokwi-slide-switch",
        "line_sw": "wokwi-slide-switch",
        "line_sw_r": "wokwi-slide-switch",
        "r_batt_top": "wokwi-resistor",
        "r_batt_bot": "wokwi-resistor",
        "bz1": "wokwi-buzzer",
        "ultrasonic1": "wokwi-hc-sr04",
        "mot_lf": "wokwi-led",
        "mot_lr": "wokwi-led",
        "mot_rf": "wokwi-led",
        "mot_rr": "wokwi-led",
    }
    for pid, ptype in expected.items():
        assert pid in part_ids, f"Missing part {pid} in diagram.json"
        assert part_ids[pid] == ptype

    for removed in ("imu1", "oled1", "stepper1", "stepper2", "wheel_l", "wheel_r", "heading_servo", "batt_disp", "batt_pot"):
        assert removed not in part_ids, f"{removed} should be removed from physical diagram"


def test_diagram_connections_reference_valid_parts(diagram):
    valid_ids = {p["id"] for p in diagram["parts"]} | {"$serialMonitor"}
    for src, dst, *_ in diagram["connections"]:
        src_id = src.split(":")[0]
        dst_id = dst.split(":")[0]
        assert src_id in valid_ids, f"Invalid connection source: {src}"
        assert dst_id in valid_ids, f"Invalid connection target: {dst}"


def test_diagram_esp32_pin_mapping_matches_firmware(diagram):
    conns = {(a, b) for a, b, *_ in diagram["connections"]}
    conns |= {(b, a) for a, b in list(conns)}

    assert ("esp:13", "mot_lf:A") in conns
    assert ("esp:14", "mot_lr:A") in conns
    assert ("esp:19", "mot_rf:A") in conns
    assert ("esp:18", "mot_rr:A") in conns
    assert ("esp:26", "btn_estop:2.r") in conns
    assert ("esp:4", "btn_touch:2.r") in conns
    assert ("esp:15", "bz1:2") in conns
    assert ("esp:12", "r1:2") in conns
    assert ("esp:25", "r_g:2") in conns
    assert ("esp:33", "r_b:2") in conns
    assert ("esp:34", "r_batt_top:2") in conns
    assert ("esp:34", "r_batt_bot:1") in conns
    assert ("esp:35", "line_sw_l:2") in conns
    assert ("esp:32", "line_sw:2") in conns
    assert ("esp:39", "line_sw_r:2") in conns
    assert ("esp:5", "ultrasonic1:TRIG") in conns
    assert ("esp:17", "ultrasonic1:ECHO") in conns


# --- FIRMWARE & COMPANION TESTS ---

def test_battery_reporting_ok_low_crit(firmware_env):
    ns, state = firmware_env

    state["adc_raw"] = 2350  # ~3.79V -> OK
    v, pct, status = ns["read_battery"]()
    assert status == "OK" and 45 <= pct <= 65
    assert "BATT:" in ns["format_battery_report"]()

    state["adc_raw"] = 2000  # ~3.22V -> CRIT
    v, pct, status = ns["read_battery"]()
    assert status == "CRIT" and pct == 0

    state["adc_raw"] = 2120  # ~3.42V -> LOW
    v, pct, status = ns["read_battery"]()
    assert status == "LOW"


@pytest.mark.parametrize("target", [90.0, -90.0])
def test_timed_n20_turn_within_5_degrees(firmware_env, target):
    ns, state = firmware_env
    status, measured, elapsed_ms = ns["turn_degrees"](target)
    assert status == "REACHED"
    assert abs(measured - target) <= 5.0
    assert elapsed_ms > 0
    # Motors must be stopped after turn completes
    assert state["pwm_duties"][13] == 0
    assert state["pwm_duties"][14] == 0
    assert state["pwm_duties"][18] == 0
    assert state["pwm_duties"][19] == 0


def test_estop_interrupt_halts_motion(firmware_env):
    ns, state = firmware_env
    state["estop_val"] = 0
    status, _ = ns["move_forward"](duration_ms=200, stop_on_line=False)
    assert status == "ESTOP"
    assert state["led_on"] is True
    assert state["beeps"] > 0


def test_estop_command_latches_and_clears(firmware_env):
    ns, state = firmware_env
    ns["handle_command"]("ESTOP")
    assert ns["emergency_stop"] is True
    assert state["led_on"] is True
    # START and motion must remain blocked while E-STOP is latched
    ns["handle_command"]("START")
    assert ns["emergency_stop"] is True
    status, _ = ns["move_forward"](duration_ms=200, stop_on_line=False)
    assert status == "ESTOP"
    # Only RESET unlatches E-STOP and restores READY
    ns["handle_command"]("RESET")
    assert ns["emergency_stop"] is False
    status, _ = ns["move_forward"](duration_ms=50, stop_on_line=False)
    assert status == "COMPLETED"


def test_obstacle_detection_halts_forward_motion(firmware_env):
    ns, state = firmware_env
    state["pulse_us"] = 500  # ~8 cm (< 15 cm threshold)
    status, _ = ns["move_forward"](duration_ms=200, stop_on_line=False)
    assert status == "OBSTACLE"
    assert state["led_on"] is True


def test_pet_touch_triggers_happy_chirp(firmware_env, capsys):
    ns, state = firmware_env
    state["touch_val"] = 0
    status, _ = ns["move_forward"](duration_ms=200, stop_on_line=False)
    assert status == "PETTED"
    assert state["beeps"] >= 2
    assert "Pet detected" in capsys.readouterr().out


def test_roam_avoids_obstacle_and_completes(firmware_env):
    ns, state = firmware_env
    state["pulse_us"] = 500  # Triggers OBSTACLE, then turns 90 deg
    status = ns["roam"](cycles=1, chunk_ms=100)
    assert status == "COMPLETED"


def test_line_sensor_stops_forward_run(firmware_env):
    ns, state = firmware_env
    state["line_val"] = 1
    status, elapsed = ns["move_forward"](duration_ms=200, stop_on_line=True)
    assert status == "REACHED"
    assert elapsed == 0


def test_serial_commands_status_and_help(firmware_env, capsys):
    ns, _ = firmware_env
    ns["handle_command"]("HELP")
    ns["handle_command"]("STATUS")
    ns["handle_command"]("BATTERY")
    out = capsys.readouterr().out
    assert "Accepted Commands:" in out
    assert "STATUS | BATT:" in out
    assert "BATT:" in out


# --- 3-CH IR, LINEFOLLOW, SIM BRIDGE & YAML SCENE TESTS ---

def test_line_array_and_sim_override(firmware_env):
    ns, state = firmware_env
    la = ns["line_array"]
    state["line_val"] = 1
    assert la.read() == (0, 1, 0)

    ns["handle_command"]("@S 42.5 1 0 1 3.95")
    assert la.read() == (1, 0, 1)
    assert ns["read_obstacle_cm"]() == 42.5
    v, pct, st = ns["read_battery"]()
    assert v == 3.95 and st == "OK"

    ns["clear_sim_overrides"]()
    assert la.read() == (0, 1, 0)


def test_linefollow_stops_on_obstacle(firmware_env):
    ns, _ = firmware_env
    ns["handle_command"]("@S 8.0 0 1 0 4.00")
    status, elapsed = ns["line_follow"](timeout_ms=500)
    assert status == "OBSTACLE"
    assert elapsed == 0
    ns["clear_sim_overrides"]()


def test_urdf_and_yaml_scenes_valid():
    import xml.etree.ElementTree as ET
    import yaml

    urdf_path = ROOT / "robot" / "desk_companion.urdf"
    assert urdf_path.exists()
    tree = ET.parse(urdf_path)
    links = {el.attrib["name"] for el in tree.getroot().findall("link")}
    for expected_link in (
        "base_link",
        "top_plate_link",
        "left_wheel_link",
        "right_wheel_link",
        "ultrasonic_link",
        "line_array_link",
        "ir_left_link",
        "ir_center_link",
        "ir_right_link",
    ):
        assert expected_link in links

    scene_files = sorted((ROOT / "scenes").glob("*.yaml"))
    assert len(scene_files) >= 3
    for sf in scene_files:
        data = yaml.safe_load(sf.read_text())
        assert "arena" in data and "robot_start" in data
        assert "walls" in data and "lines" in data

