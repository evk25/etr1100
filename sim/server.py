"""Decoupled Python web server and Wokwi RFC2217-to-WebSocket bridge."""

from __future__ import annotations

import argparse
import asyncio
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import json
import logging
import math
import mimetypes
from pathlib import Path
import threading
import time
from typing import Any

from aiohttp import WSMsgType, web
import serial
import yaml

# Ensure standard MIME types for robotics and ES module assets.
mimetypes.add_type("application/xml", ".urdf")
mimetypes.add_type("model/stl", ".stl")
mimetypes.add_type("text/javascript", ".js")
mimetypes.add_type("text/javascript", ".mjs")

logger = logging.getLogger("sim.server")

BASE_DIR = Path(__file__).resolve().parent.parent
WEB_DIR = BASE_DIR / "sim" / "web"
ROBOT_DIR = BASE_DIR / "robot"
SCENES_DIR = BASE_DIR / "scenes"

SENSOR_MIN_INTERVAL_S = 0.05  # ~20 Hz cap so UART0 is never flooded
RECONNECT_INTERVAL_S = 2.0
SERIAL_BAUDRATE = 115200
SERIAL_TIMEOUT_S = 0.05


@dataclass(frozen=True)
class ServerConfig:
    """Runtime configuration for the visualizer server and Wokwi bridge."""

    host: str = "127.0.0.1"
    port: int = 8080
    wokwi_url: str = "rfc2217://localhost:4000"
    default_scene: str = "line_track.yaml"
    standalone: bool = False
    web_dir: Path = WEB_DIR
    robot_dir: Path = ROBOT_DIR
    scenes_dir: Path = SCENES_DIR


def parse_telemetry_line(line: str) -> dict[str, Any] | None:
    """Parse an `@T <l> <r> <r> <g> <b> <beep_seq> <state>` line into a WS payload."""
    if not line.startswith("@T "):
        return None
    parts = line.split()
    if len(parts) < 8:
        return None
    try:
        l_norm = float(parts[1])
        r_norm = float(parts[2])
        r = int(parts[3])
        g = int(parts[4])
        b = int(parts[5])
        beep_seq = int(parts[6])
    except ValueError:
        return None
    if not (math.isfinite(l_norm) and math.isfinite(r_norm)):
        return None
    state = parts[7]
    sim_ms: int | None = None
    if len(parts) >= 9:
        try:
            sim_ms = int(parts[8])
        except ValueError:
            state = " ".join(parts[7:])
    payload: dict[str, Any] = {
        "type": "telemetry",
        "l": l_norm,
        "r": r_norm,
        "rgb": [r, g, b],
        "beep_seq": beep_seq,
        "state": state,
    }
    if sim_ms is not None:
        payload["sim_ms"] = sim_ms
    return payload


def format_sensor_line(msg: dict[str, Any]) -> str | None:
    """Format a browser `sensors` message wrapped in RS/US delimiters (`\\x1e@S ...\\x1f`) so it never collides with typed console input."""
    try:
        dist = float(msg["dist"])
        batt_v = float(msg["batt_v"])
        ir_raw = msg["ir"]
        if not isinstance(ir_raw, (list, tuple)) or len(ir_raw) < 3:
            return None
        ir_vals = [1 if int(ir_raw[i]) else 0 for i in range(3)]
    except (KeyError, TypeError, ValueError):
        return None
    if not (math.isfinite(dist) and math.isfinite(batt_v)):
        return None
    return f"\x1e@S {dist:.1f} {ir_vals[0]} {ir_vals[1]} {ir_vals[2]} {batt_v:.2f}\x1f"


def resolve_safe_path(base_dir: Path, rel_path: str) -> Path | None:
    """Resolve `rel_path` inside `base_dir` safely, rejecting traversal or missing files."""
    if not rel_path or "\x00" in rel_path or "\\" in rel_path or rel_path.startswith("/"):
        return None
    segments = rel_path.split("/")
    if any(seg in ("", ".", "..") for seg in segments):
        return None
    if not base_dir.is_dir():
        return None
    base_resolved = base_dir.resolve()
    target = (base_resolved / rel_path).resolve()
    if target == base_resolved or not target.is_relative_to(base_resolved):
        return None
    if not target.is_file():
        return None
    return target


class WokwiBridge:
    """Auto-reconnecting RFC2217 serial bridge and WebSocket client broadcaster."""

    def __init__(self, wokwi_url: str, standalone: bool = False) -> None:
        self.wokwi_url = wokwi_url
        self.mode: str = "standalone" if standalone else "wokwi"
        self.connected: bool = False
        self.firmware_ready: bool = False
        self.clients: set[web.WebSocketResponse] = set()

        self._loop: asyncio.AbstractEventLoop | None = None
        self._ser: serial.Serial | None = None
        self._ser_lock = threading.Lock()
        self._write_executor = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix="wokwi-tx"
        )
        self._stop_event = threading.Event()
        self._wake_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_sensor_tx: float = 0.0

    def status_payload(self) -> dict[str, Any]:
        """Build the `bridge_status` JSON payload."""
        return {
            "type": "bridge_status",
            "connected": self.connected,
            "mode": self.mode,
            "wokwi_url": self.wokwi_url,
        }

    def start(self, loop: asyncio.AbstractEventLoop) -> None:
        """Start the dedicated daemon thread for the RFC2217 serial bridge."""
        self._loop = loop
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._wake_event.clear()
        self._thread = threading.Thread(
            target=self._run_thread, name="wokwi-bridge", daemon=True
        )
        self._thread.start()

    async def stop(self) -> None:
        """Stop the bridge thread, close serial port, and close WebSocket clients."""
        self._stop_event.set()
        self._wake_event.set()
        self._close_serial()
        if self._thread is not None and self._thread.is_alive():
            await asyncio.get_running_loop().run_in_executor(
                None, self._thread.join, 2.0
            )
        self._write_executor.shutdown(wait=False, cancel_futures=True)
        for ws in list(self.clients):
            if not ws.closed:
                await ws.close()
        self.clients.clear()

    async def broadcast(self, payload: dict[str, Any]) -> None:
        """Broadcast a JSON message to all connected WebSocket clients."""
        if not self.clients:
            return
        raw = json.dumps(payload)
        dead: list[web.WebSocketResponse] = []
        for ws in list(self.clients):
            if ws.closed:
                dead.append(ws)
                continue
            try:
                await ws.send_str(raw)
            except (ConnectionError, RuntimeError):
                dead.append(ws)
        for ws in dead:
            self.clients.discard(ws)

    def _schedule_broadcast(self, payload: dict[str, Any]) -> None:
        """Thread-safe handoff to broadcast a payload on the aiohttp event loop."""
        loop = self._loop
        if loop is None or loop.is_closed():
            return
        loop.call_soon_threadsafe(
            lambda p=payload: asyncio.ensure_future(self.broadcast(p), loop=loop)
        )

    def _set_connected(self, value: bool) -> None:
        """Update connection state and broadcast `bridge_status` if it changed."""
        if self.connected == value:
            return
        self.connected = value
        self._schedule_broadcast(self.status_payload())

    def _close_serial(self) -> None:
        """Close the active serial port if open."""
        with self._ser_lock:
            ser = self._ser
            self._ser = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _write_sync(self, data: bytes) -> bool:
        """Blocking serial write executed in the single-worker TX executor."""
        with self._ser_lock:
            ser = self._ser
        if ser is None:
            return False
        try:
            ser.write(data)
            return True
        except (serial.SerialException, OSError, AttributeError, ValueError) as exc:
            logger.warning("Wokwi serial write failed: %s", exc)
            self._close_serial()
            self._wake_event.set()
            return False

    def _enqueue_write(self, text: str) -> None:
        """Schedule a non-blocking serial write from the asyncio event loop."""
        loop = self._loop
        if loop is None or loop.is_closed() or not self.connected:
            return
        loop.run_in_executor(self._write_executor, self._write_sync, text.encode("utf-8"))

    async def handle_browser_message(self, raw_text: str) -> None:
        """Handle an incoming JSON message from a browser WebSocket client."""
        try:
            msg = json.loads(raw_text)
        except json.JSONDecodeError:
            logger.debug("Ignoring malformed WebSocket JSON: %r", raw_text)
            return
        if not isinstance(msg, dict):
            return

        msg_type = msg.get("type")
        if msg_type == "sensors":
            if self.mode != "wokwi" or not self.connected or not self.firmware_ready:
                return
            now = time.monotonic()
            if now - self._last_sensor_tx < SENSOR_MIN_INTERVAL_S:
                return
            line = format_sensor_line(msg)
            if line is None:
                return
            self._last_sensor_tx = now
            self._enqueue_write(line)
        elif msg_type == "cmd":
            cmd_raw = msg.get("cmd")
            if not isinstance(cmd_raw, str):
                return
            cmd = cmd_raw.replace("\r", "").replace("\n", "").strip()
            if not cmd:
                return
            if self.mode == "wokwi":
                if self.connected:
                    self._enqueue_write(f"{cmd}\r\n")
                else:
                    await self.broadcast(
                        {"type": "log", "text": f"[bridge] not connected; dropped cmd: {cmd}"}
                    )
            else:
                await self.broadcast({"type": "log", "text": f"[standalone] > {cmd}"})
        elif msg_type == "set_mode":
            new_mode = msg.get("mode")
            if new_mode not in ("wokwi", "standalone"):
                return
            if new_mode != self.mode:
                logger.info("Switching bridge mode: %s -> %s", self.mode, new_mode)
                self.mode = new_mode
                if new_mode == "standalone":
                    self.connected = False
                    self._close_serial()
                self._wake_event.set()
                await self.broadcast(self.status_payload())

    def _dispatch_serial_line(self, line: str) -> None:
        """Parse a line received from Wokwi and broadcast telemetry or log."""
        if not line:
            return
        if "MicroPython v" in line or line.startswith(">>>"):
            self.firmware_ready = False
        telemetry = parse_telemetry_line(line)
        if telemetry is not None:
            self.firmware_ready = True
            self._schedule_broadcast(telemetry)
        else:
            if (
                "Desk Companion Robot" in line
                or line.startswith("STATUS |")
                or line.startswith("BATT:")
                or line.startswith("[RUN]")
                or line.startswith("[DONE]")
                or line.startswith("[INFO]")
                or line.startswith("[FAULT]")
            ):
                self.firmware_ready = True
            self._schedule_broadcast({"type": "log", "text": line})

    def _read_session(self, ser: serial.Serial) -> None:
        """Read lines from an open serial connection until disconnect or mode change."""
        buf = bytearray()
        while not self._stop_event.is_set() and self.mode == "wokwi":
            if not ser.is_open:
                raise serial.SerialException("Serial port closed")
            waiting = ser.in_waiting
            chunk = ser.read(waiting if waiting > 0 else 1)
            if not chunk:
                reader_thread = getattr(ser, "_thread", None)
                if reader_thread is not None and not reader_thread.is_alive():
                    raise serial.SerialException("RFC2217 remote closed connection")
                continue
            buf.extend(chunk)
            while b"\n" in buf:
                nl_idx = buf.index(b"\n")
                raw_line = bytes(buf[:nl_idx])
                del buf[: nl_idx + 1]
                line = raw_line.decode("utf-8", errors="replace").strip()
                self._dispatch_serial_line(line)

    def _wait_interruptible(self, seconds: float) -> None:
        """Sleep up to `seconds`, waking early on stop or mode change."""
        self._wake_event.wait(timeout=seconds)
        self._wake_event.clear()

    def _run_thread(self) -> None:
        """Auto-reconnecting Wokwi RFC2217 bridge loop."""
        last_err: str | None = None
        while not self._stop_event.is_set():
            if self.mode != "wokwi":
                self._close_serial()
                self._set_connected(False)
                self._wait_interruptible(0.5)
                continue

            ser: serial.Serial | None = None
            try:
                ser = serial.serial_for_url(
                    self.wokwi_url,
                    baudrate=SERIAL_BAUDRATE,
                    timeout=SERIAL_TIMEOUT_S,
                    write_timeout=0.5,
                )
                with self._ser_lock:
                    self._ser = ser
                last_err = None
                self.firmware_ready = False
                logger.info("Connected to Wokwi at %s", self.wokwi_url)
                self._set_connected(True)
                self._read_session(ser)
            except (serial.SerialException, OSError, EOFError, ValueError) as exc:
                err_msg = str(exc)
                if err_msg != last_err:
                    logger.info(
                        "Wokwi disconnected (%s); retrying every %.0fs",
                        err_msg,
                        RECONNECT_INTERVAL_S,
                    )
                    last_err = err_msg
            except Exception:
                logger.exception("Unexpected error in Wokwi bridge loop")
            finally:
                self._close_serial()
                self._set_connected(False)

            if not self._stop_event.is_set() and self.mode == "wokwi":
                self._wait_interruptible(RECONNECT_INTERVAL_S)


def build_file_response(path: Path) -> web.FileResponse:
    """Return a `FileResponse` with no-cache headers for local dev asset updates."""
    resp = web.FileResponse(path)
    resp.headers["Cache-Control"] = "no-cache"
    return resp


def create_app(config: ServerConfig) -> web.Application:
    """Create and configure the `aiohttp` web application."""
    bridge = WokwiBridge(wokwi_url=config.wokwi_url, standalone=config.standalone)
    app = web.Application()
    app["config"] = config
    app["bridge"] = bridge

    async def on_startup(application: web.Application) -> None:
        bridge.start(asyncio.get_running_loop())

    async def on_cleanup(application: web.Application) -> None:
        await bridge.stop()

    app.on_startup.append(on_startup)
    app.on_cleanup.append(on_cleanup)

    async def handle_index(request: web.Request) -> web.StreamResponse:
        index_path = config.web_dir / "index.html"
        if not index_path.is_file():
            raise web.HTTPNotFound(text="sim/web/index.html not found")
        return build_file_response(index_path)

    async def handle_web_file(request: web.Request) -> web.StreamResponse:
        rel_path = request.match_info.get("path", "")
        target = resolve_safe_path(config.web_dir, rel_path)
        if target is None:
            raise web.HTTPNotFound(text="Static file not found")
        return build_file_response(target)

    async def handle_robot_file(request: web.Request) -> web.StreamResponse:
        rel_path = request.match_info.get("path", "")
        target = resolve_safe_path(config.robot_dir, rel_path)
        if target is None:
            raise web.HTTPNotFound(text="Robot asset not found")
        return build_file_response(target)

    async def handle_list_scenes(request: web.Request) -> web.Response:
        scenes: list[dict[str, str]] = []
        if config.scenes_dir.is_dir():
            for path in sorted(config.scenes_dir.iterdir(), key=lambda p: p.name):
                if not path.is_file() or path.suffix.lower() not in (".yaml", ".yml"):
                    continue
                scene_name = path.stem
                try:
                    data = yaml.safe_load(path.read_text(encoding="utf-8"))
                    if isinstance(data, dict) and data.get("name"):
                        scene_name = str(data["name"])
                except (OSError, yaml.YAMLError) as exc:
                    logger.warning("Failed to parse scene %s: %s", path.name, exc)
                scenes.append({"file": path.name, "name": scene_name})
        return web.json_response({"default": config.default_scene, "scenes": scenes})

    async def handle_get_scene(request: web.Request) -> web.Response:
        filename = request.match_info["filename"]
        if (
            not filename
            or ".." in filename
            or "/" in filename
            or "\\" in filename
            or "\x00" in filename
        ):
            raise web.HTTPBadRequest(text="Invalid scene filename")
        if not config.scenes_dir.is_dir():
            raise web.HTTPNotFound(text="Scenes directory not found")
        scenes_root = config.scenes_dir.resolve()
        target = (scenes_root / filename).resolve()
        if target.parent != scenes_root or not target.is_file():
            raise web.HTTPNotFound(text="Scene not found")
        try:
            data = yaml.safe_load(target.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as exc:
            raise web.HTTPBadRequest(text=f"Failed to parse scene YAML: {exc}") from exc
        return web.json_response({} if data is None else data)

    async def handle_ws(request: web.Request) -> web.WebSocketResponse:
        ws = web.WebSocketResponse(heartbeat=30.0)
        await ws.prepare(request)
        bridge.clients.add(ws)
        try:
            await ws.send_str(json.dumps(bridge.status_payload()))
            async for msg in ws:
                if msg.type == WSMsgType.TEXT:
                    await bridge.handle_browser_message(msg.data)
                elif msg.type == WSMsgType.ERROR:
                    logger.debug("WebSocket error: %s", ws.exception())
        finally:
            bridge.clients.discard(ws)
        return ws

    app.router.add_get("/", handle_index)
    app.router.add_get("/ws", handle_ws)
    app.router.add_get("/api/scenes", handle_list_scenes)
    app.router.add_get("/api/scenes/{filename}", handle_get_scene)
    app.router.add_get("/robot/{path:.+}", handle_robot_file)
    app.router.add_get("/static/{path:.+}", handle_web_file)
    app.router.add_get("/{path:.+}", handle_web_file)
    return app


def parse_args(argv: list[str] | None = None) -> ServerConfig:
    """Parse CLI arguments into a `ServerConfig`."""
    parser = argparse.ArgumentParser(
        description="3D Robot Visualizer server & Wokwi RFC2217-to-WebSocket bridge"
    )
    parser.add_argument("--host", default="127.0.0.1", help="HTTP/WS bind host")
    parser.add_argument("--port", type=int, default=8080, help="HTTP/WS bind port")
    parser.add_argument(
        "--wokwi-url",
        default="rfc2217://localhost:4000",
        help="Wokwi RFC2217 serial URL",
    )
    parser.add_argument(
        "--default-scene",
        default="line_track.yaml",
        help="Default YAML scene filename in scenes/",
    )
    parser.add_argument(
        "--standalone",
        action="store_true",
        help="Start in standalone mode without connecting to Wokwi",
    )
    args = parser.parse_args(argv)
    return ServerConfig(
        host=args.host,
        port=args.port,
        wokwi_url=args.wokwi_url,
        default_scene=args.default_scene,
        standalone=args.standalone,
    )


def main(argv: list[str] | None = None) -> None:
    """CLI entry point for `sim/server.py`."""
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )
    config = parse_args(argv)
    app = create_app(config)
    logger.info(
        "Starting visualizer on http://%s:%d (mode=%s, wokwi=%s)",
        config.host,
        config.port,
        "standalone" if config.standalone else "wokwi",
        config.wokwi_url,
    )
    web.run_app(app, host=config.host, port=config.port, print=None)


if __name__ == "__main__":
    main()
