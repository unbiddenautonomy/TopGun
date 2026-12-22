"""The bench-check page (I-27) on the mock drone: the routes, rules, and JSON of firmware/src/core/bench_web.h and
hal/common/bench_web_server.cpp, serving the same firmware/web/bench.html.

BenchWeb is pure logic on the simulated clock. BenchHttpServer puts it behind a real socket for a browser.
While the firmware's server would be closed, the mock drops the connection without an answer.
"""

from __future__ import annotations

import json
import re
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from tglp import codec as c
from tglp.codec import CommandId, CommandResult, FlightState as S

PAGE = Path(__file__).resolve().parents[1] / "firmware/web/bench.html"
WRITE_HEADER = "X-TopGun-Bench"
APP_QUIET_MS = 2000
REOPEN_MS = 1000
CLOSE_DEGRADE_LEVEL = 3
ROUTES = (("GET", "/"), ("GET", "/api/status"), ("GET", "/api/params"), ("GET", "/api/frame.jpg"),
          ("POST", "/api/param"), ("POST", "/api/save"))
CSP = ("default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src blob: data:; "
       "connect-src 'self'; base-uri 'none'; form-action 'none'; frame-ancestors 'none'")

Response = tuple[int, dict, bytes]


def host_allowed(host: str | None) -> bool:
    m = re.fullmatch(r"(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})(?::(\d{1,5}))?", host or "", re.ASCII)
    return bool(m) and all(int(x) <= 255 for x in m.groups()[:4]) and (m[5] is None or 1 <= int(m[5]) <= 65535)


class BenchWeb:
    def __init__(self, drone):
        self.drone = drone
        self.clear_since: int | None = None
        self.session_seen = None
        self.session_ms = -APP_QUIET_MS
        self.is_open = False
        self.next_frame_ms = 0
        self.save_count = 0

    def tick(self, now_ms: int) -> bool:
        """BenchGate::step."""
        d = self.drone
        if d.session is not self.session_seen:
            self.session_seen = d.session
            if d.session is not None:
                self.session_ms = now_ms
        app = now_ms - self.session_ms < APP_QUIET_MS or (d.hb_rx_ms is not None and now_ms - d.hb_rx_ms < APP_QUIET_MS)
        ground = d.state in (S.CALIBRATING, S.DISARMED_SAFE, S.EMERGENCY_DISARMED)
        if not ground or app or d.degrade >= CLOSE_DEGRADE_LEVEL:
            self.clear_since = None
            self.is_open = False
        else:
            if self.clear_since is None:
                self.clear_since = now_ms
            self.is_open = now_ms - self.clear_since >= REOPEN_MS
        return self.is_open

    def can_edit(self) -> bool:
        return self.drone.state in (S.DISARMED_SAFE, S.EMERGENCY_DISARMED)

    def request(self, method: str, path: str, headers, body: bytes, now_ms: int) -> Response | None:
        """The answer, or None when the server is closed."""
        if not self.is_open:
            return None
        if not host_allowed(headers.get("Host")):
            return 403, {}, b""
        path = path.split("?", 1)[0]
        if (method, path) not in ROUTES:
            return (405 if path in [p for _, p in ROUTES] else 404), {}, b""
        if method == "POST" and headers.get(WRITE_HEADER) != "1":
            return 403, {}, b""
        if path == "/":
            return 200, {"Content-Type": "text/html; charset=utf-8", "Content-Security-Policy": CSP}, PAGE.read_bytes()
        if path == "/api/status":
            return self._json(self.status(now_ms))
        if path == "/api/params":
            return self._json(self.params())
        if path == "/api/frame.jpg":
            return self._frame(now_ms)
        if path == "/api/save":
            return self._save(now_ms) if not body else (400, {}, b"")
        return self._param(body, now_ms)

    @staticmethod
    def _json(value) -> Response:
        return 200, {"Content-Type": "application/json"}, json.dumps(value, separators=(",", ":")).encode()

    def status(self, now_ms: int) -> dict:
        d = self.drone
        t, st = d._telemetry(now_ms), d._status(now_ms)
        split = d.cfg.target == "split"
        return {
            "target": d.cfg.target, "fw": "0.1.0", "state": t.state, "reason": t.last_reason, "prearm": t.prearm_fail_mask,
            "faults": st.fault_flags, "vbat_mv": t.vbat_mv, "current_ca": t.current_ca if split else None,
            "mah_used": t.mah_used if split else None, "roll_cdeg": t.roll, "pitch_cdeg": t.pitch, "yaw_cdeg": t.yaw,
            "alt_cm": None if t.alt_cm == 0x7FFF else t.alt_cm, "fc_mode": st.fc_mode_code, "fc_arm_flags": 0,
            "fc_arm_count": 26 if split else 0, "rssi_dbm": t.rssi_dbm, "wifi_channel": st.wifi_channel,
            "uptime_s": st.uptime_s, "heap_free_kb": st.heap_free_kb, "heap_min_kb": st.heap_min_kb,
            "cpu0_pct": st.cpu0_pct, "cpu1_pct": st.cpu1_pct, "temp_c": st.temp_c, "degrade": st.degrade_level,
            "cam_fps_x10": d.cfg.fps * 10, "sd_state": st.sd_state, "can_edit": self.can_edit(),
            "unsaved": d.params != d.saved_params, "save_busy": False, "save_count": self.save_count, "save_ok": True,
        }

    def params(self) -> list[dict]:
        d = self.drone
        return [{"id": p.pid, "name": p.name, "value": d.params[p.pid], "def": p.default(d.cfg.target), "min": p.lo,
                 "max": p.hi, "boot": p.live == "boot", "allowed": list(p.allowed)}
                for p in c.PARAMS.values() if p.applies_to(d.cfg.target)]

    def _frame(self, now_ms: int) -> Response:
        from mock_drone import VIDEO_PROFILES
        d = self.drone
        if d.frame_source is None or now_ms < self.next_frame_ms:
            return 204, {}, b""
        w, h, _, fps = VIDEO_PROFILES[d.video_profile]
        self.next_frame_ms = now_ms + 1000 // min(d.cfg.fps, fps)
        d.zoom = d.params[41]
        return 200, {"Content-Type": "image/jpeg", "X-Frame-Size": f"{w}x{h}"}, d.frame_source(d, w, h, now_ms)

    def _command(self, cmd: CommandId, arg0: int, arg1: int, now_ms: int) -> tuple[CommandResult, int]:
        return self.drone._execute(c.Command(cmd_id=cmd, arg0=arg0, arg1=arg1), 0, now_ms)

    def _param(self, body: bytes, now_ms: int) -> Response:
        m = re.fullmatch(rb"id=(\d{1,3})&value=(-?\d{1,10})", body)
        if not m or int(m[1]) > 255 or not -2 ** 31 <= int(m[2]) < 2 ** 31:
            return 400, {}, b""
        if int(m[1]) not in c.PARAMS:
            result, value = CommandResult.ERR_ARG, 0
        elif not self.can_edit():
            result, value = CommandResult.ERR_STATE, self.drone.params[int(m[1])]
        else:
            result, value = self._command(CommandId.SET_PARAM, int(m[1]), int(m[2]), now_ms)
        return self._json({"result": result.name, "value": value})

    def _save(self, now_ms: int) -> Response:
        result, _ = self._command(CommandId.SAVE_PARAMS, 0, 0, now_ms)
        if result == CommandResult.OK:
            self.save_count += 1
        return self._json({"result": result.name, "value": 0})


class BenchHttpServer:
    """Serves a BenchWeb from its own threads. `lock` is the one the caller holds around the drone."""

    def __init__(self, web: BenchWeb, bind: str, port: int, lock: threading.Lock, now_ms):
        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"
            timeout = 5

            def _serve(self) -> None:
                length = self.headers.get("Content-Length", "0")
                body = self.rfile.read(int(length)) if length.isdigit() and int(length) <= 40 else b"too long"
                with lock:
                    answer = web.request(self.command, self.path, self.headers, body, now_ms())
                if answer is None:
                    self.close_connection = True
                    return
                code, headers, data = answer
                self.send_response(code)
                for k, v in {**headers, "Cache-Control": "no-store", "X-Content-Type-Options": "nosniff"}.items():
                    self.send_header(k, v)
                if code >= 400:
                    self.send_header("Connection", "close")
                if code != 204:
                    self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                if code != 204:
                    self.wfile.write(data)

            do_GET = do_POST = _serve

            def log_message(self, *args) -> None:
                pass

        class Server(ThreadingHTTPServer):
            def handle_error(self, request, client_address) -> None:
                if not isinstance(sys.exc_info()[1], OSError):     # a browser that went away is normal
                    super().handle_error(request, client_address)

        self.httpd = Server((bind, port), Handler)
        self.httpd.daemon_threads = True
        self.port = self.httpd.server_address[1]
        self.thread = threading.Thread(target=self.httpd.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
        self.thread.start()

    def close(self) -> None:
        self.httpd.shutdown()
        self.httpd.server_close()
        self.thread.join()
