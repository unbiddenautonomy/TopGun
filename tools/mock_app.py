#!/usr/bin/env python3
"""UDP stand-in for the app (blueprint 7.2).

Sends HELLO until bound, heartbeats at 10 Hz, setpoints at 50 Hz, and the commands of a timed script, then
asserts on the telemetry that returns. Used against mock_drone.py and, from Gate 0 on, against real firmware.

Script format (JSON):
  {
    "name": "arm and hover",
    "app_flags": ["APP_FOREGROUND"],
    "steps": [
      {"at_ms": 0,    "setpoint": {"throttle_cmd": -10000, "flags": ["THR_RELATIVE"], "source": "TOUCH"}},
      {"at_ms": 0,    "expect": {"state": "DISARMED_SAFE"}, "within_ms": 5000},
      {"at_ms": 2500, "command": "ARM", "expect_result": "OK"},
      {"at_ms": 3000, "setpoint": {"throttle_cmd": 4000}},
      {"at_ms": 3000, "expect": {"state": "MANUAL_FLIGHT", "flags_set": ["AIRBORNE"]}, "within_ms": 1000},
      {"at_ms": 9000, "stop_setpoints": true},
      {"at_ms": 9000, "expect": {"state": "FAILSAFE_HOLD_OR_DESCEND", "flags_set": ["FS_PHASE_HOLD"]}, "within_ms": 700}
    ]
  }

A "setpoint" step updates the fields of the setpoint being streamed. "command" takes a name from 3.1.5, with
"arg0" and "arg1"; ARM and REBOOT get their tokens by default. An "expect" step passes when one telemetry
packet in [at_ms, at_ms + within_ms] matches every listed field. Exit code 0 when every assertion passed.

Steps for the validation rules of 3.1.6 (Gate 0 test 12, tools/scripts/stale_packets.json):
  {"setpoint_age_ms": 400}                   stamp every following setpoint 400 ms in the past; 0 stops it
  {"command": "ARM", "age_ms": 400, ...}     stamp this command (and its retries) 400 ms in the past
  {"command": "ARM", "session_offset": 1}    send it with a session_id that is not the bound one
  {"replay": "COMMAND"}                      re-send the last COMMAND datagram byte for byte: same seq, so the
                                             drone must drop it. Any message type name of 3.1 works.
  {"replay_command": "ARM"}                  re-send the first datagram of the last ARM command, byte for byte
  {"rehello": true, "expect_session": "same"}  forget the session and HELLO again with the same nonce; the drone
                                             must re-bind the same session_id ("new" expects a different one)
"expect_result": "NONE" passes when no ack arrives within 500 ms: what a dropped datagram looks like.

Ready-made scripts live in tools/scripts/. Usage: mock_app.py --drone 192.168.4.1 --script tools/scripts/bench_smoke.json
"""

from __future__ import annotations

import argparse
import json
import random
import socket
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from tglp import codec as c  # noqa: E402


def _flag_value(enum_cls, names) -> int:
    v = 0
    for n in names or []:
        v |= int(enum_cls[n])
    return v


def _enum_value(enum_cls, value) -> int:
    return int(enum_cls[value]) if isinstance(value, str) else int(value)


@dataclass
class PendingCommand:
    cmd: c.Command
    first_tx_ms: int
    last_tx_ms: int
    step: dict | None = None
    ack: c.CommandAck | None = None
    age_ms: int = 0                 # header time stamp this far in the past (a stale command)
    session_offset: int = 0         # added to the bound session_id (a foreign session)


class AppClient:
    """The app side of TGLP, without sockets or a clock. Methods return datagrams to send."""

    def __init__(self, video_rx_port: int = c.VIDEO_PORT, profile: int = 1, seed: int = 3):
        self.rng = random.Random(seed)
        self.nonce = self.rng.getrandbits(32) or 1
        self.video_rx_port = video_rx_port
        self.profile = profile
        self.session_id: int | None = None
        self.hello_ack: c.HelloAck | None = None
        self.seq = {t: 0 for t in c.MsgType}
        self.rx_last_seq: dict[int, int] = {}
        self.telemetry: c.Telemetry | None = None
        self.telemetry_ms: int | None = None
        self.telemetry_log: list[tuple[int, c.Telemetry]] = []
        self.status: c.Status | None = None
        self.events: list[c.Event] = []
        self.acks: dict[int, c.CommandAck] = {}
        self.pending: dict[int, PendingCommand] = {}
        self.cmd_seq = self.rng.randint(1, 1000)
        self.setpoint = c.Setpoint(throttle_cmd=-10000, flags=int(c.SpFlag.THR_RELATIVE), source=c.SetpointSource.TOUCH)
        self.streaming = False
        self.app_flags = int(c.AppFlag.APP_FOREGROUND)
        self.next_hello_ms = 0
        self.next_hb_ms = 0
        self.next_sp_ms = 0
        self.hb_tx_ms: dict[int, int] = {}
        self.rtt_ms = 0
        self.assembler = c.FrameAssembler()
        self.frames: list[bytes] = []
        self.codec_errors = 0
        self.boot_ids: list[int] = []
        self.setpoint_age_ms = 0        # setpoints are stamped this far in the past
        self.last_sent: dict[int, bytes] = {}
        self.last_cmd_datagram: dict[int, bytes] = {}
        self.session_history: list[int] = []

    def _next(self, t: c.MsgType) -> int:
        s = self.seq[t]
        self.seq[t] = (s + 1) & 0xFFFF
        return s

    def _encode(self, msg: c.Message, now_ms: int, age_ms: int = 0, session_offset: int = 0) -> bytes:
        sid = ((self.session_id or 0) + session_offset) & 0xFFFF
        data = c.encode(msg, sid, self._next(msg.TYPE), (now_ms - age_ms) & 0xFFFFFFFF)
        self.last_sent[int(msg.TYPE)] = data
        return data

    def command(self, cmd_id: int, arg0: int = 0, arg1: int = 0, now_ms: int = 0, step: dict | None = None,
                age_ms: int = 0, session_offset: int = 0) -> bytes:
        self.cmd_seq = (self.cmd_seq + 1) & 0xFFFF
        cmd = c.Command(cmd_id=cmd_id, cmd_seq=self.cmd_seq, arg0=arg0, arg1=arg1)
        self.pending[self.cmd_seq] = PendingCommand(cmd, now_ms, now_ms, step, age_ms=age_ms,
                                                    session_offset=session_offset)
        data = self._encode(cmd, now_ms, age_ms, session_offset)
        self.last_cmd_datagram[int(cmd_id)] = data
        return data

    def replay(self, msg_type: int) -> bytes | None:
        """The last datagram of this type, unchanged. A drone that follows 3.1.6 drops it as an old sequence."""
        return self.last_sent.get(int(msg_type))

    def tick(self, now_ms: int) -> list[bytes]:
        out = []
        if self.session_id is None:
            if now_ms >= self.next_hello_ms:
                self.next_hello_ms = now_ms + 200
                out.append(self._encode(c.Hello(app_caps=0x0001, session_nonce=self.nonce, video_rx_port=self.video_rx_port,
                                                video_profile_req=self.profile, app_build=1), now_ms))
            return out
        if now_ms >= self.next_hb_ms:
            self.next_hb_ms = now_ms + 100
            seq = self.seq[c.MsgType.HEARTBEAT]
            self.hb_tx_ms[seq] = now_ms
            out.append(self._encode(c.Heartbeat(rtt_ms=self.rtt_ms, app_flags=self.app_flags, phone_batt_pct=80), now_ms))
        if self.streaming and now_ms >= self.next_sp_ms:
            self.next_sp_ms = max(self.next_sp_ms + 20, now_ms - 20)
            out.append(self._encode(self.setpoint, now_ms, self.setpoint_age_ms))
        for p in self.pending.values():
            if p.ack is None and now_ms - p.last_tx_ms >= 50 and now_ms - p.first_tx_ms < 500:
                p.last_tx_ms = now_ms
                out.append(self._encode(p.cmd, now_ms, p.age_ms, p.session_offset))
        return out

    def on_control(self, data: bytes, now_ms: int) -> None:
        try:
            header, msg = c.decode(data, accept=c.DRONE_TO_APP)
        except c.CodecError:
            self.codec_errors += 1
            return
        if isinstance(msg, c.HelloAck):
            if msg.session_nonce_echo != self.nonce:
                return
            self.hello_ack = msg
            if msg.result == c.HelloResult.OK:
                if self.boot_ids and self.boot_ids[-1] != msg.boot_id:
                    self.rx_last_seq.clear()
                self.boot_ids.append(msg.boot_id)
                self.session_id = msg.session_id
                self.session_history.append(msg.session_id)
                self.rx_last_seq.clear()
            return
        if self.session_id is None or header.session_id != self.session_id:
            return
        last = self.rx_last_seq.get(header.msg_type)
        if last is not None and not c.seq_newer(header.seq, last):
            return
        self.rx_last_seq[header.msg_type] = header.seq
        if isinstance(msg, c.Telemetry):
            self.telemetry = msg
            self.telemetry_ms = now_ms
            self.telemetry_log.append((now_ms, msg))
            tx = self.hb_tx_ms.get(msg.echo_hb_seq)
            if tx is not None:
                self.rtt_ms = max(0, now_ms - tx - msg.echo_hb_hold_ms)
        elif isinstance(msg, c.Status):
            self.status = msg
        elif isinstance(msg, c.Event):
            self.events.append(msg)
        elif isinstance(msg, c.CommandAck):
            self.acks[msg.cmd_seq] = msg
            p = self.pending.get(msg.cmd_seq)
            if p is not None:
                p.ack = msg

    def on_video(self, data: bytes) -> None:
        try:
            _, chunk = c.decode_video_chunk(data)
        except c.CodecError:
            self.codec_errors += 1
            return
        frame = self.assembler.push(chunk)
        if frame is not None:
            self.frames.append(frame)

    def lose_session(self) -> None:
        """Telemetry timeout: re-HELLO with the same nonce, which re-binds the same session_id (3.1.6)."""
        self.session_id = None


def telemetry_matches(t: c.Telemetry, expect: dict) -> bool:
    for key, want in expect.items():
        if key == "state":
            if t.state != _enum_value(c.FlightState, want):
                return False
        elif key == "last_reason":
            if t.last_reason != _enum_value(c.Reason, want):
                return False
        elif key == "flags_set":
            if t.status_flags & _flag_value(c.StatusFlag, want) != _flag_value(c.StatusFlag, want):
                return False
        elif key == "flags_clear":
            if t.status_flags & _flag_value(c.StatusFlag, want):
                return False
        elif key == "prearm_set":
            if t.prearm_fail_mask & _flag_value(c.Prearm, want) != _flag_value(c.Prearm, want):
                return False
        elif key.endswith("_min"):
            if getattr(t, key[:-4]) < want:
                return False
        elif key.endswith("_max"):
            if getattr(t, key[:-4]) > want:
                return False
        elif getattr(t, key) != want:
            return False
    return True


@dataclass
class Expectation:
    step: dict
    start_ms: int
    end_ms: int
    passed: bool = False
    failed: bool = False


@dataclass
class ScriptRunner:
    script: dict
    client: AppClient = field(default_factory=AppClient)
    t0_ms: int | None = None
    done_steps: int = 0
    expectations: list[Expectation] = field(default_factory=list)
    failures: list[str] = field(default_factory=list)
    rehello: tuple | None = None

    def __post_init__(self) -> None:
        self.steps = sorted(self.script["steps"], key=lambda s: s.get("at_ms", 0))
        self.client.app_flags = _flag_value(c.AppFlag, self.script.get("app_flags", ["APP_FOREGROUND"]))
        self.duration_ms = max((s.get("at_ms", 0) + s.get("within_ms", 0) for s in self.steps), default=0) + 100

    def step(self, now_ms: int) -> list[bytes]:
        cl = self.client
        out = cl.tick(now_ms)
        if self.rehello is not None and self.t0_ms is not None and now_ms - self.t0_ms > self.duration_ms:
            self.failures.append(f"at {self.rehello[0].get('at_ms')} ms: no HELLO_ACK OK after the re-HELLO")
            self.rehello = None
        if cl.session_id is None:
            return out
        if self.rehello is not None:
            s, count_before, old_id = self.rehello
            if len(cl.session_history) > count_before:
                self.rehello = None
                want = s.get("expect_session")
                if want == "same" and cl.session_id != old_id:
                    self.failures.append(f"at {s.get('at_ms')} ms: re-HELLO bound session {cl.session_id}, "
                                         f"expected the same session {old_id}")
                if want == "new" and cl.session_id == old_id:
                    self.failures.append(f"at {s.get('at_ms')} ms: re-HELLO kept session {old_id}, expected a new one")
        if self.t0_ms is None:
            self.t0_ms = now_ms
            cl.streaming = True
        t = now_ms - self.t0_ms
        while self.done_steps < len(self.steps) and self.steps[self.done_steps].get("at_ms", 0) <= t:
            s = self.steps[self.done_steps]
            self.done_steps += 1
            if "setpoint" in s:
                for k, v in s["setpoint"].items():
                    if k == "flags":
                        v = _flag_value(c.SpFlag, v)
                    elif k == "source":
                        v = _enum_value(c.SetpointSource, v)
                    setattr(cl.setpoint, k, v)
                cl.streaming = True
            if s.get("stop_setpoints"):
                cl.streaming = False
            if "app_flags" in s:
                cl.app_flags = _flag_value(c.AppFlag, s["app_flags"])
            if "setpoint_age_ms" in s:
                cl.setpoint_age_ms = int(s["setpoint_age_ms"])
            if "replay" in s:
                data = cl.replay(_enum_value(c.MsgType, s["replay"]))
                if data is None:
                    self.failures.append(f"at {s.get('at_ms')} ms: nothing of type {s['replay']} was sent yet")
                else:
                    out.append(data)
            if "replay_command" in s:
                data = cl.last_cmd_datagram.get(_enum_value(c.CommandId, s["replay_command"]))
                if data is None:
                    self.failures.append(f"at {s.get('at_ms')} ms: no {s['replay_command']} was sent yet")
                else:
                    out.append(data)
            if s.get("rehello"):
                self.rehello = (s, len(cl.session_history), cl.session_id)
                cl.lose_session()
                return out
            if "command" in s:
                cid = _enum_value(c.CommandId, s["command"])
                default0 = c.ARM_TOKEN if cid == c.CommandId.ARM else c.REBOOT_TOKEN if cid == c.CommandId.REBOOT else 0
                arg0 = s.get("arg0", default0)
                arg0 = arg0 - (1 << 32) if arg0 >= 1 << 31 else arg0
                out.append(cl.command(cid, arg0, s.get("arg1", 0), now_ms, s, age_ms=int(s.get("age_ms", 0)),
                                      session_offset=int(s.get("session_offset", 0))))
            if "expect" in s:
                self.expectations.append(Expectation(s, now_ms, now_ms + s.get("within_ms", 1000)))
        for e in self.expectations:
            if e.passed or e.failed:
                continue
            if cl.telemetry is not None and cl.telemetry_ms >= e.start_ms and telemetry_matches(cl.telemetry, e.step["expect"]):
                e.passed = True
            elif now_ms > e.end_ms:
                e.failed = True
                got = cl.telemetry
                self.failures.append(f"at {e.step.get('at_ms')} ms expected {e.step['expect']}, last telemetry "
                                     f"state {got.state if got else None} reason {got.last_reason if got else None} "
                                     f"flags 0x{got.status_flags if got else 0:04X}")
        for p in cl.pending.values():
            s = p.step
            if s is None or "expect_result" not in s or s.get("_checked"):
                continue
            if s["expect_result"] == "NONE":
                if p.ack is not None:
                    s["_checked"] = True
                    self.failures.append(f"{s['command']} at {s.get('at_ms')} ms: expected no ack (dropped), got "
                                         f"{c.CommandResult(p.ack.result).name}")
                elif now_ms - p.first_tx_ms > 500:
                    s["_checked"] = True
                continue
            want = _enum_value(c.CommandResult, s["expect_result"])
            if p.ack is not None:
                s["_checked"] = True
                if p.ack.result != want:
                    self.failures.append(f"{s['command']} at {s.get('at_ms')} ms: result {c.CommandResult(p.ack.result).name}, "
                                         f"value {p.ack.value}, expected {c.CommandResult(want).name}")
            elif now_ms - p.first_tx_ms > 500:
                s["_checked"] = True
                self.failures.append(f"{s['command']} at {s.get('at_ms')} ms: no ack within 500 ms")
        return out

    def finished(self, now_ms: int) -> bool:
        return self.t0_ms is not None and now_ms - self.t0_ms >= self.duration_ms


def run(drone_ip: str, script: dict, port: int = c.CONTROL_PORT, video_port: int = c.VIDEO_PORT,
        timeout_s: float = 10.0) -> list[str]:
    ctrl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ctrl.settimeout(0.002)
    vid = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    vid.bind(("0.0.0.0", video_port))
    vid.setblocking(False)
    runner = ScriptRunner(script, AppClient(video_rx_port=video_port))
    t0 = time.monotonic()
    while True:
        now = int((time.monotonic() - t0) * 1000)
        for pkt in runner.step(now):
            ctrl.sendto(pkt, (drone_ip, port))
        try:
            data, _ = ctrl.recvfrom(2048)
            runner.client.on_control(data, now)
        except (socket.timeout, BlockingIOError):
            pass
        try:
            while True:
                data, _ = vid.recvfrom(2048)
                runner.client.on_video(data)
        except (BlockingIOError, socket.timeout):
            pass
        if runner.finished(now):
            break
        if runner.t0_ms is None and now > timeout_s * 1000:
            return [f"no HELLO_ACK OK from {drone_ip}:{port} within {timeout_s} s"]
    return runner.failures


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--drone", default="192.168.4.1")
    ap.add_argument("--script", required=True)
    ap.add_argument("--port", type=int, default=c.CONTROL_PORT)
    ap.add_argument("--video-port", type=int, default=c.VIDEO_PORT)
    args = ap.parse_args(argv)
    script = json.loads(Path(args.script).read_text())
    failures = run(args.drone, script, args.port, args.video_port)
    for f in failures:
        print("FAIL", f)
    print("PASS" if not failures else f"{len(failures)} failure(s)")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
