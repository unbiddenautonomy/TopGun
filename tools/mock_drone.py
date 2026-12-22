#!/usr/bin/env python3
"""UDP stand-in for the drone (blueprint 7.2).

Speaks TGLP v1 as Section 3 defines it: sessions and the validation steps of 3.1.6, the command table of
3.1.5, TELEMETRY at 25 Hz, STATUS at 2 Hz, events, and video chunks. Its state machine covers T3, T5 to T18,
and T20 of 3.3.3. Its physics is a Python port of tg_sim::QuadSim (firmware/lib/tg_sim) with the same QuadParams.

Differences from the firmware, on purpose:
- HELLO is accepted from any source address, as in bench mode, so the mock runs on an ordinary network.
  BENCH_MODE is not reported, so arming is still possible.
- The flight controller is an ideal angle loop over the simulated quad on both targets.
- The hover estimate is the simulated hover command corrected for pack voltage, valid after 2000 ms of flight.
- Scenario standoff (option I-9) reports a forward rangefinder and walks EVENT STANDOFF through every level, one
  step every 3 s from 5 s after boot. It does not limit the simulated pitch.

The bench-check page (I-27) is on http://127.0.0.1:8080/ under the firmware's rules: it goes away while the mock app is
connected or the drone is armed. --web-port picks another port, and 0 turns it off.

Usage:
  mock_drone.py --bind 0.0.0.0 --target split --video synthetic --fps 20 --battery-mv 8400 --scenario nominal
"""

from __future__ import annotations

import argparse
import collections
import math
import random
import socket
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from bench_page import BenchHttpServer, BenchWeb  # noqa: E402
from tglp import codec as c  # noqa: E402
from tglp import udp  # noqa: E402
from tglp.codec import CommandId, CommandResult, EventCode, FlightState as S, Reason as R  # noqa: E402

SCENARIOS = ("nominal", "low_battery", "arm_refused", "busy", "version", "reboot_mid_session", "degrade_ladder",
             "sd_states", "video_stall", "telemetry_stall", "standoff")

# Scenario standoff: (StandoffLevel, forward range in mm) in turn, as the firmware reports them (I-9).
STANDOFF_STEPS = ((c.StandoffLevel.CLEAR, 2400), (c.StandoffLevel.HOLD, 1340), (c.StandoffLevel.BACK_OFF, 870),
                  (c.StandoffLevel.HOLD, 1150), (c.StandoffLevel.CLEAR, 1800), (c.StandoffLevel.FAULT, -1))

VIDEO_PROFILES = {0: (320, 240, 12, 25), 1: (640, 480, 12, 20), 2: (800, 600, 10, 15)}   # w, h, quality, fps

GRAVITY = 9.80665
AIR_DENSITY = 1.225


# ------------------------------------------------------------------------------------------------
# Physics: port of tg_sim::QuadSim.

def qmul(a, b):
    return (a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0])


def qrot(q, v):
    r = qmul(qmul(q, (0.0, v[0], v[1], v[2])), (q[0], -q[1], -q[2], -q[3]))
    return (r[1], r[2], r[3])


def qrot_inv(q, v):
    return qrot((q[0], -q[1], -q[2], -q[3]), v)


def euler(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


@dataclass
class QuadParams:
    mass_kg: float = 0.0813
    arm_m: float = 0.031
    ixx: float = 4.9e-5
    iyy: float = 4.9e-5
    izz: float = 9.0e-5
    motor_tau_s: float = 0.030
    thrust_exp: float = 1.318
    hover_u: float = 0.26
    yaw_torque_m: float = 0.008
    drag_area_m2: float = 0.013
    v_open_circuit: float = 7.6
    r_series_ohm: float = 0.070


POS_X = (-1.0, 1.0, -1.0, 1.0)     # M1 rear right, M2 front right, M3 rear left, M4 front left
POS_Y = (1.0, 1.0, -1.0, -1.0)
YAW_SIGN = (-1.0, 1.0, 1.0, -1.0)


class QuadSim:
    def __init__(self, p: QuadParams):
        self.p = p
        self.k_thrust = p.mass_kg * GRAVITY / (4.0 * p.hover_u ** p.thrust_exp)
        self.reset(0.0)

    def reset(self, height_m: float) -> None:
        self.pos = [0.0, 0.0, -height_m]
        self.vel = [0.0, 0.0, 0.0]
        self.q = (1.0, 0.0, 0.0, 0.0)
        self.omega = [0.0, 0.0, 0.0]
        self.motor_u = [0.0, 0.0, 0.0, 0.0]
        self.vbat = self.p.v_open_circuit
        self.current_a = 0.0
        self.on_ground = height_m <= 0.0
        self.f_b_g = (0.0, 0.0, -1.0)
        self.impact_speed = 0.0
        self.touchdowns = 0

    def height(self) -> float:
        return -self.pos[2]

    def step(self, u_cmd, dt: float) -> None:
        p = self.p
        a = 1.0 - math.exp(-dt / p.motor_tau_s)
        u_mean = 0.0
        for i in range(4):
            cmd = min(1.0, max(0.0, u_cmd[i]))
            self.motor_u[i] += a * (cmd - self.motor_u[i])
            u_mean += 0.25 * self.motor_u[i]
        v = self.vbat
        i_a = 0.0
        for _ in range(2):
            i_a = 0.20 + 49.6 * u_mean ** 1.70 * (v / 8.3)
            v = p.v_open_circuit - p.r_series_ohm * i_a
        self.vbat = v
        self.current_a = i_a

        t_sum = 0.0
        tau = [0.0, 0.0, 0.0]
        for i in range(4):
            eff = self.motor_u[i] * v / 7.6
            t = self.k_thrust * eff ** p.thrust_exp if eff > 0.0 else 0.0
            t_sum += t
            tau[0] += -POS_Y[i] * p.arm_m * t
            tau[1] += POS_X[i] * p.arm_m * t
            tau[2] += YAW_SIGN[i] * p.yaw_torque_m * t

        thrust_w = qrot(self.q, (0.0, 0.0, -t_sum))
        speed = math.sqrt(sum(x * x for x in self.vel))
        kd = 0.5 * AIR_DENSITY * p.drag_area_m2
        f_ng = [thrust_w[k] - kd * speed * self.vel[k] for k in range(3)]
        acc = [f_ng[0] / p.mass_kg, f_ng[1] / p.mass_kg, f_ng[2] / p.mass_kg + GRAVITY]

        if self.on_ground and acc[2] >= 0.0:
            self.vel = [0.0, 0.0, 0.0]
            self.omega = [0.0, 0.0, 0.0]
            self.pos[2] = 0.0
            self.f_b_g = qrot_inv(self.q, (0.0, 0.0, -1.0))
            return
        self.on_ground = False
        self.vel = [self.vel[k] + acc[k] * dt for k in range(3)]
        self.pos = [self.pos[k] + self.vel[k] * dt for k in range(3)]
        mg = p.mass_kg * GRAVITY
        self.f_b_g = qrot_inv(self.q, (f_ng[0] / mg, f_ng[1] / mg, f_ng[2] / mg))

        w = self.omega
        iw = (p.ixx * w[0], p.iyy * w[1], p.izz * w[2])
        gyro = (w[1] * iw[2] - w[2] * iw[1], w[2] * iw[0] - w[0] * iw[2], w[0] * iw[1] - w[1] * iw[0])
        self.omega = [w[0] + (tau[0] - gyro[0]) / p.ixx * dt, w[1] + (tau[1] - gyro[1]) / p.iyy * dt,
                      w[2] + (tau[2] - gyro[2]) / p.izz * dt]
        wn = self.omega
        dq = qmul(self.q, (0.0, wn[0], wn[1], wn[2]))
        qn = tuple(self.q[k] + 0.5 * dq[k] * dt for k in range(4))
        n = math.sqrt(sum(x * x for x in qn))
        self.q = tuple(x / n for x in qn)

        if self.pos[2] >= 0.0:
            self.impact_speed = max(0.0, self.vel[2])
            self.touchdowns += 1
            self.pos[2] = 0.0
            self.vel = [0.0, 0.0, 0.0]
            self.omega = [0.0, 0.0, 0.0]
            self.on_ground = True
            # Settle level on the ground: the mock has no tip-over model.
            r, pch, yaw = euler(self.q)
            self.q = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


class AngleController:
    """Ideal angle loop standing in for Betaflight ANGLE mode or the single-target cascade: angle P, rate P, X mixer."""

    def __init__(self, angle_kp: float = 6.0, rate_kp_rp: float = 0.012, rate_kp_yaw: float = 0.05):
        self.angle_kp = angle_kp
        self.rate_kp_rp = rate_kp_rp
        self.rate_kp_yaw = rate_kp_yaw

    def mix(self, q, omega, roll_sp: float, pitch_sp: float, yaw_rate_sp: float, thr: float) -> list[float]:
        if thr <= 0.0:
            return [0.0] * 4
        roll, pitch, _ = euler(q)
        p_des = self.angle_kp * (roll_sp - roll)
        q_des = self.angle_kp * (pitch_sp - pitch)
        r_cmd = self.rate_kp_rp * (p_des - omega[0])
        p_cmd = self.rate_kp_rp * (q_des - omega[1])
        y_cmd = self.rate_kp_yaw * (yaw_rate_sp - omega[2])
        return [min(1.0, max(0.0, thr - POS_Y[i] * r_cmd + POS_X[i] * p_cmd + YAW_SIGN[i] * y_cmd)) for i in range(4)]


# ------------------------------------------------------------------------------------------------
# Drone logic. Pure: no sockets, no wall clock. `handle` and `tick` return (datagram, address) pairs.

Out = list[tuple[bytes, tuple[str, int]]]


@dataclass
class DroneConfig:
    target: str = "split"
    fps: int = 20
    battery_mv: int = 8400
    scenario: str = "nominal"
    video: str = "synthetic"
    seed: int = 1
    physics_dt_s: float = 0.002
    baro: bool = True          # split only: the flight controller sends barometer frames (I-7)
    zoom_supported: bool = True   # the camera has a 2x window (I-25)


@dataclass
class Session:
    session_id: int
    nonce: int
    addr: tuple[str, int]
    video_port: int
    last_valid_ms: int
    last_seq: dict = field(default_factory=dict)


class DelayEstimator:
    """d_min over two 5000 ms buckets (3.1.6)."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.buckets = [None, None]
        self.bucket_start = None

    def update(self, rx_ms: int, ts_ms: int) -> int:
        d = (rx_ms - ts_ms + 2 ** 31) % 2 ** 32 - 2 ** 31
        if self.bucket_start is None or rx_ms - self.bucket_start >= 5000:
            self.buckets = [self.buckets[1], None]
            self.bucket_start = rx_ms
        cur = self.buckets[1]
        self.buckets[1] = d if cur is None else min(cur, d)
        d_min = min(x for x in self.buckets if x is not None)
        return d - d_min


class MockDrone:
    def __init__(self, cfg: DroneConfig, now_ms: int = 0, frame_source=None):
        self.cfg = cfg
        self.rng = random.Random(cfg.seed)
        self.target_type = 2 if cfg.target == "single" else 1
        self.frame_source = frame_source
        self.params = {pid: p.default(cfg.target) for pid, p in c.PARAMS.items()}
        self.saved_params = dict(self.params)
        self.next_session_id = self.rng.randint(1, 0xFFFF)
        self.counters = collections.Counter()
        self.sp_log: list[tuple[int, int]] = []
        self.mah_used = 0.0
        self.ocv_full_v = cfg.battery_mv / 1000.0
        self.reboot_at_ms: int | None = None
        self.rebooted_once = False
        self.target_visible = True
        self._ts = now_ms
        self._boot(now_ms)

    # --- boot and reboot ---------------------------------------------------------------------
    def _boot(self, now_ms: int) -> None:
        self.boot_ms = now_ms
        self.boot_id = self.rng.getrandbits(32) or 1
        self.session: Session | None = None
        self.delay = DelayEstimator()
        self.state = S.BOOT
        self.last_reason = R.NONE
        self.state_entry_ms = now_ms
        self.fs_phase = 0
        self.fs_entry_reason = R.NONE
        self.fs_phase_ms = now_ms
        self.calibrated = False
        self.cal_until_ms = None
        self.cal_kind = 0
        self.cal_commanded = False
        self.acks = collections.OrderedDict()
        self.tx_seq = collections.Counter()
        self.sp = None
        self.sp_rx_ms = None
        self.sp_seq = 0
        self.sp_history = collections.deque(maxlen=64)
        self.sp_expected = 0
        self.sp_lost = 0
        self.sp_window = collections.deque()
        self.hb = None
        self.hb_rx_ms = None
        self.hb_seq = 0
        self.takeoff_since = None
        self.floor_since = None
        self.track_bad_since = None
        self.flight_start_ms = None
        self.hover_valid = False
        self.batt_warn = self.batt_land = self.batt_crit = False
        self.degrade = 0
        self.video_profile = self.params[16]
        self.requested_profile = self.video_profile
        self.video_cap_fps = 0
        self.sd_state = c.SdState.NO_SLOT if self.cfg.scenario != "sd_states" else c.SdState.IDLE
        self.standoff_level = c.StandoffLevel.CLEAR   # scenario standoff (I-9)
        self.frame_id = 0
        self.next_telem_ms = now_ms
        self.next_status_ms = now_ms
        self.next_video_ms = now_ms
        self.next_phys_ms = now_ms
        self.next_tick_ms = now_ms
        self.events: collections.deque = collections.deque()
        self.sim = QuadSim(QuadParams(hover_u=self.params[8] / 10000.0, v_open_circuit=self.ocv_full_v))
        self.ctrl = AngleController()
        self.thr_out = 0.0
        self.armed_report = False
        self.fc_mode_code = 2
        self.frames_sent = 0
        self.frames_window = collections.deque()
        # I-25: zoom in effect and the capture time of its first frame. The event goes out with the first frame at a
        # new zoom, and once for every new session.
        self.zoom = 1
        self.zoom_switch_ts = 0
        self.zoom_event_pending = self.params[41] != 1
        self.zoom_session_seen = 0

    # --- helpers ------------------------------------------------------------------------------
    def _send(self, msg: c.Message, addr) -> tuple[bytes, tuple[str, int]]:
        sid = self.session.session_id if self.session else 0
        seq = self.tx_seq[msg.TYPE]
        self.tx_seq[msg.TYPE] = (seq + 1) & 0xFFFF
        return c.encode(msg, sid, seq, self._ts), addr

    def _event(self, code: int, severity: int, *args: int) -> None:
        a = list(args) + [0] * (3 - len(args))
        self.events.append(c.Event(event_code=code, severity=severity, arg_count=len(args), arg0=a[0], arg1=a[1],
                                   arg2=a[2]))

    def _set_state(self, new: S, reason: R, now_ms: int) -> None:
        old = self.state
        self.state = new
        self.last_reason = reason
        self.state_entry_ms = now_ms
        self._event(EventCode.STATE_CHANGE, c.Severity.INFO, int(old), int(new), int(reason))
        if new == S.FAILSAFE_HOLD_OR_DESCEND and old != S.FAILSAFE_HOLD_OR_DESCEND:
            self.fs_entry_reason = reason
        if new == S.MANUAL_FLIGHT and old == S.ARMED_IDLE:
            self.flight_start_ms = now_ms
        if new in (S.DISARMED_SAFE, S.EMERGENCY_DISARMED, S.CALIBRATING):
            self.fs_phase = 0
            self.flight_start_ms = None
            self.hover_valid = False
            if new == S.DISARMED_SAFE:
                self.batt_warn = self.batt_land = False
        if new == S.ARMED_IDLE:
            self.armed_report = False
        self.takeoff_since = None
        self.floor_since = None

    def _enter_fs(self, phase: int, reason: R, now_ms: int) -> None:
        if self.state != S.FAILSAFE_HOLD_OR_DESCEND:
            self._set_state(S.FAILSAFE_HOLD_OR_DESCEND, reason, now_ms)
        else:
            self.last_reason = reason
            self.fs_entry_reason = reason
        self.fs_phase = phase
        self.fs_phase_ms = now_ms

    def sp_age(self, now_ms: int) -> int:
        return 0xFFFF if self.sp_rx_ms is None else min(0xFFFF, now_ms - self.sp_rx_ms)

    def _throttle_at_floor(self) -> bool:
        if self.sp is None:
            return False
        rel = self.sp.flags & c.SpFlag.THR_RELATIVE
        return self.sp.throttle_cmd <= (-9000 if rel else 300)

    def _pilot(self, sp) -> bool:
        return sp is not None and sp.source in (c.SetpointSource.TOUCH, c.SetpointSource.GAMEPAD,
                                                c.SetpointSource.SCRIPT_TEST)

    def _throttle_above_gate(self) -> bool:
        if not self._pilot(self.sp):
            return False
        rel = self.sp.flags & c.SpFlag.THR_RELATIVE
        return self.sp.throttle_cmd >= (3000 if rel else 1000)

    def _usable_track(self, now_ms: int) -> bool:
        sp = self.sp
        return (sp is not None and self.sp_age(now_ms) <= 500 and sp.source == c.SetpointSource.ASSIST_PLANNER
                and bool(sp.flags & c.SpFlag.TRACK_VALID) and sp.track_age_ms <= 250)

    def sp_loss_permille(self) -> int:
        total = sum(e for e, _ in self.sp_window)
        lost = sum(lo for _, lo in self.sp_window)
        return 0 if total == 0 else min(1000, 1000 * lost // total)

    def vbat_mv(self) -> int:
        return int(self.sim.vbat * 1000)

    def vbat_comp_mv(self) -> int:
        return int(self.sim.vbat * 1000 + self.sim.current_a * self.params[13])

    def prearm_mask(self, now_ms: int) -> int:
        m = 0
        if self.session is None or self.hb_rx_ms is None or now_ms - self.hb_rx_ms > 300:
            m |= c.Prearm.LINK_NOT_FRESH
        if self.sp is None or self.sp_age(now_ms) > 500 or not self._throttle_at_floor():
            m |= c.Prearm.THROTTLE_NOT_LOW
        if not self.calibrated:
            m |= c.Prearm.NOT_CALIBRATED
        if self.vbat_comp_mv() < self.params[12]:
            m |= c.Prearm.VBAT_TOO_LOW
        if self.hb is None or not self.hb.app_flags & c.AppFlag.APP_FOREGROUND:
            m |= c.Prearm.APP_NOT_FOREGROUND
        if self.degrade >= 3:
            m |= c.Prearm.DEGRADED
        if self.state == S.EMERGENCY_DISARMED:
            m |= c.Prearm.EMERGENCY_LATCHED
        return int(m)

    def status_flags(self, now_ms: int) -> int:
        f = 0
        if self.session and self.hb_rx_ms is not None and now_ms - self.hb_rx_ms <= 500:
            f |= c.StatusFlag.LINK_OK
        f |= c.StatusFlag.VEHICLE_HEALTHY
        if self.calibrated:
            f |= c.StatusFlag.CALIBRATED
        if self.state in (S.ARMED_IDLE, S.MANUAL_FLIGHT, S.ASSISTED_TRACKING, S.FAILSAFE_HOLD_OR_DESCEND):
            f |= c.StatusFlag.MOTORS_LIVE
        if self.state in (S.MANUAL_FLIGHT, S.ASSISTED_TRACKING, S.FAILSAFE_HOLD_OR_DESCEND):
            f |= c.StatusFlag.AIRBORNE
        if self.hover_valid:
            f |= c.StatusFlag.HOVER_VALID
        if self.batt_warn:
            f |= c.StatusFlag.BATT_WARN
        if self.batt_land:
            f |= c.StatusFlag.BATT_LAND
        if self.state == S.FAILSAFE_HOLD_OR_DESCEND:
            f |= c.StatusFlag.FS_PHASE_HOLD if self.fs_phase == 1 else c.StatusFlag.FS_PHASE_DESCEND
        if self.state == S.ASSISTED_TRACKING or (self.sp and self.sp.source in (2, 3)):
            f |= c.StatusFlag.ASSIST_LIMITS_ACTIVE
        if self.sp_age(now_ms) > 150:
            f |= c.StatusFlag.SETPOINT_STALE
        return int(f)

    # --- receive ------------------------------------------------------------------------------
    def handle(self, data: bytes, addr: tuple[str, int], now_ms: int) -> Out:
        self._ts = now_ms
        try:
            header, msg = c.decode(data, accept=c.APP_TO_DRONE)
        except c.CodecError as e:
            self.counters[e.reason] += 1
            return []
        if self.state == S.BOOT and now_ms - self.boot_ms < 200:
            return []   # the socket is not bound yet
        if header.msg_type == c.MsgType.HELLO:
            return self._hello(msg, addr, now_ms)
        s = self.session
        if s is None or addr != s.addr:
            self.counters["drop_peer"] += 1
            return []
        if header.session_id != s.session_id:
            self.counters["drop_session"] += 1
            return []
        last = s.last_seq.get(header.msg_type)
        if last is not None and not c.seq_newer(header.seq, last):
            self.counters["drop_seq"] += 1
            return []
        s.last_seq[header.msg_type] = header.seq
        s.last_valid_ms = now_ms
        delay = self.delay.update(now_ms, header.timestamp_ms)
        if header.msg_type == c.MsgType.HEARTBEAT:
            self.hb, self.hb_rx_ms, self.hb_seq = msg, now_ms, header.seq
            return []
        if header.msg_type == c.MsgType.SETPOINT:
            return self._setpoint(msg, header, delay, now_ms)
        return self._command(msg, addr, delay, now_ms)

    def _hello(self, m: c.Hello, addr, now_ms: int) -> Out:
        ack = c.HelloAck(target_type=self.target_type, video_profile=self.video_profile,
                         tilt_max_manual=self.params[1], tilt_max_assist=self.params[2],
                         yaw_rate_max_manual=self.params[3], yaw_rate_max_assist=self.params[4],
                         thr_rel_up=self.params[6], thr_rel_down=self.params[7], session_nonce_echo=m.session_nonce,
                         capabilities=self._caps(), boot_id=self.boot_id)
        if self.cfg.scenario == "version" or m.proto_min > 1 or m.proto_max < 1:
            ack.result = c.HelloResult.VERSION
            return [self._send(ack, addr)]
        s = self.session
        kind = 0
        if self.cfg.scenario == "busy":
            kind = -1
        elif s is None:
            kind = 1
        elif m.session_nonce == s.nonce:
            kind = 3
        elif self.state in (S.CALIBRATING, S.DISARMED_SAFE, S.EMERGENCY_DISARMED) or now_ms - s.last_valid_ms >= 2000:
            kind = 2
        else:
            kind = -1
        if kind < 0:
            ack.result = c.HelloResult.BUSY
            ack.session_id = s.session_id if s else 0
            return [self._send(ack, addr)]
        if kind in (1, 2):
            sid = self.next_session_id
            self.next_session_id = (sid + 1) & 0xFFFF or 1
            self.session = Session(sid, m.session_nonce, addr, m.video_rx_port, now_ms)
            self.sp = None
            self.sp_rx_ms = None
            self.hb = None
            self.hb_rx_ms = None
        else:
            s.addr = addr
            s.video_port = m.video_rx_port
            s.last_seq = {}
            s.last_valid_ms = now_ms
        self.delay.reset()
        if self.video_profile != m.video_profile_req and m.video_profile_req <= 2 and self.degrade == 0:
            self.video_profile = m.video_profile_req
        ack.video_profile = self.video_profile
        ack.session_id = self.session.session_id
        self._event(EventCode.SESSION, c.Severity.INFO, kind, self.session.session_id)
        if self.cfg.scenario == "reboot_mid_session" and not self.rebooted_once and self.reboot_at_ms is None:
            self.reboot_at_ms = now_ms + 15000
        return [self._send(ack, addr)]

    def _caps(self) -> int:
        caps = c.Capability.CAMERA | c.Capability.ATTITUDE_25HZ
        if self.cfg.scenario == "sd_states":
            caps |= c.Capability.SD_SLOT
            if self.sd_state not in (c.SdState.NO_CARD, c.SdState.NO_SLOT):
                caps |= c.Capability.SD_CARD_MOUNTED
        if self.cfg.target == "split":
            caps |= c.Capability.CURRENT_SENSOR
        if self.has_baro():
            caps |= c.Capability.BARO
        if self.cfg.scenario == "standoff":
            caps |= c.Capability.TOF_FORWARD
        return int(caps)

    def has_baro(self) -> bool:
        """Only the split target has a barometer, on the flight controller (I-7). The single target has none."""
        return self.cfg.target == "split" and self.cfg.baro

    def _setpoint(self, m: c.Setpoint, header: c.Header, delay: int, now_ms: int) -> Out:
        if m.flags & c.SpFlag.ESTOP and self.state not in (S.BOOT, S.EMERGENCY_DISARMED):
            self._set_state(S.EMERGENCY_DISARMED, R.CMD_ESTOP, now_ms)
        if self.sp_seq and self.sp_rx_ms is not None:
            gap = (header.seq - self.sp_seq) & 0xFFFF
            self.sp_window.append((gap, gap - 1))
        else:
            self.sp_window.append((1, 0))
        while len(self.sp_window) > 50:
            self.sp_window.popleft()
        self.sp_log.append((now_ms, header.seq))
        self.sp_seq = header.seq
        if delay > 150:
            self.counters["stale_setpoint"] += 1
            return []
        m.roll_cmd = max(-3500, min(3500, m.roll_cmd))
        m.pitch_cmd = max(-3500, min(3500, m.pitch_cmd))
        m.yaw_rate_cmd = max(-2000, min(2000, m.yaw_rate_cmd))
        m.throttle_cmd = max(-10000, min(10000, m.throttle_cmd))
        self.sp = m
        self.sp_rx_ms = now_ms
        self.sp_history.append((now_ms, m.source))
        return []

    def _command(self, m: c.Command, addr, delay: int, now_ms: int) -> Out:
        if m.cmd_seq in self.acks:
            return [self._send(self.acks[m.cmd_seq], addr)]
        result, value = self._execute(m, delay, now_ms)
        ack = c.CommandAck(cmd_id=m.cmd_id, result=int(result), cmd_seq=m.cmd_seq, value=int(value),
                           state_after=int(self.state), prearm_fail_mask=self.prearm_mask(now_ms))
        self.acks[m.cmd_seq] = ack
        while len(self.acks) > 4:
            self.acks.popitem(last=False)
        return [self._send(ack, addr)]

    def _execute(self, m: c.Command, delay: int, now_ms: int) -> tuple[CommandResult, int]:
        st = self.state
        cid = m.cmd_id
        if st == S.BOOT and cid != CommandId.ESTOP:
            return CommandResult.ERR_STATE, 0
        late = delay > 300
        if cid == CommandId.ARM:
            if st != S.DISARMED_SAFE:
                return CommandResult.ERR_STATE, 0
            if (m.arg0 & 0xFFFFFFFF) != c.ARM_TOKEN:
                return CommandResult.ERR_TOKEN, 0
            if late:
                return CommandResult.ERR_BUSY, delay
            mask = self.prearm_mask(now_ms)
            if mask:
                self._event(EventCode.PREARM_FAIL, c.Severity.WARNING, mask)
                return CommandResult.ERR_PREARM, mask
            self._set_state(S.ARMED_IDLE, R.CMD_ARM, now_ms)
            return CommandResult.OK, 0
        if cid == CommandId.DISARM:
            if st in (S.BOOT, S.CALIBRATING, S.DISARMED_SAFE, S.EMERGENCY_DISARMED):
                return CommandResult.OK, 0
            if st in (S.MANUAL_FLIGHT, S.ASSISTED_TRACKING) and not self._throttle_at_floor():
                return CommandResult.ERR_STATE, 1
            self._set_state(S.DISARMED_SAFE, R.CMD_DISARM, now_ms)
            return CommandResult.OK, 0
        if cid == CommandId.ESTOP:
            if st != S.EMERGENCY_DISARMED:
                self._set_state(S.EMERGENCY_DISARMED, R.CMD_ESTOP, now_ms)
            return CommandResult.OK, 0
        if cid == CommandId.SET_MODE:
            if m.arg0 > 1 or m.arg0 < 0:
                return CommandResult.ERR_ARG, 0
            if m.arg0 == 0:
                if st not in (S.MANUAL_FLIGHT, S.ASSISTED_TRACKING):
                    return CommandResult.ERR_STATE, 1 << 7
                if st == S.ASSISTED_TRACKING:
                    self._set_state(S.MANUAL_FLIGHT, R.CMD_MODE_MANUAL, now_ms)
                return CommandResult.OK, 0
            if st == S.ASSISTED_TRACKING:
                return CommandResult.OK, 0
            if st != S.MANUAL_FLIGHT:
                return CommandResult.ERR_STATE, 1 << 7
            if late:
                return CommandResult.ERR_BUSY, delay
            bits = 0
            if not self.hover_valid:
                bits |= 1 << 0
            if self.flight_start_ms is None or now_ms - self.flight_start_ms < 3000:
                bits |= 1 << 1
            if self.sp is None or self.sp.source != c.SetpointSource.ASSIST_PLANNER or not (self.sp.flags & c.SpFlag.THR_RELATIVE):
                bits |= 1 << 2
            if not self._usable_track(now_ms):
                bits |= 1 << 3
            if self.sp_loss_permille() > 100:
                bits |= 1 << 4
            if self.degrade > 1:
                bits |= 1 << 5
            if self.batt_land:
                bits |= 1 << 6
            if bits:
                return CommandResult.ERR_STATE, bits
            self._set_state(S.ASSISTED_TRACKING, R.CMD_MODE_ASSIST, now_ms)
            return CommandResult.OK, 0
        if cid == CommandId.LAND:
            if st in (S.MANUAL_FLIGHT, S.ASSISTED_TRACKING) or (st == S.FAILSAFE_HOLD_OR_DESCEND and self.fs_phase == 1):
                self._enter_fs(2, R.CMD_LAND, now_ms)
                return CommandResult.OK, 0
            if st == S.FAILSAFE_HOLD_OR_DESCEND:
                return CommandResult.OK, 0
            if st == S.ARMED_IDLE:
                self._set_state(S.DISARMED_SAFE, R.CMD_DISARM, now_ms)
                return CommandResult.OK, 0
            if st == S.DISARMED_SAFE:
                return CommandResult.OK, 0
            return CommandResult.ERR_STATE, 0
        if cid == CommandId.RESUME:
            if st != S.FAILSAFE_HOLD_OR_DESCEND:
                return CommandResult.ERR_STATE, 1 << 7
            if late:
                return CommandResult.ERR_BUSY, delay
            bits = 0
            if self.fs_entry_reason not in (R.LINK_LOSS, R.CMD_LAND):
                bits |= 1
            if self.batt_land:
                bits |= 2
            if self.degrade >= 4:
                bits |= 4
            if not (self._pilot(self.sp) and self.sp_age(now_ms) <= 150):
                bits |= 8
            if bits:
                return CommandResult.ERR_STATE, bits
            self._set_state(S.MANUAL_FLIGHT, R.CMD_RESUME, now_ms)
            self.flight_start_ms = self.flight_start_ms or now_ms
            return CommandResult.OK, 0
        if cid == CommandId.CALIBRATE:
            if m.arg0 not in (1, 2):
                return CommandResult.ERR_ARG, 0
            if st != S.DISARMED_SAFE:
                return CommandResult.ERR_STATE, 0
            if m.arg0 == 2 and self.cfg.target == "split":
                return CommandResult.ERR_UNSUPPORTED, 0
            self._set_state(S.CALIBRATING, R.CMD_CALIBRATE, now_ms)
            self.cal_until_ms = now_ms + 2000
            self.cal_kind = m.arg0
            self.cal_commanded = True
            return CommandResult.OK, 0
        if cid == CommandId.SET_VIDEO_PROFILE:
            if not 0 <= m.arg0 <= 2 or not (m.arg1 == 0 or 5 <= m.arg1 <= 30):
                return CommandResult.ERR_ARG, self.video_profile
            self.requested_profile = m.arg0
            self.video_cap_fps = m.arg1
            self.video_profile = 0 if self.degrade >= 1 else m.arg0
            w, h, q, fps = VIDEO_PROFILES[self.video_profile]
            self._event(EventCode.VIDEO_PROFILE, c.Severity.INFO, self.video_profile, self.video_cap_fps or fps, q)
            return CommandResult.OK, self.video_profile
        if cid == CommandId.SD_RECORD:
            if m.arg0 not in (0, 1) or m.arg1 != 0:          # argument check first, as command_router.cpp does
                return CommandResult.ERR_ARG, 0
            if self.cfg.scenario != "sd_states":
                return CommandResult.ERR_UNSUPPORTED, int(c.SdState.NO_SLOT)
            if m.arg0 == 1:
                if self.sd_state in (c.SdState.NO_CARD, c.SdState.ERROR):
                    return CommandResult.ERR_STORAGE, int(self.sd_state)
                if self.degrade >= 2:
                    return CommandResult.ERR_BUSY, int(self.sd_state)
                self._sd(c.SdState.RECORDING)
            else:
                if self.sd_state in (c.SdState.RECORDING, c.SdState.PAUSED_OVERLOAD):
                    self._sd(c.SdState.IDLE)
            return CommandResult.OK, int(self.sd_state)
        if cid in (CommandId.SET_PARAM, CommandId.GET_PARAM):
            p = c.PARAMS.get(m.arg0)
            if p is None:
                return CommandResult.ERR_ARG, 0
            if not p.applies_to(self.cfg.target):
                return CommandResult.ERR_UNSUPPORTED, 0
            if cid == CommandId.GET_PARAM:
                return CommandResult.OK, self.params[p.pid]
            if p.live is not True and st not in (S.CALIBRATING, S.DISARMED_SAFE, S.EMERGENCY_DISARMED):
                return CommandResult.ERR_STATE, self.params[p.pid]
            if p.pid == 41 and m.arg1 == 2 and not self.cfg.zoom_supported:
                return CommandResult.ERR_UNSUPPORTED, self.params[p.pid]
            if not p.valid(m.arg1):
                return CommandResult.ERR_ARG, self.params[p.pid]
            if p.pid == 41 and m.arg1 != self.params[41]:
                self.zoom_event_pending = True
            self.params[p.pid] = m.arg1
            self._event(EventCode.PARAM_CHANGED, c.Severity.INFO, p.pid, m.arg1, 0)
            return CommandResult.OK, m.arg1
        if cid == CommandId.SAVE_PARAMS:
            if st not in (S.DISARMED_SAFE, S.EMERGENCY_DISARMED):
                return CommandResult.ERR_STATE, 0
            if m.arg0 != 0 or m.arg1 != 0:
                return CommandResult.ERR_ARG, 0
            for pid, v in self.params.items():
                if self.saved_params.get(pid) != v:
                    self._event(EventCode.PARAM_CHANGED, c.Severity.INFO, pid, v, 1)
            self.saved_params = dict(self.params)
            return CommandResult.OK, 0
        if cid == CommandId.CLEAR_EMERGENCY:
            if st != S.EMERGENCY_DISARMED:
                return CommandResult.ERR_STATE, 1 << 7
            if late:
                return CommandResult.ERR_BUSY, delay
            if now_ms - self.state_entry_ms < 2000:
                return CommandResult.ERR_STATE, 1
            if self.calibrated:
                self._set_state(S.DISARMED_SAFE, R.CMD_CLEAR_EMERGENCY, now_ms)
            else:
                self._set_state(S.CALIBRATING, R.CMD_CLEAR_EMERGENCY, now_ms)
                self.cal_until_ms = now_ms + 1500
            return CommandResult.OK, 0
        if cid == CommandId.REBOOT:
            if st not in (S.CALIBRATING, S.DISARMED_SAFE, S.EMERGENCY_DISARMED):
                return CommandResult.ERR_STATE, 0
            if (m.arg0 & 0xFFFFFFFF) != c.REBOOT_TOKEN:
                return CommandResult.ERR_TOKEN, 0
            self.reboot_at_ms = now_ms + 200
            return CommandResult.OK, 0
        return CommandResult.ERR_UNSUPPORTED, 0

    def _sd(self, new: c.SdState, arg1: int = 0) -> None:
        if new != self.sd_state:
            self.sd_state = new
            self._event(EventCode.SD_STATE, c.Severity.INFO, int(new), arg1, 3000)

    # --- 10 ms state tick ----------------------------------------------------------------------
    def _state_tick(self, now_ms: int) -> None:
        st = self.state
        sp_age = self.sp_age(now_ms)
        hold_ms = 1000 + self.params[37] + 4000

        # T18 and T19: critical battery.
        if self.batt_crit and st in (S.ARMED_IDLE, S.MANUAL_FLIGHT, S.ASSISTED_TRACKING, S.FAILSAFE_HOLD_OR_DESCEND):
            self._set_state(S.EMERGENCY_DISARMED, R.VBAT_CRITICAL, now_ms)
            return
        if st == S.BOOT:
            if now_ms - self.boot_ms >= 200:
                self._set_state(S.CALIBRATING, R.BOOT_OK, now_ms)
                self.cal_until_ms = now_ms + 1500
                self.cal_kind = 0
                self.cal_commanded = False
            return
        if st == S.CALIBRATING:
            if self.cal_until_ms is not None and now_ms >= self.cal_until_ms:
                self.calibrated = True
                self.cal_until_ms = None
                self._event(EventCode.CAL_RESULT, c.Severity.INFO, 1, self.cal_kind, 0)
                self._set_state(S.DISARMED_SAFE, R.CAL_DONE, now_ms)
            return
        if st == S.FAILSAFE_HOLD_OR_DESCEND:
            # T13 inside state 6: a new cause replaces the entry reason.
            if self.fs_phase == 1 and self.batt_land:
                self._enter_fs(2, R.LOW_BATT_LAND, now_ms)
                return
            if self.degrade >= 4 and self.fs_entry_reason != R.RESOURCE_CRITICAL:
                self._enter_fs(2, R.RESOURCE_CRITICAL, now_ms)
                return
            if self.fs_phase == 2 and self.batt_land and self.fs_entry_reason not in (R.LOW_BATT_LAND,):
                self.fs_entry_reason = R.LOW_BATT_LAND
            # T17
            if self.fs_phase == 2 and self.cfg.target == "single" and self.sim.on_ground and now_ms - self.fs_phase_ms >= 1000:
                self._set_state(S.DISARMED_SAFE, R.TOUCHDOWN, now_ms)
                return
            if self.fs_phase == 2 and now_ms - self.fs_phase_ms > hold_ms:
                self._set_state(S.DISARMED_SAFE, R.DESCEND_COMPLETE, now_ms)
                return
            # T14
            if self.fs_phase == 1 and self.fs_entry_reason == R.LINK_LOSS:
                recent = sum(1 for t, src in self.sp_history if now_ms - t <= 200 and src in (1, 4, 5))
                if recent >= 5:
                    self._set_state(S.MANUAL_FLIGHT, R.LINK_RECOVERED, now_ms)
                    return
            # T15
            if self.fs_phase == 1 and now_ms - self.fs_phase_ms >= 1000:
                self.fs_phase = 2
                self.fs_phase_ms = now_ms
            return
        if st in (S.MANUAL_FLIGHT, S.ASSISTED_TRACKING):
            if self.batt_land:
                self._enter_fs(2, R.LOW_BATT_LAND, now_ms)
                return
            if self.degrade >= 4:
                self._enter_fs(2, R.RESOURCE_CRITICAL, now_ms)
                return
            if sp_age > 500:
                self._enter_fs(1, R.LINK_LOSS, now_ms)
                return
            if st == S.ASSISTED_TRACKING:
                if self.sp is not None and self.sp_age(now_ms) <= 150 and self.sp.source != c.SetpointSource.ASSIST_PLANNER:
                    self._set_state(S.MANUAL_FLIGHT, R.PILOT_OVERRIDE, now_ms)
                    return
                if self._usable_track(now_ms):
                    self.track_bad_since = None
                else:
                    self.track_bad_since = self.track_bad_since or now_ms
                    if now_ms - self.track_bad_since >= 400:
                        self._set_state(S.MANUAL_FLIGHT, R.TRACK_LOST, now_ms)
                        return
                if self.sp_loss_permille() > 200 or self.degrade >= 2:
                    self._set_state(S.MANUAL_FLIGHT, R.LINK_DEGRADED, now_ms)
                    return
            if st == S.MANUAL_FLIGHT:
                if self._throttle_at_floor():
                    self.floor_since = self.floor_since if self.floor_since is not None else now_ms
                    if now_ms - self.floor_since >= 2000:
                        self._set_state(S.ARMED_IDLE, R.LANDED_STICK, now_ms)
                        return
                else:
                    self.floor_since = None
            if self.flight_start_ms is not None and now_ms - self.flight_start_ms >= 2000:
                self.hover_valid = True
            return
        if st == S.ARMED_IDLE:
            entry = now_ms - self.state_entry_ms
            if self.cfg.target == "split" and entry >= 50 and self.cfg.scenario != "arm_refused":
                self.armed_report = True
            if self._throttle_above_gate() and sp_age <= 150 and (self.cfg.target != "split" or self.armed_report):
                self.takeoff_since = self.takeoff_since if self.takeoff_since is not None else now_ms
                if now_ms - self.takeoff_since >= 200:
                    self._set_state(S.MANUAL_FLIGHT, R.TAKEOFF_THROTTLE, now_ms)
                    return
            else:
                self.takeoff_since = None
            if sp_age > 500:
                self._set_state(S.DISARMED_SAFE, R.LINK_LOSS, now_ms)
            elif self.batt_land:
                self._set_state(S.DISARMED_SAFE, R.LOW_BATT_LAND, now_ms)
            elif self.degrade >= 4:
                self._set_state(S.DISARMED_SAFE, R.RESOURCE_CRITICAL, now_ms)
            elif self.cfg.target == "split" and not self.armed_report and entry >= 1500:
                # I-22: the arming-disable flags Betaflight 4.5 reports for a missing ANGLE mode (ANGLE, ARM_SWITCH).
                self._event(EventCode.FC_ARM_REFUSED, c.Severity.ERROR, self.fc_mode_code, 0x02000100, 26)
                self._set_state(S.DISARMED_SAFE, R.FC_ARM_REFUSED, now_ms)
            elif entry >= 5000:
                self._set_state(S.DISARMED_SAFE, R.IDLE_TIMEOUT, now_ms)

    # --- motor command (shaper of 4.3, simplified to its throttle mapping and limits) -------------
    def hover_est(self) -> float:
        """Ideal hover estimate: the simulated hover command corrected for the loaded pack voltage.
        Until HOVER_VALID it is the parameter default, as in the firmware before learning."""
        if not self.hover_valid:
            return self.params[8] / 10000.0
        return min(1.0, self.sim.p.hover_u * 7.6 / max(5.0, self.sim.vbat))

    def _attitude_command(self, now_ms: int) -> tuple[float, float, float, float]:
        st = self.state
        hover = self.hover_est()
        ceil = self.params[5] / 10000.0
        if st == S.ARMED_IDLE:
            return 0.0, 0.0, 0.0, 0.055
        if st not in (S.MANUAL_FLIGHT, S.ASSISTED_TRACKING, S.FAILSAFE_HOLD_OR_DESCEND):
            return 0.0, 0.0, 0.0, 0.0
        assist = st == S.ASSISTED_TRACKING
        tilt_max = math.radians((self.params[2] if assist else self.params[1]) / 100.0)
        yaw_max = math.radians((self.params[4] if assist else self.params[3]) / 10.0)
        if st == S.FAILSAFE_HOLD_OR_DESCEND:
            k = 1.0
            if self.fs_phase == 2:
                t = now_ms - self.fs_phase_ms
                factor = self.params[20] / 10000.0
                k = 1.0 - (1.0 - factor) * min(1.0, t / 1000.0)
            return 0.0, 0.0, 0.0, min(ceil, hover * k)
        sp = self.sp
        if sp is None or self.sp_age(now_ms) > 150 or sp.flags & c.SpFlag.HOLD_REQUEST:
            return 0.0, 0.0, 0.0, hover
        roll = math.radians(sp.roll_cmd / 100.0)
        pitch = math.radians(sp.pitch_cmd / 100.0)
        mag = math.hypot(roll, pitch)
        if mag > tilt_max:
            roll, pitch = roll * tilt_max / mag, pitch * tilt_max / mag
        yaw = max(-yaw_max, min(yaw_max, math.radians(sp.yaw_rate_cmd / 10.0)))
        cmd = sp.throttle_cmd / 10000.0
        if sp.flags & c.SpFlag.THR_RELATIVE:
            t = hover + cmd * (self.params[6] if cmd >= 0 else self.params[7]) / 10000.0
            thr = max(0.10, min(ceil, t))
        else:
            thr = max(0.0, min(ceil, cmd))
        thr /= max(0.8, math.cos(roll) * math.cos(pitch))
        return roll, pitch, yaw, min(1.0, thr)

    # --- scenarios ----------------------------------------------------------------------------------
    def _scenario(self, now_ms: int) -> None:
        t = now_ms - self.boot_ms
        sc = self.cfg.scenario
        if sc == "degrade_ladder" and t >= 10000:
            phase = (t - 10000) // 5000
            level = int(phase) if phase <= 4 else max(0, 8 - int(phase))
            self._set_degrade(level, 11 if level < self.degrade else 1)
        if sc == "sd_states" and t >= 5000:
            cycle = [c.SdState.IDLE, c.SdState.RECORDING, c.SdState.PAUSED_OVERLOAD, c.SdState.RECORDING,
                     c.SdState.ERROR, c.SdState.NO_CARD, c.SdState.IDLE]
            self._sd(cycle[int((t - 5000) // 5000) % len(cycle)], 1 if self.sd_state == c.SdState.PAUSED_OVERLOAD else 0)
        if sc == "standoff" and t >= 5000:
            level, mm = STANDOFF_STEPS[int((t - 5000) // 3000) % len(STANDOFF_STEPS)]
            if level != self.standoff_level:
                self.standoff_level = level
                sev = c.Severity.INFO if level == c.StandoffLevel.CLEAR else c.Severity.WARNING
                self._event(EventCode.STANDOFF, sev, int(level), mm)

    def _set_degrade(self, level: int, trigger: int) -> None:
        if level == self.degrade:
            return
        sev = c.Severity.WARNING if level > self.degrade else c.Severity.INFO
        self._event(EventCode.DEGRADE_CHANGE, sev, self.degrade, level, trigger)
        self.degrade = level
        new_profile = 0 if level >= 1 else self.requested_profile
        if new_profile != self.video_profile:
            self.video_profile = new_profile
            w, h, q, fps = VIDEO_PROFILES[new_profile]
            self._event(EventCode.VIDEO_PROFILE, c.Severity.INFO, new_profile, fps, q + 4 * min(level, 2))

    def _battery(self, now_ms: int, dt_s: float) -> None:
        drain = 20.0 if self.cfg.scenario == "low_battery" else 1.0
        self.mah_used += self.sim.current_a * dt_s / 3.6 * drain
        # Open-circuit voltage falls linearly from the starting value to 6.6 V over 450 mAh.
        self.sim.p.v_open_circuit = max(5.0, self.ocv_full_v - (self.ocv_full_v - 6.6) * self.mah_used / 450.0)
        if self.state in (S.BOOT, S.CALIBRATING, S.DISARMED_SAFE, S.EMERGENCY_DISARMED):
            self.sim.vbat = self.sim.p.v_open_circuit
            self.sim.current_a = 0.2
        comp = self.vbat_comp_mv()
        for level, attr, threshold in ((1, "batt_warn", self.params[9]), (2, "batt_land", self.params[10]),
                                       (3, "batt_crit", self.params[11])):
            if not getattr(self, attr) and comp < threshold:
                setattr(self, attr, True)
                self._event(EventCode.BATTERY, c.Severity.WARNING if level == 1 else c.Severity.ERROR, level, comp,
                            self.vbat_mv())

    # --- periodic work ------------------------------------------------------------------------------
    def tick(self, now_ms: int) -> Out:
        """Advance to now_ms. Returns the datagrams due: acks are sent from handle(), the rest from here."""
        self._ts = now_ms
        out: Out = []
        if self.reboot_at_ms is not None and now_ms >= self.reboot_at_ms:
            self.reboot_at_ms = None
            self.rebooted_once = True
            self._boot(now_ms)
        while self.next_phys_ms <= now_ms:
            roll, pitch, yaw, thr = self._attitude_command(self.next_phys_ms)
            if thr <= 0.0:
                u = [0.0] * 4
            elif self.state == S.ARMED_IDLE:
                u = [thr] * 4
            else:
                u = self.ctrl.mix(self.sim.q, self.sim.omega, roll, pitch, yaw, thr)
            self.sim.step(u, self.cfg.physics_dt_s)
            self.thr_out = sum(u) / 4.0
            self._battery(self.next_phys_ms, self.cfg.physics_dt_s)
            self.next_phys_ms += int(self.cfg.physics_dt_s * 1000)
        while self.next_tick_ms <= now_ms:
            self._scenario(self.next_tick_ms)
            self._state_tick(self.next_tick_ms)
            self.next_tick_ms += 10
        s = self.session
        if s is None:
            self.events.clear()
            return out
        stall = (self.cfg.scenario == "telemetry_stall" and now_ms - self.boot_ms >= 10000
                 and (now_ms - self.boot_ms - 10000) % 20000 < 1500)
        while self.events:
            out.append(self._send(self.events.popleft(), s.addr))
        if now_ms >= self.next_telem_ms:
            self.next_telem_ms = max(self.next_telem_ms + 40, now_ms - 40)
            if not stall:
                out.append(self._send(self._telemetry(now_ms), s.addr))
        if now_ms >= self.next_status_ms:
            self.next_status_ms = max(self.next_status_ms + 500, now_ms - 500)
            if not stall:
                out.append(self._send(self._status(now_ms), s.addr))
        out.extend(self._video(now_ms))
        return out

    def _telemetry(self, now_ms: int) -> c.Telemetry:
        roll, pitch, yaw = euler(self.sim.q)
        hb_hold = 0 if self.hb_rx_ms is None else min(0xFFFF, now_ms - self.hb_rx_ms)
        return c.Telemetry(
            state=int(self.state), last_reason=int(self.last_reason), status_flags=self.status_flags(now_ms),
            roll=int(round(math.degrees(roll) * 100)), pitch=int(round(math.degrees(pitch) * 100)),
            yaw=max(-18000, min(17999, int(round(math.degrees(yaw) * 100)))),
            yaw_rate=0x7FFF if self.cfg.target == "split" else int(round(math.degrees(self.sim.omega[2]) * 10)),
            vbat_mv=self.vbat_mv(), vbat_comp_mv=self.vbat_comp_mv(), current_ca=int(self.sim.current_a * 100),
            mah_used=int(self.mah_used), throttle_out=int(self.thr_out * 10000), hover_thr=int(self.hover_est() * 10000),
            echo_hb_seq=self.hb_seq, echo_hb_hold_ms=hb_hold, last_sp_seq=self.sp_seq,
            sp_age_ms=self.sp_age(now_ms), sp_loss_permille=self.sp_loss_permille(), rssi_dbm=-48,
            thr_ceiling_pct=self.params[5] // 100, prearm_fail_mask=self.prearm_mask(now_ms),
            alt_cm=max(-32767, min(32767, int(self.sim.height() * 100))) if self.has_baro() else 0x7FFF)

    def _status(self, now_ms: int) -> c.Status:
        w, h, q, fps = VIDEO_PROFILES[self.video_profile]
        now_s = now_ms / 1000.0
        while self.frames_window and now_s - self.frames_window[0] > 1.0:
            self.frames_window.popleft()
        return c.Status(uptime_s=(now_ms - self.boot_ms) // 1000, heap_free_kb=142, heap_min_kb=120, psram_free_kb=6100,
                        heap_largest_kb=96, cpu0_pct=38, cpu1_pct=22, loop_max_us=180,
                        cam_fps_x10=len(self.frames_window) * 10, tx_fps_x10=len(self.frames_window) * 10,
                        frames_dropped=self.counters["frames_dropped"] & 0xFFFF, video_profile=self.video_profile,
                        jpeg_quality=q + 4 * min(self.degrade, 2), sd_state=int(self.sd_state),
                        degrade_level=self.degrade, temp_c=47, reset_reason=1, fault_flags=0,
                        fc_mode_code=self.fc_mode_code if self.cfg.target == "split" else 0, wifi_channel=6)

    def _video(self, now_ms: int) -> Out:
        s = self.session
        if s is None or self.frame_source is None or self.degrade >= 3 or now_ms < self.next_video_ms:
            return []
        w, h, q, prof_fps = VIDEO_PROFILES[self.video_profile]
        fps = min(self.cfg.fps, self.video_cap_fps or prof_fps)
        if self.degrade == 2:
            fps = min(fps, 10)
        self.next_video_ms = max(self.next_video_ms + 1000 // max(1, fps), now_ms - 100)
        if (self.cfg.scenario == "video_stall" and now_ms - self.boot_ms >= 10000
                and (now_ms - self.boot_ms - 10000) % 20000 < 5000):
            return []
        if self.zoom_event_pending:
            self.zoom_event_pending = False
            self.zoom = self.params[41]
            self.zoom_switch_ts = now_ms
            self._event(EventCode.CAM_ZOOM, c.Severity.INFO, self.zoom, now_ms, int(c.CamZoomResult.OK))
        elif s.session_id != self.zoom_session_seen:
            self._event(EventCode.CAM_ZOOM, c.Severity.INFO, self.zoom, self.zoom_switch_ts, int(c.CamZoomResult.OK))
        self.zoom_session_seen = s.session_id
        jpeg = self.frame_source(self, w, h, now_ms)
        if not jpeg:
            return []
        self.frame_id = (self.frame_id + 1) & 0xFFFF
        self.frames_window.append(now_ms / 1000.0)
        dest = (s.addr[0], s.video_port)
        out = []
        for chunk in c.split_frame(jpeg, self.frame_id, now_ms):
            seq = self.tx_seq[c.MsgType.VIDEO_CHUNK]
            self.tx_seq[c.MsgType.VIDEO_CHUNK] = (seq + 1) & 0xFFFF
            out.append((c.encode_video_chunk(s.session_id, seq, now_ms, chunk), dest))
        return out


# ------------------------------------------------------------------------------------------------
# Frame sources

def synthetic_source(target_motion: str = "walk"):
    from scene_renderer import SceneRenderer, Target
    renderers: dict[tuple[int, int], SceneRenderer] = {}
    target = Target()

    def source(drone: MockDrone, w: int, h: int, now_ms: int) -> bytes:
        z = getattr(drone, "zoom", 1)
        r = renderers.setdefault((w, h, z), SceneRenderer(w, h, zoom=z))
        if target_motion == "walk":
            target.east_m = 1.0 * math.sin(now_ms / 6000.0)
        target.visible = drone.target_visible
        pos = tuple(drone.sim.pos)
        q = drone.sim.q
        if drone.sim.height() < 0.05:
            pos = (pos[0], pos[1], -0.05)
        return r.render(pos, q, target, quality=max(10, 90 - 5 * VIDEO_PROFILES[drone.video_profile][2]))

    return source


def mjpeg_source(path: str):
    data = Path(path).read_bytes()
    frames = []
    i = 0
    while True:
        a = data.find(b"\xFF\xD8", i)
        if a < 0:
            break
        b = data.find(b"\xFF\xD9", a + 2)
        if b < 0:
            break
        frames.append(data[a:b + 2])
        i = b + 2
    if not frames:
        raise SystemExit(f"no JPEG frames in {path}")
    state = {"i": 0}

    def source(drone: MockDrone, w: int, h: int, now_ms: int) -> bytes:
        f = frames[state["i"] % len(frames)]
        state["i"] += 1
        if getattr(drone, "zoom", 1) == 2:     # I-25: the centre half of the frame at the same size
            import io
            from PIL import Image
            img = Image.open(io.BytesIO(f))
            fw, fh = img.size
            img = img.crop((fw // 4, fh // 4, fw // 4 + fw // 2, fh // 4 + fh // 2)).resize((fw, fh))
            buf = io.BytesIO()
            img.convert("RGB").save(buf, format="JPEG", quality=80)
            f = buf.getvalue()
        return f

    return source


# ------------------------------------------------------------------------------------------------
# Socket loop

def serve(args) -> None:
    cfg = DroneConfig(target=args.target, fps=args.fps, battery_mv=args.battery_mv, scenario=args.scenario,
                      video=args.video, seed=args.seed, baro=not getattr(args, "no_baro", False))
    source = synthetic_source() if args.video == "synthetic" else mjpeg_source(args.video)
    t0 = time.monotonic()

    def now_ms() -> int:
        return int((time.monotonic() - t0) * 1000)

    drone = MockDrone(cfg, now_ms(), source)
    ctrl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ctrl.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    ctrl.bind((args.bind, args.port))
    ctrl.settimeout(0.002)
    video = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    log = open(args.log_setpoints, "w") if args.log_setpoints else None
    if log:
        log.write("rx_ms,seq,gap_ms\n")
    print(f"mock drone: {cfg.target}, scenario {cfg.scenario}, control {args.bind}:{args.port}", flush=True)
    lock = threading.Lock()      # the page's HTTP threads read and change the drone too
    bench, web_server = BenchWeb(drone), None
    if getattr(args, "web_port", 0):
        web_server = BenchHttpServer(bench, args.bind, args.web_port, lock, now_ms)
        host = "127.0.0.1" if args.bind == "0.0.0.0" else args.bind
        print(f"bench page: http://{host}:{web_server.port}/", flush=True)
    last_report = 0
    logged = 0
    try:
        while True:
            got = udp.recv(ctrl, 2048)
            if got:
                with lock:
                    replies = drone.handle(got[0], got[1], now_ms())
                for pkt, dest in replies:
                    ctrl.sendto(pkt, dest)
            with lock:
                due = drone.tick(now_ms())
                bench.tick(now_ms())
            for pkt, dest in due:
                (video if pkt[3] == c.MsgType.VIDEO_CHUNK else ctrl).sendto(pkt, dest)
            if log:
                while logged < len(drone.sp_log):
                    t, seq = drone.sp_log[logged]
                    gap = t - drone.sp_log[logged - 1][0] if logged else 0
                    log.write(f"{t},{seq},{gap}\n")
                    logged += 1
            if now_ms() - last_report >= 10000:
                last_report = now_ms()
                print(setpoint_report(drone.sp_log, last_report - 10000, last_report), dict(drone.counters), flush=True)
            if len(drone.sp_log) > 200000:
                del drone.sp_log[:100000]
                logged = max(0, logged - 100000)
    except KeyboardInterrupt:
        pass
    finally:
        if web_server:
            web_server.close()
        if log:
            log.close()


def setpoint_report(sp_log: list[tuple[int, int]], start_ms: int, end_ms: int) -> str:
    times = [t for t, _ in sp_log if start_ms <= t < end_ms]
    if len(times) < 2:
        return "setpoints: none"
    gaps = [b - a for a, b in zip(times, times[1:])]
    rate = 1000.0 * (len(times) - 1) / max(1, times[-1] - times[0])
    over = sum(1 for g in gaps if g > 40)
    return f"setpoints: {rate:.1f} Hz, max gap {max(gaps)} ms, gaps over 40 ms {over} of {len(gaps)}"


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=c.CONTROL_PORT)
    ap.add_argument("--web-port", type=int, default=8080, help="port of the bench-check page (I-27), 0 for none")
    ap.add_argument("--target", choices=("split", "single"), default="split")
    ap.add_argument("--video", default="synthetic", help="synthetic, or a .mjpeg file of concatenated JPEG frames")
    ap.add_argument("--fps", type=int, default=20, choices=range(5, 31), metavar="5..30")
    ap.add_argument("--battery-mv", type=int, default=8400, choices=range(6000, 8701), metavar="6000..8700")
    ap.add_argument("--scenario", choices=SCENARIOS, default="nominal")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--log-setpoints", help="CSV file of setpoint arrival times")
    ap.add_argument("--no-baro", action="store_true",
                    help="split: a flight controller that sends no barometer frames (Betaflight 4.5), so no altitude")
    serve(ap.parse_args(argv))


if __name__ == "__main__":
    main()
