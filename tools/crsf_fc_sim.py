#!/usr/bin/env python3
"""Serial flight controller stand-in (blueprint 7.2).

Lets the split firmware run on a bare XIAO with a USB serial adapter: reads the CRSF RC frames the XIAO
sends at 420000 baud and answers with battery, attitude, and flight-mode telemetry the way Betaflight does
with the configuration of docs/betaflight_cli.txt. Exercises T6, FC_ARM_REFUSED, and FC_LINK_FAULT
without a flight controller. With --baro it also sends barometric altitude frames (0x09, option I-7).

Behaviour, from the CLI block of 4.5:
- CH5 at 1700 us or more is the ARM switch (aux 0). CH6 at 1300 us or more is ANGLE mode (aux 1).
- Betaflight arms only with CH3 at or below min_check (1050 us), and only after the arm delay.
- The flight-mode string is "STAB" when armed in ANGLE mode, "ACRO" without ANGLE, and gets a trailing
  "*" while disarmed. "!FS!" is sent when no RC frame arrived for 300 ms (failsafe).
- Attitude follows the roll and pitch sticks through a first-order lag, as an angle-mode response would.
- With --baro, height follows the throttle: it climbs above HOVER_THR and sinks below it, never below the
  ground, and falls back to the ground when disarmed. The 0x09 frame carries height relative to the power-on
  point plus --baro-offset-m, in the 3-byte form of Betaflight 2025.12 and newer (altitude, then vertical
  speed), at 10 Hz like every frame of that Betaflight schedule. Betaflight 4.5 never sends 0x09.
- MSP over CRSF (option I-22): a 0x7A request for MSP_STATUS_EX is answered in the next poll with 0x7B frames, as
  Betaflight's telemetry task does. The arming-disable flags follow the simulated state: RX_FAILSAFE without RC
  frames, THROTTLE with the throttle above min_check, the --arming-flags given (ANGLE with --refuse-arm), and
  ARM_SWITCH while the arm switch is on and any other flag is set. --arming-flag-count picks the Betaflight table:
  26 for 4.5, 29 for 2025.12, 30 for 2026.6.

Usage: crsf_fc_sim.py --port /dev/ttyUSB0 --arm-delay-ms 100 [--refuse-arm] [--silent-after-s 30]
                      [--baro [--baro-offset-m 0.0]] [--arming-flags 0x100] [--arming-flag-count 26] [--no-msp]
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from tglp import codec as c  # noqa: E402
from tglp import msp  # noqa: E402

ANGLE_LIMIT_DEG = 35.0    # set angle_limit = 35
TAU_S = 0.12              # attitude response lag of the stand-in
HOVER_THR = 0.35          # stand-in hover throttle for the --baro height model
CLIMB_PER_THR = 8.0       # m/s of climb per unit of throttle above HOVER_THR
FALL_MS = 3.0             # m/s sink rate when disarmed in the air


@dataclass
class FcSimConfig:
    arm_delay_ms: int = 100
    refuse_arm: bool = False
    silent_after_s: float | None = None
    vbat_dv: int = 80        # 8.0 V
    current_da: int = 3
    baro: bool = False       # send 0x09 frames (I-7)
    baro_offset_m: float = 0.0   # what the barometer reads on the ground, before the firmware's arming rezero
    msp: bool = True             # answer MSP over CRSF (I-22), as Betaflight with USE_MSP_OVER_TELEMETRY does
    arming_flags: int | None = None   # extra arming-disable flags. None: ANGLE when refuse_arm, else none
    arming_flag_count: int = 26  # Betaflight 4.5


class FcSim:
    """Pure logic: feed() takes UART bytes, poll() returns the bytes to write. Times in seconds."""

    def __init__(self, cfg: FcSimConfig, t0: float = 0.0):
        self.cfg = cfg
        self.t0 = t0
        self.parser = c.CrsfParser()
        self.channels_us = [1500] * 16
        self.last_rc_t: float | None = None
        self.armed = False
        self.arm_request_t: float | None = None
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.mah = 0.0
        self.last_t = t0
        self.next_att = t0
        self.next_batt = t0
        self.next_mode = t0
        self.next_baro = t0
        self.rc_frames = 0
        self.alt_m = 0.0
        self.vz_ms = 0.0
        self.msp_out: list[bytes] = []
        self.msp_requests = 0

    def feed(self, data: bytes, t: float) -> None:
        for frame_type, payload in self.parser.feed(data):
            if frame_type == c.CRSF_TYPE_RC and len(payload) == 22:
                self.channels_us = [c.crsf_ticks_to_us(x) for x in c.crsf_rc_ticks(payload)]
                self.last_rc_t = t
                self.rc_frames += 1
            elif frame_type == msp.TYPE_REQUEST and self.cfg.msp:
                req = msp.parse_request(payload)
                if req is not None and req[2] == msp.CMD_STATUS_EX:
                    self.msp_requests += 1
                    data = msp.status_ex(self.arming_disable_flags(t), self.cfg.arming_flag_count)
                    self.msp_out = msp.response_frames(msp.CMD_STATUS_EX, data, self.msp_requests & 0x0F, dest=req[0])

    def arming_disable_flags(self, t: float) -> int:
        """Betaflight's armingDisableFlags as this stand-in models them (bit numbers of 4.5 up to bit 24)."""
        if self.armed:
            return 0
        flags = self.cfg.arming_flags if self.cfg.arming_flags is not None else (1 << 8 if self.cfg.refuse_arm else 0)
        if self.failsafe(t):
            return flags | 1 << 2                 # RX_FAILSAFE; the channels then hold their failsafe values
        if self.channels_us[2] > 1050:
            flags |= 1 << 7                       # THROTTLE
        if flags and self.channels_us[4] >= 1700:
            flags |= 1 << (self.cfg.arming_flag_count - 1)   # ARM_SWITCH, always the last flag
        return flags

    def failsafe(self, t: float) -> bool:
        return self.last_rc_t is None or t - self.last_rc_t > 0.3

    def angle_mode(self) -> bool:
        return self.channels_us[5] >= 1300

    def mode_string(self, t: float) -> str:
        if self.failsafe(t) and self.armed:
            return "!FS!"
        base = "STAB" if self.angle_mode() else "ACRO"
        return base if self.armed else base + "*"

    def mode_code(self, t: float) -> int:
        text = self.mode_string(t).rstrip("*")
        return {"ACRO": 1, "AIR": 1, "STAB": 2, "HOR": 3, "!FS!": 4, "!ERR": 5}.get(text, 6)

    def _update(self, t: float) -> None:
        dt = max(0.0, t - self.last_t)
        self.last_t = t
        ch = self.channels_us
        arm_switch = ch[4] >= 1700
        if not arm_switch or self.failsafe(t):
            self.armed = False
            self.arm_request_t = None
        elif not self.armed and not self.cfg.refuse_arm:
            if self.arm_request_t is None and ch[2] <= 1050:
                self.arm_request_t = t
            if self.arm_request_t is not None and (t - self.arm_request_t) * 1000 >= self.cfg.arm_delay_ms:
                self.armed = True
        a = 1.0 - math.exp(-dt / TAU_S) if dt > 0 else 0.0
        roll_sp = (ch[0] - 1500) / 500.0 * math.radians(ANGLE_LIMIT_DEG) if self.armed else 0.0
        pitch_sp = (ch[1] - 1500) / 500.0 * math.radians(ANGLE_LIMIT_DEG) if self.armed else 0.0
        self.roll += a * (roll_sp - self.roll)
        self.pitch += a * (pitch_sp - self.pitch)
        if self.armed:
            self.yaw = (self.yaw + (ch[3] - 1500) / 500.0 * math.radians(200) * dt + math.pi) % (2 * math.pi) - math.pi
            thr = (ch[2] - 1000) / 1000.0
            self.mah += (0.3 + 12.0 * max(0.0, thr) ** 1.7) * dt / 3.6
            self.vz_ms = (thr - HOVER_THR) * CLIMB_PER_THR
        else:
            self.vz_ms = -FALL_MS if self.alt_m > 0.0 else 0.0
        self.alt_m = max(0.0, self.alt_m + self.vz_ms * dt)
        if self.alt_m == 0.0 and self.vz_ms < 0.0:
            self.vz_ms = 0.0

    def poll(self, t: float) -> bytes:
        self._update(t)
        if self.cfg.silent_after_s is not None and t - self.t0 >= self.cfg.silent_after_s:
            return b""
        out = b"".join(self.msp_out)              # ad-hoc replies go first, as in Betaflight's processCrsf
        self.msp_out = []
        if t >= self.next_att:
            self.next_att = t + 0.04     # 25 Hz
            # Betaflight reports nose-down pitch as positive (4.5), hence the default FC_ATT_SIGNS of 2.
            out += c.crsf_attitude(int(-self.pitch * 10000), int(self.roll * 10000), int(self.yaw * 10000))
        if t >= self.next_batt:
            self.next_batt = t + 0.1     # 10 Hz
            pct = max(0, min(100, int(100 - self.mah / 4.5)))
            out += c.crsf_battery(self.cfg.vbat_dv, self.cfg.current_da, int(self.mah), pct)
        if t >= self.next_mode:
            self.next_mode = t + 0.2     # 5 Hz
            out += c.crsf_flight_mode(self.mode_string(t))
        if self.cfg.baro and t >= self.next_baro:
            self.next_baro = t + 0.1     # 10 Hz
            alt_dm = round((self.alt_m + self.cfg.baro_offset_m) * 10)
            out += c.crsf_baro(alt_dm, vario_cm_s=round(self.vz_ms * 100))
        return out


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="serial port of the USB serial adapter")
    ap.add_argument("--arm-delay-ms", type=int, default=100)
    ap.add_argument("--refuse-arm", action="store_true")
    ap.add_argument("--silent-after-s", type=float)
    ap.add_argument("--baro", action="store_true",
                    help="send 0x09 barometric altitude frames, as Betaflight 2025.12 or newer with a barometer does")
    ap.add_argument("--baro-offset-m", type=float, default=0.0,
                    help="barometer reading on the ground; the firmware rezeros it at arming")
    ap.add_argument("--arming-flags", type=lambda v: int(v, 0),
                    help="arming-disable flags to report, for example 0x100 (ANGLE); see tglp/msp.py")
    ap.add_argument("--arming-flag-count", type=int, choices=sorted(msp.ARMING_DISABLE_NAMES), default=26,
                    help="26: Betaflight 4.5, 29: 2025.12, 30: 2026.6")
    ap.add_argument("--no-msp", action="store_true", help="ignore MSP requests, as a build without MSP over telemetry")
    args = ap.parse_args(argv)
    import serial   # pyserial, imported here so the tests run without a port

    port = serial.Serial(args.port, c.CRSF_BAUD, timeout=0)
    t0 = time.monotonic()
    sim = FcSim(FcSimConfig(args.arm_delay_ms, args.refuse_arm, args.silent_after_s,
                            baro=args.baro, baro_offset_m=args.baro_offset_m, msp=not args.no_msp,
                            arming_flags=args.arming_flags, arming_flag_count=args.arming_flag_count), 0.0)
    last_print = 0.0
    try:
        while True:
            t = time.monotonic() - t0
            data = port.read(512)
            if data:
                sim.feed(data, t)
            out = sim.poll(t)
            if out:
                port.write(out)
            if t - last_print >= 1.0:
                last_print = t
                print(f"t={t:.0f}s rc={sim.rc_frames} crc_err={sim.parser.crc_errors} armed={sim.armed} "
                      f"mode={sim.mode_string(t)} ch={sim.channels_us[:8]}"
                      + (f" alt={sim.alt_m:.1f}m" if args.baro else "")
                      + (f" msp={sim.msp_requests}" if sim.cfg.msp else ""), flush=True)
            time.sleep(0.002)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
