"""crsf_fc_sim.py: arming rules, refusal, silence, and the telemetry it writes."""

from crsf_fc_sim import FcSim, FcSimConfig
from tglp import codec as c
from tglp import vectors as v

DISARMED = v.CRSF_RC_VECTORS[0][2]
ARMED_IDLE = v.CRSF_RC_VECTORS[1][2]
FLIGHT = v.CRSF_RC_VECTORS[2][2]


def run(sim, frame, t0, t1, dt=0.01):
    parser = c.CrsfParser()
    seen = []
    t = t0
    while t < t1:
        sim.feed(frame, t)
        seen += parser.feed(sim.poll(t))
        t += dt
    return seen


def modes(frames):
    return [p[:-1].decode() for t, p in frames if t == c.CRSF_TYPE_FLIGHT_MODE]


def test_arms_after_delay_and_reports_stab():
    sim = FcSim(FcSimConfig(arm_delay_ms=100))
    assert modes(run(sim, DISARMED, 0.0, 0.5))[-1] == "STAB*"
    out = run(sim, ARMED_IDLE, 0.5, 1.0)
    assert sim.armed and modes(out)[-1] == "STAB"
    kinds = {t for t, _ in out}
    assert {c.CRSF_TYPE_ATTITUDE, c.CRSF_TYPE_BATTERY, c.CRSF_TYPE_FLIGHT_MODE} <= kinds


def test_refuse_arm_keeps_the_star():
    sim = FcSim(FcSimConfig(refuse_arm=True))
    run(sim, DISARMED, 0.0, 0.3)
    assert modes(run(sim, ARMED_IDLE, 0.3, 2.0))[-1] == "STAB*" and not sim.armed


def test_attitude_follows_sticks_with_betaflight_pitch_sign():
    sim = FcSim(FcSimConfig(arm_delay_ms=0))
    run(sim, DISARMED, 0.0, 0.2)
    run(sim, ARMED_IDLE, 0.2, 0.4)
    out = run(sim, FLIGHT, 0.4, 1.4)
    att = [p for t, p in out if t == c.CRSF_TYPE_ATTITUDE][-1]
    pitch, roll, yaw = (int.from_bytes(att[i:i + 2], "big", signed=True) for i in (0, 2, 4))
    assert roll > 0          # CH1 1571: right roll
    assert pitch > 0         # CH2 1464: nose down, reported positive by Betaflight


def test_silent_after_and_failsafe_string():
    sim = FcSim(FcSimConfig(arm_delay_ms=0, silent_after_s=1.0))
    run(sim, DISARMED, 0.0, 0.2)
    run(sim, ARMED_IDLE, 0.2, 0.5)
    assert sim.mode_string(0.9) == "!FS!" and sim.mode_code(0.9) == 4
    assert run(sim, ARMED_IDLE, 1.0, 1.5) == []


def _rc(thr_us):
    return c.crsf_rc_frame([1500, 1500, thr_us, 1500, 1800, 1800, 1000, 1000] + [1500] * 8)


def baro_frames(frames):
    return [p for t, p in frames if t == c.CRSF_TYPE_BARO]


def test_no_baro_frames_without_the_option():
    sim = FcSim(FcSimConfig(arm_delay_ms=0))
    assert baro_frames(run(sim, ARMED_IDLE, 0.0, 1.0)) == []


def test_baro_frames_at_10_hz_in_the_betaflight_2025_12_form():
    sim = FcSim(FcSimConfig(arm_delay_ms=0, baro=True, baro_offset_m=12.3))
    frames = baro_frames(run(sim, DISARMED, 0.0, 1.0))
    assert 9 <= len(frames) <= 11
    assert all(len(p) == 3 for p in frames)            # altitude u16 then vertical-speed byte
    assert c.crsf_baro_alt_cm(frames[-1]) == 1230      # on the ground: only the offset


def test_baro_height_follows_throttle_and_stays_above_ground():
    sim = FcSim(FcSimConfig(arm_delay_ms=0, baro=True, baro_offset_m=5.0))
    run(sim, _rc(1000), 0.0, 0.3)                       # arm at low throttle
    assert sim.armed
    climb = baro_frames(run(sim, _rc(1800), 0.3, 2.3))  # 0.8 throttle: (0.8 - 0.35) * 8 = 3.6 m/s
    heights = [c.crsf_baro_alt_cm(p) - 500 for p in climb]
    assert heights == sorted(heights) and 650 <= heights[-1] <= 750
    assert int.from_bytes(climb[-1][2:3], "big", signed=True) == c.crsf_vario_packed(360) > 0
    sink = baro_frames(run(sim, _rc(1000), 2.3, 5.0))  # 0 throttle: -2.8 m/s, stops at the ground
    assert c.crsf_baro_alt_cm(sink[-1]) == 500 and sink[-1][2] == 0
