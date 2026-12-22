"""mock_app.py against mock_drone.py: sessions, the command table, the state machine rows the mock covers,
the scenarios, and video. Runs in-process on a simulated clock, plus one real UDP round trip on localhost."""

import io
import json
import socket
import threading
import time
from pathlib import Path

import pytest
from PIL import Image

from loopback import APP_ADDR, run_loopback
from mock_app import AppClient, ScriptRunner, run
from mock_drone import DroneConfig, MockDrone, setpoint_report, synthetic_source
from tglp import codec as c
from tglp import msp

FLOOR = {"throttle_cmd": -10000, "flags": ["THR_RELATIVE"], "source": "TOUCH"}


def arm_and_fly(extra_steps, takeoff_at=2500):
    steps = [
        {"at_ms": 0, "setpoint": FLOOR},
        {"at_ms": 0, "expect": {"state": "DISARMED_SAFE", "flags_set": ["CALIBRATED", "LINK_OK"]}, "within_ms": 2400},
        {"at_ms": takeoff_at, "command": "ARM", "expect_result": "OK"},
        {"at_ms": takeoff_at + 200, "setpoint": {"throttle_cmd": 4000}},
        {"at_ms": takeoff_at + 200, "expect": {"state": "MANUAL_FLIGHT", "last_reason": "TAKEOFF_THROTTLE"},
         "within_ms": 600},
        {"at_ms": takeoff_at + 1500, "setpoint": {"throttle_cmd": 0}},
    ]
    return {"steps": steps + extra_steps}


def test_arm_takeoff_hover_and_land_with_the_stick():
    script = arm_and_fly([
        {"at_ms": 7000, "expect": {"state": "MANUAL_FLIGHT", "alt_cm_min": 30, "flags_set": ["AIRBORNE", "HOVER_VALID"]},
         "within_ms": 200},
        {"at_ms": 7000, "setpoint": {"throttle_cmd": -10000}},
        {"at_ms": 9100, "expect": {"state": "ARMED_IDLE", "last_reason": "LANDED_STICK"}, "within_ms": 300},
        {"at_ms": 9500, "command": "DISARM", "expect_result": "OK"},
        {"at_ms": 9600, "expect": {"state": "DISARMED_SAFE", "flags_clear": ["MOTORS_LIVE"]}, "within_ms": 200},
    ])
    runner, drone = run_loopback(script)
    assert runner.failures == []
    # With the learned hover command the thrust balances the weight: the climb rate no longer changes.
    # There is no altitude hold (none in the firmware either), so the take-off climb rate remains.
    alt = {t - runner.t0_ms: x.alt_cm for t, x in runner.client.telemetry_log}
    near = lambda ms: alt[min(alt, key=lambda k: abs(k - ms))]  # noqa: E731
    rate1 = near(6400) - near(6000)
    rate2 = near(6800) - near(6400)
    assert abs(rate2 - rate1) < 20   # drag alone, about 0.6 m/s2 at the take-off climb rate


def test_link_loss_hold_descend_and_descend_complete():
    script = arm_and_fly([
        {"at_ms": 6000, "stop_setpoints": True},
        {"at_ms": 6000, "expect": {"state": "FAILSAFE_HOLD_OR_DESCEND", "last_reason": "LINK_LOSS",
                                   "flags_set": ["FS_PHASE_HOLD"]}, "within_ms": 600},
        {"at_ms": 7200, "expect": {"flags_set": ["FS_PHASE_DESCEND"]}, "within_ms": 600},
        # Descend phase from about 7500 ms, complete after 1000 + FS_DESCEND_HOLD_MS + 4000 ms.
        {"at_ms": 15000, "expect": {"state": "DISARMED_SAFE", "last_reason": "DESCEND_COMPLETE"}, "within_ms": 1000},
    ])
    runner, drone = run_loopback(script)
    assert runner.failures == []
    # The hold entered 500 ms after the last setpoint, within one tick.
    sc = [e for e in runner.client.events if e.event_code == c.EventCode.STATE_CHANGE and e.arg1 == 6]
    assert sc and sc[0].arg2 == c.Reason.LINK_LOSS


def test_link_recovered_during_hold_returns_to_manual():
    script = arm_and_fly([
        {"at_ms": 6000, "stop_setpoints": True},
        {"at_ms": 6650, "setpoint": {"throttle_cmd": 0}},
        {"at_ms": 6650, "expect": {"state": "MANUAL_FLIGHT", "last_reason": "LINK_RECOVERED"}, "within_ms": 400},
    ])
    assert run_loopback(script)[0].failures == []


def test_land_then_resume():
    script = arm_and_fly([
        {"at_ms": 6000, "command": "LAND", "expect_result": "OK"},
        {"at_ms": 6100, "expect": {"state": "FAILSAFE_HOLD_OR_DESCEND", "flags_set": ["FS_PHASE_DESCEND"]}, "within_ms": 200},
        {"at_ms": 7000, "command": "RESUME", "expect_result": "OK"},
        {"at_ms": 7100, "expect": {"state": "MANUAL_FLIGHT", "last_reason": "CMD_RESUME"}, "within_ms": 200},
    ])
    assert run_loopback(script)[0].failures == []


def test_estop_and_clear_emergency():
    script = arm_and_fly([
        {"at_ms": 5000, "command": "ESTOP", "expect_result": "OK"},
        {"at_ms": 5100, "expect": {"state": "EMERGENCY_DISARMED", "last_reason": "CMD_ESTOP", "prearm_set": ["EMERGENCY_LATCHED"]},
         "within_ms": 200},
        {"at_ms": 5500, "command": "CLEAR_EMERGENCY", "expect_result": "ERR_STATE"},
        {"at_ms": 7300, "command": "CLEAR_EMERGENCY", "expect_result": "OK"},
        {"at_ms": 7400, "expect": {"state": "DISARMED_SAFE", "last_reason": "CMD_CLEAR_EMERGENCY"}, "within_ms": 200},
    ])
    assert run_loopback(script)[0].failures == []


def test_estop_setpoint_flag():
    script = arm_and_fly([
        {"at_ms": 5000, "setpoint": {"flags": ["THR_RELATIVE", "ESTOP"]}},
        {"at_ms": 5000, "expect": {"state": "EMERGENCY_DISARMED", "last_reason": "CMD_ESTOP"}, "within_ms": 200},
    ])
    assert run_loopback(script)[0].failures == []


def test_prearm_refusals():
    script = {"app_flags": [], "steps": [
        {"at_ms": 0, "setpoint": {"throttle_cmd": 2000, "flags": ["THR_RELATIVE"], "source": "TOUCH"}},
        {"at_ms": 2500, "command": "ARM", "expect_result": "ERR_PREARM"},
        {"at_ms": 2600, "expect": {"prearm_set": ["THROTTLE_NOT_LOW", "APP_NOT_FOREGROUND"]}, "within_ms": 100},
        {"at_ms": 2700, "command": "ARM", "arg0": 0x12345678, "expect_result": "ERR_TOKEN"},
        {"at_ms": 2800, "app_flags": ["APP_FOREGROUND"], "setpoint": {"throttle_cmd": -10000}},
        {"at_ms": 3000, "command": "ARM", "expect_result": "OK"},
    ]}
    runner, drone = run_loopback(script)
    assert runner.failures == []
    assert any(e.event_code == c.EventCode.PREARM_FAIL for e in runner.client.events)


def test_idle_timeout_and_arm_refused_by_flight_controller():
    script = {"steps": [
        {"at_ms": 0, "setpoint": FLOOR},
        {"at_ms": 2500, "command": "ARM", "expect_result": "OK"},
        {"at_ms": 7400, "expect": {"state": "DISARMED_SAFE", "last_reason": "IDLE_TIMEOUT"}, "within_ms": 300},
    ]}
    assert run_loopback(script)[0].failures == []
    script = {"steps": [
        {"at_ms": 0, "setpoint": FLOOR},
        {"at_ms": 2500, "command": "ARM", "expect_result": "OK"},
        {"at_ms": 2700, "setpoint": {"throttle_cmd": 4000}},
        {"at_ms": 3900, "expect": {"state": "DISARMED_SAFE", "last_reason": "FC_ARM_REFUSED"}, "within_ms": 300},
    ]}
    runner, _ = run_loopback(script, DroneConfig(scenario="arm_refused"))
    assert runner.failures == []
    refused = [e for e in runner.client.events if e.event_code == c.EventCode.FC_ARM_REFUSED]
    assert refused and (refused[0].arg_count, refused[0].arg1, refused[0].arg2) == (3, 0x02000100, 26)
    assert msp.flag_names(refused[0].arg1, refused[0].arg2) == ["ANGLE", "ARM_SWITCH"]


def test_parameters_and_unsupported_commands():
    script = {"steps": [
        {"at_ms": 0, "setpoint": FLOOR},
        {"at_ms": 2000, "command": "GET_PARAM", "arg0": 5, "expect_result": "OK"},
        {"at_ms": 2050, "command": "SET_PARAM", "arg0": 5, "arg1": 99999, "expect_result": "ERR_ARG"},
        {"at_ms": 2100, "command": "SET_PARAM", "arg0": 23, "arg1": 1, "expect_result": "ERR_UNSUPPORTED"},
        {"at_ms": 2150, "command": "SET_PARAM", "arg0": 5, "arg1": 7000, "expect_result": "OK"},
        {"at_ms": 2200, "command": "SAVE_PARAMS", "expect_result": "OK"},
        {"at_ms": 2250, "command": "CALIBRATE", "arg0": 2, "expect_result": "ERR_UNSUPPORTED"},
        {"at_ms": 2300, "command": "SD_RECORD", "arg0": 1, "expect_result": "ERR_UNSUPPORTED"},
        {"at_ms": 2350, "command": "SET_VIDEO_PROFILE", "arg0": 0, "arg1": 0, "expect_result": "OK"},
        {"at_ms": 2400, "command": 0x42, "expect_result": "ERR_UNSUPPORTED"},
        {"at_ms": 2450, "command": "RESUME", "expect_result": "ERR_STATE"},
    ]}
    runner, drone = run_loopback(script)
    assert runner.failures == []
    assert drone.params[5] == 7000 and drone.saved_params[5] == 7000
    assert drone.video_profile == 0


def test_command_retry_is_answered_from_the_ack_cache():
    drone = MockDrone(DroneConfig(), 0)
    app = AppClient()
    now = 0
    while app.session_id is None:
        for p in app.tick(now):
            for r, _ in drone.handle(p, APP_ADDR, now):
                app.on_control(r, now)
        drone.tick(now)
        now += 10
    while drone.state != c.FlightState.DISARMED_SAFE:
        drone.tick(now)
        now += 10
    first = app.command(c.CommandId.CALIBRATE, 1, 0, now)
    acks = drone.handle(first, APP_ADDR, now)
    retry = c.encode(c.decode(first)[1], app.session_id, 99, now + 50)
    again = drone.handle(retry, APP_ADDR, now + 50)
    assert c.decode(acks[0][0])[1] == c.decode(again[0][0])[1]
    assert drone.state == c.FlightState.CALIBRATING


def test_session_rules():
    drone = MockDrone(DroneConfig(), 0)
    for t in range(0, 2000, 10):
        drone.tick(t)

    def hello(nonce, addr, t, proto=(1, 1)):
        h = c.Hello(proto_min=proto[0], proto_max=proto[1], session_nonce=nonce)
        out = drone.handle(c.encode(h, 0, t, t), addr, t)
        return c.decode(out[0][0])[1]

    a = hello(1, ("192.168.4.2", 5000), 2000)
    assert a.result == c.HelloResult.OK and a.session_nonce_echo == 1
    same = hello(1, ("192.168.4.2", 5001), 2010)
    assert same.result == c.HelloResult.OK and same.session_id == a.session_id      # re-bind
    replaced = hello(2, ("192.168.4.3", 5000), 2020)                                # state 2: replace
    assert replaced.result == c.HelloResult.OK and replaced.session_id != a.session_id
    assert hello(3, ("192.168.4.4", 5000), 2030, proto=(2, 3)).result == c.HelloResult.VERSION
    codes = [(e.event_code, e.arg0) for e in drone.events if e.event_code == c.EventCode.SESSION]
    assert codes == [(c.EventCode.SESSION, 1), (c.EventCode.SESSION, 3), (c.EventCode.SESSION, 2)]
    # A peer that is not bound is dropped.
    hb = c.encode(c.Heartbeat(app_flags=1), replaced.session_id, 1, 2040)
    assert drone.handle(hb, ("192.168.4.9", 1), 2040) == [] and drone.counters["drop_peer"] == 1
    hb = c.encode(c.Heartbeat(app_flags=1), 0x1234, 1, 2040)
    assert drone.handle(hb, ("192.168.4.3", 5000), 2040) == [] and drone.counters["drop_session"] == 1


def test_busy_while_flying_and_scenarios_busy_and_version():
    for scenario, result in (("busy", c.HelloResult.BUSY), ("version", c.HelloResult.VERSION)):
        drone = MockDrone(DroneConfig(scenario=scenario), 0)
        drone.tick(500)
        out = drone.handle(c.encode(c.Hello(session_nonce=5), 0, 0, 500), APP_ADDR, 500)
        assert c.decode(out[0][0])[1].result == result


def test_stale_setpoints_are_not_applied():
    drone = MockDrone(DroneConfig(), 0)
    drone.tick(2000)
    drone.handle(c.encode(c.Hello(session_nonce=5), 0, 0, 2000), APP_ADDR, 2000)
    sid = drone.session.session_id
    drone.handle(c.encode(c.Setpoint(throttle_cmd=-10000, flags=1), sid, 1, 2000), APP_ADDR, 2000)   # d_min 0
    drone.handle(c.encode(c.Setpoint(throttle_cmd=500, flags=1), sid, 2, 2000), APP_ADDR, 2200)      # 200 ms late
    assert drone.counters["stale_setpoint"] == 1 and drone.sp.throttle_cmd == -10000


@pytest.mark.parametrize("scenario,code", [
    ("low_battery", c.EventCode.BATTERY),
    ("degrade_ladder", c.EventCode.DEGRADE_CHANGE),
    ("sd_states", c.EventCode.SD_STATE),
    ("standoff", c.EventCode.STANDOFF),
])
def test_event_scenarios(scenario, code):
    script = arm_and_fly([{"at_ms": 30000, "expect": {}, "within_ms": 100}]) if scenario == "low_battery" else \
        {"steps": [{"at_ms": 0, "setpoint": FLOOR}, {"at_ms": 30000, "expect": {}, "within_ms": 100}]}
    runner, drone = run_loopback(script, DroneConfig(scenario=scenario))
    assert any(e.event_code == code for e in runner.client.events)
    if scenario == "degrade_ladder":
        levels = [e.arg1 for e in runner.client.events if e.event_code == code]
        assert levels[:4] == [1, 2, 3, 4]
    if scenario == "standoff":
        steps = [(e.arg0, e.arg1) for e in runner.client.events if e.event_code == code]
        assert steps[:5] == [(1, 1340), (2, 870), (1, 1150), (0, 1800), (3, -1)]
        assert runner.client.hello_ack.capabilities & c.Capability.TOF_FORWARD
    if scenario == "low_battery":
        levels = [e.arg0 for e in runner.client.events if e.event_code == code]
        assert levels[:2] == [1, 2]
        reasons = [e.arg2 for e in runner.client.events if e.event_code == c.EventCode.STATE_CHANGE]
        assert c.Reason.LOW_BATT_LAND in reasons


def test_reboot_mid_session_changes_boot_id():
    script = {"steps": [{"at_ms": 0, "setpoint": FLOOR}, {"at_ms": 22000, "expect": {}, "within_ms": 100}]}

    def hook(now, drone, runner):
        # The app's telemetry timeout: no telemetry for 1000 ms starts the reconnect cycle.
        cl = runner.client
        if cl.session_id is not None and cl.telemetry_ms is not None and now - cl.telemetry_ms > 1000:
            cl.lose_session()

    runner, drone = run_loopback(script, DroneConfig(scenario="reboot_mid_session"), hooks=hook)
    assert len(set(runner.client.boot_ids)) == 2


def test_video_frames_arrive_and_decode():
    script = {"steps": [{"at_ms": 0, "setpoint": FLOOR}, {"at_ms": 2000, "expect": {}, "within_ms": 100}]}
    runner, drone = run_loopback(script, DroneConfig(fps=10), frame_source=synthetic_source())
    frames = runner.client.frames
    assert len(frames) >= 15
    img = Image.open(io.BytesIO(frames[-1]))
    assert img.size == (640, 480)


def test_setpoint_report():
    log = [(i * 20, i) for i in range(100)] + [(2100, 100)]
    text = setpoint_report(log, 0, 3000)
    assert "gaps over 40 ms 1 of 100" in text


def test_real_udp_round_trip_on_localhost():
    from mock_drone import serve
    import argparse

    port = _free_port()
    vport = _free_port()
    args = argparse.Namespace(bind="127.0.0.1", port=port, target="single", video="synthetic", fps=5,
                              battery_mv=8400, scenario="nominal", seed=1, log_setpoints=None)
    th = threading.Thread(target=serve, args=(args,), daemon=True)
    th.start()
    time.sleep(0.3)
    script = {"steps": [
        {"at_ms": 0, "setpoint": FLOOR},
        {"at_ms": 0, "expect": {"state": "DISARMED_SAFE"}, "within_ms": 2500},
        {"at_ms": 2000, "command": "GET_PARAM", "arg0": 8, "expect_result": "OK"},
    ]}
    failures = run("127.0.0.1", script, port, vport, timeout_s=3)
    assert failures == []


def _free_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def test_every_bundled_script_passes_against_the_mock():
    import json
    from pathlib import Path

    scripts = sorted((Path(__file__).resolve().parents[1] / "scripts").glob("*.json"))
    assert scripts
    for path in scripts:
        runner, _ = run_loopback(json.loads(path.read_text()))
        assert runner.failures == [], path.name


@pytest.mark.parametrize("cfg, has_baro", [(DroneConfig(), True), (DroneConfig(baro=False), False),
                                           (DroneConfig(target="single"), False)])
def test_altitude_and_baro_capability_only_with_a_barometer(cfg, has_baro):
    drone = MockDrone(cfg, 0)
    for t in range(0, 2000, 10):
        drone.tick(t)
    h = c.Hello(proto_min=1, proto_max=1, session_nonce=7)
    ack = c.decode(drone.handle(c.encode(h, 0, 2000, 2000), APP_ADDR, 2000)[0][0])[1]
    assert bool(ack.capabilities & c.Capability.BARO) == has_baro
    alt = drone._telemetry(2000).alt_cm
    assert (alt != 0x7FFF) == has_baro and (alt == 0 or not has_baro)


def _bound_drone(cfg=None):
    """A drone with a bound session. Also returns the CAM_ZOOM events tick() sent on the way."""
    drone = MockDrone(cfg or DroneConfig(), 0, frame_source=synthetic_source("still"))
    app = AppClient()
    now = 0
    sent = []

    def tick(t):
        for d, _ in drone.tick(t):
            if d[3] == c.MsgType.EVENT:
                e = c.decode(d)[1]
                if e.event_code == c.EventCode.CAM_ZOOM:
                    sent.append((e.arg0, e.arg1, e.arg2))

    while app.session_id is None:
        for p in app.tick(now):
            for r, _ in drone.handle(p, APP_ADDR, now):
                app.on_control(r, now)
        tick(now)
        now += 10
    while drone.state != c.FlightState.DISARMED_SAFE:
        tick(now)
        now += 10
    return drone, app, now, sent


def _zoom_events(drone):
    return [(e.arg0, e.arg1, e.arg2) for e in drone.events if e.event_code == c.EventCode.CAM_ZOOM]


def _frame_at(drone, now):
    """The JPEG of the next frame the mock sends, decoded."""
    drone.next_video_ms = now
    chunks = [c.decode_video_chunk(d)[1] for d, _ in drone._video(now)]
    jpeg = b"".join(ch.data for ch in sorted(chunks, key=lambda ch: ch.chunk_idx))
    return Image.open(io.BytesIO(jpeg)).convert("L")


def test_cam_zoom_event_marks_the_first_zoomed_frame_and_the_view_narrows():
    drone, app, now, sent = _bound_drone()
    assert sent == [(1, 0, 0)]                                # once for the new session: 1x since boot
    drone.events.clear()
    wide = _frame_at(drone, now)
    assert _zoom_events(drone) == []
    ack = c.decode(drone.handle(app.command(c.CommandId.SET_PARAM, 41, 2, now), APP_ADDR, now)[0][0])[1]
    assert ack.result == c.CommandResult.OK and ack.value == 2
    assert _zoom_events(drone) == []                          # nothing until a frame is captured at 2x
    zoomed = _frame_at(drone, now + 100)
    assert _zoom_events(drone) == [(2, now + 100, 0)]
    assert drone.zoom == 2
    # The horizon and the ground texture fill more of a 2x frame: the image differs from the wide one.
    diff = sum(abs(a - b) for a, b in zip(wide.tobytes(), zoomed.tobytes())) / (wide.width * wide.height)
    assert diff > 2


def test_cam_zoom_unsupported_keeps_1x():
    drone, app, now, _ = _bound_drone(DroneConfig(zoom_supported=False))
    ack = c.decode(drone.handle(app.command(c.CommandId.SET_PARAM, 41, 2, now), APP_ADDR, now)[0][0])[1]
    assert ack.result == c.CommandResult.ERR_UNSUPPORTED and ack.value == 1
    assert drone.params[41] == 1


# --- Gate 0 test 12 scripts and the validation steps of mock_app.py ---------------------------------------------
SCRIPTS = sorted((Path(__file__).resolve().parents[1] / "scripts").glob("*.json"))


@pytest.mark.parametrize("target", ["split", "single"])
@pytest.mark.parametrize("path", SCRIPTS, ids=[p.stem for p in SCRIPTS])
def test_ready_made_scripts_pass_against_the_mock_drone(path, target):
    runner, _ = run_loopback(json.loads(path.read_text()), DroneConfig(target=target))
    assert runner.failures == []


def test_the_gate_0_scripts_exist():
    assert {"session", "commands", "stale_packets"} <= {p.stem for p in SCRIPTS}


def test_stale_and_foreign_packets_are_built_as_asked():
    cl = AppClient()
    cl.session_id = 7
    old = cl.command(c.CommandId.ARM, c.ARM_TOKEN, 0, now_ms=10000, age_ms=400)
    header, _ = c.decode(old, accept=c.APP_TO_DRONE)
    assert header.timestamp_ms == 9600 and header.session_id == 7
    foreign = cl.command(c.CommandId.GET_PARAM, 5, 0, now_ms=10000, session_offset=1)
    assert c.decode(foreign, accept=c.APP_TO_DRONE)[0].session_id == 8
    assert cl.replay(c.MsgType.COMMAND) == foreign
    assert cl.last_cmd_datagram[int(c.CommandId.ARM)] == old
    cl.setpoint_age_ms = 400
    cl.streaming = True
    sp = [d for d in cl.tick(20000) if d[3] == c.MsgType.SETPOINT]
    assert c.decode(sp[0], accept=c.APP_TO_DRONE)[0].timestamp_ms == 19600


def test_validation_steps_fail_when_the_drone_does_not_drop():
    """The new steps must be able to fail: a command in the bound session is answered, so NONE fails."""
    script = {"steps": [{"at_ms": 0, "setpoint": FLOOR},
                        {"at_ms": 3000, "command": "GET_PARAM", "arg0": 5, "expect_result": "NONE"},
                        {"at_ms": 3100, "rehello": True, "expect_session": "new"}]}
    runner, _ = run_loopback(script, DroneConfig())
    assert any("expected no ack" in f for f in runner.failures)
    assert any("expected a new one" in f for f in runner.failures)


def test_a_late_arm_is_refused_and_a_replayed_arm_is_dropped():
    script = {"steps": [{"at_ms": 0, "setpoint": FLOOR},
                        {"at_ms": 3000, "command": "ARM", "age_ms": 400, "expect_result": "ERR_BUSY"},
                        {"at_ms": 3500, "command": "ARM", "expect_result": "OK"},
                        {"at_ms": 3900, "command": "DISARM", "expect_result": "OK"},
                        {"at_ms": 4100, "replay_command": "ARM"},
                        {"at_ms": 4400, "expect": {"state": "DISARMED_SAFE"}, "within_ms": 50}]}
    runner, drone = run_loopback(script, DroneConfig())
    assert runner.failures == []
    late = [a for a in runner.client.acks.values() if a.result == c.CommandResult.ERR_BUSY]
    assert late and late[0].value >= 300            # value is the measured delay
    assert drone.counters["drop_seq"] >= 1


# --- the two stall scenarios ------------------------------------------------------------------------------------
def _arrivals(scenario: str, until_ms: int = 17000):
    frames, telem = [], []

    def hook(now, drone, runner):
        cl = runner.client
        if len(cl.frames) > hook.frames:
            frames.append(now)
            hook.frames = len(cl.frames)
        if cl.telemetry_log and cl.telemetry_log[-1][0] == now and (not telem or telem[-1] != now):
            telem.append(now)
    hook.frames = 0
    buf = io.BytesIO()
    Image.new("RGB", (64, 48), (90, 120, 60)).save(buf, "JPEG", quality=60)
    jpeg = buf.getvalue()                                 # a fixed small frame: the stall timing is what is tested
    script = {"steps": [{"at_ms": 0, "setpoint": FLOOR}, {"at_ms": until_ms, "expect": {}, "within_ms": 10}]}
    run_loopback(script, DroneConfig(scenario=scenario), frame_source=lambda d, w, h, t: jpeg, hooks=hook)
    return frames, telem


def _within(times, a, b):
    return [t for t in times if a <= t < b]


def test_video_stall_stops_video_for_5_s_and_keeps_telemetry():
    frames, telem = _arrivals("video_stall")
    assert len(_within(frames, 6000, 10000)) >= 50       # 20 fps before the stall
    assert _within(frames, 10200, 14800) == []           # 10 s to 15 s after boot: no frame
    assert len(_within(frames, 15500, 17000)) >= 15      # video is back
    assert len(_within(telem, 10200, 14800)) >= 100      # telemetry at 25 Hz throughout


def test_telemetry_stall_stops_telemetry_for_1500_ms_and_keeps_video():
    frames, telem = _arrivals("telemetry_stall")
    assert len(_within(telem, 8000, 10000)) >= 45
    assert _within(telem, 10100, 11400) == []            # 10.0 s to 11.5 s after boot: no telemetry
    assert len(_within(telem, 11700, 13000)) >= 25
    assert len(_within(frames, 10100, 11400)) >= 20      # video keeps flowing
