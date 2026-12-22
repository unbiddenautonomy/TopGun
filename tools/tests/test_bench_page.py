"""The bench-check page (I-27): the mock drone's copy of the rules, the same JSON as the firmware, and what the page and
its server may reach."""

import http.client
import json
import re
import subprocess
import sys
import threading
from pathlib import Path

import pytest

from bench_page import PAGE, ROUTES, WRITE_HEADER, BenchHttpServer, BenchWeb, host_allowed
from loopback import APP_ADDR
from mock_app import AppClient
from mock_drone import DroneConfig, MockDrone
from tglp import codec as c

REPO = Path(__file__).resolve().parents[2]
FW = REPO / "firmware/src"
HOST = {"Host": "192.168.4.1"}
WRITE = {**HOST, WRITE_HEADER: "1"}


def booted(until_ms=4000, **cfg):
    drone = MockDrone(DroneConfig(**cfg), 0, lambda d, w, h, t: b"\xFF\xD8 frame \xFF\xD9")
    web = BenchWeb(drone)
    run(drone, web, 0, until_ms)
    return drone, web


def run(drone, web, start, end):
    for now in range(start, end, 10):
        drone.tick(now)
        web.tick(now)


def ask(web, method, path, now, headers=HOST, body=b""):
    r = web.request(method, path, headers, body, now)
    return None if r is None else (r[0], json.loads(r[2]) if r[1].get("Content-Type") == "application/json" else r[2])


def golden(name):
    src = (REPO / "firmware/test/test_bench_web/test_main.cpp").read_text()
    body = src.split(f"const char {name}[] =", 1)[1].split(";\n", 1)[0]
    return json.loads("".join(re.findall(r'R"\((.*?)\)"', body)))


def same_shape(mock, firmware):
    assert list(mock) == list(firmware)
    for k, v in firmware.items():
        assert mock[k] is None or type(mock[k]) is type(v), k


@pytest.mark.parametrize("target", ["split", "single"])
def test_json_has_the_firmware_fields(target):
    drone, web = booted(target=target)
    code, status = ask(web, "GET", "/api/status", 4000)
    assert code == 200 and status["state"] == c.FlightState.DISARMED_SAFE and status["can_edit"]
    same_shape(status, golden("kStatusJson"))
    code, params = ask(web, "GET", "/api/params", 4000)
    assert [p["id"] for p in params] == [i for i, p in c.PARAMS.items() if p.applies_to(target)]
    for p in params:
        same_shape(p, golden("kParamJson"))


def test_set_and_save_follow_the_parameter_rules():
    drone, web = booted()

    def put(body):
        return ask(web, "POST", "/api/param", 4000, WRITE, body)

    assert put(b"id=5&value=7000") == (200, {"result": "OK", "value": 7000})
    assert drone.params[5] == 7000 and ask(web, "GET", "/api/status", 4000)[1]["unsaved"]
    assert put(b"id=5&value=99999") == (200, {"result": "ERR_ARG", "value": 7000})
    assert put(b"id=17&value=15000") == (200, {"result": "ERR_ARG", "value": 20000})
    assert put(b"id=23&value=1") == (200, {"result": "ERR_UNSUPPORTED", "value": 0})      # single target only
    assert put(b"id=99&value=1") == (200, {"result": "ERR_ARG", "value": 0})
    for bad in (b"", b"id=5", b"id=5&value=1&x=1", b"id=300&value=1", b"id=5&value=3000000000"):
        assert put(bad)[0] == 400
    assert ask(web, "POST", "/api/save", 4000, WRITE) == (200, {"result": "OK", "value": 0})
    status = ask(web, "GET", "/api/status", 4000)[1]
    assert not status["unsaved"] and status["save_count"] == 1 and drone.saved_params[5] == 7000


def test_requests_from_other_sites_are_refused():
    drone, web = booted()
    assert ask(web, "POST", "/api/param", 4000, HOST, b"id=5&value=7000")[0] == 403       # no write header
    assert ask(web, "GET", "/api/status", 4000, {"Host": "evil.example"})[0] == 403       # DNS rebinding
    assert ask(web, "GET", "/api/status", 4000, {})[0] == 403
    assert drone.params[5] == 8000
    assert host_allowed("192.168.4.1:80") and not host_allowed("192.168.4.1.evil.example") and not host_allowed("1.2.3.256")


def test_only_the_listed_routes_exist():
    _, web = booted()
    for path in ("/api/arm", "/api/command", "/api/motor", "/api/reboot", "/api/calibrate", "/api/setpoint", "/index.html"):
        for method in ("GET", "POST"):
            assert ask(web, method, path, 4000, WRITE)[0] == 404
    assert ask(web, "GET", "/api/save", 4000, WRITE)[0] == 405
    fw = re.findall(r'\{"(GET|POST)", "([^"]+)"\}', (FW / "core/bench_web.h").read_text())
    assert tuple(fw) == ROUTES


def test_the_page_gives_way_to_the_app_and_comes_back():
    drone, web = booted()
    assert web.is_open
    app = AppClient(video_rx_port=50001)
    drone.handle(c.encode(c.Hello(session_nonce=7, video_rx_port=50001), 0, 1, 4000), APP_ADDR, 4000)
    web.tick(4000)
    assert not web.is_open and ask(web, "GET", "/", 4000) is None
    sid = drone.session.session_id
    for i, now in enumerate(range(4100, 9000, 100)):
        drone.handle(c.encode(c.Heartbeat(app_flags=1), sid, i + 1, now), APP_ADDR, now)
        web.tick(now)
        assert not web.is_open
    run(drone, web, 9000, 11880)
    assert not web.is_open                      # last heartbeat at 8900, quiet from 10900, open from 11900
    run(drone, web, 11880, 11950)
    assert web.is_open
    assert app is not None


@pytest.mark.parametrize("state", [c.FlightState.ARMED_IDLE, c.FlightState.MANUAL_FLIGHT, c.FlightState.ASSISTED_TRACKING,
                                   c.FlightState.FAILSAFE_HOLD_OR_DESCEND])
def test_the_page_is_closed_with_the_motors_live(state):
    drone, web = booted()
    drone.state = state
    web.tick(4010)
    assert ask(web, "GET", "/api/status", 4010) is None
    assert ask(web, "POST", "/api/param", 4010, WRITE, b"id=1&value=2500") is None and drone.params[1] == 2000


def test_edits_wait_for_the_calibration():
    drone, web = booted()
    drone.state = c.FlightState.CALIBRATING
    assert ask(web, "POST", "/api/param", 4000, WRITE, b"id=1&value=2500")[1]["result"] == "ERR_STATE"
    assert drone.params[1] == 2000


def test_real_http_round_trip():
    drone, web = booted()
    server = BenchHttpServer(web, "127.0.0.1", 0, threading.Lock(), lambda: 4000)
    try:
        conn = http.client.HTTPConnection("127.0.0.1", server.port, timeout=5)
        conn.request("GET", "/")
        r = conn.getresponse()
        assert r.status == 200 and r.read() == PAGE.read_bytes() and "default-src 'none'" in r.getheader("Content-Security-Policy")
        conn.request("GET", "/api/frame.jpg")
        r = conn.getresponse()
        assert r.status == 200 and r.read().startswith(b"\xFF\xD8")
        conn.request("GET", "/api/frame.jpg")            # the camera has no newer frame
        r = conn.getresponse()
        assert r.status == 204 and r.read() == b""
        conn.request("POST", "/api/param", b"id=9&value=7100", {WRITE_HEADER: "1"})
        r = conn.getresponse()
        assert json.loads(r.read()) == {"result": "OK", "value": 7100}
        web.is_open = False
        conn.request("GET", "/api/status")
        with pytest.raises((http.client.RemoteDisconnected, ConnectionError)):
            conn.getresponse()
    finally:
        server.close()


def test_embedded_page_is_current():
    subprocess.run([sys.executable, str(REPO / "tools/gen_bench_page.py"), "--check"], check=True)


def test_page_names_every_parameter_and_loads_nothing_from_outside():
    html = PAGE.read_text()
    meta = html.split("const META = {", 1)[1].split("\n};", 1)[0]
    ids = [int(x) for x in re.findall(r"(?:^  |\], )(\d+): \[\"", meta, re.M)]
    assert sorted(ids) == sorted(c.PARAMS)
    assert not re.search(r"https?://|//[a-z]", re.sub(r"(?m)//.*$", "", html))
    assert set(re.findall(r'"(/api/[^"]*)"', html)) == {p for _, p in ROUTES if p != "/"}
    results = {r.name for r in c.CommandResult} - {"OK", "ERR_PREARM", "ERR_TOKEN"}      # the ones SET and SAVE can give
    assert results == set(re.findall(r"\b(ERR_\w+):", html))


def test_firmware_server_cannot_reach_commands_or_motors():
    """The page must stay unable to fly: neither the server nor its hooks touch the command, setpoint, or motor path."""
    server = (FW / "hal/common/bench_web_server.cpp").read_text() + (FW / "hal/common/bench_web_server.h").read_text()
    hooks = (FW / "app/orchestrator.cpp").read_text().split("bench page hooks (I-27)", 1)[1]
    code = re.sub(r"//.*", "", server + hooks + (FW / "core/bench_web.cpp").read_text())
    for word in ("cmd_queue", "sp_mailbox", "RxCommand", "RxSetpoint", "CommandId", "estop", "motor", "Motor", "vehicle_",
                 "fsm_", "out_mailbox", "reboot", "Arm("):
        assert word not in code, word
    # Every request passes the open check, the host check, and for a POST the write header, before any handler.
    entry = server.split("esp_err_t BenchWebServer::onRequest", 1)[1].split("\n}\n", 1)[0]
    order = [entry.index(x) for x in ("open_.load", "hostAllowed", "kWriteHeader", "self->page(req)")]
    assert order == sorted(order)
