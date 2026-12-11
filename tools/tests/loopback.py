"""In-process link between mock_app.ScriptRunner and mock_drone.MockDrone on a simulated clock."""

from __future__ import annotations

from mock_app import AppClient, ScriptRunner
from mock_drone import DroneConfig, MockDrone
from tglp import codec as c

APP_ADDR = ("192.168.4.2", 50000)


def run_loopback(script: dict, cfg: DroneConfig | None = None, frame_source=None, step_ms: int = 2,
                 max_ms: int = 120000, hooks=None):
    cfg = cfg or DroneConfig()
    drone = MockDrone(cfg, 0, frame_source)
    runner = ScriptRunner(script, AppClient(video_rx_port=50001))
    now = 0
    while now < max_ms:
        for pkt in runner.step(now):
            for reply, dest in drone.handle(pkt, APP_ADDR, now):
                runner.client.on_control(reply, now)
        for pkt, dest in drone.tick(now):
            if pkt[3] == c.MsgType.VIDEO_CHUNK:
                runner.client.on_video(pkt)
            else:
                runner.client.on_control(pkt, now)
        if hooks:
            hooks(now, drone, runner)
        if runner.finished(now):
            break
        now += step_ms
    return runner, drone
