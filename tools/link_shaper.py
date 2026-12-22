#!/usr/bin/env python3
"""UDP relay that adds loss, delay, jitter, reordering, and duplication (blueprint 7.2).

Sits between the app and the mock drone, or the real drone on the bench. Datagrams from the app side to
--listen go to --forward; datagrams from the forward side go back to the last app address. The same
impairments apply in both directions. Seeds are fixed, so runs repeat.

With --video-port N the relay also listens on N and forwards to the last app address at port N. Point the
app's video port at the relay host when the app does not run on the relay host.

Usage:
  link_shaper.py --listen 47800 --forward 192.168.4.1:47800 --loss 0.05 --delay-ms 80 --jitter-ms 10 \\
                 --reorder 0.01 --dup 0.01 --drop-window 30,3
"""

from __future__ import annotations

import argparse
import heapq
import random
import select
import socket
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from tglp import udp  # noqa: E402


@dataclass
class ShaperConfig:
    loss: float = 0.0
    delay_ms: float = 0.0
    jitter_ms: float = 0.0
    reorder: float = 0.0
    dup: float = 0.0
    drop_window: tuple[float, float] | None = None   # (start_s, length_s) from the relay start
    seed: int = 1


@dataclass
class Shaper:
    """Pure scheduling: process() decides when (and how often) a datagram is released."""

    cfg: ShaperConfig
    rng: random.Random = field(init=False)
    counters: dict = field(default_factory=lambda: {"in": 0, "out": 0, "lost": 0, "window": 0, "dup": 0, "reordered": 0})
    _last_release: float = 0.0

    def __post_init__(self) -> None:
        self.rng = random.Random(self.cfg.seed)

    def in_drop_window(self, t_s: float) -> bool:
        w = self.cfg.drop_window
        return w is not None and w[0] <= t_s < w[0] + w[1]

    def process(self, t_s: float) -> list[float]:
        """Release times in seconds for one datagram that arrived at t_s. Empty when it is dropped."""
        c = self.cfg
        self.counters["in"] += 1
        if self.in_drop_window(t_s):
            self.counters["window"] += 1
            return []
        if self.rng.random() < c.loss:
            self.counters["lost"] += 1
            return []
        copies = 2 if self.rng.random() < c.dup else 1
        if copies == 2:
            self.counters["dup"] += 1
        out = []
        for _ in range(copies):
            delay = c.delay_ms + (self.rng.uniform(-c.jitter_ms, c.jitter_ms) if c.jitter_ms > 0 else 0.0)
            release = t_s + max(0.0, delay) / 1000.0
            if self.rng.random() < c.reorder:
                # Hold this datagram back so that the next one overtakes it.
                release += max(0.002, 2 * c.jitter_ms / 1000.0, 0.02)
                self.counters["reordered"] += 1
            elif c.jitter_ms > 0:
                # Jitter alone must not reorder: keep FIFO order unless reordering was asked for.
                release = max(release, self._last_release)
                self._last_release = release
            out.append(release)
        self.counters["out"] += len(out)
        return out


def parse_addr(text: str) -> tuple[str, int]:
    host, port = text.rsplit(":", 1)
    return host, int(port)


def relay(args) -> None:
    cfg = ShaperConfig(loss=args.loss, delay_ms=args.delay_ms, jitter_ms=args.jitter_ms, reorder=args.reorder,
                       dup=args.dup, seed=args.seed,
                       drop_window=tuple(float(x) for x in args.drop_window.split(",")) if args.drop_window else None)
    up = Shaper(cfg)                                     # app to drone
    down = Shaper(ShaperConfig(**{**cfg.__dict__, "seed": cfg.seed + 1}))   # drone to app
    forward = parse_addr(args.forward)
    app_side = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    app_side.bind(("0.0.0.0", args.listen))
    drone_side = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    drone_side.bind(("0.0.0.0", 0))
    video = None
    if args.video_port:
        video = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        video.bind(("0.0.0.0", args.video_port))
    app_addr = None
    queue: list[tuple[float, int, socket.socket, bytes, tuple[str, int]]] = []
    counter = 0
    t0 = time.monotonic()
    last_report = 0.0
    print(f"link shaper: :{args.listen} -> {forward[0]}:{forward[1]}, {cfg}", flush=True)
    socks = [app_side, drone_side] + ([video] if video else [])
    while True:
        now = time.monotonic() - t0
        timeout = 0.01 if not queue else max(0.0, min(0.01, queue[0][0] - now))
        ready, _, _ = select.select(socks, [], [], timeout)
        now = time.monotonic() - t0
        for s in ready:
            got = udp.recv(s, 4096)
            if got is None:
                continue
            data, addr = got
            if s is app_side:
                app_addr = addr
                for t in up.process(now):
                    counter += 1
                    heapq.heappush(queue, (t, counter, drone_side, data, forward))
            elif app_addr is not None:
                dest = app_addr if s is drone_side else (app_addr[0], args.video_port)
                for t in down.process(now):
                    counter += 1
                    heapq.heappush(queue, (t, counter, app_side if s is drone_side else video, data, dest))
        while queue and queue[0][0] <= now:
            _, _, sock, data, dest = heapq.heappop(queue)
            sock.sendto(data, dest)
        if now - last_report >= 10.0:
            last_report = now
            print(f"t={now:.0f}s up {up.counters} down {down.counters}", flush=True)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--listen", type=int, required=True)
    ap.add_argument("--forward", required=True, help="ip:port of the drone or mock drone")
    ap.add_argument("--loss", type=float, default=0.0)
    ap.add_argument("--delay-ms", type=float, default=0.0)
    ap.add_argument("--jitter-ms", type=float, default=0.0)
    ap.add_argument("--reorder", type=float, default=0.0)
    ap.add_argument("--dup", type=float, default=0.0)
    ap.add_argument("--drop-window", help="start_s,len_s: drop everything in both directions in this window")
    ap.add_argument("--video-port", type=int, default=0)
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args(argv)
    for name in ("loss", "reorder", "dup"):
        if not 0.0 <= getattr(args, name) <= 1.0:
            ap.error(f"--{name} must be 0..1")
    try:
        relay(args)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
