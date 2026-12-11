"""link_shaper.py: every impairment, measured on the pure scheduler, and run repeatability."""

import statistics

from link_shaper import Shaper, ShaperConfig, parse_addr


def run(cfg, n=20000, period_s=0.02):
    s = Shaper(cfg)
    releases = []
    for i in range(n):
        t = i * period_s
        releases.append((t, s.process(t)))
    return s, releases


def test_passthrough_is_exact():
    s, rel = run(ShaperConfig(), n=100)
    assert all(r == [t] for t, r in rel)


def test_loss_rate():
    s, rel = run(ShaperConfig(loss=0.1))
    lost = sum(1 for _, r in rel if not r)
    assert 0.09 < lost / len(rel) < 0.11
    assert s.counters["lost"] == lost


def test_delay_and_jitter_bounds_and_fifo():
    s, rel = run(ShaperConfig(delay_ms=80, jitter_ms=10))
    delays = [(r[0] - t) * 1000 for t, r in rel]
    assert min(delays) >= 70 - 1e-6 and max(delays) <= 90 + 1e-6
    assert abs(statistics.mean(delays) - 80) < 1.0
    flat = [r[0] for _, r in rel]
    assert flat == sorted(flat)   # jitter alone never reorders


def test_reorder_and_duplicate():
    s, rel = run(ShaperConfig(delay_ms=20, reorder=0.05, dup=0.02))
    flat = [x for _, r in rel for x in r]
    assert sum(1 for _, r in rel if len(r) == 2) == s.counters["dup"]
    assert 0.015 < s.counters["dup"] / len(rel) < 0.025
    inversions = sum(1 for a, b in zip(flat, flat[1:]) if b < a)
    assert inversions > 0 and 0.03 < s.counters["reordered"] / len(rel) < 0.07


def test_drop_window():
    s, rel = run(ShaperConfig(drop_window=(30.0, 3.0)), n=2500)
    dropped = [t for t, r in rel if not r]
    assert min(dropped) == 30.0 and max(dropped) < 33.0
    assert len(dropped) == 150


def test_seeded_runs_repeat():
    cfg = ShaperConfig(loss=0.2, delay_ms=50, jitter_ms=20, reorder=0.1, dup=0.1, seed=42)
    assert run(cfg, n=2000)[1] == run(cfg, n=2000)[1]
    assert run(cfg, n=2000)[1] != run(ShaperConfig(**{**cfg.__dict__, "seed": 43}), n=2000)[1]


def test_parse_addr():
    assert parse_addr("192.168.4.1:47800") == ("192.168.4.1", 47800)
