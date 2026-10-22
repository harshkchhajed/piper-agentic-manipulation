"""SYNC mark log and the video alignment maths (piper_agentic/scripts/video_sync_align.py). Software only: no robot, camera or screen."""
import csv
import os
import sys

import numpy as np
import pytest

from piper_dashboard import server as S

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "piper_agentic", "scripts"))
import video_sync_align as V  # noqa: E402


def test_sync_marks_are_numbered_and_logged(tmp_path):
    p = str(tmp_path / "cfg" / "sync_marks.csv")
    assert S.append_sync_mark(p, 1791300000.123456, "start") == 1
    assert S.append_sync_mark(p, 1791300010.5, "a,b\nc") == 2        # commas / newlines cannot break the csv
    rows = list(csv.DictReader(open(p)))
    assert [r["n"] for r in rows] == ["1", "2"]
    assert float(rows[0]["t_epoch_s"]) == pytest.approx(1791300000.123456, abs=1e-6)
    assert rows[1]["label"] == "a b c"


def _bursts(rng, t):
    s = np.zeros_like(t)
    for c, w in ((8, 1.5), (15, 2.0), (24, 1.2), (33, 1.8), (41, 1.5), (50, 2.2)):
        s += np.exp(-0.5 * ((t - c) / (w / 2.5)) ** 2) * (0.8 + 0.4 * rng.random())
    return s


@pytest.mark.parametrize("lag,fps", [(0.113, 30), (0.231, 60), (0.0, 30), (0.4, 30)])
def test_lag_recovered_from_signals(lag, fps):
    rng = np.random.default_rng(3)
    t = np.arange(0, 60, 0.005); spd = _bursts(rng, t)
    tf = 2.0 + np.arange(int(55 * fps)) / fps
    e = np.interp(tf - lag, t, spd) + rng.normal(0, 0.05, len(tf))
    L, peak, _ = V.measure_lag(tf, e, t, spd, 1.0)
    assert L == pytest.approx(lag, abs=0.005) and peak > 0.9


def test_flat_signals_do_not_crash_or_claim_a_match():
    t = np.arange(0, 30, 0.01)
    L, peak, _ = V.measure_lag(np.arange(1, 29, 1 / 30), np.zeros(840), t, np.zeros_like(t), 1.0)
    assert peak == 0.0


def test_too_short_overlap_is_reported():
    t = np.arange(0, 3, 0.01)
    with pytest.raises(ValueError):
        V.measure_lag(np.arange(0, 3, 1 / 30), np.ones(90), t, np.ones_like(t), 1.0)


def test_end_to_end_on_synthetic_videos():
    assert V.selftest() == 0     # webcam 30 fps and screen 60 fps with known delays, recovered within 20 ms


# ---- CPU throttle detector (dashboard banner) ----
def test_slowdown_detector_flags_a_clamp_and_recovers():
    d = S.SlowdownDetector()
    for _ in range(20):
        d.feed(0.005)
    assert not d.throttled() and d.slowdown() == pytest.approx(1.0, abs=0.01)
    for _ in range(3):
        d.feed(0.040)                     # clock collapsed to ~1/8
    assert d.throttled() and d.slowdown() == pytest.approx(8.0, abs=0.1)
    for _ in range(3):
        d.feed(0.0052)                    # back to normal
    assert not d.throttled()


def test_slowdown_detector_ignores_a_single_blip_and_needs_history():
    d = S.SlowdownDetector()
    d.feed(0.005); d.feed(0.5)
    assert not d.throttled()              # too little history to judge
    for _ in range(20):
        d.feed(0.005)
    d.feed(0.2)                           # one hiccup (median of the last 3 is still normal)
    assert not d.throttled()
