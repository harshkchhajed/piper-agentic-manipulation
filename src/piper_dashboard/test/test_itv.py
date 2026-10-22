"""ITV maths (trajectory.compute_itv) on synthetic replays with known answers. Software only."""
import numpy as np
import pytest

from piper_dashboard.trajectory import compute_itv

HEAD = ("capture_timestamp,kinematic_pos_x,kinematic_pos_y,kinematic_pos_z,target_pos_x,target_pos_y,target_pos_z,"
        "kinematic_orient_x,kinematic_orient_y,kinematic_orient_z,kinematic_orient_w,"
        "target_orient_x,target_orient_y,target_orient_z,target_orient_w")
HZ, DUR = 50.0, 6.0


def target(t):
    """A 10 cm circle in the y-z plane, 1 revolution in DUR s (closed path, like the study shapes)."""
    a = 2 * np.pi * t / DUR
    return np.stack([0.2 + 0 * t, 0.1 * np.cos(a), 0.3 + 0.1 * np.sin(a)], 1)


def write(path, offset=(0, 0, 0), lag_s=0.0, noise=0.0, seed=0, t_end=DUR):
    rng = np.random.default_rng(seed)
    t = np.arange(0, t_end, 1 / HZ)
    tgt = target(t)
    act = target(t - lag_s) + np.asarray(offset) + rng.normal(0, noise, (len(t), 3))
    q = np.tile([0.0, 0.0, 0.0, 1.0], (len(t), 1))
    rows = np.column_stack([1000.0 + t, act, tgt, q, q])
    np.savetxt(path, rows, delimiter=",", header=HEAD, comments="")
    return str(path)


def run(tmp_path, specs):
    paths = [write(tmp_path / f"r{i}.csv", seed=i, **kw) for i, kw in enumerate(specs)]
    return compute_itv(paths, str(tmp_path), write_files=False)


def test_identical_runs_have_zero_itv(tmp_path):
    r = run(tmp_path, [{}] * 3)
    assert r["time_aligned"]["itv_mm"]["max"] < 1e-6 and r["time_free"]["itv_mm"]["max"] < 1e-6
    assert r["rmse_mean_mm"] < 1e-6


def test_known_offset_gives_known_itv(tmp_path):
    # two runs, one shifted by 4 mm in x: sample std of {0, 4 mm} = 4/sqrt(2) = 2.828 mm at every instant
    r = run(tmp_path, [{}, {"offset": (0.004, 0, 0)}])
    assert r["time_aligned"]["itv_mm"]["mean"] == pytest.approx(4 / np.sqrt(2), abs=0.01)
    assert r["time_free"]["itv_mm"]["mean"] == pytest.approx(4 / np.sqrt(2), abs=0.2)


def test_three_runs_use_sample_std(tmp_path):
    # offsets 0, 3, 6 mm in z: sample std (ddof=1) = 3 mm
    r = run(tmp_path, [{}, {"offset": (0, 0, 0.003)}, {"offset": (0, 0, 0.006)}])
    assert r["time_aligned"]["itv_mm"]["mean"] == pytest.approx(3.0, abs=0.01)


def test_lag_counts_in_time_aligned_error_but_not_time_free(tmp_path):
    r = run(tmp_path, [{"lag_s": 0.2}] * 2)          # both runs identical, both 200 ms late
    assert r["time_aligned"]["itv_mm"]["max"] < 1e-6          # repeatable ...
    assert r["rmse_mean_mm"] > 10                              # ... but late: lag is error when time-aligned
    assert r["time_free"]["path_err_mm"] < 1.0                 # on the path
    assert r["time_free"]["lag_ms"] == pytest.approx(200, abs=40)   # timing reported separately


def test_orientation_spread_zero_when_orientation_identical(tmp_path):
    r = run(tmp_path, [{}, {"offset": (0.001, 0, 0)}])
    assert r["time_free"]["itv_orient_deg"]["max"] < 1e-6 and r["time_aligned"]["orient_err_deg"] < 1e-6


def test_needs_two_runs(tmp_path):
    with pytest.raises(ValueError):
        compute_itv([write(tmp_path / "a.csv")], str(tmp_path), write_files=False)


def test_runs_are_cut_to_the_shortest(tmp_path):
    paths = [write(tmp_path / "a.csv"), write(tmp_path / "b.csv", t_end=4.0)]
    assert compute_itv(paths, str(tmp_path), write_files=False)["aligned_duration_s"] == pytest.approx(4.0, abs=0.05)
