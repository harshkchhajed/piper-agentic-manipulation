"""CSV trajectories: load, record (piper_evaluation column format), ITV."""
import csv
import json
import math
import os
import threading
import time

import numpy as np

# Same 19 columns piper_evaluation writes, so existing analysis scripts keep working
COLUMNS = [
    "capture_timestamp",
    "target_pos_x", "target_pos_y", "target_pos_z",
    "target_orient_x", "target_orient_y", "target_orient_z", "target_orient_w",
    "kinematic_pos_x", "kinematic_pos_y", "kinematic_pos_z",
    "kinematic_orient_x", "kinematic_orient_y", "kinematic_orient_z", "kinematic_orient_w",
    "ik_solver_delay_ms", "e2e_latency_at_control_ms", "e2e_latency_at_eval_ms", "sync_delta_ms",
]

DEFAULT_QUAT = (0.0, 0.675, 0.0, 0.738)  # AR-CV / bridge default (x, y, z, w)

_ALIASES = {
    "t": ["capture_timestamp", "timestamp_ns", "timestamp", "time", "t"],
    "x": ["target_pos_x", "pos_x", "position_x", "x"],
    "y": ["target_pos_y", "pos_y", "position_y", "y"],
    "z": ["target_pos_z", "pos_z", "position_z", "z"],
    "qx": ["target_orient_x", "quat_x", "orient_x", "orientation_x", "qx"],
    "qy": ["target_orient_y", "quat_y", "orient_y", "orientation_y", "qy"],
    "qz": ["target_orient_z", "quat_z", "orient_z", "orientation_z", "qz"],
    "qw": ["target_orient_w", "quat_w", "orient_w", "orientation_w", "qw"],
}


def load_trajectory(path, default_rate_hz=30.0, min_duration_s=0.5):
    """Return list of (t_rel_s, (x,y,z), (qx,qy,qz,qw)) in FILE order. Raises ValueError on bad files.

    Rows are replayed in recorded order: capture logs repeat timestamps and sometimes step backwards,
    so sorting would reorder samples (and would zig-zag a file made of two concatenated sessions).
    Time is made non-decreasing instead. Units are inferred from the median sample interval.
    """
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        header = {h.strip().lower(): h for h in (reader.fieldnames or [])}
        col = {k: next((header[a] for a in al if a in header), None) for k, al in _ALIASES.items()}
        missing = [k for k in ("x", "y", "z") if col[k] is None]
        if missing:
            raise ValueError(f"CSV needs position columns (e.g. target_pos_x); missing {missing}")
        pts = []
        for i, row in enumerate(reader):
            try:
                p = tuple(float(row[col[k]]) for k in ("x", "y", "z"))
                q = tuple(float(row[col[k]]) if col[k] and row[col[k]] not in ("", None) else math.nan
                          for k in ("qx", "qy", "qz", "qw"))
                t = float(row[col["t"]]) if col["t"] else i / default_rate_hz
            except (TypeError, ValueError):
                continue
            if not all(math.isfinite(v) for v in (*p, t)):
                continue
            n = math.sqrt(sum(v * v for v in q)) if all(math.isfinite(v) for v in q) else 0.0
            q = tuple(v / n for v in q) if n > 1e-6 else DEFAULT_QUAT
            pts.append((t, p, q))
    if len(pts) < 2:
        raise ValueError("CSV has fewer than 2 usable rows")
    ts = [r[0] for r in pts]
    steps = sorted(b - a for a, b in zip(ts, ts[1:]) if b > a)
    if not steps:
        raise ValueError("timestamps never increase")
    med = steps[len(steps) // 2]
    scale = 1.0 if med < 1.0 else 1e-3 if med < 1e3 else 1e-9  # s, ms, ns (30-100 Hz logs)
    if col["t"] and col["t"].lower().endswith("_ns"):
        scale = 1e-9
    out, t_prev = [], -math.inf
    for t, p, q in pts:
        t_prev = max(t_prev, t * scale)
        out.append((t_prev, p, q))
    t0 = out[0][0]
    out = [(t - t0, p, q) for t, p, q in out]
    if out[-1][0] < min_duration_s:
        raise ValueError(f"trajectory lasts only {out[-1][0]:.2f}s (check the time column / units)")
    if out[-1][0] > 3600:
        raise ValueError(f"trajectory lasts {out[-1][0]:.0f}s; time column units look wrong")
    return out


def next_free(folder, prefix):
    n = 1
    while os.path.exists(os.path.join(folder, f"{prefix}_{n}.csv")):
        n += 1
    return os.path.join(folder, f"{prefix}_{n}.csv")


class Recorder:
    """Buffers target/actual rows; one active file at a time."""

    def __init__(self, metric_for=None):
        """metric_for(stamp_ns) -> (ik_ms, e2e_at_control_ms, e2e_at_eval_ms) or None. Looked up when
        the file is written: the IK's metric for a pose arrives after the row was added."""
        self.metric_for = metric_for or (lambda _k: None)
        self.lock = threading.Lock()
        self.rows = []
        self.stamps = []
        self.path = None
        self.started = None

    @property
    def active(self):
        return self.path is not None

    def start(self, path):
        with self.lock:
            self.rows, self.stamps, self.path, self.started = [], [], path, time.time()

    def add(self, t, target_p, target_q, ee, stamp_ns=None):
        """ee: ((x,y,z),(qx,qy,qz,qw), t_wall) or None. stamp_ns: header stamp of the target pose."""
        with self.lock:
            if self.path is None:
                return
            kp, kq, kt = ee if ee else ((math.nan,) * 3, (math.nan,) * 4, math.nan)
            sync_ms = (kt - t) * 1000.0 if ee else math.nan
            self.rows.append([t, *target_p, *target_q, *kp, *kq, math.nan, math.nan, math.nan, sync_ms])
            self.stamps.append(stamp_ns)

    def _fill_metrics(self, rows, stamps):
        """IK metrics per row; NaN where the IK never processed that pose (e.g. superseded by a newer
        one within the same control cycle)."""
        for row, k in zip(rows, stamps):
            m = self.metric_for(k) if k is not None else None
            if m:
                row[15:18] = m
        return rows

    def stop(self, path_override=None):
        """Write the buffer and close the session. Rows are only cleared after a successful write,
        so a failed write (disk full, permissions) leaves them for a retry."""
        with self.lock:
            path, rows, stamps = path_override or self.path, [list(r) for r in self.rows], list(self.stamps)
        if not path or not rows:
            with self.lock:
                self.path, self.rows, self.stamps = None, [], []
            return None, 0
        rows = self._fill_metrics(rows, stamps)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = path + ".tmp"
        with open(tmp, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(COLUMNS)
            w.writerows(rows)
        os.replace(tmp, path)
        with self.lock:
            self.path, self.rows, self.stamps = None, [], []
        return path, len(rows)

    def status(self):
        with self.lock:
            return {"active": self.path is not None, "file": self.path, "samples": len(self.rows),
                    "elapsed": round(time.time() - self.started, 1) if self.path else 0}


def _quat_angle_deg(a, b):
    """Angle between unit quaternions (rows), degrees; sign-invariant."""
    d = np.abs(np.sum(a * b, axis=1))
    return np.degrees(2.0 * np.arccos(np.clip(d, 0.0, 1.0)))


def _orient_spread_deg(q):
    """q: trials x points x 4. Per point: RMS angle of each trial to the (sign-aligned) mean, degrees."""
    ref = q[0]
    sign = np.where(np.sum(q * ref, axis=2, keepdims=True) < 0, -1.0, 1.0)
    qa = q * sign
    mean = qa.mean(axis=0)
    mean /= np.linalg.norm(mean, axis=1, keepdims=True)
    ang = np.stack([_quat_angle_deg(qa[k], mean) for k in range(len(qa))])
    return np.sqrt((ang ** 2).sum(axis=0) / max(len(qa) - 1, 1))


def _stats(v, nd=3):
    return {"mean": round(float(np.mean(v)), nd), "median": round(float(np.median(v)), nd),
            "p95": round(float(np.percentile(v, 95)), nd), "max": round(float(np.max(v)), nd)}


def _match_spatial(ref_t, ref_p, t, act, band_s):
    """Time-free correspondence: for each reference (target) point, the closest executed point whose
    time is within +-band_s (the band only stops a closed or self-crossing path from matching the
    wrong pass; lag inside the band costs nothing). Indices are forced monotonic (no going back)."""
    d = np.linalg.norm(ref_p[:, None, :] - act[None, :, :], axis=2)
    d[np.abs(ref_t[:, None] - t[None, :]) > band_s] = np.inf
    return np.maximum.accumulate(d.argmin(axis=1))


def compute_itv(run_paths, out_dir, grid_hz=50.0, band_s=3.0, max_ref_points=600, write_files=True):
    """Inter-trial variability and accuracy of the actual EE path across replay runs, two ways.

    time_aligned: runs aligned by time since their first sample, resampled at grid_hz over the
      shortest run; ITV(t) = sqrt(var_x + var_y + var_z) across trials (sample std, mm); error =
      actual vs the target at the same instant (so robot lag counts as error).
    time_free (spatial, 6D): each run is matched to the target path by position (see _match_spatial),
      ignoring when it got there. ITV = spread across runs at each target point; path error = distance
      from each executed point to the nearest target point; orientation compared at matched points.
      Timing is reported separately as lag (median executed - target time at matched points).
    """
    runs = []
    for p in run_paths:
        a = np.genfromtxt(p, delimiter=",", names=True)
        t = a["capture_timestamp"] - a["capture_timestamp"][0]
        act = np.stack([a["kinematic_pos_x"], a["kinematic_pos_y"], a["kinematic_pos_z"]], 1)
        tgt = np.stack([a["target_pos_x"], a["target_pos_y"], a["target_pos_z"]], 1)
        aq = np.stack([a[f"kinematic_orient_{k}"] for k in "xyzw"], 1)
        tq = np.stack([a[f"target_orient_{k}"] for k in "xyzw"], 1)
        ok = ~np.isnan(act).any(1) & ~np.isnan(aq).any(1)
        runs.append((os.path.basename(p), t[ok], act[ok], tgt[ok], aq[ok], tq[ok]))
    if len(runs) < 2 or any(len(r[1]) < 2 for r in runs):
        raise ValueError("need at least 2 runs with actual EE samples")

    # ---- time-aligned ----
    t_end = min(r[1][-1] for r in runs)
    grid = np.arange(0.0, t_end, 1.0 / grid_hz)
    if len(grid) < 2:
        raise ValueError(f"runs too short to compare ({t_end:.2f}s)")
    stack = np.stack([np.stack([np.interp(grid, t, act[:, k]) for k in range(3)], 1)
                      for _, t, act, *_ in runs])  # trials x samples x 3
    itv_mm = np.sqrt(stack.var(axis=0, ddof=1).sum(axis=1)) * 1000.0
    mean_path = stack.mean(axis=0)

    # ---- time-free: reference = first run's target path (identical in every replay run) ----
    _, rt, _, rtgt, _, rtq = runs[0]
    step = max(1, len(rt) // max_ref_points)
    ref_t, ref_p, ref_q = rt[::step], rtgt[::step], rtq[::step]
    m_pos, m_q = [], []

    per_run = []
    for name, t, act, tgt, aq, tq in runs:
        err = np.linalg.norm(act - tgt, axis=1) * 1000.0
        idx = _match_spatial(ref_t, ref_p, t, act, band_s)
        m_pos.append(act[idx])
        m_q.append(aq[idx])
        # executed -> nearest target point (deviation from the path), same band
        back = _match_spatial(t, act, ref_t, ref_p, band_s)
        path_err = np.linalg.norm(act - ref_p[back], axis=1) * 1000.0
        ang_free = _quat_angle_deg(aq[idx], ref_q)
        per_run.append({"file": name, "samples": int(len(t)), "duration_s": round(float(t[-1]), 2),
                        "rmse_mm": round(float(np.sqrt((err ** 2).mean())), 2),
                        "max_err_mm": round(float(err.max()), 2),
                        "orient_err_deg": round(float(_quat_angle_deg(aq, tq).mean()), 3),
                        "path_err_mm": round(float(path_err.mean()), 2),
                        "path_err_max_mm": round(float(path_err.max()), 2),
                        "orient_err_free_deg": round(float(ang_free.mean()), 3),
                        "lag_ms": round(float(np.median(t[idx] - ref_t)) * 1000.0, 1)})
    m_pos, m_q = np.stack(m_pos), np.stack(m_q)
    itv_free_mm = np.sqrt(m_pos.var(axis=0, ddof=1).sum(axis=1)) * 1000.0
    itv_free_deg = _orient_spread_deg(m_q)

    def avg(k, nd=2):
        return round(float(np.mean([r[k] for r in per_run])), nd)

    result = {
        "runs": len(runs),
        "aligned_duration_s": round(float(t_end), 2),
        # time-aligned (kept at top level for older readers of itv_summary.json)
        "itv_mean_mm": round(float(itv_mm.mean()), 3),
        "itv_median_mm": round(float(np.median(itv_mm)), 3),
        "itv_p95_mm": round(float(np.percentile(itv_mm, 95)), 3),
        "itv_max_mm": round(float(itv_mm.max()), 3),
        "rmse_mean_mm": avg("rmse_mm"),
        "time_aligned": {"itv_mm": _stats(itv_mm), "rmse_mm": avg("rmse_mm"),
                         "orient_err_deg": avg("orient_err_deg", 3)},
        "time_free": {"itv_mm": _stats(itv_free_mm), "itv_orient_deg": _stats(itv_free_deg),
                      "path_err_mm": avg("path_err_mm"), "path_err_max_mm": max(r["path_err_max_mm"] for r in per_run),
                      "orient_err_deg": avg("orient_err_free_deg", 3), "lag_ms": avg("lag_ms", 1),
                      "band_s": band_s, "ref_points": int(len(ref_t))},
        "per_run": per_run,
        "definition": "ITV(t)=sqrt(sum_axes var_trials(actual_pos(t))), sample std, runs aligned by "
                      f"time since first sample, resampled at {grid_hz:g} Hz",
        "definition_time_free": "each run matched to the target path by nearest position (monotonic, "
                                f"+-{band_s:g} s search band), ITV = spread across runs at each target "
                                "point; path error = executed point to nearest target point",
    }
    if write_files:
        with open(os.path.join(out_dir, "itv_summary.json"), "w") as f:
            json.dump(result, f, indent=2)
        with open(os.path.join(out_dir, "itv_per_sample.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "itv_mm", "mean_x", "mean_y", "mean_z"])
            for i in range(len(grid)):
                w.writerow([f"{grid[i]:.3f}", f"{itv_mm[i]:.4f}", *(f"{v:.5f}" for v in mean_path[i])])
        with open(os.path.join(out_dir, "itv_time_free_per_point.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["target_t_s", "target_x", "target_y", "target_z", "itv_mm", "itv_orient_deg"])
            for i in range(len(ref_t)):
                w.writerow([f"{ref_t[i]:.3f}", *(f"{v:.5f}" for v in ref_p[i]),
                            f"{itv_free_mm[i]:.4f}", f"{itv_free_deg[i]:.4f}"])
    # Downsampled curves for the dashboard chart (time-free plotted against target time)
    step = max(1, len(grid) // 300)
    result["curve"] = {"t": [round(float(v), 2) for v in grid[::step]],
                       "itv_mm": [round(float(v), 3) for v in itv_mm[::step]]}
    step = max(1, len(ref_t) // 300)
    result["curve_free"] = {"t": [round(float(v), 2) for v in ref_t[::step]],
                            "itv_mm": [round(float(v), 3) for v in itv_free_mm[::step]]}
    return result
