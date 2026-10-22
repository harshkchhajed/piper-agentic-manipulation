#!/usr/bin/env python3
"""Align a webcam video and a screen recording of the dashboard to the robot's own joint data, and build a synced video.

Input: a session folder written by sync_record.py:
    webcam/{video.mp4,frames.csv}  screen/{video.mp4,frames.csv}  bag/  [sync_marks.csv]

Every frame already has an epoch timestamp (the computer's clock, the same clock as the bag). What is unknown is each
video's pipeline delay L: a video shows an event L seconds AFTER it physically happened (webcam: exposure -> USB -> arrival;
screen: the dashboard only draws joints it received ~60-150 ms ago, plus capture). L is measured from the footage: the
amount of picture change per frame is correlated with the arm's joint speed from the bag, and L is the lag with the best match.

  video_sync_align.py --session DIR                      # prints the delays, writes DIR/align.json
  video_sync_align.py --session DIR --compose out.mp4    # + side-by-side video on the physical timeline
  video_sync_align.py --selftest                         # synthetic videos with known delays (no hardware)

Options: --webcam-roi x,y,w,h and --screen-roi x,y,w,h (pixels in the video; crop to the arm / the 3D panel for a sharper
match), --max-lag 1.0 (s), --start/--end (epoch seconds) to limit the analysed window, --layout h|v (stack side by side or on top).
A reliable result needs the arm to move (a Home pose move, or any demo move); the peak correlation is printed (>0.5 is good).
"""
import argparse, csv, glob, json, math, os, sqlite3, subprocess, sys, tempfile
import numpy as np

GRID_HZ = 100.0


# ---------------------------------------------------------------- signals
def joint_speed(bag_dir, topics=("/joint_states_feedback", "/joint_states")):
    """(t_epoch, speed rad/s) from a rosbag2 sqlite bag: max over joints of |dq/dt|, 5-sample median filtered.
    Real arm: /joint_states_feedback (measured). Simulation: /joint_states (Gazebo). Joints are matched by name."""
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState
    dbs = sorted(glob.glob(os.path.join(bag_dir, "*.db3")))
    if not dbs:
        raise SystemExit(f"no bag found in {bag_dir}: record with sync_record.py (without --no-bag)")
    c = sqlite3.connect(f"file:{dbs[0]}?mode=ro", uri=True)
    tid = {n: i for i, n in c.execute("select id,name from topics")}
    names = [f"joint{i}" for i in range(1, 7)]
    for topic in topics:
        if topic not in tid:
            continue
        rows = c.execute("select timestamp,data from messages where topic_id=? order by timestamp", (tid[topic],)).fetchall()
        t, q = [], []
        for ts, d in rows:
            m = deserialize_message(d, JointState)
            pos = dict(zip(m.name, m.position))
            if all(n in pos for n in names):
                t.append(ts * 1e-9); q.append([pos[n] for n in names])
        if len(t) > 20:
            return speed_from_samples(np.array(t), np.array(q))
    raise SystemExit(f"the bag has no joint data on {' or '.join(topics)}: start the robot stack (sim or real) BEFORE recording")


def speed_from_samples(t, q):
    dt = np.diff(t); ok = dt > 1e-4
    v = np.max(np.abs(np.diff(q, axis=0)), axis=1)[ok] / dt[ok]
    tm = 0.5 * (t[1:] + t[:-1])[ok]
    k = 5
    vp = np.pad(v, k // 2, mode="edge")
    vm = np.median(np.stack([vp[i:i + len(v)] for i in range(k)]), axis=0)
    return tm, vm


def video_energy(video, times, roi=None, width=160, gap=1):
    """Mean absolute difference between frame i and frame i-gap (grey, downscaled), per frame; a larger gap lifts slow motion
    out of the sensor noise. The value describes motion centred between the two frames' timestamps."""
    import cv2
    from collections import deque
    cap = cv2.VideoCapture(video)
    hist, e = deque(maxlen=gap), []
    while True:
        ok, f = cap.read()
        if not ok:
            break
        if roi:
            x, y, w, h = roi; f = f[y:y + h, x:x + w]
        g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        g = cv2.resize(g, (width, max(2, int(g.shape[0] * width / g.shape[1]))), interpolation=cv2.INTER_AREA)
        g = cv2.GaussianBlur(g, (5, 5), 0).astype(np.float32)
        e.append(0.0 if len(hist) < gap else float(np.mean(np.abs(g - hist[0]))))
        hist.append(g)
    cap.release()
    n = min(len(e), len(times))
    t = np.asarray(times[:n], dtype=float)
    t[gap:] = 0.5 * (t[gap:] + t[:-gap])
    return t, np.asarray(e[:n])


def measure_lag(t_vid, e_vid, t_spd, spd, max_lag=1.0, t0=None, t1=None, smooth_s=0.0):
    """Delay L (s) of the video: energy(t) ~ speed(t - L). Returns (L, peak_correlation, curve) with sub-sample refinement."""
    lo = max(t_vid[0], t_spd[0]) + max_lag if t0 is None else t0
    hi = min(t_vid[-1], t_spd[-1]) - max_lag if t1 is None else t1
    if hi - lo < 3:
        raise ValueError("overlap between video and joint data is too short to measure a delay")
    grid = np.arange(lo, hi, 1.0 / GRID_HZ)
    e = np.interp(grid, t_vid, e_vid)
    if smooth_s > 0:   # box-filter the joint speed over the same window the video difference spans
        ug = np.arange(t_spd[0], t_spd[-1], 1.0 / GRID_HZ)
        us = np.interp(ug, t_spd, spd); w = max(1, int(round(smooth_s * GRID_HZ)))
        t_spd, spd = ug, np.convolve(us, np.ones(w) / w, mode="same")
    lags = np.arange(-0.2, max_lag + 1e-9, 1.0 / GRID_HZ)
    corr = []
    for L in lags:
        s = np.interp(grid - L, t_spd, spd)
        if np.std(s) < 1e-9 or np.std(e) < 1e-9:
            corr.append(0.0); continue
        corr.append(float(np.corrcoef(e, s)[0, 1]))
    corr = np.asarray(corr); i = int(np.argmax(corr))
    L = lags[i]
    if 0 < i < len(lags) - 1:                           # parabolic refinement
        y0, y1, y2 = corr[i - 1], corr[i], corr[i + 1]
        d = (y0 - 2 * y1 + y2)
        if abs(d) > 1e-12:
            L += 0.5 * (y0 - y2) / d / GRID_HZ
    return float(L), float(corr[i]), (lags, corr)


# ---------------------------------------------------------------- composing
def read_frames_csv(path):
    return np.array([float(r["t_epoch_s"]) for r in csv.DictReader(open(path))])


def compose(session, result, out, layout="h", height=1080, start=None, end=None):
    wl, sl = result["webcam"]["lag_s"], result["screen"]["lag_s"]
    wt, st = read_frames_csv(f"{session}/webcam/frames.csv"), read_frames_csv(f"{session}/screen/frames.csv")
    # physical time of a frame = its epoch minus that video's delay
    t0 = max(wt[0] - wl, st[0] - sl) if start is None else start
    t1 = min(wt[-1] - wl, st[-1] - sl) if end is None else end
    if t1 - t0 < 1:
        raise ValueError("the two recordings do not overlap")
    ss_w, ss_s = t0 + wl - wt[0], t0 + sl - st[0]       # seek (s) into each file
    dur = t1 - t0
    f = (f"[0:v]scale=-2:{height},fps=30,setpts=PTS-STARTPTS[a];[1:v]scale=-2:{height},fps=30,setpts=PTS-STARTPTS[b];"
         + ("[a][b]hstack=inputs=2" if layout == "h" else "[a][b]vstack=inputs=2") + "[v]")
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-ss", f"{max(ss_w, 0):.3f}", "-t", f"{dur:.3f}", "-i", f"{session}/webcam/video.mp4",
           "-ss", f"{max(ss_s, 0):.3f}", "-t", f"{dur:.3f}", "-i", f"{session}/screen/video.mp4", "-filter_complex", f, "-map", "[v]",
           "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", out]
    subprocess.run(cmd, check=True)
    return {"physical_start_epoch_s": t0, "physical_end_epoch_s": t1, "duration_s": dur, "webcam_seek_s": ss_w, "screen_seek_s": ss_s}


# ---------------------------------------------------------------- main
def parse_roi(s):
    return tuple(int(v) for v in s.split(",")) if s else None


def analyse(session, a):
    t_spd, spd = joint_speed(os.path.join(session, "bag"))
    res = {"session": session, "joint_speed_peak_rad_s": float(spd.max())}
    for name, roi in (("webcam", parse_roi(a.webcam_roi)), ("screen", parse_roi(a.screen_roi))):
        v = f"{session}/{name}/video.mp4"
        if not os.path.exists(v):
            continue
        t = read_frames_csv(f"{session}/{name}/frames.csv")
        tv, e = video_energy(v, t, roi, gap=a.diff_gap)
        fps = (len(t) - 1) / (t[-1] - t[0])
        L, pk, _ = measure_lag(tv, e, t_spd, spd, a.max_lag, a.start, a.end, smooth_s=a.diff_gap / fps)
        res[name] = {"lag_s": round(L, 4), "lag_ms": round(1e3 * L, 1), "peak_correlation": round(pk, 3),
                     "frames": int(len(tv)), "quality": "good" if pk > 0.5 else "weak: move the arm more / set --*-roi"}
    return res


def selftest():
    """Synthetic: a bar whose speed follows a known joint-speed signal; videos delayed by known amounts; recover them."""
    import cv2
    rng = np.random.default_rng(1)
    t = np.arange(0, 60, 0.01)
    spd = np.zeros_like(t)
    for c, w in ((8, 1.5), (15, 2.0), (24, 1.2), (33, 1.8), (41, 1.5), (50, 2.2)):          # arm movement bursts
        spd += np.exp(-0.5 * ((t - c) / (w / 2.5)) ** 2) * (0.8 + 0.4 * rng.random())
    pos = np.cumsum(spd) * 0.01                                                              # integrated speed = bar position
    ok = True
    d = tempfile.mkdtemp()
    for name, fps, lag in (("webcam", 30, 0.113), ("screen", 60, 0.231)):
        n = int(58 * fps); tf = 2.0 + np.arange(n) / fps + rng.normal(0, 0.0015, n).cumsum() * 0.01   # frame epochs (jitter, small drift)
        path = f"{d}/{name}.avi"
        vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), fps, (160, 120))
        xs = np.arange(160)[None, :]
        for ti in tf:
            shift = np.interp(ti - lag, t, pos) * 30.0                                       # px; the video shows the pattern L late
            row = 128 + 90 * np.sin(2 * np.pi * (xs - shift) / 37.0)                         # smooth, sub-pixel exact, never wraps
            img = np.repeat(np.repeat(row[:, :, None], 120, axis=0), 3, axis=2)
            img = np.clip(img + rng.normal(0, 2, img.shape), 0, 255).astype(np.uint8)
            vw.write(img)
        vw.release()
        tv, e = video_energy(path, tf)
        # joint data is sampled at 200 Hz with its own jitter, like the real feedback stream
        ts = np.sort(t[::2] + rng.normal(0, 0.0004, len(t[::2])))
        L, pk, _ = measure_lag(tv, e, ts, np.interp(ts, t, spd), 1.0)
        err = abs(L - lag) * 1e3
        print(f"selftest {name}: true delay {lag * 1e3:.0f} ms, recovered {L * 1e3:.1f} ms, error {err:.1f} ms, peak corr {pk:.2f}")
        ok &= err < 20 and pk > 0.5
    print("selftest", "PASSED" if ok else "FAILED")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--session"); ap.add_argument("--compose"); ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--webcam-roi"); ap.add_argument("--screen-roi")
    ap.add_argument("--max-lag", type=float, default=1.0)
    ap.add_argument("--diff-gap", type=int, default=4, help="compare frames this many steps apart (4 suits slow arm motion; 1 for fast)")
    ap.add_argument("--start", type=float); ap.add_argument("--end", type=float)
    ap.add_argument("--layout", default="h", choices=["h", "v"]); ap.add_argument("--height", type=int, default=1080)
    a = ap.parse_args()
    if a.selftest:
        sys.exit(selftest())
    if not a.session:
        ap.error("--session or --selftest")
    res = analyse(a.session, a)
    if a.compose:
        if "webcam" not in res or "screen" not in res:
            sys.exit("composing needs both webcam/ and screen/ in the session")
        res["compose"] = compose(a.session, res, a.compose, a.layout, a.height, a.start, a.end)
    json.dump(res, open(os.path.join(a.session, "align.json"), "w"), indent=2)
    print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
