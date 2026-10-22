#!/usr/bin/env python3
"""One command that records everything needed for a synced video, on ONE clock (the computer's clock):

  * the dashboard window (screen capture, GPU-encoded with NVENC when available, so it costs almost no CPU)
  * the webcam (webcam_sync_record.py: every frame stamped with the host clock)   [--no-webcam to skip]
  * a ROS bag of the joints, targets and TF (rosbag2 stamps with the same clock)         [--no-bag to skip]
  * the dashboard's SYNC marks (dashboard_config/sync_marks.csv), copied into the session

Every video frame gets an epoch timestamp in <session>/{screen,webcam}/frames.csv, so the three sources line up
without any manual syncing. What no clock can know is each camera's own pipeline delay; tools/video_sync_align.py
measures that from the footage.

  sync_record.py --out ~/piper_agentic_logs/take1            # start; stop with Ctrl+C (or touch <out>/STOP)
  sync_record.py --out DIR --no-webcam                 # simulation take: screen + bag only

While recording: open the dashboard, click Timecode (a millisecond clock in the corner), press SYNC once, then do
your demo. Do not move or resize the dashboard window (its position is read at the start).
Run in an environment with ROS sourced (for the bag) and ffmpeg + xwininfo installed.
"""
import argparse, csv, json, os, re, shutil, signal, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_TOPICS = ["/joint_states_feedback", "/joint_states", "/joint_states_single", "/target_pose_raw", "/target_pose", "/tf",
                  "/piper/gripper_present"]


def find_window(title):
    """(x, y, w, h, id) of the first X11 window whose title contains `title` (Brave: 'PiPER Mission Control - Brave')."""
    out = subprocess.run(["xwininfo", "-root", "-tree"], capture_output=True, text=True).stdout
    for line in out.splitlines():
        if title in line and "(has no name)" not in line:
            m = re.search(r"(0x[0-9a-f]+) .*?\s(\d+)x(\d+)\+(-?\d+)\+(-?\d+)\s+\+(-?\d+)\+(-?\d+)", line)
            if m:   # absolute position = the last pair
                wid, w, h, _, _, ax, ay = m.groups()
                return int(ax), int(ay), int(w), int(h), wid
    return None


def frame_epochs(path):
    """Per-frame presentation timestamps (s) of a video, via ffprobe packets (works on old and new ffprobe), sorted."""
    out = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "packet=pts_time", "-of", "csv=p=0", path],
                         capture_output=True, text=True).stdout.split()
    return sorted(float(x.strip(",")) for x in out if x.strip(",") not in ("N/A", ""))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--window-title", default="PiPER Mission Control", help="part of the dashboard window's title")
    ap.add_argument("--screen-fps", type=int, default=30)
    ap.add_argument("--screen-width", type=int, default=1920, help="scale the capture to this width (keeps aspect)")
    ap.add_argument("--encoder", default="auto", choices=["auto", "nvenc", "x264"])
    ap.add_argument("--display", default=os.environ.get("DISPLAY", ":0"))
    ap.add_argument("--no-screen", action="store_true")
    ap.add_argument("--no-webcam", action="store_true")
    ap.add_argument("--no-bag", action="store_true")
    ap.add_argument("--webcam-device", default="auto", help="auto = the Logitech BRIO colour node")
    ap.add_argument("--webcam-size", default="1920x1080")
    ap.add_argument("--marks", default=os.path.expanduser(os.path.join(os.environ.get("PIPER_WS_ROOT", "~/piper_agentic_ws"), "dashboard_config", "sync_marks.csv")))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    for f in ("STOP",):
        try: os.remove(os.path.join(a.out, f))
        except OSError: pass
    procs, meta = {}, {"started_epoch_s": time.time(), "argv": sys.argv}

    # ---- bag ----
    if not a.no_bag:
        procs["bag"] = subprocess.Popen(["ros2", "bag", "record", "-o", os.path.join(a.out, "bag")] + DEFAULT_TOPICS,
                                        stdout=open(os.path.join(a.out, "bag.log"), "w"), stderr=subprocess.STDOUT)
    # ---- webcam ----
    if not a.no_webcam:
        py = os.path.expanduser(os.environ.get("PIPER_WEBCAM_PYTHON", sys.executable))
        procs["webcam"] = subprocess.Popen([py if os.path.exists(py) else sys.executable, os.path.join(HERE, "webcam_sync_record.py"),
                                            "--out", os.path.join(a.out, "webcam"), "--device", str(a.webcam_device), "--size", a.webcam_size],
                                           stdout=open(os.path.join(a.out, "webcam.log"), "w"), stderr=subprocess.STDOUT)
    # ---- screen ----
    raw = os.path.join(a.out, "screen", "raw.mkv")
    if not a.no_screen:
        os.makedirs(os.path.dirname(raw), exist_ok=True)
        win = find_window(a.window_title)
        if not win:
            for q in procs.values():          # never leave the bag / webcam recorders running after a failed start
                if q.poll() is None: q.send_signal(signal.SIGINT)
            for q in procs.values():
                try: q.wait(15)
                except subprocess.TimeoutExpired: q.kill()
            sys.exit(f'no window with "{a.window_title}" in its title: open the dashboard in the browser first '
                     "(or use --no-screen)")
        x, y, w, h, wid = win
        w, h = w - w % 2, h - h % 2
        sw = a.screen_width - a.screen_width % 2
        sh = int(round(h * sw / w)) // 2 * 2
        nv = a.encoder == "nvenc" or (a.encoder == "auto" and b"h264_nvenc" in subprocess.run(["ffmpeg", "-hide_banner", "-encoders"], capture_output=True).stdout)
        enc = ["-c:v", "h264_nvenc", "-preset", "p4", "-rc", "vbr", "-cq", "23", "-b:v", "0"] if nv else \
              ["-c:v", "libx264", "-preset", "ultrafast", "-crf", "23"]
        cmd = ["ffmpeg", "-y", "-loglevel", "error", "-use_wallclock_as_timestamps", "1", "-f", "x11grab", "-framerate", str(a.screen_fps),
               "-video_size", f"{w}x{h}", "-i", f"{a.display}+{x},{y}", "-vf", f"scale={sw}:{sh}", "-pix_fmt", "yuv420p", *enc,
               "-vsync", "vfr", "-copyts", raw]
        procs["screen"] = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=open(os.path.join(a.out, "screen.log"), "w"))
        meta["screen"] = {"window": a.window_title, "x": x, "y": y, "w": w, "h": h, "out_w": sw, "out_h": sh, "fps": a.screen_fps,
                          "encoder": "h264_nvenc" if nv else "libx264"}
    time.sleep(2.0)
    dead = [k for k, p in procs.items() if p.poll() is not None]
    if dead:
        for p in procs.values():
            if p.poll() is None: p.send_signal(signal.SIGINT)
        sys.exit(f"failed to start: {dead} (see the .log files in {a.out})")
    meta["recording_epoch_s"] = time.time()
    print(f"recording to {a.out}: {', '.join(procs)}\nPress SYNC once on the dashboard, do your demo, then Ctrl+C here (or touch {a.out}/STOP).", flush=True)

    stop = {"v": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(v=True)); signal.signal(signal.SIGTERM, lambda *_: stop.update(v=True))
    while not stop["v"] and not os.path.exists(os.path.join(a.out, "STOP")):
        time.sleep(0.3)
        if any(p.poll() is not None for p in procs.values()):
            print("a recorder exited early:", [k for k, p in procs.items() if p.poll() is not None], flush=True); break
    meta["stopped_epoch_s"] = time.time()

    # ---- stop everything cleanly (SIGINT finalises mp4/mkv/bag) ----
    for k in ("screen", "webcam", "bag"):
        p = procs.get(k)
        if p and p.poll() is None:
            if k == "screen": p.stdin.write(b"q"); p.stdin.flush()   # ffmpeg quits and finalises on 'q'
            else: p.send_signal(signal.SIGINT)
    for k, p in procs.items():
        try: p.wait(30)
        except subprocess.TimeoutExpired: p.kill()

    # ---- screen: per-frame epochs, then a normal mp4 starting at 0 ----
    if not a.no_screen and os.path.exists(raw):
        ts = frame_epochs(raw)
        if ts and ts[0] > 1e9:                       # absolute wall-clock pts survived
            pass
        elif ts:                                     # relative pts: anchor on the recording start (less precise, flagged)
            ts = [meta["recording_epoch_s"] + t for t in ts]; meta["screen"]["epoch_anchor"] = "approximate (python start time)"
        with open(os.path.join(a.out, "screen", "frames.csv"), "w", newline="") as f:
            wr = csv.writer(f); wr.writerow(["frame", "t_epoch_s"]); wr.writerows((i, f"{t:.6f}") for i, t in enumerate(ts))
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", raw, "-c", "copy", os.path.join(a.out, "screen", "video.mp4")])
        meta["screen"]["frames"] = len(ts)
        if len(ts) > 2:
            gaps = sorted(b - a_ for a_, b in zip(ts, ts[1:]))
            meta["screen"]["fps_measured"] = round((len(ts) - 1) / (ts[-1] - ts[0]), 2)
            meta["screen"]["frame_gap_ms_p50_p99_max"] = [round(1e3 * gaps[len(gaps) // 2], 1), round(1e3 * gaps[int(len(gaps) * .99)], 1), round(1e3 * gaps[-1], 1)]
        if os.path.exists(os.path.join(a.out, "screen", "video.mp4")): os.remove(raw)
    # ---- marks ----
    if os.path.exists(a.marks):
        rows = [r for r in csv.DictReader(open(a.marks)) if meta["started_epoch_s"] - 5 <= float(r["t_epoch_s"]) <= meta["stopped_epoch_s"] + 5]
        with open(os.path.join(a.out, "sync_marks.csv"), "w", newline="") as f:
            wr = csv.writer(f); wr.writerow(["n", "t_epoch_s", "label"]); wr.writerows((r["n"], r["t_epoch_s"], r["label"]) for r in rows)
        meta["sync_marks"] = len(rows)
    json.dump(meta, open(os.path.join(a.out, "session.json"), "w"), indent=2)
    print(json.dumps({k: v for k, v in meta.items() if k != "argv"}, indent=2))


if __name__ == "__main__":
    main()
