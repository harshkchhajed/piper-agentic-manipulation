#!/usr/bin/env python3
"""Record a webcam with a per-frame host-clock timestamp, for syncing with ROS data (bag, joint states).

Every frame is stamped with time.time() the moment read() returns. rosbag2 and the PiPER driver use the same
system clock, so video and robot data share one clock with no extra hardware. What is NOT known is the
webcam's own pipeline delay (exposure -> USB -> arrival); webcam_sync_align.py measures it from the footage.

  python3 webcam_sync_record.py --out DIR [--device 2] [--size 1920x1080] [--fps 30] [--seconds N] [--lock-exposure]
Stop with Ctrl+C (or create DIR/STOP). Outputs: video.mp4 (H.264, constant frame rate), frames.csv
(frame, t_epoch_s), meta.json. Frame i of video.mp4 is at time frames.csv[i].
"""
import argparse, csv, json, os, queue, signal, subprocess, sys, threading, time
import cv2

stop = threading.Event()

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--device", default="auto", help="/dev/videoN of the webcam, or auto = the Logitech BRIO colour node (numbering changes; its IR node is black-and-white)")
ap.add_argument("--size", default="1920x1080")
ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until Ctrl+C)")
ap.add_argument("--encoder", default="auto", choices=["auto", "nvenc", "x264"], help="auto = GPU (NVENC) if available: far less CPU than x264")
ap.add_argument("--preview-port", type=int, default=8767, help="serve a live MJPEG preview on http://127.0.0.1:PORT/stream (the dashboard's Webcam panel shows it); 0 = off")
ap.add_argument("--preview-width", type=int, default=960)
ap.add_argument("--preview-fps", type=int, default=15)
ap.add_argument("--lock-exposure", action="store_true", help="manual exposure: avoids the auto-exposure frame-rate drops in dim light")
ap.add_argument("--exposure", type=int, default=156, help="exposure_time_absolute (x100 us) with --lock-exposure")
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
def find_webcam(name="BRIO"):
    """/dev/videoN of the colour capture node of the camera whose name contains `name`. The numbering changes after a reboot or
    replug, and a BRIO also exposes an infrared node (format GREY: black-and-white, flickers), which must not be picked."""
    import re
    out = subprocess.run(["v4l2-ctl", "--list-devices"], capture_output=True, text=True).stdout
    block = None
    for line in out.splitlines():
        if line and not line.startswith(("\t", " ")):
            block = name.lower() in line.lower()
        elif block and "/dev/video" in line:
            n = int(re.search(r"/dev/video(\d+)", line).group(1))
            fm = subprocess.run(["v4l2-ctl", "-d", f"/dev/video{n}", "--list-formats"], capture_output=True, text=True).stdout
            if "MJPG" in fm or "YUYV" in fm or "NV12" in fm:
                return n
    return None

a.device = find_webcam() if a.device == "auto" else int(a.device)
if a.device is None:
    sys.exit("no Logitech BRIO colour camera found (v4l2-ctl --list-devices)")
print(f"webcam: /dev/video{a.device}", flush=True)

# ---- live preview: one MJPEG stream on localhost, so the dashboard can show the webcam (only one program can open the camera) ----
import http.server, socketserver
_pv = {"jpg": None, "n": 0}
_pv_cv = threading.Condition()


class _PreviewHandler(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a): pass

    def do_GET(self):
        if not self.path.startswith("/stream"):
            self.send_response(404); self.end_headers(); return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache"); self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        last = -1
        try:
            while not stop.is_set():
                with _pv_cv:
                    _pv_cv.wait_for(lambda: _pv["n"] != last or stop.is_set(), timeout=2.0)
                    jpg, last = _pv["jpg"], _pv["n"]
                if jpg is None: continue
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass


class _PreviewServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


W, H = map(int, a.size.lower().split("x"))

def v4l2(*ctrls):
    subprocess.run(["v4l2-ctl", "-d", f"/dev/video{a.device}"] + [x for c in ctrls for x in ("-c", c)],
                   check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

# Logitech cameras drop to 15 fps in dim light unless dynamic frame rate is off (restored at the end)
v4l2("exposure_dynamic_framerate=0")
if a.lock_exposure:
    v4l2("auto_exposure=1", f"exposure_time_absolute={a.exposure}")
cap = cv2.VideoCapture(a.device, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, W); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H); cap.set(cv2.CAP_PROP_FPS, a.fps)
# (no BUFFERSIZE override: it limited the BRIO to 15 fps)
if not cap.isOpened():
    sys.exit(f"cannot open /dev/video{a.device}")
W, H = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
for _ in range(10):   # let the sensor settle
    cap.read()

nv = a.encoder == "nvenc" or (a.encoder == "auto" and b"h264_nvenc" in subprocess.run(["ffmpeg", "-hide_banner", "-encoders"], capture_output=True).stdout)
enc = ["-c:v", "h264_nvenc", "-preset", "p4", "-rc", "vbr", "-cq", "19", "-b:v", "0"] if nv else ["-c:v", "libx264", "-preset", "veryfast", "-crf", "18"]
ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}",
                       "-framerate", str(a.fps), "-i", "-", *enc, "-pix_fmt", "yuv420p", os.path.join(a.out, "video.mp4")], stdin=subprocess.PIPE)
q = queue.Queue(maxsize=240)
signal.signal(signal.SIGINT, lambda *_: stop.set()); signal.signal(signal.SIGTERM, lambda *_: stop.set())

def writer():
    while True:
        item = q.get()
        if item is None:
            break
        ff.stdin.write(item.tobytes())
    ff.stdin.close()
wt = threading.Thread(target=writer); wt.start()

if a.preview_port:
    try:
        _srv = _PreviewServer(("127.0.0.1", a.preview_port), _PreviewHandler)
        threading.Thread(target=_srv.serve_forever, daemon=True).start()
    except OSError as e:
        print(f"preview not started on port {a.preview_port}: {e}", file=sys.stderr); a.preview_port = 0
last_pv = 0.0
times, dropped = [], 0
t_start = time.time()
while not stop.is_set():
    ok, frame = cap.read()
    t = time.time()                       # arrival time of this frame
    if not ok:
        continue
    try:
        q.put_nowait(frame)
    except queue.Full:
        dropped += 1                      # encoder too slow: the frame is lost (listed in meta.json)
        continue
    times.append(t)
    if a.preview_port and t - last_pv >= 1.0 / a.preview_fps:       # downscaled JPEG for the dashboard (cheap: ~5 ms)
        last_pv = t
        small = cv2.resize(frame, (a.preview_width, int(H * a.preview_width / W)), interpolation=cv2.INTER_AREA)
        ok2, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok2:
            with _pv_cv:
                _pv["jpg"], _pv["n"] = jpg.tobytes(), _pv["n"] + 1; _pv_cv.notify_all()
    if a.seconds and t - t_start >= a.seconds or os.path.exists(os.path.join(a.out, "STOP")):
        break
q.put(None); wt.join(); ff.wait(); cap.release()
v4l2("exposure_dynamic_framerate=1", "auto_exposure=3")   # back to the camera defaults

with open(os.path.join(a.out, "frames.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["frame", "t_epoch_s"]); w.writerows((i, f"{t:.6f}") for i, t in enumerate(times))
gaps = sorted(b - a_ for a_, b in zip(times, times[1:]))
meta = {"device": a.device, "size": [W, H], "fps_requested": a.fps, "frames": len(times), "dropped_frames": dropped,
        "t_first_epoch_s": times[0] if times else None, "t_last_epoch_s": times[-1] if times else None,
        "fps_measured": round((len(times) - 1) / (times[-1] - times[0]), 3) if len(times) > 1 else None,
        "frame_gap_ms_p50_p99_max": [round(1e3 * gaps[len(gaps) // 2], 1), round(1e3 * gaps[int(len(gaps) * .99)], 1), round(1e3 * gaps[-1], 1)] if gaps else None,
        "encoder": "h264_nvenc" if nv else "libx264", "exposure_locked": a.lock_exposure, "clock": "time.time() (CLOCK_REALTIME), same as rosbag2 and the driver"}
json.dump(meta, open(os.path.join(a.out, "meta.json"), "w"), indent=2)
print(json.dumps(meta, indent=2))
