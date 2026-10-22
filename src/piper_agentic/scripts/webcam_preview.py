#!/usr/bin/env python3
"""Live Logitech webcam feed for the dashboard's "Webcam (Logitech)" panel. Records nothing.

  python3 webcam_preview.py            # then in the dashboard: Customize -> add "Webcam (Logitech)" (or pick the
                                             # "Recording view" layout). Stop with Ctrl+C.

Serves a small MJPEG stream on http://127.0.0.1:8767/stream. Only one program can open the camera at a time, so do not run
this together with tools/sync_record.py / webcam_sync_record.py (those serve the same stream themselves while recording).
"""
import argparse, signal, subprocess, sys, threading, time
import cv2
import http.server, socketserver

ap = argparse.ArgumentParser()
ap.add_argument("--device", default="auto", help="/dev/videoN of the webcam, or auto = the Logitech BRIO's colour node (the numbering changes; its IR node is black-and-white)")
ap.add_argument("--size", default="1280x720"); ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--port", type=int, default=8767); ap.add_argument("--width", type=int, default=960, help="width of the streamed image")
ap.add_argument("--stream-fps", type=int, default=15)
a = ap.parse_args()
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
W, H = map(int, a.size.split("x"))
stop, cv, frame = threading.Event(), threading.Condition(), {"jpg": None, "n": 0}
v4l2 = lambda *c: subprocess.run(["v4l2-ctl", "-d", f"/dev/video{a.device}"] + [x for k in c for x in ("-c", k)], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
v4l2("exposure_dynamic_framerate=0")      # Logitech cameras drop to 15 fps in dim light unless this is off (restored on exit)


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, *x): pass
    def do_GET(self):
        if not self.path.startswith("/stream"):
            self.send_response(404); self.end_headers(); return
        self.send_response(200); self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache"); self.end_headers()
        last = -1
        try:
            while not stop.is_set():
                with cv:
                    cv.wait_for(lambda: frame["n"] != last or stop.is_set(), timeout=2.0); jpg, last = frame["jpg"], frame["n"]
                if jpg: self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True; allow_reuse_address = True


cap = cv2.VideoCapture(a.device, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")); cap.set(cv2.CAP_PROP_FRAME_WIDTH, W); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H); cap.set(cv2.CAP_PROP_FPS, a.fps)
if not cap.isOpened():
    sys.exit(f"cannot open /dev/video{a.device}: is another program (Cheese, the recorder, a browser tab) using the camera?")
try:
    srv = Server(("127.0.0.1", a.port), Handler)
except OSError as e:
    sys.exit(f"port {a.port} is busy ({e}): is the recorder or another preview already running?")
threading.Thread(target=srv.serve_forever, daemon=True).start()
print(f"streaming /dev/video{a.device} at http://127.0.0.1:{a.port}/stream  (Ctrl+C to stop)", flush=True)
last = 0.0
signal.signal(signal.SIGINT, lambda *_: stop.set()); signal.signal(signal.SIGTERM, lambda *_: stop.set())   # also when started from a script
try:
    while not stop.is_set():
        ok, img = cap.read()
        if not ok: continue
        t = time.time()
        if t - last < 1.0 / a.stream_fps: continue
        last = t
        small = cv2.resize(img, (a.width, int(img.shape[0] * a.width / img.shape[1])), interpolation=cv2.INTER_AREA)
        ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with cv: frame["jpg"], frame["n"] = jpg.tobytes(), frame["n"] + 1; cv.notify_all()
except KeyboardInterrupt:
    pass
finally:
    stop.set(); cap.release(); v4l2("exposure_dynamic_framerate=1", "auto_exposure=3"); print("stopped")
