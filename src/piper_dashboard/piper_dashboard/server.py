"""PiPER dashboard backend: serves the UI, runs the ROS stack, records/replays, computes ITV.

Run:  ros2 run piper_dashboard dashboard [--port 8080] [--lan] [--data-root ~/eval/piper/userstudy]
Open: http://localhost:8080  (with --lan: the printed http://<this-pc>:8080/?token=... link)
"""
import argparse
import asyncio
import glob
import json
import math
import os
import re
import secrets
import socket
import subprocess
import threading
import time

import aiohttp
from aiohttp import web, WSMsgType
from ament_index_python.packages import get_package_share_directory

from .procs import ProcessManager
from .ros_io import Replayer, RosThread
from .trajectory import compute_itv, load_trajectory, next_free

# Capture sources that cannot run together (both want port 8765)
CAPTURE = {"arpose": ["arpose"], "arcv": ["arcv_cam", "arcv_bridge"]}
SAFE_NAME = re.compile(r"^[A-Za-z0-9_][A-Za-z0-9_.-]*$")  # no leading '.', so no '..' / hidden dirs
ARCV_VIDEO = "ws://127.0.0.1:8766"
ARCV_KEYS = set("cwhfat0123456")  # keys the dashboard may send to AR-CV (no 'q' quit, no 'e' fault sim)
TOKEN_COOKIE = "piper_dash_token"
LAYOUT_SCHEMA = 1
LAYOUT_COLS, LAYOUT_ROWS_MAX = 12, 48


def validate_layout(obj, stamp=True):
    """Normalise a dashboard layout; raise ValueError if unusable. Unknown panel ids are kept out by the UI,
    here we only enforce shape and bounds so a bad file can never break the page."""
    if not isinstance(obj, dict) or obj.get("schema") != LAYOUT_SCHEMA:
        raise ValueError(f"layout must be an object with schema {LAYOUT_SCHEMA}")
    panels, seen = [], set()
    for p in obj.get("panels", [])[:40]:
        if not isinstance(p, dict):
            continue
        pid = p.get("id")
        if not isinstance(pid, str) or not re.fullmatch(r"[a-z0-9_]{1,32}", pid) or pid in seen:
            continue
        try:
            x, y, w, h = (int(p[k]) for k in ("x", "y", "w", "h"))
        except (KeyError, TypeError, ValueError):
            continue
        w = max(1, min(w, LAYOUT_COLS))
        x = max(0, min(x, LAYOUT_COLS - w))
        h = max(1, min(h, LAYOUT_ROWS_MAX))
        y = max(0, min(y, LAYOUT_ROWS_MAX))
        panels.append({"id": pid, "x": x, "y": y, "w": w, "h": h})
        seen.add(pid)
    if not panels:
        raise ValueError("layout has no panels")
    name = " ".join(str(obj.get("name") or "").split())[:64] or "My layout"
    saved_at = time.strftime("%Y-%m-%dT%H:%M:%S") if stamp else str(obj.get("saved_at") or "")[:32]
    return {"schema": LAYOUT_SCHEMA, "name": name, "saved_at": saved_at, "panels": panels}


MAX_LAYOUTS = 20


class SlowdownDetector:
    """Spots the laptop's periodic CPU clock collapse (busy clock ~400 MHz instead of ~3 GHz, for ~25-35 s). Fed with the time
    a fixed small computation took; the baseline is the fastest recent time, so the verdict needs no calibration.
    throttled <=> the median of the last 3 timings is more than `factor` x the baseline."""

    def __init__(self, factor=3.0, history=300):
        self.factor, self.history, self.dts = factor, history, []

    def feed(self, dt):
        self.dts = (self.dts + [dt])[-self.history:]

    def slowdown(self):
        if len(self.dts) < 5:
            return 1.0
        last = sorted(self.dts[-3:])[1]
        return round(last / max(min(self.dts), 1e-6), 2)

    def throttled(self):
        return self.slowdown() > self.factor


class CpuProbe(threading.Thread):
    """Times a fixed ~5 ms computation once a second (negligible load) and feeds a SlowdownDetector."""

    def __init__(self):
        super().__init__(daemon=True)
        self.det = SlowdownDetector()

    def run(self):
        while True:
            t = time.perf_counter()
            x = 0
            for i in range(60000):
                x += i * i
            self.det.feed(time.perf_counter() - t)
            time.sleep(1.0)

    def status(self):
        return {"slowdown": self.det.slowdown(), "throttled": self.det.throttled()}


def append_sync_mark(path, t, label=""):
    """Append one SYNC mark: n, epoch seconds (the same clock as the ROS bag, the driver and tools/sync_record.py), label.
    Returns the mark's number (1-based)."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    n = 1
    if os.path.exists(path):
        with open(path) as f:
            n = sum(1 for _ in f)  # header line + k marks -> the next mark is k + 1
    with open(path, "a") as f:
        if n == 1:
            f.write("n,t_epoch_s,label\n")
        f.write(f"{n},{t:.6f},{str(label).replace(',', ' ').replace(chr(10), ' ')}\n")
    return n


def read_layouts(path, legacy_path=None):
    """Saved layouts, in file order. A missing layouts file falls back to the single-layout file of older
    versions (migrated on the next save). Raises ValueError/OSError if the file exists but is unreadable."""
    try:
        with open(path) as f:
            raw = json.load(f)
        items = raw.get("layouts") if isinstance(raw, dict) else None
        if not isinstance(items, list):
            raise ValueError('layouts file must look like {"layouts": [...]}')
    except FileNotFoundError:
        items = []
        if legacy_path and os.path.exists(legacy_path):
            try:
                with open(legacy_path) as f:
                    items = [json.load(f)]
            except (OSError, ValueError):
                items = []
    out, seen = [], set()
    for it in items:
        try:
            lay = validate_layout(it, stamp=False)
        except ValueError:
            continue
        if lay["name"].casefold() not in seen:  # names are unique, case-insensitively
            seen.add(lay["name"].casefold())
            out.append(lay)
    return out[:MAX_LAYOUTS]


def write_layouts(path, layouts):
    """Atomic write; the previous file is kept as .bak."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump({"layouts": layouts}, f, indent=2)
    if os.path.exists(path):
        os.replace(path, path + ".bak")
    os.replace(tmp, path)


def upsert_layout(layouts, layout):
    """Replace the layout with the same name (case-insensitive) in place, else append. Returns the new list."""
    key = layout["name"].casefold()
    out = [layout if l["name"].casefold() == key else l for l in layouts]
    if not any(l["name"].casefold() == key for l in layouts):
        if len(layouts) >= MAX_LAYOUTS:
            raise ValueError(f"at most {MAX_LAYOUTS} layouts; delete one first")
        out.append(layout)
    return out


def port_open(port, host="127.0.0.1"):
    with socket.socket() as s:
        s.settimeout(0.2)
        return s.connect_ex((host, port)) == 0


def can_state(iface):
    try:
        out = subprocess.run(["ip", "-br", "link", "show", iface], capture_output=True, text=True, timeout=2)
    except Exception:
        return "unknown"
    if out.returncode != 0:
        return "missing"
    return "up" if " UP " in f" {out.stdout} " else "down"


def stale_processes(pm):
    """Gazebo processes not owned by us (left over from other terminals) break sim relaunches."""
    if pm.running("sim"):
        return []
    out = subprocess.run(["pgrep", "-a", "-x", "gzserver|gzclient"], capture_output=True, text=True)
    return [l for l in out.stdout.splitlines() if l.strip()]


def _json_safe(o):
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if isinstance(o, dict):
        return {k: _json_safe(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_json_safe(v) for v in o]
    return o


def dumps(msg):
    """Strict JSON (browsers reject NaN); sanitize only when needed."""
    try:
        return json.dumps(msg, allow_nan=False)
    except ValueError:
        return json.dumps(_json_safe(msg), allow_nan=False)


class Client:
    """One browser connection with a bounded outbox; a slow client drops state frames, not memory."""

    def __init__(self, ws):
        self.ws = ws
        self.queue = asyncio.Queue(maxsize=200)
        self.task = asyncio.ensure_future(self._writer())

    def send(self, data, droppable=False):
        if self.queue.full():
            if droppable:
                return
            try:
                self.queue.get_nowait()  # make room for important messages
            except asyncio.QueueEmpty:
                pass
        self.queue.put_nowait(data)

    async def _writer(self):
        try:
            while not self.ws.closed:
                data = await self.queue.get()
                await self.ws.send_str(data)
        except (asyncio.CancelledError, Exception):  # closed / reset sockets: the client is gone
            pass

    def close(self):
        self.task.cancel()


class Dashboard:
    def __init__(self, args):
        self.args = args
        self.clients = {}  # ws -> Client
        self.loop = None
        self.mode = "sim"
        self.itv_last = None
        self.busy = set()  # long actions in flight (stack start etc.)
        self.stack_task = None
        self.homing = False
        self.sys_cache = (0.0, "unknown", [])  # (time, can state, stale procs); subprocess calls are slow

        ws_root = os.path.expanduser(args.ws_root)
        setup = (f"source /opt/ros/humble/setup.bash && source {ws_root}/install/setup.bash")
        self.cpu_probe = CpuProbe()
        self.cpu_probe.start()
        self.pm = ProcessManager(self._on_line, registry_key=args.port)
        self.pm.add("sim", "ros2 launch piper_gazebo piper_gazebo.launch.py gui:=false", ws_root, setup)
        self.pm.add("real", lambda can="can0", **_: f"ros2 launch piper start_single_piper.launch.py can_port:={can}",
                    ws_root, setup)
        self.pm.add("ik", lambda mode="sim", **_: f"ros2 launch piper_ik_to_controller piper_ik_position.launch.py mode:={mode}",
                    ws_root, setup)
        self.pm.add("arpose", "ros2 run piper_teleop_bridge websocket_bridge_4", ws_root, setup)
        arcv_dir = os.path.expanduser(args.arcv_dir)
        arcv_py = args.arcv_python
        if arcv_py == "auto":  # the AR-CV venv has the CUDA OpenCV + pyrealsense2 2.50 the L515 needs
            venv_py = os.path.join(arcv_dir, "venv", "bin", "python")
            arcv_py = venv_py if os.path.exists(venv_py) else "python3"
        self.arcv_engine = "fast"

        def arcv_cmd(engine="fast", **_):
            # fast: GPU hand tracking + hand gate + re-acquisition ramp (final_lowlat.py); no OpenCV window, the feed is on the dashboard.
            # orig: --legacy restores the original behaviour of every change (CPU tracker, old loop) as a one-click rollback.
            base = f"{arcv_py} final_lowlat.py --no-window"
            mode = "--legacy" if engine == "orig" else "--tracker tasks-gpu --gate --reacq-ramp 0.3"
            return f"{base} {mode} {args.arcv_extra}".strip()

        self.pm.add("arcv_cam", arcv_cmd, arcv_dir, setup)
        self.pm.add("arcv_bridge", "ros2 run piper_teleop_bridge websocket_bridge_3", ws_root, setup)

        self.ros = RosThread()
        self.node = self.ros.node
        self.replayer = Replayer(self.node, self._notify_threadsafe)

    # ---------- messaging ----------
    def _send_all(self, msg, droppable=False):
        data = dumps(msg)
        for c in list(self.clients.values()):
            c.send(data, droppable)

    def _on_line(self, service, line):
        self._send_all({"type": "log", "service": service, "line": line}, droppable=True)

    def _notify_threadsafe(self, kind, payload):
        if kind == "itv":
            self.itv_last = payload
        elif kind == "itv_reset":
            self.itv_last = None  # a new batch: never show the previous batch's result as current
        self.loop.call_soon_threadsafe(self._send_all, {"type": kind, **payload})

    def toast(self, msg, level="info"):
        self._send_all({"type": "toast", "level": level, "msg": msg})

    def state(self):
        running = {n: s.running for n, s in self.pm.services.items()}
        robot = "sim" if running["sim"] else "real" if running["real"] else "offline"
        capture = next((k for k, v in CAPTURE.items() if any(running[s] for s in v)), None)
        return {
            "type": "state",
            "services": self.pm.status(),
            "robot": robot,
            "mode": self.mode,
            "cpu": self.cpu_probe.status(),
            "capture": capture,
            "busy": sorted(self.busy),
            "replay": dict(self.replayer.state),
            "can": self.sys_cache[1],
            "stale": self.sys_cache[2],
            "host": self.args.public_host,
            "lan": self.args.lan,
            "pipeline": self.pipeline_health() if self.pm.running("ik") else None,
            "data_root": self.args.data_root,
            "arcv_engine": self.arcv_engine,
            **self.node.snapshot(robot if robot != "offline" else None),
        }

    async def state_loop(self):
        while True:
            await asyncio.sleep(0.05)  # 20 Hz: the 3D view mirrors the arm from these snapshots
            try:
                if time.time() - self.sys_cache[0] > 2.0:
                    can, stale = await self.loop.run_in_executor(
                        None, lambda: (can_state(self.args.can_port), stale_processes(self.pm)))
                    self.sys_cache = (time.time(), can, stale)
                if self.clients:
                    self._send_all(self.state(), droppable=True)
            except Exception as e:  # never let the UI feed die silently
                print(f"[dashboard] state loop error: {e!r}")

    # ---------- actions ----------
    async def wait_for(self, cond, timeout, what, alive=()):
        end = time.time() + timeout
        while time.time() < end:
            if cond():
                return True
            dead = [s for s in alive if not self.pm.running(s)]
            if dead:
                raise RuntimeError(f"{dead[0]} exited while waiting for {what} - see its log")
            await asyncio.sleep(0.5)
        raise RuntimeError(f"timed out after {timeout:.0f}s waiting for {what}")

    async def stack_start(self, mode):
        if mode not in ("sim", "real"):
            raise RuntimeError(f"unknown mode {mode}")
        if self.pm.running("sim") or self.pm.running("real"):
            raise RuntimeError("robot stack already running; stop it first")
        if mode == "sim":
            if stale_processes(self.pm):
                raise RuntimeError("stale Gazebo processes running (see warning banner); kill them first")
        elif can_state(self.args.can_port) != "up":
            raise RuntimeError(f"{self.args.can_port} is not up. Run in a terminal: "
                               f"bash {os.path.expanduser(self.args.ws_root)}/can_activate.sh {self.args.can_port} 1000000")
        self.mode = mode
        self.node.reset_tf()  # sim time restarts at 0; old stamps would block new TF
        if mode == "sim":
            await self.pm["sim"].start()
            # JTC creates its command subscriber when configured; activation follows immediately
            await self.wait_for(lambda: self.node.count_subscribers("/arm_controller/joint_trajectory") > 0,
                                90, "Gazebo arm_controller", alive=["sim"])
            await asyncio.sleep(2.0)
        else:
            await self.pm["real"].start(can=self.args.can_port)
            await self.wait_for(lambda: self.node.count_publishers("/joint_states_feedback") > 0,
                                20, "piper driver", alive=["real"])
            await asyncio.sleep(2.0)
            if not self.pm.running("real"):
                raise RuntimeError("piper driver exited (CAN / enable failure) - see its log")
        await self.pm["ik"].start(mode=mode)
        await self.wait_for(lambda: self.node.count_publishers("/target_pose") > 0, 20, "pose filter / IK",
                            alive=["ik", mode])
        self.toast(f"{mode.upper()} stack ready", "ok")

    async def cancel_stack_start(self):
        t = self.stack_task
        if t and not t.done():
            t.cancel()
            try:
                await t
            except (asyncio.CancelledError, Exception):
                pass

    async def stack_stop(self):
        await self.cancel_stack_start()
        if self.replayer.active:
            self.replayer.stop()
        await self.pm["ik"].stop()
        await asyncio.gather(self.pm["sim"].stop(), self.pm["real"].stop())
        self.node.reset_tf()
        self.toast("Robot stack stopped")

    async def capture_start(self, source, engine="fast"):
        if engine not in ("fast", "orig"):
            raise RuntimeError(f"unknown AR-CV engine {engine}")
        if source not in CAPTURE:
            raise RuntimeError(f"unknown capture source {source}")
        if self.replayer.active:
            raise RuntimeError("replay in progress")
        other = [s for k, v in CAPTURE.items() if k != source for s in v]
        await asyncio.gather(*(self.pm[s].stop() for s in other))
        if port_open(8765) and not any(self.pm.running(s) for s in CAPTURE[source]):
            raise RuntimeError("port 8765 is already in use by another program (old bridge / AR-CV?)")
        self.arcv_engine = engine
        for s in CAPTURE[source]:
            if s == "arcv_cam":
                await self.pm[s].start(engine=engine)
            else:
                await self.pm[s].start()
        self.toast(f"Capture started: {'ARPose app' if source == 'arpose' else 'AR-CV (L515 + IMU), ' + ('low-latency GPU engine' if engine == 'fast' else 'original engine')}", "ok")

    async def capture_stop(self):
        await asyncio.gather(*(self.pm[s].stop() for v in CAPTURE.values() for s in v))

    def user_dir(self, user):
        if not user or not SAFE_NAME.match(user):
            raise RuntimeError("user id must start with a letter/digit/_ and use only letters, digits, _ . -")
        return os.path.join(self.args.data_root, user)

    def rec_start(self, user, prefix):
        if self.replayer.active:
            raise RuntimeError("replay in progress")
        if not prefix or not SAFE_NAME.match(prefix):
            raise RuntimeError("prefix may only contain letters, digits, _ . -")
        if self.node.recorder.active:
            raise RuntimeError("already recording")
        path = next_free(self.user_dir(user), prefix)
        if not self.node.ee_sample():
            self.toast("No end-effector TF yet: actual pose columns will be empty", "warn")
        self.node.recorder.start(path)
        self.node.record_topic = True
        self.node.trigger(f"START:{prefix.upper()}")
        self.toast(f"Recording to {os.path.basename(path)}", "ok")

    def rec_stop(self):
        if not self.node.record_topic:
            return  # the replay owns the recorder; never close its run from here
        self.node.record_topic = False
        try:
            path, n = self.node.recorder.stop()
        except OSError as e:
            self.node.record_topic = True  # rows kept; user can retry Stop & save
            raise RuntimeError(f"could not save recording ({e}); data kept, try again")
        self.node.trigger("STOP")
        if path:
            self.toast(f"Saved {os.path.basename(path)} ({n} rows)", "ok")
        else:
            self.toast("Nothing recorded (no /target_pose_raw messages)", "warn")

    def _within(self, base, rel):
        p = os.path.realpath(os.path.join(base, rel or ""))
        if not p.startswith(os.path.realpath(base) + os.sep):
            raise RuntimeError("path outside the user folder")
        return p

    def pipeline_health(self):
        """None if the command chain is alive, else what is missing. Uses the ROS graph, because a
        launch file keeps running when one of its nodes dies."""
        if not (self.pm.running("sim") or self.pm.running("real")):
            return "robot stack stopped"
        if not self.pm.running("ik"):
            return "filter/IK stopped"
        for name in ("sim", "real", "ik"):
            dead = self.pm[name].dead_children
            if self.pm.running(name) and dead:
                return f"{', '.join(dead)} died (inside the {name} launch)"
        g = self.node
        if g.count_publishers("/target_pose") == 0:
            return "pose filter node is not running"
        # the dashboard itself subscribes to /target_pose (chart), so count everyone else
        if not [i for i in g.get_subscriptions_info_by_topic("/target_pose") if i.node_name != g.get_name()]:
            return "IK node is not running"
        if self.pm.running("sim") and g.count_subscribers("/arm_controller/joint_trajectory") == 0:
            return "Gazebo arm_controller is not running"
        if self.pm.running("real") and g.count_publishers("/joint_states_feedback") == 0:
            return "piper driver is not running"
        return None

    replay_health = pipeline_health

    async def replay_start(self, user, rel, repeat, interval_s, settle_s):
        if self.replayer.active:
            raise RuntimeError("replay already running")
        if self.node.recorder.active:
            raise RuntimeError("stop the recording first")
        if self.replay_health():
            raise RuntimeError("start the SIM or REAL stack first")
        capture = [s for v in CAPTURE.values() for s in v if self.pm.running(s)]
        if capture:
            raise RuntimeError("stop capture first (it also publishes /target_pose_raw)")
        udir = self.user_dir(user)
        if isinstance(rel, str) and rel.startswith("dataset/"):  # shared dataset, outside the user folder
            path = self._within(self.args.dataset_root, rel[len("dataset/"):])
        else:
            path = self._within(udir, rel)
        if not os.path.isfile(path):
            raise RuntimeError(f"file not found: {rel}")
        try:
            repeat = max(1, min(int(repeat), 50))
            interval_s, settle_s = max(0.0, float(interval_s)), max(1.0, float(settle_s))
        except (TypeError, ValueError):
            raise RuntimeError("repeat / pause / settle must be numbers")
        traj = await self.loop.run_in_executor(None, load_trajectory, path)
        stem = os.path.splitext(os.path.basename(path))[0]
        if rel.startswith("dataset/"):
            stem = "dataset_" + stem
        out_dir = os.path.join(udir, "replays", f"{stem}_{time.strftime('%Y%m%d_%H%M%S')}")
        n = 2
        while os.path.exists(out_dir):
            out_dir = f"{out_dir.rsplit('~', 1)[0]}~{n}"
            n += 1
        os.makedirs(out_dir)
        with open(os.path.join(out_dir, "source.json"), "w") as f:  # provenance for later analysis
            json.dump({"source": rel, "robot": "sim" if self.pm.running("sim") else "real",
                       "repeat": repeat, "interval_s": interval_s, "settle_s": settle_s,
                       "points": len(traj), "duration_s": round(traj[-1][0], 3),
                       "started": time.strftime("%Y-%m-%dT%H:%M:%S")}, f, indent=2)
        self.replayer.start(traj, out_dir, repeat, interval_s, settle_s, rel, health=self.replay_health)
        self.toast(f"Replaying {rel}: {len(traj)} pts, {traj[-1][0]:.1f}s x {repeat}", "ok")

    # Safe start / end pose = the all-joints-zero rest pose (FK of the URDF), base_link, x y z / qx qy qz qw.
    # (0.06, 0, 0.20) with the default orientation is just outside the joint2 / joint3 limits.
    HOME_POSE = ((0.0561, 0.0, 0.2132), (0.0, 0.676, 0.0, 0.737))

    async def home(self):
        if self.replayer.active:
            raise RuntimeError("a replay or home move is already running")
        if self.node.recorder.active:
            raise RuntimeError("stop the recording first")
        if self.replay_health():
            raise RuntimeError("start the SIM or REAL stack first")
        capture = [s for v in CAPTURE.values() for s in v if self.pm.running(s)]
        if capture:
            raise RuntimeError("stop capture first (it also publishes /target_pose_raw)")
        if self.mode == "real":
            return await self.home_joint()
        p, q = self.HOME_POSE
        n = math.sqrt(sum(v * v for v in q))
        secs, dist_mm, ang = self.replayer.start_home(p, tuple(v / n for v in q), health=self.replay_health)
        self.toast(f"Moving to home pose: {dist_mm} mm, {ang}° over {secs} s", "ok")

    HOME_JOINT_SPEED = 10  # % of the driver's MOVE J speed (same as the `po3` alias)

    async def home_joint(self):
        """Real arm: all joints to 0 in joint space. The Cartesian home can leave J4/J6 twisted at
        +-90 deg (same tool pose). The IK streams /joint_states at 100 Hz and would fight the command,
        so it is stopped for the move and restarted from the measured pose."""
        if self.homing:
            raise RuntimeError("home move already running")
        self.homing = True
        try:
            await self.pm["ik"].stop()
            self.toast(f"Homing: all joints to 0 at {self.HOME_JOINT_SPEED}% speed", "ok")
            t0, done = time.time(), None
            while time.time() - t0 < 45:
                self.node.publish_joint_home(self.HOME_JOINT_SPEED)
                await asyncio.sleep(0.2)
                _, vals = self.node.joint_state("real")
                if vals and all(abs(vals[f"joint{i}"]) < math.radians(1.0) for i in range(1, 7)):
                    done = done or time.time()
                    if time.time() - done > 1.0:
                        break
            if done:
                self.toast("At home pose (all joints 0)", "ok")
            else:
                self.toast("Home did not reach 0 within 45 s", "error")
        finally:
            try:
                await self.pm["ik"].start(mode="real")
                await self.wait_for(lambda: self.node.count_publishers("/target_pose") > 0, 20,
                                    "pose filter / IK", alive=["ik", "real"])
            finally:
                self.homing = False

    def list_files(self, user):
        udir = self.user_dir(user)
        files, batches = [], []
        if os.path.isdir(udir):
            for root, dirs, names in os.walk(udir):
                rel_root = os.path.relpath(root, udir)
                parts = rel_root.split(os.sep)
                if parts[0] == "replays":
                    if "itv_summary.json" in names:
                        batches.append(rel_root)
                    continue
                dirs[:] = [d for d in dirs if not d.startswith(".")]
                for n in names:
                    if n.endswith(".csv"):
                        p = os.path.join(root, n)
                        files.append({"path": os.path.normpath(os.path.join(rel_root, n)),
                                      "size": os.path.getsize(p), "mtime": os.path.getmtime(p)})
        files.sort(key=lambda f: -f["mtime"])
        batches.sort(reverse=True)
        return {"type": "files", "user": user, "files": files, "batches": batches, "dataset": self.list_dataset()}

    def list_dataset(self):
        """CSV trajectories under <ws>/Dataset (samples + whatever full dataset the user pasted there)."""
        root, out = self.args.dataset_root, []
        if os.path.isdir(root):
            for dirpath, dirs, names in os.walk(root):
                dirs[:] = sorted(d for d in dirs if not d.startswith("."))
                for n in sorted(names):
                    if n.lower().endswith(".csv"):
                        p = os.path.join(dirpath, n)
                        out.append({"path": "dataset/" + os.path.relpath(p, root), "size": os.path.getsize(p)})
                        if len(out) >= 2000:
                            return out
        return out

    def load_batch(self, user, rel):
        udir = self.user_dir(user)
        p = os.path.join(self._within(os.path.join(udir, "replays"), os.path.relpath(rel or "", "replays")),
                         "itv_summary.json")
        with open(p) as f:
            res = json.load(f)
        d = os.path.dirname(p)
        if "time_free" not in res:
            # batch from before time-free metrics existed: compute them (the saved file is left as is)
            runs = sorted(glob.glob(os.path.join(d, "robot_*.csv")),
                          key=lambda f: int(re.findall(r"robot_(\d+)\.csv$", f)[0]))
            try:
                res = compute_itv(runs, d, write_files=False)
            except Exception:
                pass  # show what was saved
        res.update(out_dir=d, live=False)
        return res

    async def stop_all(self):
        await self.cancel_stack_start()
        self.replayer.stop()
        self.rec_stop()
        await self.pm.stop_all()
        self.node.reset_tf()
        self.toast("All processes stopped", "warn")

    async def kill_stale(self):
        if self.pm.running("sim"):
            raise RuntimeError("the dashboard's own Gazebo is running; use Stop stack")
        await self.loop.run_in_executor(None, lambda: subprocess.run(["pkill", "-INT", "-x", "gzserver|gzclient"]))
        await asyncio.sleep(3)
        await self.loop.run_in_executor(None, lambda: subprocess.run(["pkill", "-KILL", "-x", "gzserver|gzclient"]))
        self.toast("Stale Gazebo processes killed", "warn")

    async def handle(self, client, msg):
        if not isinstance(msg, dict) or not isinstance(msg.get("cmd"), str):
            return
        cmd = msg["cmd"]
        long_cmds = {"stack_start", "stack_stop", "capture_start", "capture_stop", "stop_all", "kill_stale"}
        if cmd in long_cmds:
            if cmd in self.busy:
                return
            self.busy.add(cmd)
        try:
            if cmd == "ping":  # the 3D view's latency flag measures the browser<->server round trip
                client.send(dumps({"type": "pong", "t": msg.get("t")}))
            elif cmd == "sync_mark":  # visible flash + timecode on every open dashboard, logged for tools/video_sync_align.py
                t = time.time()
                label = str(msg.get("label") or "")[:40]
                n = append_sync_mark(self.args.sync_marks_path, t, label)
                self._send_all({"type": "sync", "t": t, "n": n, "label": label})
            elif cmd == "stack_start":
                self.stack_task = asyncio.ensure_future(self.stack_start(msg.get("mode", "sim")))
                try:
                    await self.stack_task
                except asyncio.CancelledError:
                    self.toast("Stack start cancelled", "warn")
            elif cmd == "stack_stop":
                await self.stack_stop()
            elif cmd == "capture_start":
                await self.capture_start(msg.get("source"), msg.get("engine", "fast"))
            elif cmd == "capture_stop":
                await self.capture_stop()
            elif cmd == "rec_start":
                self.rec_start(msg.get("user"), msg.get("prefix", "human"))
            elif cmd == "rec_stop":
                self.rec_stop()
            elif cmd == "replay_start":
                await self.replay_start(msg.get("user"), msg.get("file"), msg.get("repeat", 5),
                                        msg.get("interval", 5), msg.get("settle", 5))
            elif cmd == "home":
                await self.home()
            elif cmd == "replay_stop":
                self.replayer.stop()
            elif cmd == "files":
                client.send(dumps(self.list_files(msg.get("user"))))
            elif cmd == "batch":
                res = await self.loop.run_in_executor(None, self.load_batch, msg.get("user"), msg.get("path"))
                client.send(dumps({"type": "itv", **res}))
            elif cmd == "logs":
                svc = self.pm.services.get(msg.get("name"))
                if svc:
                    client.send(dumps({"type": "logs", "service": svc.name, "lines": list(svc.log)}))
            elif cmd == "stop_all":
                await self.stop_all()
            elif cmd == "kill_stale":
                await self.kill_stale()
            else:
                raise RuntimeError(f"unknown command {cmd}")
        except Exception as e:
            client.send(dumps({"type": "toast", "level": "error", "msg": str(e)}))
        finally:
            if cmd in long_cmds:
                self.busy.discard(cmd)

    # ---------- http ----------
    @web.middleware
    async def guard(self, request, handler):
        """Same-origin check for browsers (blocks other web pages driving the robot) and, in --lan mode,
        a token cookie (blocks other machines on the network)."""
        origin = request.headers.get("Origin")
        if origin and request.path != "/":
            host = origin.split("://", 1)[-1]
            if host != request.host:
                raise web.HTTPForbidden(text="cross-origin request refused")
        if self.args.lan:
            if request.path == "/" and request.query.get("token") == self.args.token:
                resp = web.HTTPFound("/")
                resp.set_cookie(TOKEN_COOKIE, self.args.token, httponly=True, samesite="Strict")
                raise resp
            if request.cookies.get(TOKEN_COOKIE) != self.args.token:
                raise web.HTTPForbidden(text="open the tokenized link printed by the dashboard")
        return await handler(request)

    async def ws_handler(self, request):
        ws = web.WebSocketResponse(heartbeat=20)
        await ws.prepare(request)
        client = self.clients[ws] = Client(ws)
        client.send(dumps(self.state()))
        if self.itv_last:
            client.send(dumps({"type": "itv", **self.itv_last}))
        try:
            async for m in ws:
                if m.type == WSMsgType.TEXT:
                    try:
                        msg = json.loads(m.data)
                    except ValueError:
                        continue
                    asyncio.ensure_future(self.handle(client, msg))
        finally:
            self.clients.pop(ws, None)
            client.close()
        return ws

    async def video_proxy(self, request):
        """Relay AR-CV's local JPEG stream (127.0.0.1 only) to the browser; forward whitelisted keys."""
        ws = web.WebSocketResponse(heartbeat=20)
        await ws.prepare(request)
        try:
            async with aiohttp.ClientSession() as session, session.ws_connect(ARCV_VIDEO) as up:
                async def down():
                    async for m in up:
                        if m.type == WSMsgType.BINARY and not ws.closed:
                            # drop frames rather than queue them when the browser is slow
                            tr = request.transport
                            if tr is not None and tr.get_write_buffer_size() < 2_000_000:
                                await ws.send_bytes(m.data)
                t = asyncio.ensure_future(down())
                async for m in ws:
                    if m.type == WSMsgType.TEXT:
                        try:
                            k = json.loads(m.data).get("key", "")
                        except (ValueError, AttributeError):
                            continue
                        if isinstance(k, str) and len(k) == 1 and k in ARCV_KEYS:
                            await up.send_str(json.dumps({"type": "key", "key": k}))
                t.cancel()
        except (aiohttp.ClientError, OSError):
            await ws.close(code=1011, message=b"AR-CV video not available")
        return ws

    async def upload(self, request):
        """POST /api/upload?user=U&name=file.csv, body = CSV text. Saved to <user>/uploads/."""
        try:
            udir = self.user_dir(request.query.get("user"))
            name = os.path.basename(request.query.get("name", ""))
            if not name.lower().endswith(".csv") or not SAFE_NAME.match(name):
                raise RuntimeError("file name must be a .csv of letters, digits, _ . -")
            path = os.path.join(udir, "uploads", name)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            tmp = path + ".upload"
            with open(tmp, "wb") as f:
                f.write(await request.read())
            try:
                traj = await asyncio.get_running_loop().run_in_executor(None, load_trajectory, tmp)
            except ValueError as e:
                os.remove(tmp)  # an earlier good file with the same name is untouched
                raise RuntimeError(str(e))
            replaced = os.path.exists(path)
            os.replace(tmp, path)
            return web.json_response({"ok": True, "path": f"uploads/{name}", "points": len(traj),
                                      "duration": round(traj[-1][0], 2), "replaced": replaced})
        except Exception as e:
            return web.json_response({"ok": False, "error": str(e)}, status=400)

    async def layouts_get(self, request):
        path = self.args.layouts_path
        try:
            return web.json_response({"layouts": read_layouts(path, self.args.layout_path), "path": path})
        except (OSError, ValueError) as e:  # corrupt file: the UI falls back, the file is left for inspection
            return web.json_response({"layouts": [], "path": path, "error": f"saved layouts unreadable: {e}"})

    async def layouts_post(self, request):
        """Save a layout under its name: same name = update, new name = a new layout."""
        try:
            if (request.content_length or 0) > 64 * 1024:
                raise ValueError("layout too large")
            layout = validate_layout(await request.json())
            layouts = upsert_layout(read_layouts(self.args.layouts_path, self.args.layout_path), layout)
            write_layouts(self.args.layouts_path, layouts)
            return web.json_response({"ok": True, "layout": layout, "layouts": layouts, "path": self.args.layouts_path})
        except Exception as e:
            return web.json_response({"ok": False, "error": str(e)}, status=400)

    async def layouts_delete(self, request):
        try:
            key = " ".join(request.query.get("name", "").split()).casefold()
            layouts = read_layouts(self.args.layouts_path, self.args.layout_path)
            kept = [l for l in layouts if l["name"].casefold() != key]
            if len(kept) == len(layouts):
                raise ValueError("no layout with that name")
            write_layouts(self.args.layouts_path, kept)
            return web.json_response({"ok": True, "layouts": kept})
        except Exception as e:
            return web.json_response({"ok": False, "error": str(e)}, status=400)

    async def layout_get(self, request):
        try:
            with open(self.args.layout_path) as f:
                return web.json_response({"layout": validate_layout(json.load(f), stamp=False), "path": self.args.layout_path})
        except FileNotFoundError:
            return web.json_response({"layout": None, "path": self.args.layout_path})
        except (OSError, ValueError) as e:  # corrupt file: the UI falls back, the file is left for inspection
            return web.json_response({"layout": None, "path": self.args.layout_path, "error": f"saved layout unreadable: {e}"})

    async def layout_post(self, request):
        """Save the dashboard layout into the workspace (atomic write, previous version kept as .bak)."""
        try:
            if (request.content_length or 0) > 64 * 1024:
                raise ValueError("layout too large")
            layout = validate_layout(await request.json())
            path = self.args.layout_path
            os.makedirs(os.path.dirname(path), exist_ok=True)
            tmp = path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(layout, f, indent=2)
            if os.path.exists(path):
                os.replace(path, path + ".bak")
            os.replace(tmp, path)
            return web.json_response({"ok": True, "layout": layout, "path": path})
        except Exception as e:
            return web.json_response({"ok": False, "error": str(e)}, status=400)

    async def urdf(self, request):
        xml = self.args.urdf_xml_no_gripper if request.query.get("gripper") == "0" else self.args.urdf_xml
        return web.Response(text=xml, content_type="application/xml")

    async def index(self, request):
        return web.FileResponse(os.path.join(self.args.static, "index.html"))

    async def on_startup(self, app):
        self.loop = asyncio.get_running_loop()
        left = self.pm.leftovers()
        if left:
            print(f"[dashboard] stopping processes left by a previous dashboard run: {', '.join(left)}")
            await ProcessManager.kill_leftovers(left)
        asyncio.ensure_future(self.state_loop())

    async def on_shutdown(self, app):
        # Never leave Gazebo / bridges orphaned: they block the next launch
        await self.cancel_stack_start()
        self.replayer.stop()
        self.rec_stop()
        await self.pm.stop_all()
        for ws, c in list(self.clients.items()):
            c.close()
            await ws.close()
        self.ros.shutdown()


GRIPPER_LINKS = ("gripper_base", "link7", "link8")


def strip_visuals(urdf_xml, links):
    """Same kinematic tree with the given links drawn invisible: the no-gripper view keeps the
    gripper_base frame, so the EE point (TF) and the model check still line up."""
    import xml.etree.ElementTree as ET
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError:
        return urdf_xml
    for link in root.findall("link"):
        if link.get("name") in links:
            for v in link.findall("visual"):
                link.remove(v)
    return ET.tostring(root, encoding="unicode")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--lan", action="store_true",
                    help="listen on all interfaces (other machines can open it); requires the printed token link")
    ap.add_argument("--ws-root", default=os.environ.get("PIPER_WS_ROOT", "~/piper_agentic_ws"))
    ap.add_argument("--config-dir", default=None, help="where layouts are saved (default <ws-root>/dashboard_config)")
    ap.add_argument("--arcv-dir", default="~/AR-CV", help="folder with final_lowlat.py / final.py and the venv")
    ap.add_argument("--arcv-python", default="auto", help="interpreter for AR-CV: auto = <arcv-dir>/venv/bin/python if present, else python3")
    ap.add_argument("--arcv-extra", default="", help="extra arguments appended to the AR-CV command (testing, e.g. '--bag file.bag --auto-origin')")
    ap.add_argument("--data-root", default="~/eval/piper/userstudy")
    ap.add_argument("--can-port", default="can0")
    ap.add_argument("--dataset-root", default=None, help="trajectory dataset folder (default <ws-root>/Dataset)")
    args, _ = ap.parse_known_args()  # ignore --ros-args from ros2 run
    args.data_root = os.path.expanduser(args.data_root)
    ws_root = os.path.expanduser(args.ws_root)
    args.dataset_root = os.path.expanduser(args.dataset_root or os.path.join(ws_root, "Dataset"))
    cfg_dir = os.path.expanduser(args.config_dir) if args.config_dir else os.path.join(ws_root, "dashboard_config")
    args.layout_path = os.path.join(cfg_dir, "layout.json")
    args.layouts_path = os.path.join(cfg_dir, "layouts.json")
    args.sync_marks_path = os.path.join(cfg_dir, "sync_marks.csv")
    args.static = os.path.join(get_package_share_directory("piper_dashboard"), "static")
    desc = get_package_share_directory("piper_description")
    try:  # same model the IK uses
        import xacro
        args.urdf_xml = xacro.process_file(os.path.join(desc, "urdf", "piper_description.xacro")).toxml()
    except Exception as e:
        print(f"[dashboard] xacro failed ({e}); using piper_description.urdf")
        with open(os.path.join(desc, "urdf", "piper_description.urdf")) as f:
            args.urdf_xml = f.read()
    args.urdf_xml_no_gripper = strip_visuals(args.urdf_xml, GRIPPER_LINKS)
    args.token = secrets.token_urlsafe(12) if args.lan else None
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            args.public_host = s.getsockname()[0]
    except OSError:
        args.public_host = "127.0.0.1"

    dash = Dashboard(args)
    app = web.Application(client_max_size=64 * 1024 * 1024, middlewares=[dash.guard])
    app.router.add_get("/", dash.index)
    app.router.add_get("/ws", dash.ws_handler)
    app.router.add_get("/video", dash.video_proxy)
    app.router.add_post("/api/upload", dash.upload)
    # follow_symlinks: a --symlink-install build installs symlinks into src/, which aiohttp otherwise answers with 404
    # (the 3D view then has no arm meshes; merge 2026-10-20). The server listens on localhost only.
    app.router.add_static("/static", args.static, follow_symlinks=True)
    app.router.add_get("/robot/piper.urdf", dash.urdf)
    app.router.add_get("/api/layouts", dash.layouts_get)
    app.router.add_post("/api/layouts", dash.layouts_post)
    app.router.add_delete("/api/layouts", dash.layouts_delete)
    app.router.add_get("/api/layout", dash.layout_get)
    app.router.add_post("/api/layout", dash.layout_post)
    app.router.add_static("/pkg/piper_description/meshes", os.path.join(desc, "meshes"), follow_symlinks=True)
    app.on_startup.append(dash.on_startup)
    app.on_shutdown.append(dash.on_shutdown)
    if args.lan:
        print(f"PiPER dashboard (LAN): http://{args.public_host}:{args.port}/?token={args.token}")
    else:
        print(f"PiPER dashboard: http://localhost:{args.port}   (this PC only; add --lan for other machines)")
    web.run_app(app, host="0.0.0.0" if args.lan else "127.0.0.1", port=args.port, print=None)


if __name__ == "__main__":
    main()
