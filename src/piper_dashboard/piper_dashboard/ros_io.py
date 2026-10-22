"""ROS side of the dashboard: live topics, EE pose from TF, recording, replay."""
import collections
import math
import os
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String
from piper_eval_msgs.msg import PiperTeleopMetric
import tf2_ros

from .trajectory import Recorder, compute_itv


class RateMeter:
    def __init__(self, window=1.0):
        self.window = window
        self.stamps = collections.deque()
        self.last = 0.0

    def tick(self):
        now = time.time()
        self.last = now
        self.stamps.append(now)

    def hz(self):
        now = time.time()
        while self.stamps and now - self.stamps[0] > self.window:
            self.stamps.popleft()
        return round(len(self.stamps) / self.window, 1)


def _pose(msg):
    p, q = msg.pose.position, msg.pose.orientation
    return (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)


def _finite(*vals):
    return all(math.isfinite(v) for v in vals)


def _rpy_deg(q):
    """Roll / pitch / yaw in degrees (fixed-axis XYZ) from a unit quaternion x y z w."""
    x, y, z, w = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]


def _clean(v, nd=4):
    """JSON-safe rounding: NaN/Inf -> None (json.dumps would emit invalid 'NaN')."""
    if v is None:
        return None
    if isinstance(v, (list, tuple)):
        return [_clean(x, nd) for x in v]
    return round(v, nd) if math.isfinite(v) else None


class DashboardNode(Node):
    def __init__(self, base_frame="base_link", ee_frame="gripper_base"):
        super().__init__("piper_dashboard")
        self.base_frame, self.ee_frame = base_frame, ee_frame
        be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)  # matches any publisher
        self.create_subscription(PoseStamped, "/target_pose_raw", self._on_raw, be)
        self.create_subscription(PoseStamped, "/target_pose", self._on_filt, be)
        self.create_subscription(JointState, "/joint_states", lambda m: self._on_js(m, "sim"), be)
        self.create_subscription(JointState, "/joint_states_single", lambda m: self._on_js(m, "real"), be)
        self.create_subscription(Float32, "/gripper", self._on_gripper, be)
        # IK per-cycle metrics -> ik_solver_delay_ms / e2e columns, matched to rows by source stamp
        self.create_subscription(PiperTeleopMetric, "/piper/teleop_metrics_raw", self._on_metric,
                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        self.metrics = {}  # source stamp (ns) -> (ik_ms, e2e_at_control_ms, e2e_at_eval_ms), first metric only
        self._metric_keys = collections.deque()
        self.metrics_lock = threading.Lock()
        # Real driver: latched gripper presence (None = unknown -> assume the gripper model)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.gripper_present = None
        self.create_subscription(Bool, "/piper/gripper_present", self._on_gripper_present, latched)
        self.pose_pub = self.create_publisher(PoseStamped, "/target_pose_raw", 10)
        self.joint_cmd_pub = self.create_publisher(JointState, "/joint_states", 10)  # real driver command topic
        # Kept for compatibility with piper_evaluation's recorder node
        self.trigger_pub = self.create_publisher(String, "/piper/experiment_trigger", 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(0.01, self._poll_ee)  # 100 Hz, matches robot_state_publisher publish_frequency (real)

        self.rates = {k: RateMeter() for k in ("raw", "filt", "js", "ee")}
        self.raw = self.filt = self.ee = None
        self.bad_poses = 0  # non-finite poses seen on /target_pose_raw
        self.gripper = None  # (wall time, slider 0..1) from the capture app
        self._tf_cleared = 0.0
        # latest joint positions per source: (wall time, {name: value}). On the real robot /joint_states
        # carries IK *commands* (driver input), the measured state is /joint_states_single.
        self.joint_src = {"sim": (0.0, {}), "real": (0.0, {})}
        self.js_transit = {"sim": None, "real": None}  # s from joint measurement to our receipt
        self.recorder = Recorder(self.metric_for)
        self.record_topic = False  # True: record live /target_pose_raw (human session)

    def _on_raw(self, msg):
        self.rates["raw"].tick()
        pose = _pose(msg)
        if not _finite(*pose[0], *pose[1]):
            self.bad_poses += 1
            return
        self.raw = pose
        if self.record_topic:
            # Prefer the source's stamp (bridge stamps on receipt); fall back to our receive time
            now = time.time()
            st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.recorder.add(st if abs(st - now) < 5.0 else now, *pose, self.ee_sample(),
                              stamp_ns=msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)

    MAX_METRICS = 60000  # > 10 min at 100 Hz: covers any run until the recorder writes it

    def _on_metric(self, msg):
        key = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        with self.metrics_lock:
            if key in self.metrics:
                return  # the IK republishes the last target's stamp every cycle; keep the first (fresh) one
            e2e_ctrl = msg.e2e_latency_ms_at_control
            if not (math.isfinite(e2e_ctrl) and -1000.0 < e2e_ctrl < 10000.0):
                e2e_ctrl = math.nan  # clock mismatch (e.g. an old IK build using sim time)
            e2e_eval = (time.time() - key * 1e-9) * 1000.0  # same definition as piper_evaluator
            self.metrics[key] = (msg.ik_solver_delay_ms, e2e_ctrl, e2e_eval)
            self._metric_keys.append(key)
            while len(self._metric_keys) > self.MAX_METRICS:
                self.metrics.pop(self._metric_keys.popleft(), None)

    def metric_for(self, stamp_ns):
        with self.metrics_lock:
            return self.metrics.get(stamp_ns)

    def _on_gripper_present(self, msg):
        self.gripper_present = bool(msg.data)

    def _on_gripper(self, msg):
        if math.isfinite(msg.data):
            self.gripper = (time.time(), min(max(msg.data, 0.0), 1.0))

    def _on_filt(self, msg):
        self.rates["filt"].tick()
        self.filt = _pose(msg)

    def _on_js(self, msg, src):
        vals = {n: v for n, v in zip(msg.name, msg.position) if math.isfinite(v)}
        if not all(f"joint{i}" in vals for i in range(1, 7)):
            return  # partial messages (e.g. IK commands in sim go elsewhere; gripper-only states)
        self.rates["js"].tick()
        now = time.time()
        self.joint_src[src] = (now, vals)
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # Real driver stamps with the CAN frame's wall time; sim stamps with sim time (not comparable)
        self.js_transit[src] = (now - st) if 0.0 <= now - st < 1.0 else None

    def joint_state(self, robot=None):
        """(source, {name: value}) for the running robot; never shows real-mode IK commands as state."""
        order = ["real"] if robot == "real" else ["sim"] if robot == "sim" else ["real", "sim"]
        for src in order:
            t, vals = self.joint_src[src]
            if vals and time.time() - t < 1.0:
                return src, vals
        return None, {}

    def publish_joint_home(self, speed_pct):
        """The `po3` alias: all joints 0, gripper 0.01, driver MOVE J speed (%) in velocity[6]."""
        m = JointState()
        m.header.frame_id = "piper_single"
        m.name = [f"joint{i}" for i in range(1, 8)]
        m.position = [0.0] * 6 + [0.01]
        m.velocity = [0.0] * 6 + [float(speed_pct)]
        m.effort = [0.0] * 6 + [0.5]
        self.joint_cmd_pub.publish(m)

    def reset_tf(self):
        """Forget cached TF. Needed after sim restarts: sim time jumps back and tf2 would reject the
        new (older-stamped) transforms as TF_OLD_DATA, freezing the EE pose."""
        self.tf_buffer.clear()
        self.ee = None
        self._tf_cleared = time.time()

    def _poll_ee(self):
        stale = self.ee is None or time.time() - self.ee[2] > 3.0
        if stale and time.time() - self._tf_cleared > 3.0:
            self.reset_tf()  # cheap: a live robot_state_publisher refills it within one message
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, self.ee_frame, rclpy.time.Time())
        except tf2_ros.TransformException:
            return
        t, r = tf.transform.translation, tf.transform.rotation
        stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        if self.ee and self.ee[3] == stamp:
            return  # no new TF
        self.rates["ee"].tick()
        self.ee = ((t.x, t.y, t.z), (r.x, r.y, r.z, r.w), time.time(), stamp)

    def ee_sample(self):
        """(pos, quat, t_wall) if TF is fresh, else None."""
        if self.ee and time.time() - self.ee[2] < 0.5:
            return self.ee[:3]
        return None

    def publish_pose(self, p, q):
        m = PoseStamped()
        m.header.frame_id = self.base_frame
        now = self.get_clock().now()
        m.header.stamp = now.to_msg()
        (m.pose.position.x, m.pose.position.y, m.pose.position.z) = p
        (m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w) = q
        self.pose_pub.publish(m)
        return now.nanoseconds  # the stamp the IK metrics will carry

    def trigger(self, text):
        self.trigger_pub.publish(String(data=text))

    def snapshot(self, robot=None):
        ee = self.ee_sample()
        src, js = self.joint_state(robot)
        if "joint7" in js:
            fingers = [js["joint7"], js.get("joint8", -js["joint7"])]
        elif "gripper" in js:  # real driver: total opening width in m -> symmetric fingers
            fingers = [js["gripper"] / 2.0, -js["gripper"] / 2.0]
        else:
            fingers = None
        return {
            "rates": {k: m.hz() for k, m in self.rates.items()},
            "raw": _clean(self.raw[0]) if self.raw else None,
            "filt": _clean(self.filt[0]) if self.filt else None,
            "ee": _clean(ee[0]) if ee else None,
            "ee_q": _clean(ee[1]) if ee else None,  # base_link -> gripper_base (last link), x y z w
            "ee_rpy": _clean(_rpy_deg(ee[1])) if ee else None,
            "joints": [_clean(js.get(f"joint{i}"), 4) for i in range(1, 7)],
            "fingers": _clean(fingers, 4),
            "joint_src": src,
            # latency flag in the 3D view: how old the joints are when this snapshot leaves the server
            "js_age_ms": _clean((time.time() - self.joint_src[src][0]) * 1000.0, 1) if src else None,
            "js_transit_ms": _clean(self.js_transit[src] * 1000.0, 1) if src and self.js_transit[src] is not None else None,
            "t_srv": round(time.time(), 3),
            "gripper_present": self.gripper_present,
            "bad_poses": self.bad_poses,
            "gripper_cmd": _clean(self.gripper[1], 3) if self.gripper and time.time() - self.gripper[0] < 5 else None,
            "recording": self.recorder.status(),
        }


def _lerp_pose(a, b, u):
    p = tuple(x + (y - x) * u for x, y in zip(a[0], b[0]))
    qb = b[1] if sum(x * y for x, y in zip(a[1], b[1])) >= 0 else tuple(-v for v in b[1])
    q = [x + (y - x) * u for x, y in zip(a[1], qb)]
    n = math.sqrt(sum(v * v for v in q)) or 1.0
    return p, tuple(v / n for v in q)


class Replayer:
    """Follow a trajectory N times, recording robot_<i>.csv per run, then compute ITV."""

    def __init__(self, node, notify):
        self.node = node
        self.notify = notify  # callable(kind, payload)
        self.stop_evt = threading.Event()
        self.thread = None
        self.health = lambda: None  # callable -> error string when the robot stack is not usable
        self.abort_reason = None
        self._health_t = 0.0
        self.state = {"active": False}
        self._itv_seq = 0  # bumped per batch end / start; stale live results are dropped
        self._itv_busy = False

    @property
    def active(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, traj, out_dir, repeat, interval_s, settle_s, source, health=None):
        self.stop_evt.clear()
        self.abort_reason = None
        self.health = health or (lambda: None)
        self.state = {"active": True, "run": 0, "total": repeat, "phase": "starting",
                      "progress": 0.0, "out_dir": out_dir, "source": source}
        self._itv_seq += 1
        self.notify("itv_reset", {"out_dir": out_dir, "total": repeat})
        self.thread = threading.Thread(
            target=self._run, args=(traj, out_dir, repeat, interval_s, settle_s), daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_evt.set()

    HOME_SPEED = 0.05      # m/s, average along the straight line to home
    HOME_ROT_SPEED = 0.5   # rad/s
    HOME_MIN_S, HOME_MAX_S = 3.0, 15.0

    def start_home(self, p, q, health=None):
        """Drive the EE to a fixed safe pose (start / end of a session). Same smoothstep ramp as the
        replay's move to the start point; duration from distance and rotation, then a 1 s hold."""
        ee = self.node.ee_sample()
        if not ee:
            raise RuntimeError("no end-effector pose (TF) yet")
        dist = math.dist(ee[0], p)
        dot = abs(sum(a * b for a, b in zip(ee[1], q)))
        ang = 2.0 * math.acos(min(1.0, dot))
        ramp = min(self.HOME_MAX_S, max(self.HOME_MIN_S, dist / self.HOME_SPEED, ang / self.HOME_ROT_SPEED))
        seconds = max(ramp / 0.6, ramp + 1.0)  # _approach ramps over 60% of this, then holds (>= 1 s)
        self.stop_evt.clear()
        self.abort_reason = None
        self.health = health or (lambda: None)
        self.state = {"active": True, "mode": "home", "run": 0, "total": 0, "phase": "moving home",
                      "progress": 0.0, "out_dir": None, "source": "home pose"}

        def run():
            try:
                stopped = self._approach(p, q, seconds)
                if self.abort_reason:
                    self.state.update(phase=f"aborted: {self.abort_reason}")
                elif stopped:
                    self.state.update(phase="stopped")
                else:
                    self.state.update(phase="home", progress=1.0)
                    self.notify("toast", {"level": "ok", "msg": "At home pose"})
            except Exception as e:
                self.state.update(phase=f"error: {e}")
                self.notify("toast", {"level": "error", "msg": f"Home failed: {e}"})
            finally:
                self.state["active"] = False

        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()
        return round(seconds, 1), round(dist * 1000.0), round(math.degrees(ang), 1)

    def _live_itv(self, runs, out_dir, total):
        """ITV over the runs so far, off the replay thread (it must not disturb replay timing).
        Skipped while the previous one is still computing; the next saved run triggers another."""
        if self._itv_busy:
            return
        self._itv_busy = True
        seq = self._itv_seq

        def work():
            try:
                result = compute_itv(runs, out_dir, write_files=False)
                result.update(out_dir=out_dir, live=True, total=total)
                if seq == self._itv_seq:
                    self.notify("itv", result)
            except Exception:
                pass  # the final computation reports errors
            finally:
                self._itv_busy = False

        threading.Thread(target=work, daemon=True).start()

    def _sleep(self, s):
        """Wait s seconds; True if the replay must end (user stop or robot stack failure)."""
        if self.stop_evt.wait(s):
            return True
        if time.time() - self._health_t < 0.5:  # graph queries are cheap, but not per sample
            return False
        self._health_t = time.time()
        err = self.health()
        if err:
            self.abort_reason = err
            self.stop_evt.set()
            return True
        return False

    def _approach(self, p, q, seconds, hz=30.0):
        """Ramp from the current EE pose to (p, q) over 60% of `seconds`, then hold.
        No step jump to the first pose (the filter alone would not smooth it on the real robot)."""
        ee = self.node.ee_sample()
        start = (ee[0], ee[1]) if ee else (p, q)
        ramp = max(seconds * 0.6, 1e-3)
        t0 = time.time()
        while time.time() - t0 < seconds:
            u = min(1.0, (time.time() - t0) / ramp)
            self.node.publish_pose(*_lerp_pose(start, (p, q), u * u * (3 - 2 * u)))  # smoothstep
            if self._sleep(1.0 / hz):
                return True
        return False

    def _run(self, traj, out_dir, repeat, interval_s, settle_s):
        node, rec = self.node, self.node.recorder
        os.makedirs(out_dir, exist_ok=True)
        runs = []
        duration = traj[-1][0]
        try:
            for i in range(1, repeat + 1):
                self.state.update(run=i, phase="moving to start", progress=0.0)
                if self._approach(traj[0][1], traj[0][2], settle_s):
                    break
                path = os.path.join(out_dir, f"robot_{i}.csv")
                self.state.update(phase="replaying")
                node.trigger("START:ROBOT")
                rec.start(path)
                t_start = time.perf_counter()
                for t_rel, p, q in traj:
                    delay = t_start + t_rel - time.perf_counter()
                    if delay > 0 and self._sleep(delay):
                        break
                    stamp_ns = node.publish_pose(p, q)
                    rec.add(stamp_ns * 1e-9, p, q, node.ee_sample(), stamp_ns=stamp_ns)
                    self.state["progress"] = round(t_rel / duration, 3) if duration else 1.0
                node.trigger("STOP")
                if self.stop_evt.is_set():
                    # Keep the data but out of the robot_*.csv glob used by analysis / ITV
                    saved, n = rec.stop(os.path.join(out_dir, f"partial_robot_{i}.csv"))
                    why = self.abort_reason or "stopped by user"
                    self.notify("toast", {"level": "warn" if not self.abort_reason else "error",
                                          "msg": f"Replay ended during run {i} ({why}); "
                                                 f"kept as partial_robot_{i}.csv"})
                    break
                saved, n = rec.stop()
                runs.append(saved)
                self.notify("toast", {"level": "ok", "msg": f"Run {i}/{repeat} saved ({n} rows)"})
                if 2 <= len(runs) and i < repeat:
                    self._live_itv(list(runs), out_dir, repeat)
                if i < repeat:
                    self.state.update(phase=f"waiting {interval_s:g}s")
                    if self._sleep(interval_s):
                        break
            self._itv_seq += 1  # a live computation still running must not overwrite the final one
            if len(runs) >= 2:
                self.state.update(phase="computing ITV")
                result = compute_itv(runs, out_dir)
                result.update(out_dir=out_dir, live=False, total=repeat)
                self.notify("itv", result)
            if self.abort_reason:
                self.state.update(phase=f"aborted: {self.abort_reason}")
            else:
                self.state.update(phase="done" if not self.stop_evt.is_set() else "stopped")
        except Exception as e:  # surface to the UI instead of dying silently
            if rec.active:
                rec.stop()
            self.state.update(phase=f"error: {e}")
            self.notify("toast", {"level": "error", "msg": f"Replay failed: {e}"})
        finally:
            self.state["active"] = False


class RosThread:
    def __init__(self):
        rclpy.init()
        self.node = DashboardNode()
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def shutdown(self):
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.try_shutdown()
