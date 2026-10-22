"""

This ROS 2 node acts as a WebSocket-to-ROS bridge for AR-based teleoperation.
It hosts a WebSocket server that receives real-time pose and gripper data (from the ARCore App), converts the incoming  JSON messages into ROS 2 messages, 
and publishes them to appropriate ROS topics.

Specifically, the node:
- Receives end-effector position and orientation data over WebSocket
- Publishes the pose as a geometry_msgs/PoseStamped message
- Publishes gripper commands as a std_msgs/Float32 message
- Applies a user-defined default orientation when rotation tracking is disabled
- Runs the WebSocket server asynchronously in a separate thread to avoid blocking the ROS 2 executor
- Sends robot feedback (TeleopMetric) back to the connected AR client(s) for visualization

Enables low-latency, network-based teleoperation of a robotic manipulator using external AR or vision-based interfaces.

"""

#!/usr/bin/env python3
import json
import math
import threading
import time
from threading import Lock
from typing import Optional, Set
import socket

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
import tf2_ros
from builtin_interfaces.msg import Time as TimeMsg

# Import the correct message type
from piper_eval_msgs.msg import PiperTeleopMetric


def _reject_constant(name):
    """json.loads accepts NaN/Infinity by default; a single NaN would poison filter and IK."""
    raise ValueError(f"non-finite number {name} in message")


def _shutdown_safely(node: Optional[Node] = None):
    try:
        if node is not None:
            node.destroy_node()
    except Exception:
        pass
    try:
        rclpy.shutdown()
    except Exception:
        pass



def _qmul(a, b):
    x1, y1, z1, w1 = a
    x2, y2, z2, w2 = b
    return (w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2, w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2)


def _swap_roll_yaw(q, ref, signs):
    """Rotation of q relative to ref, in the world frame, with its X and Z components swapped
    (the app's roll/yaw are interchanged w.r.t. the gripper; pitch is correct), re-applied to ref."""
    d = _qmul(q, (-ref[0], -ref[1], -ref[2], ref[3]))
    if d[3] < 0.0:
        d = tuple(-v for v in d)
    s = math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
    if s < 1e-9:
        return q
    ang = 2.0 * math.atan2(s, d[3])
    wx, wy, wz = (ang * d[0] / s, ang * d[1] / s, ang * d[2] / s)
    nx, ny, nz = signs[0] * wz, signs[1] * wy, signs[2] * wx
    na = math.sqrt(nx * nx + ny * ny + nz * nz)
    if na < 1e-12:
        return ref
    h, k = math.sin(na / 2.0) / na, math.cos(na / 2.0)
    return _qmul((nx * h, ny * h, nz * h, k), ref)


class WebSocketBridgeNode4(Node):
    def __init__(self) -> None:
        super().__init__("WebSocketBridgeNode4")

        # --- Configuration ---
        self.declare_parameter("server_port", 8765)
        self.declare_parameter("pose_topic", "/target_pose_raw")  # Output Topic 1 (-> pose_filter_node -> /target_pose)
        self.declare_parameter("gripper_topic", "/gripper")  # Output Topic 2
        self.declare_parameter("feedback_topic", "/piper/teleop_metrics_raw")  # Input Topic (Feedback), published by the IK
        self.declare_parameter("robot_frame_id", "base_link")

        self.port = self.get_parameter("server_port").value
        self.pose_topic = self.get_parameter("pose_topic").value
        self.gripper_topic = self.get_parameter("gripper_topic").value
        self.feedback_topic = self.get_parameter("feedback_topic").value
        self.frame_id = self.get_parameter("robot_frame_id").value

        # --- Default Orientation ---
        # User requested default: [x, y, z, w]
        self.default_orientation = [0.0, 0.675, 0.0, 0.738]
        # Quick fix (ablation 2026-10-01): the app's roll and yaw come out interchanged at the gripper.
        # Swap them; remap_signs flips an axis of the swapped rotation (x, y, z) if a direction is reversed.
        self.declare_parameter("swap_roll_yaw", True)
        self.declare_parameter("remap_signs", [1.0, 1.0, 1.0])

        # --- QoS ---
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.history = HistoryPolicy.KEEP_LAST

        # --- Publishers ---
        self.pose_pub = self.create_publisher(PoseStamped, self.pose_topic, qos)
        self.gripper_pub = self.create_publisher(Float32, self.gripper_topic, qos)

        # --- Subscriber (Feedback) ---
        self.feedback_sub = self.create_subscription(
            PiperTeleopMetric, self.feedback_topic, self._feedback_cb, qos
        )

        # --- Robot state -> app (measured EE pose; the app re-latches the clutch and mirrors from it) ---
        self.declare_parameter("robot_state_rate_hz", 20.0)
        self.declare_parameter("ee_frame", "gripper_base")  # the IK's tip frame: same frame as the targets
        self.ee_frame = self.get_parameter("ee_frame").value
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self._ee_stamp = None      # last TF stamp seen
        self._ee_fresh_at = 0.0    # wall time the TF last changed
        self._gripper_open = None  # measured opening 0..1 (None until a joint state carries the gripper)
        be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointState, "/joint_states_single", self._on_real_js, be)  # real driver
        self.create_subscription(JointState, "/joint_states", self._on_sim_js, be)          # Gazebo
        rate = float(self.get_parameter("robot_state_rate_hz").value)
        if rate > 0:
            self.create_timer(1.0 / rate, self._send_robot_state)

        # --- Server State ---
        self.connected_clients = set()
        self.clients_lock = Lock()  # set is shared between the asyncio thread and ROS callbacks
        self.loop = None # Asyncio loop reference
        self._last_feedback = 0.0  # monotonic time of the last feedback broadcast

        # Get local IP
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("8.8.8.8", 80))
            local_ip = s.getsockname()[0]
            s.close()
        except:
            local_ip = "127.0.0.1"

        self.get_logger().info(
            f"ARPose Bridge Node Initialized. Server IP: {local_ip}, Port: {self.port}"
        )
        self.get_logger().info(
            f"Publishing to: {self.pose_topic}, {self.gripper_topic}"
        )
        self.get_logger().info(
            f"Subscribed to feedback: {self.feedback_topic}"
        )

        # Run the event loop in a separate thread so ROS spin isn't blocked
        self.ws_thread = threading.Thread(target=self.run_async_server, daemon=True)
        self.ws_thread.start()

    def run_async_server(self):
        # Asyncio Loop for WebSocket Server
        import asyncio
        import websockets

        # Create a new event loop for this thread
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)

        async def runner():
            # This must be inside the async function so 'serve' finds the running loop
            async with websockets.serve(self.websocket_handler, "0.0.0.0", self.port):
                await asyncio.Future()  # Run forever

        try:
            self.loop.run_until_complete(runner())
        except Exception as e:
            self.get_logger().error(f"Asyncio loop error: {e}")

    async def websocket_handler(self, websocket):
        self.get_logger().info(f"New Client Connected: {websocket.remote_address}")
        import websockets
        import json
        
        # Register client
        with self.clients_lock:
            self.connected_clients.add(websocket)

        try:
            async for message in websocket:
                try:
                    data = json.loads(message, parse_constant=_reject_constant)
                    self.process_json_data(data)
                except ValueError as e:  # includes JSONDecodeError
                    self.get_logger().warn(f"Rejected message: {e}", throttle_duration_sec=2.0)
                except Exception as e:
                    self.get_logger().error(f"Error processing message: {e}")
        except websockets.exceptions.ConnectionClosed:
            self.get_logger().info("Client Disconnected")
        except Exception as e:
            self.get_logger().error(f"Socket Error: {e}")
        finally:
            # Unregister client
            with self.clients_lock:
                self.connected_clients.discard(websocket)

    def process_json_data(self, data):
        """
        Parses ARPose JSON and publishes to ROS.
        """
        # Gripper-only message {"gripper": g}: slider moved while the clutch is released.
        # Updates the gripper without touching the arm.
        if isinstance(data, dict) and "gripper" in data and "position" not in data:
            self._publish_gripper(data["gripper"])
            return

        # Non-pose messages (e.g. dashboard_ping) must not become a (0,0,0) target
        if not isinstance(data, dict) or "position" not in data:
            self.get_logger().warn(
                f"Ignoring non-pose message: {str(data)[:120]}",
                throttle_duration_sec=5.0,
            )
            return

        pos_data = data.get("position", {})
        if not isinstance(pos_data, dict) or not all(k in pos_data for k in ("x", "y", "z")):
            # A missing coordinate would default to 0 and send the arm toward the base
            self.get_logger().warn("Ignoring pose without x/y/z", throttle_duration_sec=5.0)
            return

        # 1. Publish PoseStamped
        msg_pose = PoseStamped()
        msg_pose.header.frame_id = self.frame_id
        msg_pose.header.stamp = self.get_clock().now().to_msg()

        try:
            # Position
            msg_pose.pose.position.x = float(pos_data.get("x", 0.0))
            msg_pose.pose.position.y = float(pos_data.get("y", 0.0))
            msg_pose.pose.position.z = float(pos_data.get("z", 0.0))

            # Orientation
            qx = float(pos_data.get("qx", 0.0))
            qy = float(pos_data.get("qy", 0.0))
            qz = float(pos_data.get("qz", 0.0))
            qw = float(pos_data.get("qw", 1.0))

            vals = (msg_pose.pose.position.x, msg_pose.pose.position.y, msg_pose.pose.position.z, qx, qy, qz, qw)
            if not all(math.isfinite(v) for v in vals):
                self.get_logger().warn("Ignoring pose with non-finite values", throttle_duration_sec=2.0)
                return
            qn = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)

            # Check if App is sending Identity (Rotation Tracking OFF) or no rotation at all
            if qn < 1e-3 or (
                abs(qx) < 1e-6
                and abs(qy) < 1e-6
                and abs(qz) < 1e-6
                and abs(qw - 1.0) < 1e-6
            ):
                # Use User-Defined Default
                msg_pose.pose.orientation.x = self.default_orientation[0]
                msg_pose.pose.orientation.y = self.default_orientation[1]
                msg_pose.pose.orientation.z = self.default_orientation[2]
                msg_pose.pose.orientation.w = self.default_orientation[3]
            else:
                # Use Live Data (unit quaternion)
                qo = (qx / qn, qy / qn, qz / qn, qw / qn)
                if self.get_parameter("swap_roll_yaw").value:
                    qo = _swap_roll_yaw(qo, self.default_orientation, list(self.get_parameter("remap_signs").value))
                msg_pose.pose.orientation.x = qo[0]
                msg_pose.pose.orientation.y = qo[1]
                msg_pose.pose.orientation.z = qo[2]
                msg_pose.pose.orientation.w = qo[3]

            self.pose_pub.publish(msg_pose)

            # 2. Publish Gripper - only when the app sends one (a missing key must not mean "close")
            if "gripper" in data:
                self._publish_gripper(data["gripper"])

        except Exception as e:
            self.get_logger().error(f"Failed to parse/publish data: {e}")

    def _publish_gripper(self, value):
        """Slider 0..1 (0 = closed, 1 = open) -> /gripper; non-numeric / non-finite values are ignored."""
        try:
            g = float(value)
        except (TypeError, ValueError):
            return
        if math.isfinite(g):
            self.gripper_pub.publish(Float32(data=min(max(g, 0.0), 1.0)))

    GRIPPER_MAX_WIDTH_M = 0.07

    def _on_real_js(self, msg):
        # piper driver: "gripper" = total opening width (m)
        if "gripper" in msg.name:
            w = msg.position[msg.name.index("gripper")]
            if math.isfinite(w):
                self._gripper_open = min(max(w / self.GRIPPER_MAX_WIDTH_M, 0.0), 1.0)

    def _on_sim_js(self, msg):
        # Gazebo: joint7 = one finger (half the opening). Real mode's /joint_states (IK commands) has no joint7.
        if "joint7" in msg.name:
            w = 2.0 * msg.position[msg.name.index("joint7")]
            if math.isfinite(w):
                self._gripper_open = min(max(w / self.GRIPPER_MAX_WIDTH_M, 0.0), 1.0)

    def _send_robot_state(self):
        """Measured EE pose to the app as {"type":"robot_state", ...} (the app's RemoteRobotState).
        Only while TF is live: a stale pose must not become the app's re-latch point."""
        if not self.connected_clients or self.loop is None:
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.frame_id, self.ee_frame, rclpy.time.Time())
        except tf2_ros.TransformException:
            return
        stamp = (tf.header.stamp.sec, tf.header.stamp.nanosec)
        now = time.time()
        if stamp != self._ee_stamp:
            self._ee_stamp, self._ee_fresh_at = stamp, now
        if now - self._ee_fresh_at > 0.5:
            return
        t, r = tf.transform.translation, tf.transform.rotation
        vals = (t.x, t.y, t.z, r.x, r.y, r.z, r.w)
        if not all(math.isfinite(v) for v in vals):
            return
        payload = {
            "type": "robot_state",
            "position": {"x": t.x, "y": t.y, "z": t.z},
            "orientation": {"x": r.x, "y": r.y, "z": r.z, "w": r.w},
            "gripper": self._gripper_open if self._gripper_open is not None else 0.0,
            "timestamp": int(now * 1000),  # ms, as the app parses it (optLong)
        }
        self._broadcast(json.dumps(payload))

    def _broadcast(self, text):
        import asyncio
        with self.clients_lock:
            clients = list(self.connected_clients)
        for ws in clients:
            # websockets>=14 has no .open; closed sockets just fail the send, which we swallow
            fut = asyncio.run_coroutine_threadsafe(ws.send(text), self.loop)
            fut.add_done_callback(lambda f: f.exception())

    def _feedback_cb(self, msg: PiperTeleopMetric):
        """
        Sends robot feedback back to connected WebSocket clients.
        """
        import asyncio
        
        if not self.connected_clients or self.loop is None:
            return
        # The IK publishes a metric every control cycle (100 Hz); the app only needs a display rate
        now = time.monotonic()
        if now - self._last_feedback < 0.1:
            return
        self._last_feedback = now

        try:
            # Construct feedback payload
            payload = {
                "type": "feedback",
                "x": msg.target_pose.position.x,
                "y": msg.target_pose.position.y,
                "z": msg.target_pose.position.z,
                "ik_delay": getattr(msg, "ik_solver_delay_ms", 0.0),
            }
            json_str = json.dumps(payload)

            # Broadcast to all connected clients
            # Since we are in a ROS thread, we must use run_coroutine_threadsafe to schedule on the asyncio loop
            # Iterate over a copy to avoid modification issues during iteration
            with self.clients_lock:
                clients = list(self.connected_clients)
            for ws in clients:
                # websockets>=14 has no .open; closed sockets just fail the send, which we swallow
                fut = asyncio.run_coroutine_threadsafe(ws.send(json_str), self.loop)
                fut.add_done_callback(lambda f: f.exception())

        except Exception as e:
            self.get_logger().error(f"Error sending feedback: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = WebSocketBridgeNode4()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        _shutdown_safely(node)


if __name__ == "__main__":
    main()
