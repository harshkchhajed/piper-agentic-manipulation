#!/usr/bin/env python3
"""
Gripper teleoperation: maps the capture app's gripper slider onto the PiPER gripper.

  /gripper (std_msgs/Float32, 0.0..1.0 from websocket_bridge_4)
      0.0 = fully closed, 1.0 = fully open, anything between = proportional opening

Outputs (both are published; only the one whose consumer is running has any effect):
  sim : /gripper_controller/joint_trajectory  joint7 = width / 2  (joint8 is mirrored by joint8_ctrl.py)
  real: /gripper_cmd (std_msgs/Float32)        total opening width in metres -> piper driver GripperCtrl

Commands are sent only when the opening changes by more than `deadband_m`, at most `max_rate_hz`.
"""
import math

import rclpy
import rclpy.executors
from rclpy.node import Node
from std_msgs.msg import Float32
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class GripperTeleop(Node):
    def __init__(self):
        super().__init__("gripper_teleop")
        self.declare_parameter("input_topic", "/gripper")
        self.declare_parameter("max_width_m", 0.07)   # URDF: 2 x 0.035 m finger travel; SDK gripper_range 0..0.07
        self.declare_parameter("deadband_m", 0.0005)  # ignore changes below 0.5 mm (slider jitter)
        self.declare_parameter("max_rate_hz", 20.0)
        self.declare_parameter("sim_topic", "/gripper_controller/joint_trajectory")
        self.declare_parameter("real_topic", "/gripper_cmd")
        self.declare_parameter("move_time_s", 0.1)    # sim: time to reach each new opening

        self.max_width = float(self.get_parameter("max_width_m").value)
        self.deadband = float(self.get_parameter("deadband_m").value)
        self.min_period = 1.0 / max(float(self.get_parameter("max_rate_hz").value), 1e-3)
        self.move_time = float(self.get_parameter("move_time_s").value)

        self.sim_pub = self.create_publisher(JointTrajectory, self.get_parameter("sim_topic").value, 10)
        self.real_pub = self.create_publisher(Float32, self.get_parameter("real_topic").value, 10)
        self.create_subscription(Float32, self.get_parameter("input_topic").value, self.on_slider, 10)

        self.pending = None    # latest requested width not yet sent (rate limit)
        self.sent = None       # last width sent
        self.last_sent_t = 0.0
        self.create_timer(self.min_period, self.flush)
        self.get_logger().info(
            f"Gripper teleop: slider 0..1 -> opening 0..{self.max_width * 1000:.0f} mm (0 = closed)")

    def on_slider(self, msg: Float32):
        v = float(msg.data)
        if not math.isfinite(v):
            self.get_logger().warn("Ignoring non-finite gripper value", throttle_duration_sec=2.0)
            return
        v = min(max(v, 0.0), 1.0)
        self.pending = v * self.max_width
        self.flush()

    def flush(self):
        if self.pending is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_sent_t < self.min_period:
            return  # the timer sends it once the rate limit allows
        w, self.pending = self.pending, None
        # Always send a full close/open end stop; otherwise honour the deadband
        at_end = w <= 1e-6 or w >= self.max_width - 1e-6
        if self.sent is not None and abs(w - self.sent) < self.deadband and not (at_end and w != self.sent):
            return
        self.sent, self.last_sent_t = w, now

        traj = JointTrajectory()  # zero stamp: start on receipt (sim-time stamps get rejected)
        traj.joint_names = ["joint7"]
        pt = JointTrajectoryPoint()
        pt.positions = [w / 2.0]
        pt.time_from_start = Duration(sec=int(self.move_time), nanosec=int((self.move_time % 1.0) * 1e9))
        traj.points.append(pt)
        self.sim_pub.publish(traj)
        self.real_pub.publish(Float32(data=w))


def main(args=None):
    rclpy.init(args=args)
    node = GripperTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):   # launch stop: not a crash (exit 0)
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
