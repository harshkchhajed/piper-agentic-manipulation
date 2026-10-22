#!/usr/bin/env python3
"""Stand-in for the PiPER CAN driver (sim check 2026-10-21; no hardware, nothing touches CAN).

Speaks the real driver's topic contract as the original ARBot IK expects it: commands in on /joint_states
(sensor_msgs/JointState joint1..joint6[, joint7]), feedback out on /joint_states_feedback AND /joint_states_single at
200 Hz (the real driver publishes both; the dashboard's real-mode robot_state_publisher reads /joint_states_single). The "arm" is ideal:
each joint moves toward its command at <= --vmax rad/s (the PiPER's ~3 rad/s at 100 % speed). Starts at the zero pose.
For the piper_agentic pick scripts it also serves /enable_srv (always succeeds) and a gripper: /gripper_cmd (Float32 opening, m)
-> feedback joint "gripper" (m, 0..0.07, 0.1 m/s); with --object-width W the fingers stop at W when closing (an object in hand).
Usage: fake_piper_driver.py [--vmax 3.0] [--cmd /joint_states] [--fb /joint_states_feedback] [--object-width 0.0554]
"""
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from piper_msgs.srv import Enable

NAMES = [f'joint{i}' for i in range(1, 7)]


class FakeDriver(Node):
    def __init__(self, vmax, cmd, fb, obj=0.0):
        super().__init__('fake_piper_driver')
        self.vmax, self.q, self.tgt = vmax, np.zeros(6), np.zeros(6)
        self.g, self.g_tgt, self.obj = 0.0, 0.0, obj
        self.create_subscription(Float32, '/gripper_cmd', lambda m: setattr(self, 'g_tgt', min(max(m.data, 0.0), 0.07)), 10)
        self.create_service(Enable, '/enable_srv', self.on_enable)
        self.create_subscription(JointState, cmd, self.on_cmd, 10)
        self.pub = self.create_publisher(JointState, fb, 10)
        self.pub_single = self.create_publisher(JointState, '/joint_states_single', 10)
        self.create_timer(0.005, self.tick)
        self.get_logger().info(f'fake PiPER driver: {cmd} -> {fb}, vmax {vmax} rad/s (no hardware)')

    def on_cmd(self, m):
        d = dict(zip(m.name, m.position))
        if all(n in d for n in NAMES):                       # the real driver ignores incomplete commands (dashboard fix)
            self.tgt = np.array([d[n] for n in NAMES])

    def on_enable(self, req, res):
        res.enable_response = True
        return res

    def tick(self):
        self.q += np.clip(self.tgt - self.q, -self.vmax * 0.005, self.vmax * 0.005)
        self.g += np.clip(self.g_tgt - self.g, -0.1 * 0.005, 0.1 * 0.005)
        if self.obj > 0 and self.g_tgt < self.obj and self.g < self.obj:      # closing on the object: fingers stop at its width
            self.g = self.obj
        m = JointState(); m.header.stamp = self.get_clock().now().to_msg(); m.name = list(NAMES) + ['gripper']
        m.position = [float(v) for v in self.q] + [float(self.g)]; m.velocity = [0.0] * 7; m.effort = [0.0] * 7; self.pub.publish(m)
        self.pub_single.publish(m)


def main():
    fa = lambda k, d: type(d)(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else d
    rclpy.init(); n = FakeDriver(fa('--vmax', 3.0), fa('--cmd', '/joint_states'), fa('--fb', '/joint_states_feedback'),
                       fa('--object-width', 0.0))
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
