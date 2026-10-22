#!/usr/bin/env python3
# -*-coding:utf8-*-
# This file controls a single robotic arm node and handles the movement of the robotic arm with a gripper.
import rclpy
import rclpy.executors
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import time
import threading
import argparse
import math
from piper_sdk import *
from piper_sdk import C_PiperInterface
from piper_msgs.msg import PiperStatusMsg, PosCmd
from piper_msgs.srv import Enable
from geometry_msgs.msg import Pose, PoseStamped
from scipy.spatial.transform import Rotation as R  # For Euler angle to quaternion conversion
from numpy import clip
from builtin_interfaces.msg import Time

class PiperRosNode(Node):
    """ROS2 node for the robotic arm"""

    def __init__(self) -> None:
        super().__init__('piper_ctrl_single_node')
        # ROS parameters
        self.declare_parameter('can_port', 'can0')
        self.declare_parameter('auto_enable', False)
        self.declare_parameter('gripper_exist', True)
        self.declare_parameter('gripper_val_mutiple', 1)

        self.can_port = self.get_parameter('can_port').get_parameter_value().string_value
        self.auto_enable = self.get_parameter('auto_enable').get_parameter_value().bool_value
        self.gripper_exist = self.get_parameter('gripper_exist').get_parameter_value().bool_value
        self.gripper_val_mutiple = self.get_parameter('gripper_val_mutiple').get_parameter_value().integer_value
        self.gripper_val_mutiple = max(0, min(self.gripper_val_mutiple, 10))

        self.get_logger().info(f"can_port is {self.can_port}")
        self.get_logger().info(f"auto_enable is {self.auto_enable}")
        self.get_logger().info(f"gripper_exist is {self.gripper_exist}")
        self.get_logger().info(f"gripper_val_mutiple is {self.gripper_val_mutiple}")
        # Publishers
        self.joint_pub = self.create_publisher(JointState, 'joint_states_single', 1)
        self.joint_feedback_pub = self.create_publisher(JointState, 'joint_states_feedback', 1)
        self.joint_ctrl_pub = self.create_publisher(JointState, 'joint_ctrl', 1)
        self.arm_status_pub = self.create_publisher(PiperStatusMsg, 'arm_status', 1)
        self.end_pose_pub = self.create_publisher(Pose, 'end_pose', 1)
        self.end_pose_stamped_pub = self.create_publisher(PoseStamped, 'end_pose_stamped', 1)
        # Gripper presence, latched so late subscribers (dashboard) get it. The arm relays gripper
        # feedback (0x2A8) at 200 Hz even with no gripper attached, but then every field is 0.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.gripper_present_pub = self.create_publisher(Bool, '/piper/gripper_present', latched)
        self.gripper_present = None  # unknown until ~2 s of feedback has been seen
        self._gripper_zero_since = time.time()
        # MotionCtrl_2 (CAN control, MOVE J, speed %) is a mode command: send it when it changes or
        # after (re)enable, not before every JointCtrl
        self._motion_mode = None
        self._motion_sent_at = 0.0
        # Service
        self.motor_srv = self.create_service(Enable, 'enable_srv', self.handle_enable_service)
        # Joint
        # Joint arrays: 6 joints, plus 'gripper' only when a gripper is fitted (merge 2026-10-20)
        joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        if self.gripper_exist:
            joint_names.append('gripper')
        num_joints = len(joint_names)
        self.joint_states = JointState()
        self.joint_states.name = list(joint_names)
        self.joint_states.position = [0.0] * num_joints
        self.joint_states.velocity = [0.0] * num_joints
        self.joint_states.effort = [0.0] * num_joints

        self.joint_states_feedback = JointState()
        self.joint_states_feedback.name = list(joint_names)
        self.joint_states_feedback.position = [0.0] * num_joints
        self.joint_states_feedback.velocity = [0.0] * num_joints
        self.joint_states_feedback.effort = [0.0] * num_joints
        # Joint ctrl
        self.joint_ctrl = JointState()
        self.joint_ctrl.name = list(joint_names)
        self.joint_ctrl.position = [0.0] * num_joints
        self.joint_ctrl.velocity = [0.0] * num_joints
        self.joint_ctrl.effort = [0.0] * num_joints
        # Enable flag
        self.__enable_flag = False
        # Create piper class and open CAN interface
        self.piper = C_PiperInterface(can_name=self.can_port)
        self.piper.ConnectPort()

        # Start subscription thread
        self.create_subscription(PosCmd, 'pos_cmd', self.pos_callback, 1)
        self.create_subscription(JointState, 'joint_ctrl_single', self.joint_callback, 1)
        self.create_subscription(Bool, 'enable_flag', self.enable_callback, 1)
        # Gripper-only command, independent of arm joints: total opening width in metres (0 = closed)
        self.create_subscription(Float32, 'gripper_cmd', self.gripper_callback, 1)

        # daemon: on SIGINT the context shuts down while this thread waits in rate.sleep(), which then
        # never returns; a non-daemon thread kept the process alive until launch escalated to SIGTERM
        self.publisher_thread = threading.Thread(target=self.publish_thread, daemon=True)
        self.publisher_thread.start()

    def GetEnableFlag(self):
        return self.__enable_flag

    def publish_thread(self):
        """Publish messages from the robotic arm.
        Auto-enable (merge 2026-10-20): retried (5 Hz) until ALL six motors report enabled, never exits on a
        timeout - a motor that does not come up (e.g. a latched driver fault) is retried, the driver keeps publishing.
        A lost CAN link is logged and retried instead of shutting the node down.
        """
        rate = self.create_rate(200)  # 200 Hz
        last_try = 0.0
        while rclpy.ok():
            if self.auto_enable and not self.__enable_flag and time.time() - last_try > 0.2:
                last_try = time.time()
                try:
                    enable_statuses = self.piper.GetArmEnableStatus()
                    if enable_statuses and all(enable_statuses):
                        self.__enable_flag = True
                        self._motion_mode = None                     # (re)enabled: send the mode command again
                        self._ensure_motion_mode(0x01, 100)
                        self.get_logger().info("Piper CAN bus active and arm in CAN_CTRL mode.")
                    else:
                        self._hold_measured_pose()
                        self.piper.EnableArm(7)
                        self._gripper_enable_hold()
                        self.get_logger().info(f"Waiting for all six motors to enable: {enable_statuses}",
                                               throttle_duration_sec=5.0)
                except Exception as e:
                    self.get_logger().warn(f"Auto-enable exception: {e}", throttle_duration_sec=5.0)
            try:
                if self.piper.isOk():
                    self._update_gripper_present()
                    self.PublishArmState()
                    self.PublishArmJointAndGripper()
                    self.PublishArmCtrlAndGripper()
                    self.PublishArmEndPose()
                else:
                    self.get_logger().error(f"{self.can_port} is lost (retrying)", throttle_duration_sec=5.0)
            except Exception as e:
                self.get_logger().warn(f"Publish state exception: {e}", throttle_duration_sec=5.0)
            rate.sleep()

    def PublishArmState(self):
        arm_status = PiperStatusMsg()
        arm_status.ctrl_mode = self.piper.GetArmStatus().arm_status.ctrl_mode
        arm_status.arm_status = self.piper.GetArmStatus().arm_status.arm_status
        arm_status.mode_feedback = self.piper.GetArmStatus().arm_status.mode_feed
        arm_status.teach_status = self.piper.GetArmStatus().arm_status.teach_status
        arm_status.motion_status = self.piper.GetArmStatus().arm_status.motion_status
        arm_status.trajectory_num = self.piper.GetArmStatus().arm_status.trajectory_num
        arm_status.err_code = self.piper.GetArmStatus().arm_status.err_code
        arm_status.joint_1_angle_limit = self.piper.GetArmStatus().arm_status.err_status.joint_1_angle_limit
        arm_status.joint_2_angle_limit = self.piper.GetArmStatus().arm_status.err_status.joint_2_angle_limit
        arm_status.joint_3_angle_limit = self.piper.GetArmStatus().arm_status.err_status.joint_3_angle_limit
        arm_status.joint_4_angle_limit = self.piper.GetArmStatus().arm_status.err_status.joint_4_angle_limit
        arm_status.joint_5_angle_limit = self.piper.GetArmStatus().arm_status.err_status.joint_5_angle_limit
        arm_status.joint_6_angle_limit = self.piper.GetArmStatus().arm_status.err_status.joint_6_angle_limit
        arm_status.communication_status_joint_1 = self.piper.GetArmStatus().arm_status.err_status.communication_status_joint_1
        arm_status.communication_status_joint_2 = self.piper.GetArmStatus().arm_status.err_status.communication_status_joint_2
        arm_status.communication_status_joint_3 = self.piper.GetArmStatus().arm_status.err_status.communication_status_joint_3
        arm_status.communication_status_joint_4 = self.piper.GetArmStatus().arm_status.err_status.communication_status_joint_4
        arm_status.communication_status_joint_5 = self.piper.GetArmStatus().arm_status.err_status.communication_status_joint_5
        arm_status.communication_status_joint_6 = self.piper.GetArmStatus().arm_status.err_status.communication_status_joint_6
        self.arm_status_pub.publish(arm_status)

    def float_to_ros_time(self, t: float) -> Time:
        ros_time = Time()
        ros_time.sec = int(t)
        ros_time.nanosec = int((t - ros_time.sec) * 1e9)
        return ros_time

    def PublishArmJointAndGripper(self):
        # Assign timestamp
        # self.joint_states.header.stamp = self.get_clock().now().to_msg()
        new_time = max(self.piper.GetArmJointMsgs().time_stamp, self.piper.GetArmHighSpdInfoMsgs().time_stamp)
        self.joint_states.header.stamp = self.float_to_ros_time(new_time)
        # Here, you can set the joint positions to any value you want
        # The raw data obtained is in degrees multiplied by 1000. To convert to radians, divide by 1000, multiply by π/180, and wrap to [-pi, pi]
        joint_0: float = _wrap_to_pi((self.piper.GetArmJointMsgs().joint_state.joint_1 / 1000) * 0.017444)
        joint_1: float = _wrap_to_pi((self.piper.GetArmJointMsgs().joint_state.joint_2 / 1000) * 0.017444)
        joint_2: float = _wrap_to_pi((self.piper.GetArmJointMsgs().joint_state.joint_3 / 1000) * 0.017444)
        joint_3: float = _wrap_to_pi((self.piper.GetArmJointMsgs().joint_state.joint_4 / 1000) * 0.017444)
        joint_4: float = _wrap_to_pi((self.piper.GetArmJointMsgs().joint_state.joint_5 / 1000) * 0.017444)
        joint_5: float = _wrap_to_pi((self.piper.GetArmJointMsgs().joint_state.joint_6 / 1000) * 0.017444)
        vel_0: float = self.piper.GetArmHighSpdInfoMsgs().motor_1.motor_speed / 1000
        vel_1: float = self.piper.GetArmHighSpdInfoMsgs().motor_2.motor_speed / 1000
        vel_2: float = self.piper.GetArmHighSpdInfoMsgs().motor_3.motor_speed / 1000
        vel_3: float = self.piper.GetArmHighSpdInfoMsgs().motor_4.motor_speed / 1000
        vel_4: float = self.piper.GetArmHighSpdInfoMsgs().motor_5.motor_speed / 1000
        vel_5: float = self.piper.GetArmHighSpdInfoMsgs().motor_6.motor_speed / 1000
        effort_0:float = self.piper.GetArmHighSpdInfoMsgs().motor_1.effort/1000
        effort_1:float = self.piper.GetArmHighSpdInfoMsgs().motor_2.effort/1000
        effort_2:float = self.piper.GetArmHighSpdInfoMsgs().motor_3.effort/1000
        effort_3:float = self.piper.GetArmHighSpdInfoMsgs().motor_4.effort/1000
        effort_4:float = self.piper.GetArmHighSpdInfoMsgs().motor_5.effort/1000
        effort_5:float = self.piper.GetArmHighSpdInfoMsgs().motor_6.effort/1000
        pos_list = [joint_0, joint_1, joint_2, joint_3, joint_4, joint_5]
        vel_list = [vel_0, vel_1, vel_2, vel_3, vel_4, vel_5]
        eff_list = [effort_0, effort_1, effort_2, effort_3, effort_4, effort_5]
        if self.gripper_exist:
            pos_list.append(self.piper.GetArmGripperMsgs().gripper_state.grippers_angle / 1000000)
            eff_list.append(self.piper.GetArmGripperMsgs().gripper_state.grippers_effort / 1000)
        self.joint_states.position = pos_list
        self.joint_states.velocity = vel_list
        self.joint_states.effort = eff_list

        self.joint_states_feedback.position = list(pos_list)
        self.joint_states_feedback.velocity = list(vel_list)
        self.joint_states_feedback.effort = list(eff_list)
        self.joint_states_feedback.header.stamp = self.joint_states.header.stamp
        # 发布所有消息
        if any(abs(pos) > 3.5 for pos in self.joint_states_feedback.position):
            self.get_logger().warn("Joint state abnormal: value exceeds ±3.5 rad")
        else:
            self.joint_feedback_pub.publish(self.joint_states_feedback)
            self.joint_pub.publish(self.joint_states)

    def PublishArmCtrlAndGripper(self):
        if self.gripper_exist:
            new_time = max(self.piper.GetArmJointCtrl().time_stamp, self.piper.GetArmGripperCtrl().time_stamp)
        else:
            new_time = self.piper.GetArmJointCtrl().time_stamp
        self.joint_ctrl.header.stamp = self.float_to_ros_time(new_time)
        jc = self.piper.GetArmJointCtrl().joint_ctrl
        ctrl_pos = [_wrap_to_pi((getattr(jc, f'joint_{i}') / 1000) * 0.017444) for i in range(1, 7)]
        if self.gripper_exist:
            ctrl_pos.append(self.piper.GetArmGripperCtrl().gripper_ctrl.grippers_angle / 1000000)
        self.joint_ctrl.position = ctrl_pos
        self.joint_ctrl_pub.publish(self.joint_ctrl)

    def PublishArmEndPose(self):
        new_time = self.piper.GetArmEndPoseMsgs().time_stamp
        # End effector pose
        endpos = Pose()
        endpos.position.x = self.piper.GetArmEndPoseMsgs().end_pose.X_axis / 1000000
        endpos.position.y = self.piper.GetArmEndPoseMsgs().end_pose.Y_axis / 1000000
        endpos.position.z = self.piper.GetArmEndPoseMsgs().end_pose.Z_axis / 1000000
        roll = self.piper.GetArmEndPoseMsgs().end_pose.RX_axis / 1000
        pitch = self.piper.GetArmEndPoseMsgs().end_pose.RY_axis / 1000
        yaw = self.piper.GetArmEndPoseMsgs().end_pose.RZ_axis / 1000
        roll = math.radians(roll)
        pitch = math.radians(pitch)
        yaw = math.radians(yaw)
        quaternion = R.from_euler('xyz', [roll, pitch, yaw]).as_quat()
        endpos.orientation.x = quaternion[0]
        endpos.orientation.y = quaternion[1]
        endpos.orientation.z = quaternion[2]
        endpos.orientation.w = quaternion[3]
        self.end_pose_pub.publish(endpos)
        #  时间戳的endpose
        end_pos_stamp = PoseStamped()
        end_pos_stamp.pose = endpos
        end_pos_stamp.header.stamp = self.float_to_ros_time(new_time)
        # end_pos_stamp.header.stamp = self.get_clock().now().to_msg()
        self.end_pose_stamped_pub.publish(end_pos_stamp)

    def pos_callback(self, pos_data):
        """Callback function for subscribing to the end effector pose

        Args:
            pos_data (): The position data
        """
        factor = 180 / 3.1415926
        self.get_logger().info(f"Received PosCmd:")
        self.get_logger().info(f"x: {pos_data.x}")
        self.get_logger().info(f"y: {pos_data.y}")
        self.get_logger().info(f"z: {pos_data.z}")
        self.get_logger().info(f"roll: {pos_data.roll}")
        self.get_logger().info(f"pitch: {pos_data.pitch}")
        self.get_logger().info(f"yaw: {pos_data.yaw}")
        self.get_logger().info(f"gripper: {pos_data.gripper}")
        self.get_logger().info(f"mode1: {pos_data.mode1}")
        self.get_logger().info(f"mode2: {pos_data.mode2}")
        x = round(pos_data.x*1000) * 1000
        y = round(pos_data.y*1000) * 1000
        z = round(pos_data.z*1000) * 1000
        rx = round(pos_data.roll*1000*factor)
        ry = round(pos_data.pitch*1000*factor)
        rz = round(pos_data.yaw*1000*factor)
        if(self.GetEnableFlag()):
            self._ensure_motion_mode(0x00, 50)  # MOVE P
            self.piper.EndPoseCtrl(x, y, z, rx, ry, rz)
            gripper = round(pos_data.gripper * 1000 * 1000)
            if pos_data.gripper > 80000:
                gripper = 80000
            if pos_data.gripper < 0:
                gripper = 0
            if self.gripper_exist:
                self.piper.GripperCtrl(abs(gripper), 1000, 0x01, 0)

    # Joint limits (deg) of the PiPER firmware / SDK: the hold target is clamped into them
    _JOINT_LIM_DEG = ((-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-120, 120))

    def _hold_measured_pose(self):
        """Before (re)enabling: joint target = the MEASURED pose, at 10 % speed, so the motors hold the arm where it is.
        The firmware starts with a joint target of 0: enabling without this drove the arm to the zero pose at ~135 deg/s
        (B2, 2026-10-21: the sagged wrist j5 snapped 21 deg). Clamped into the joint limits (a joint resting just past
        a limit, e.g. j2 -2.4 deg, is brought to the limit slowly). The motion-mode cache is reset so the next command's
        speed is sent again."""
        js = self.piper.GetArmJointMsgs().joint_state
        q = [getattr(js, f'joint_{i}') for i in range(1, 7)]                     # 0.001 deg, same units as JointCtrl
        q = [int(min(max(v, lo * 1000), hi * 1000)) for v, (lo, hi) in zip(q, self._JOINT_LIM_DEG)]
        self.piper.MotionCtrl_2(0x01, 0x01, 10)
        self.piper.JointCtrl(*q)
        self._motion_mode = (0x01, 10)
        self._motion_sent_at = time.time()

    def _gripper_enable_hold(self):
        """Enable the gripper at its current opening. It used to be enabled with target 0, which
        closed it (dropping anything held) on every driver start / enable."""
        if not self.gripper_exist:
            return
        held = abs(int(self.piper.GetArmGripperMsgs().gripper_state.grippers_angle))  # 0.001 mm
        self.piper.GripperCtrl(held, 1000, 0x01, 0)

    def _update_gripper_present(self):
        """Gripper attached <=> its relayed feedback is ever non-zero. Absent after 2 s of all-zero
        feedback. Called from the 200 Hz publish thread; publishes only on change."""
        g = self.piper.GetArmGripperMsgs().gripper_state
        now = time.time()
        if not self.gripper_exist:
            present = False
        elif g.grippers_angle or g.grippers_effort or g.status_code:
            self._gripper_zero_since = now
            present = True
        elif now - self._gripper_zero_since > 2.0:
            present = False
        else:
            return  # undecided
        if present != self.gripper_present:
            self.gripper_present = present
            self.gripper_present_pub.publish(Bool(data=present))
            self.get_logger().info(f"Gripper {'detected' if present else 'not detected'}")

    def _ensure_motion_mode(self, move_mode, speed):
        """Send MotionCtrl_2 only when the move mode / speed changes, after (re)enable, or (at most
        1 Hz) when the arm reports it has left CAN control mode."""
        now = time.time()
        want = (move_mode, speed)
        if want == self._motion_mode:
            if self.piper.GetArmStatus().arm_status.ctrl_mode == 0x01 or now - self._motion_sent_at < 1.0:
                return
            self.get_logger().warn("Arm left CAN control mode; re-sending MotionCtrl_2",
                                   throttle_duration_sec=5.0)
        self.piper.MotionCtrl_2(0x01, move_mode, speed)
        self._motion_mode = want
        self._motion_sent_at = now

    def joint_callback(self, joint_data):
        """Callback function for joint angles

        Args:
            joint_data (): The joint data
        """
        factor = 57324.840764  # 1000*180/3.14
        # self.get_logger().info(f"Received Joint States:")

        # 创建一个字典来存储关节名称与位置的映射
        joint_positions = {}
        joint_6 = 0

        # 遍历joint_data.name来映射位置
        # Safety: only act on complete, finite arm commands. A partial JointState used to send the
        # missing joints to 0 at 100% speed (joint_positions.get(name, 0) below).
        if len(joint_data.position) < len(joint_data.name):
            self.get_logger().warn("Ignoring JointState with fewer positions than names",
                                   throttle_duration_sec=2.0)
            return
        for idx, joint_name in enumerate(joint_data.name):
            self.get_logger().debug(f"{joint_name}: {joint_data.position[idx]}")
            if not math.isfinite(joint_data.position[idx]):
                self.get_logger().warn(f"Ignoring JointState: {joint_name} is not finite",
                                       throttle_duration_sec=2.0)
                return
            joint_positions[joint_name.replace('joint_', 'joint')] = round(joint_data.position[idx] * factor)
        missing = [f"joint{i}" for i in range(1, 7) if f"joint{i}" not in joint_positions]
        if missing:
            self.get_logger().warn(f"Ignoring JointState without {', '.join(missing)}",
                                   throttle_duration_sec=2.0)
            return
        
        # 获取第7个关节的位置
        if len(joint_data.position) >= 7:
            # self.get_logger().info(f"joint_7: {joint_data.position[6]}")
            joint_6 = round(joint_data.position[6] * 1000 * 1000)
            joint_6 = joint_6 * self.gripper_val_mutiple

        # 控制电机速度
        if self.GetEnableFlag():
            if joint_data.velocity != []:
                all_zeros = all(v == 0 for v in joint_data.velocity)
            else:
                all_zeros = True
            speed = 100
            if not all_zeros and len(joint_data.velocity) == 7:
                speed = int(clip(round(joint_data.velocity[6]), 1, 100))
                self.get_logger().debug(f"vel_all: {speed}")
            self._ensure_motion_mode(0x01, speed)  # CAN control, MOVE J

            # 使用关节名称来动态控制关节
            self.piper.JointCtrl(
                joint_positions.get('joint1', 0),
                joint_positions.get('joint2', 0),
                joint_positions.get('joint3', 0),
                joint_positions.get('joint4', 0),
                joint_positions.get('joint5', 0),
                joint_positions.get('joint6', 0)
            )

            # 夹爪控制
            # Only command the gripper when the message carries a gripper value (7th position).
            # Arm-only commands (e.g. the IK, 6 joints) used to send GripperCtrl(0) = close, every message.
            if self.gripper_exist and len(joint_data.position) >= 7:
                if len(joint_data.effort) >= 7:
                    gripper_effort = clip(joint_data.effort[6], 0.5, 3)
                    # self.get_logger().info(f"gripper_effort: {gripper_effort}")
                    if not math.isnan(gripper_effort):
                        gripper_effort = round(gripper_effort * 1000)
                    else:
                        # self.get_logger().warning("Gripper effort is NaN, using default value.")
                        gripper_effort = 1000  # 设置默认值
                    self.piper.GripperCtrl(abs(joint_6), gripper_effort, 0x01, 0)
                else:
                    self.piper.GripperCtrl(abs(joint_6), 1000, 0x01, 0)


    GRIPPER_MAX_WIDTH_M = 0.07  # piper_sdk gripper_range [0, 0.07] m

    def gripper_callback(self, msg: Float32):
        """Set the gripper opening (total width between fingers, m). 0 closes it fully."""
        w = float(msg.data)
        if not math.isfinite(w):
            self.get_logger().warn("Ignoring non-finite gripper command", throttle_duration_sec=2.0)
            return
        if not self.gripper_exist or not self.GetEnableFlag():
            return
        w = min(max(w, 0.0), self.GRIPPER_MAX_WIDTH_M)
        self.piper.GripperCtrl(round(w * 1e6), 1000, 0x01, 0)  # units: 0.001 mm, effort 1 N·m

    def enable_callback(self, enable_flag: Bool):
        """Callback function for enabling the robotic arm

        Args:
            enable_flag (): Boolean flag
        """
        self.get_logger().info(f"Received enable flag:")
        self.get_logger().info(f"enable_flag: {enable_flag.data}")
        if enable_flag.data:
            self.__enable_flag = True
            self._motion_mode = None
            self._hold_measured_pose()
            self.piper.EnableArm(7)
            if self.gripper_exist:
                self.piper.GripperCtrl(0, 1000, 0x02, 0)
                self._gripper_enable_hold()
        else:
            self.__enable_flag = False
            self.piper.DisableArm(7)
            if self.gripper_exist:
                self.piper.GripperCtrl(0, 1000, 0x02, 0)

    def handle_enable_service(self, req, resp):
        """Handle enable service for the robotic arm"""
        self.get_logger().info(f"Received request: {req.enable_request}")
        enable_flag = False
        loop_flag = False
        # Set timeout duration (seconds)
        timeout = 5
        # Record the time before entering the loop
        start_time = time.time()
        while not loop_flag:
            elapsed_time = time.time() - start_time
            self.get_logger().info(f"--------------------")
            enable_list = []
            enable_list.append(self.piper.GetArmLowSpdInfoMsgs().motor_1.foc_status.driver_enable_status)
            enable_list.append(self.piper.GetArmLowSpdInfoMsgs().motor_2.foc_status.driver_enable_status)
            enable_list.append(self.piper.GetArmLowSpdInfoMsgs().motor_3.foc_status.driver_enable_status)
            enable_list.append(self.piper.GetArmLowSpdInfoMsgs().motor_4.foc_status.driver_enable_status)
            enable_list.append(self.piper.GetArmLowSpdInfoMsgs().motor_5.foc_status.driver_enable_status)
            enable_list.append(self.piper.GetArmLowSpdInfoMsgs().motor_6.foc_status.driver_enable_status)

            if req.enable_request:
                enable_flag = all(enable_list)
                self._motion_mode = None
                self._hold_measured_pose()
                self.piper.EnableArm(7)
                self._gripper_enable_hold()
            else:
                enable_flag = any(enable_list)
                self.piper.DisableArm(7)
                self.piper.GripperCtrl(0, 1000, 0x02, 0)

            self.get_logger().info(f"Enable status: {enable_flag}")
            self.__enable_flag = enable_flag
            self.get_logger().info(f"--------------------")

            if enable_flag == req.enable_request:
                loop_flag = True
                enable_flag = True
            else:
                loop_flag = False
                enable_flag = False

            # Check if timeout duration has been exceeded
            if elapsed_time > timeout:
                self.get_logger().info(f"Timeout...")
                enable_flag = False
                loop_flag = True
                break

            time.sleep(0.5)

        resp.enable_response = enable_flag
        self.get_logger().info(f"Returning response: {resp.enable_response}")
        return resp


def _wrap_to_pi(ang):
    return math.atan2(math.sin(ang), math.cos(ang))


def _shutdown():
    # SIGINT (launch stop) already shuts the context down; a second rclpy.shutdown() raised RCLError
    if rclpy.ok():
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    piper_single_node = PiperRosNode()
    try:
        rclpy.spin(piper_single_node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        piper_single_node.destroy_node()
        _shutdown()
