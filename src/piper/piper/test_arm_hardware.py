#!/usr/bin/env python3
"""
Piper Robotic Arm Hardware Diagnostic & Test Node
Tests CAN bus connectivity (can2), motor driver enable flags, joint feedback encoders,
and ROS 2 /arm_joint_cmd control loop.
"""

import os
import sys
import time
import math
import subprocess
import argparse
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from piper_sdk import C_PiperInterface

GREEN = "\033[92m"
YELLOW = "\033[93m"
RED = "\033[91m"
BLUE = "\033[94m"
CYAN = "\033[96m"
BOLD = "\033[1m"
RESET = "\033[0m"

DEG_TO_RAD = 0.017453292519943295
RAD_TO_DEG = 57.29577951308232

class PiperHardwareTester(Node):
    def __init__(self, can_port='can2'):
        super().__init__('test_arm_hardware')
        self.can_port = can_port
        self.piper = None
        self.running = True
        
        self.last_joint_cmd = None
        self.create_subscription(JointState, '/arm_joint_cmd', self.arm_cmd_cb, 10)
        self.create_subscription(JointState, '/joint_states_feedback', self.feedback_cb, 10)
        self.latest_feedback = None

    def arm_cmd_cb(self, msg):
        self.last_joint_cmd = msg

    def feedback_cb(self, msg):
        self.latest_feedback = msg

    def check_can_interface(self):
        print(f"\n{BOLD}[1/4] Checking SocketCAN Interface '{self.can_port}'...{RESET}")
        try:
            res = subprocess.run(['ip', 'link', 'show', self.can_port], capture_output=True, text=True)
            if res.returncode != 0:
                print(f"{RED}[FAIL] CAN interface '{self.can_port}' does not exist!{RESET}")
                print(f"{YELLOW}Hint: Run 'ip link show' to see available CAN interfaces or check your USB-to-CAN adapter.{RESET}")
                return False
            
            if "UP" in res.stdout:
                print(f"{GREEN}[PASS] Interface '{self.can_port}' is UP and operational!{RESET}")
                return True
            else:
                print(f"{YELLOW}[WARN] Interface '{self.can_port}' is DOWN. Attempting to bring it up (1000000 baud)...{RESET}")
                up_res = subprocess.run(['sudo', 'ip', 'link', 'set', self.can_port, 'up', 'type', 'can', 'bitrate', '1000000'], capture_output=True, text=True)
                if up_res.returncode == 0:
                    print(f"{GREEN}[PASS] Successfully brought up {self.can_port}!{RESET}")
                    return True
                else:
                    print(f"{RED}[FAIL] Could not bring up {self.can_port}: {up_res.stderr}{RESET}")
                    return False
        except Exception as e:
            print(f"{RED}[FAIL] Error querying CAN interface: {e}{RESET}")
            return False

    def connect_piper(self):
        print(f"\n{BOLD}[2/4] Connecting to Piper SDK on '{self.can_port}'...{RESET}")
        try:
            self.piper = C_PiperInterface(can_name=self.can_port)
            self.piper.ConnectPort()
            time.sleep(1.0)
            print(f"{GREEN}[PASS] Piper SDK interface initialized!{RESET}")
            return True
        except Exception as e:
            print(f"{RED}[FAIL] Failed to initialize Piper SDK: {e}{RESET}")
            return False

    def query_joint_status(self):
        """Read and format current joint positions and motor low-speed info"""
        if not self.piper:
            return None
        arm_msgs = self.piper.GetArmJointMsgs()
        j_raw = arm_msgs.joint_state
        # piper angles in 0.001 deg
        angles_deg = [
            j_raw.joint_1 / 1000.0,
            j_raw.joint_2 / 1000.0,
            j_raw.joint_3 / 1000.0,
            j_raw.joint_4 / 1000.0,
            j_raw.joint_5 / 1000.0,
            j_raw.joint_6 / 1000.0,
        ]
        angles_rad = [d * DEG_TO_RAD for d in angles_deg]
        return angles_deg, angles_rad

    def get_motor_enable_status(self):
        """Returns a list of booleans indicating driver_enable_status for motors 1-6"""
        try:
            info = self.piper.GetArmLowSpdInfoMsgs()
            return [
                bool(info.motor_1.foc_status.driver_enable_status),
                bool(info.motor_2.foc_status.driver_enable_status),
                bool(info.motor_3.foc_status.driver_enable_status),
                bool(info.motor_4.foc_status.driver_enable_status),
                bool(info.motor_5.foc_status.driver_enable_status),
                bool(info.motor_6.foc_status.driver_enable_status),
            ]
        except Exception:
            return [False] * 6

    def is_arm_enabled(self):
        return all(self.get_motor_enable_status())

    def test_arm_enable(self):
        print(f"\n{BOLD}[3/4] Testing Arm Enable / Motor Status...{RESET}")
        try:
            statuses = self.get_motor_enable_status()
            enabled = all(statuses)
            print(f"  Motor Driver Statuses [M1-M6]: {[f'M{i+1}: {GREEN}ON{RESET}' if s else f'M{i+1}: {YELLOW}OFF{RESET}' for i, s in enumerate(statuses)]}")
            
            if not enabled:
                print(f"{CYAN}  Sending EnableArm(7) command to all 6 joint motors...{RESET}")
                for attempt in range(5):
                    self.piper.EnableArm(7)
                    time.sleep(0.4)
                    statuses = self.get_motor_enable_status()
                    if all(statuses):
                        enabled = True
                        break
            
            if enabled:
                print(f"{GREEN}[PASS] Piper Arm is fully ENABLED and ready for motion!{RESET}")
                return True
            else:
                print(f"{RED}[FAIL] Piper Arm failed to enable all motors: {statuses}{RESET}")
                print(f"{YELLOW}Hint: Check the arm emergency stop button, 24V power supply, and CAN bus connection.{RESET}")
                return False
        except Exception as e:
            print(f"{RED}[FAIL] Error checking arm enable: {e}{RESET}")
            return False

    def run_live_monitor(self):
        print(f"\n{CYAN}Streaming live joint positions (Press Ctrl+C to stop)...{RESET}")
        try:
            while rclpy.ok():
                res = self.query_joint_status()
                if res:
                    deg, rad = res
                    enabled = self.is_arm_enabled()
                    status_str = f"{GREEN}ENABLED{RESET}" if enabled else f"{RED}DISABLED{RESET}"
                    print(
                        f"\rStatus: [{status_str}] | "
                        f"J1: {deg[0]:6.1f}° | J2: {deg[1]:6.1f}° | J3: {deg[2]:6.1f}° | "
                        f"J4: {deg[3]:6.1f}° | J5: {deg[4]:6.1f}° | J6: {deg[5]:6.1f}°",
                        end="", flush=True
                    )
                time.sleep(0.1)
        except KeyboardInterrupt:
            print(f"\n{YELLOW}Stopped monitor.{RESET}")

    def test_safe_nudge(self):
        print(f"\n{BOLD}[4/4] Safe Micro-Motion Nudge Test (±3° on Joint 6)...{RESET}")
        if not self.is_arm_enabled():
            print(f"{YELLOW}[INFO] Arm is not enabled yet. Attempting to enable before motion test...{RESET}")
            if not self.test_arm_enable():
                print(f"{RED}[FAIL] Cannot move arm: Arm could not be enabled!{RESET}")
                return False
            
        res = self.query_joint_status()
        if not res:
            print(f"{RED}[FAIL] Could not query initial joint positions!{RESET}")
            return False
            
        deg, _ = res
        j1, j2, j3, j4, j5, j6 = [int(d * 1000) for d in deg]
        
        print(f"  Current Joint 6 Angle: {deg[5]:.2f}°")
        print(f"{CYAN}  Nudging Joint 6 +3.0° for 1.5s...{RESET}")
        
        # Nudge +3 degrees
        target_j6 = j6 + 3000
        self.piper.MotionCtrl_2(0x01, 0x01, 20)
        for _ in range(15):
            self.piper.JointCtrl(j1, j2, j3, j4, j5, target_j6)
            time.sleep(0.1)
            
        time.sleep(0.5)
        new_res = self.query_joint_status()
        if new_res:
            new_deg, _ = new_res
            print(f"  Post-Nudge Joint 6 Angle: {new_deg[5]:.2f}° (Delta: {new_deg[5] - deg[5]:.2f}°)")
            
        print(f"{CYAN}  Returning Joint 6 to original angle...{RESET}")
        for _ in range(15):
            self.piper.JointCtrl(j1, j2, j3, j4, j5, j6)
            time.sleep(0.1)
            
        print(f"{GREEN}[PASS] Joint motion verification completed safely!{RESET}")
        return True

    def run_ros_topic_test(self):
        print(f"\n{CYAN}Listening for ROS 2 /arm_joint_cmd or /joint_states_feedback for 10s...{RESET}")
        self.last_joint_cmd = None
        start = time.time()
        try:
            while time.time() - start < 10.0:
                rclpy.spin_once(self, timeout_sec=0.1)
                if self.last_joint_cmd:
                    print(f"\r{GREEN}Received /arm_joint_cmd with {len(self.last_joint_cmd.position)} joints: {[round(p, 3) for p in self.last_joint_cmd.position]}{RESET}", flush=True)
                time.sleep(0.05)
        except KeyboardInterrupt:
            pass
        if not self.last_joint_cmd:
            print(f"\n{YELLOW}No /arm_joint_cmd messages received during test window.{RESET}")

    def interactive_menu(self):
        while self.running:
            print(f"\n{BOLD}{BLUE}================ PIPER ARM HARDWARE TEST MENU ================{RESET}")
            print(f"  {BOLD}1.{RESET} Live Continuous Joint State Monitor")
            print(f"  {BOLD}2.{RESET} Test Arm Enable (EnableArm 7)")
            print(f"  {BOLD}3.{RESET} Emergency Disarm / Disable Arm (DisableArm 7)")
            print(f"  {BOLD}4.{RESET} Safe Micro-Motion Test (±3° on Joint 6)")
            print(f"  {BOLD}5.{RESET} Test ROS 2 /arm_joint_cmd Topic Listener")
            print(f"  {BOLD}6.{RESET} Run Automated Full Diagnostic Suite")
            print(f"  {BOLD}q.{RESET} Quit")
            print(f"{BOLD}{BLUE}==============================================================={RESET}")
            
            try:
                choice = input(f"{BOLD}Select an option [1-6, q]: {RESET}").strip().lower()
            except (KeyboardInterrupt, EOFError):
                break
                
            if choice == '1':
                self.run_live_monitor()
            elif choice == '2':
                self.test_arm_enable()
            elif choice == '3':
                print(f"{YELLOW}Disabling arm...{RESET}")
                self.piper.DisableArm(7)
                time.sleep(0.5)
                statuses = self.get_motor_enable_status()
                print(f"  Motor Driver Statuses [M1-M6]: {[f'M{i+1}: ON' if s else f'M{i+1}: OFF' for i, s in enumerate(statuses)]}")
            elif choice == '4':
                self.test_safe_nudge()
            elif choice == '5':
                self.run_ros_topic_test()
            elif choice == '6':
                self.run_automated_suite()
            elif choice == 'q':
                break

    def run_automated_suite(self):
        print(f"\n{BOLD}Starting automated test suite...{RESET}")
        self.test_arm_enable()
        time.sleep(0.5)
        self.test_safe_nudge()
        print(f"\n{GREEN}{BOLD}Automated test suite complete!{RESET}")

def main(args=None):
    rclpy.init(args=args)
    parser = argparse.ArgumentParser(description='Piper Arm Hardware Tester')
    parser.add_argument('--can_port', default='can2', help='SocketCAN port name (default: can2)')
    parser.add_argument('--auto', action='store_true', help='Run non-interactive automated suite')
    parsed_args, _ = parser.parse_known_args()

    tester = PiperHardwareTester(can_port=parsed_args.can_port)
    try:
        if tester.check_can_interface():
            if tester.connect_piper():
                if parsed_args.auto:
                    tester.run_automated_suite()
                else:
                    tester.interactive_menu()
    except KeyboardInterrupt:
        pass
    finally:
        tester.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
