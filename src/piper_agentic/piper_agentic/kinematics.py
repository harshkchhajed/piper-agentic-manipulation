"""PiPER arm kinematics for the pick scripts: the arm chain piper_base_link -> gripper_base with the TCP at the
gripper centre (0.0976 m along the tip z axis), exactly as the original development code built it for the
2026-10-21 runs. The chain is read from urdf/piper_arm_chain.urdf (extracted from that code's URDF)."""
import os
import numpy as np
from piper_agentic.arm_kinematics import ArmKinematics

TCP = np.array([0.0, 0.0, 0.0976])
_K = None


def urdf_path():
    """The installed share copy when ROS is sourced; the source tree otherwise (tests, offline use)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('piper_agentic'), 'urdf', 'piper_arm_chain.urdf')
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'urdf', 'piper_arm_chain.urdf')


def kin():
    """Arm kinematics with the TCP as the tip: errors are TCP errors."""
    global _K
    if _K is None:
        with open(urdf_path()) as f:
            _K = ArmKinematics(f.read(), tool=TCP)
    return _K
