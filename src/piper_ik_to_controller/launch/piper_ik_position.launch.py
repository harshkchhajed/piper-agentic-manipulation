import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def launch_setup(context):
    mode = LaunchConfiguration("mode").perform(context)
    if mode not in ("sim", "real"):
        raise RuntimeError(f"mode must be 'sim' or 'real', got '{mode}'")
    sim = mode == "sim"

    # --- Get Package Paths ---
    pkg_piper_ik = get_package_share_directory("piper_ik_to_controller")
    pkg_piper_description = get_package_share_directory("piper_description")

    # --- Load Configuration and Robot Model ---
    # We use the same config file because the parameters (gains, limits) are shared
    params_file = os.path.join(pkg_piper_ik, "config", "piper_ik.yaml")
    urdf_path = os.path.join(pkg_piper_description, "urdf", "piper_description.xacro")
    robot_description = Command(["xacro ", urdf_path])

    # Pose Filter Node
    # Subscribes to "/target_pose_raw" -> Publishes "/target_pose"
    pose_filter_node = Node(
        package="piper_ik_to_controller",
        executable="pose_filter_node",
        name="pose_filter_node",
        output="screen",
        # Wall clock: dt comes from the (wall-timed) teleop stream, not sim /clock
        parameters=[{"filter_type": "kalman"}],
    )

    if sim:
        # Sim: read Gazebo joint_state_broadcaster; keep IK's JointState
        # command off /joint_states so JSB is its only publisher.
        topics = {"joint_state_topic": "/joint_states",
                  "joint_command_topic": "/piper_ik/joint_command"}
    else:
        # Real: piper driver feedback in, driver command (joint_ctrl_single -> /joint_states) out
        topics = {"joint_state_topic": "/joint_states_feedback",
                  "joint_command_topic": "/joint_states"}

    # --- Position Controller Node ---
    piper_ik_node = Node(
        package="piper_ik_to_controller",
        executable="piper_ik_to_controller_position",
        name="piper_ik_to_controller",
        output="screen",
        parameters=[
            params_file,
            {"robot_description": robot_description},
            {"use_sim_time": sim},
            topics,
        ],
    )

    # App gripper slider (/gripper, 0 closed .. 1 open) -> Gazebo gripper_controller / piper driver gripper_cmd
    gripper_node = Node(
        package="piper_teleop_bridge",
        executable="gripper_teleop",
        name="gripper_teleop",
        output="screen",
    )

    nodes = [pose_filter_node, piper_ik_node, gripper_node]
    if not sim:
        # Sim: Gazebo launch owns robot_state_publisher. Real: TF from measured
        # joints (/joint_states carries IK commands on the real robot).
        nodes.append(Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            # publish_frequency caps TF (default 20 Hz); the driver publishes joints at ~200 Hz
            parameters=[{"robot_description": robot_description, "publish_frequency": 100.0}],
            remappings=[("joint_states", "/joint_states_single")],
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="sim",
                              description="sim (Gazebo) or real (piper CAN driver)"),
        OpaqueFunction(function=launch_setup),
    ])
