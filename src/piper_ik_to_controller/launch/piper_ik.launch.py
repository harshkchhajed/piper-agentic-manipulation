import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # --- Launch Arguments ---
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    # --- Get Package Paths ---
    pkg_piper_ik = get_package_share_directory("piper_ik_to_controller")
    pkg_piper_description = get_package_share_directory("piper_description")

    # --- Load Configuration and Robot Model ---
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
        parameters=[
            {
                "filter_type": "kalman",
                "use_sim_time": use_sim_time
            }
        ],
    )

    # --- VELOCITY IK CONTROLLER NODE ---
    # Points to the new executable, and overrides the node name so the YAML params load correctly.
    piper_ik_node = Node(
        package="piper_ik_to_controller",
        executable="piper_ik_to_controller_velocity",
        name="piper_ik_to_controller_node", 
        output="screen",
        parameters=[params_file, {"robot_description": robot_description, "use_sim_time": use_sim_time}],
    )

    # --- Create and Return the Launch Description ---
    return LaunchDescription(
        [
            use_sim_time_arg,
            pose_filter_node,
            piper_ik_node,
        ]
    )