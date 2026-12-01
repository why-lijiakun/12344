import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    config_file = os.path.join(
        get_package_share_directory("unitree_cmd_vel_bridge"),
        "config",
        "a2.yaml",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use /clock from rosbag or simulation.",
            ),
            Node(
                package="unitree_cmd_vel_bridge",
                executable="unitree_cmd_vel_bridge_node",
                name="unitree_a2_cmd_vel_bridge",
                output="screen",
                parameters=[
                    config_file,
                    {"use_sim_time": use_sim_time},
                ],
            ),
        ]
    )
