import launch
import launch_ros.actions

from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration("namespace")
    config_file = LaunchConfiguration("config_file")
    lio_config_file = LaunchConfiguration("lio_config_file")
    rviz = LaunchConfiguration("rviz")

    config_path = PathJoinSubstitution(
        [FindPackageShare("fastlio2"), "config", lio_config_file]
    )

    rviz_cfg = PathJoinSubstitution(
        [FindPackageShare("fastlio2"), "rviz", "fastlio2.rviz"]
    )

    return launch.LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                default_value="fastlio2",
                description="Namespace for fastlio2 node.",
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value="fastlio_go2.yaml",
                description="Backward-compatible alias for LIO config yaml under fastlio2/config.",
            ),
            DeclareLaunchArgument(
                "lio_config_file",
                default_value=config_file,
                description="LIO config yaml under fastlio2/config. Overrides config_file when both are provided.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Start RViz2 or not.",
            ),
            launch_ros.actions.Node(
                package="fastlio2",
                namespace=namespace,
                executable="lio_node",
                name="lio_node",
                output="screen",
                parameters=[{"config_path": config_path}],
            ),
            launch_ros.actions.Node(
                package="rviz2",
                namespace=namespace,
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_cfg],
                condition=IfCondition(rviz),
            ),
        ]
    )
