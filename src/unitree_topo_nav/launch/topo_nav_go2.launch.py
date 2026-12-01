from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    topology_file = LaunchConfiguration("topology_file")
    params_file = LaunchConfiguration("params_file")
    start_go2_bridge = LaunchConfiguration("start_go2_bridge")

    pkg_topo_nav = FindPackageShare("unitree_topo_nav")
    pkg_unitree_bridge = FindPackageShare("unitree_cmd_vel_bridge")

    topo_nav_node = Node(
        package="unitree_topo_nav",
        executable="topo_nav_node",
        name="topo_nav_node",
        output="screen",
        parameters=[
            params_file,
            {
                "use_sim_time": use_sim_time,
                "topology_file": topology_file,
            },
        ],
    )

    go2_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [pkg_unitree_bridge, "launch", "go2_cmd_vel_bridge.launch.py"]
            )
        ),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
        condition=IfCondition(start_go2_bridge),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("topology_file", default_value=""),
            DeclareLaunchArgument(
                "params_file",
                default_value=PathJoinSubstitution(
                    [pkg_topo_nav, "config", "topo_nav_go2.yaml"]
                ),
            ),
            DeclareLaunchArgument("start_go2_bridge", default_value="false"),
            topo_nav_node,
            go2_bridge_launch,
        ]
    )
