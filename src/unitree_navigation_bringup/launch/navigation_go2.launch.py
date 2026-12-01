from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_profile = LaunchConfiguration("robot_profile")
    map_dir = LaunchConfiguration("map_dir")
    map_basename = LaunchConfiguration("map_basename")
    topology_file = LaunchConfiguration("topology_file")
    topo_nav_params_file = LaunchConfiguration("topo_nav_params_file")
    start_localizer = LaunchConfiguration("start_localizer")
    start_topo_nav = LaunchConfiguration("start_topo_nav")
    start_safety_supervisor = LaunchConfiguration("start_safety_supervisor")
    start_local_planner = LaunchConfiguration("start_local_planner")
    start_bridge = LaunchConfiguration("start_bridge")
    safety_profile = LaunchConfiguration("safety_profile")
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_profile", default_value="go2"),
            DeclareLaunchArgument("map_dir", default_value=""),
            DeclareLaunchArgument("map_basename", default_value="pgo_global_map"),
            DeclareLaunchArgument("topology_file", default_value=""),
            DeclareLaunchArgument("topo_nav_params_file", default_value=""),
            DeclareLaunchArgument("start_localizer", default_value="true"),
            DeclareLaunchArgument("start_topo_nav", default_value="true"),
            DeclareLaunchArgument("start_safety_supervisor", default_value="true"),
            DeclareLaunchArgument("start_local_planner", default_value="false"),
            DeclareLaunchArgument("start_bridge", default_value="true"),
            DeclareLaunchArgument("safety_profile", default_value="test"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("unitree_navigation_bringup"), "launch", "navigation.launch.py"]
                    )
                ),
                launch_arguments={
                    "robot_profile": robot_profile,
                    "map_dir": map_dir,
                    "map_basename": map_basename,
                    "topology_file": topology_file,
                    "topo_nav_params_file": topo_nav_params_file,
                    "start_localizer": start_localizer,
                    "start_topo_nav": start_topo_nav,
                    "start_safety_supervisor": start_safety_supervisor,
                    "start_local_planner": start_local_planner,
                    "start_bridge": start_bridge,
                    "safety_profile": safety_profile,
                    "use_sim_time": use_sim_time,
                }.items(),
            ),
        ]
    )
