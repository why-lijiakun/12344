from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from unitree_navigation_bringup.profile_validation import (
    as_bool,
    load_profile_file,
    resolve_topology_file,
    validate_requested_components,
    validate_map_arguments,
    validate_safety_profile,
    validate_robot_profile,
)


def _profile_default(profile, section, key, fallback=""):
    value = profile.get(section, {}).get(key, fallback)
    return str(value)


def _navigation_setup(context):
    robot_profile = LaunchConfiguration("robot_profile").perform(context).strip()
    validate_robot_profile(robot_profile)
    bringup_share = Path(get_package_share_directory("unitree_navigation_bringup"))
    profile = load_profile_file(bringup_share / "config" / "profiles" / f"{robot_profile}.yaml")

    safety_profile = LaunchConfiguration("safety_profile").perform(context).strip()
    validate_safety_profile(profile, safety_profile)
    validate_requested_components(
        LaunchConfiguration("start_safety_supervisor").perform(context),
        LaunchConfiguration("start_local_planner").perform(context),
        LaunchConfiguration("start_bridge").perform(context),
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    map_dir_value = LaunchConfiguration("map_dir").perform(context).strip()
    map_basename_value = LaunchConfiguration("map_basename").perform(context).strip()
    start_localizer_value = LaunchConfiguration("start_localizer").perform(context)
    start_topo_nav_value = LaunchConfiguration("start_topo_nav").perform(context)
    topology_file_raw = LaunchConfiguration("topology_file").perform(context)
    validate_map_arguments(
        map_dir_value,
        topology_file_raw,
        start_localizer_value,
        start_topo_nav_value,
    )
    topology_file_value = resolve_topology_file(
        map_dir_value,
        topology_file_raw,
    )
    topo_nav_params_override = LaunchConfiguration("topo_nav_params_file").perform(context).strip()

    actions = []
    if as_bool(LaunchConfiguration("start_safety_supervisor").perform(context)):
        actions.append(
            Node(
                package="unitree_nav_safety",
                executable="nav_safety_supervisor",
                name="nav_safety_supervisor",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "cmd_vel_nav_topic": "/cmd_vel_nav",
                        "cmd_vel_topic": "/cmd_vel",
                    }
                ],
            )
        )

    if as_bool(start_localizer_value):
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("localizer"), "launch", "localizer_launch.py"]
                    )
                ),
                launch_arguments={
                    "robot_profile": robot_profile,
                    "map_dir": map_dir_value,
                    "map_basename": map_basename_value,
                    "use_sim_time": use_sim_time,
                    "use_localizer_rviz": "false",
                }.items(),
            )
        )

    if as_bool(start_topo_nav_value):
        topo_nav_launch = _profile_default(profile, "topo_nav", "launch_file")
        topo_nav_params = _profile_default(profile, "topo_nav", "params_file")
        topo_nav_params_value = topo_nav_params_override or PathJoinSubstitution(
            [FindPackageShare("unitree_topo_nav"), "config", topo_nav_params]
        )
        bridge_argument = f"start_{robot_profile}_bridge"
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("unitree_topo_nav"), "launch", topo_nav_launch]
                    )
                ),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "topology_file": topology_file_value,
                    "params_file": topo_nav_params_value,
                    bridge_argument: "false",
                }.items(),
            )
        )

    if as_bool(LaunchConfiguration("start_bridge").perform(context)):
        bridge_launch = _profile_default(profile, "bridge", "launch_file")
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("unitree_cmd_vel_bridge"), "launch", bridge_launch]
                    )
                ),
                launch_arguments={"use_sim_time": use_sim_time}.items(),
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_profile", default_value="g1"),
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
            OpaqueFunction(function=_navigation_setup),
        ]
    )
