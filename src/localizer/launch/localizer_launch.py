import re
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


_PROFILE_NAME_RE = re.compile(r"^[A-Za-z0-9_.-]+$")


def _load_runtime_profile(profile_name: str) -> dict:
    if not _PROFILE_NAME_RE.fullmatch(profile_name):
        raise RuntimeError(f"Invalid robot_profile: {profile_name}")
    profile_path = (
        Path(get_package_share_directory("localizer"))
        / "config"
        / "runtime_profiles"
        / f"{profile_name}.yaml"
    )
    if not profile_path.is_file():
        raise RuntimeError(f"Runtime profile not found: {profile_path}")
    profile = yaml.safe_load(profile_path.read_text(encoding="utf-8")) or {}
    for key in ("lio_config_file", "localizer_config_file"):
        value = profile.get(key)
        if not isinstance(value, str) or not _PROFILE_NAME_RE.fullmatch(value):
            raise RuntimeError(f"Runtime profile '{profile_name}' has invalid {key}")
    return profile


def _launch_localization_nodes(context):
    profile_name = LaunchConfiguration("robot_profile").perform(context)
    profile = _load_runtime_profile(profile_name)
    legacy_lio_config = LaunchConfiguration("config_file").perform(context).strip()
    lio_config = LaunchConfiguration("lio_config_file").perform(context).strip()
    lio_config = lio_config or legacy_lio_config
    localizer_config = LaunchConfiguration("localizer_config_file").perform(context).strip()
    lio_config = lio_config or profile["lio_config_file"]
    localizer_config = localizer_config or profile["localizer_config_file"]

    map_prefix = LaunchConfiguration("map").perform(context).strip()
    if map_prefix:
        map_pcd_path = f"{map_prefix}.pcd"
    else:
        map_dir = LaunchConfiguration("map_dir").perform(context).strip()
        map_basename = LaunchConfiguration("map_basename").perform(context).strip()
        map_pcd_path = str(Path(map_dir) / f"{map_basename}.pcd")

    pkg_loc = Path(get_package_share_directory("localizer"))
    pkg_lio = Path(get_package_share_directory("fastlio2"))
    use_sim_time = LaunchConfiguration("use_sim_time")
    return [
        Node(
            package="fastlio2",
            namespace="fastlio2",
            executable="lio_node",
            name="lio_node",
            output="screen",
            parameters=[
                {
                    "config_path": str(pkg_lio / "config" / lio_config),
                    "use_sim_time": use_sim_time,
                }
            ],
        ),
        Node(
            package="localizer",
            namespace="localizer",
            executable="localizer_node",
            name="localizer_node",
            output="screen",
            parameters=[
                {
                    "config_path": str(pkg_loc / "config" / localizer_config),
                    "map_path": map_pcd_path,
                    "use_sim_time": use_sim_time,
                }
            ],
        ),
    ]


def generate_launch_description():
    use_localizer_rviz = LaunchConfiguration("use_localizer_rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    pkg_loc = get_package_share_directory("localizer")
    rviz_cfg = PathJoinSubstitution([pkg_loc, "rviz", "localizer.rviz"])

    rviz_node = Node(
        package="rviz2",
        namespace="localizer",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_cfg],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(use_localizer_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value="",
                description="Backward-compatible FAST-LIO config filename alias.",
            ),
            DeclareLaunchArgument(
                "lio_config_file",
                default_value="",
                description="Optional FAST-LIO config override. Empty uses robot_profile.",
            ),
            DeclareLaunchArgument(
                "localizer_config_file",
                default_value="",
                description="Optional localizer config override. Empty uses robot_profile.",
            ),
            DeclareLaunchArgument(
                "robot_profile",
                default_value="g1",
                description="Shared runtime profile under localizer/config/runtime_profiles.",
            ),
            DeclareLaunchArgument(
                "map",
                default_value="",
                description="Map prefix without extension; overrides map_dir/map_basename.",
            ),
            DeclareLaunchArgument(
                "map_dir",
                default_value="/home/lsu/test_ws/src/unitree-b2-slam-web/maps/map_20260605075028/",
                description="Directory containing pgo_global_map.yaml/.pcd.",
            ),
            DeclareLaunchArgument(
                "map_basename",
                default_value="pgo_global_map",
                description="Map file basename without extension.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use /clock from rosbag or simulation.",
            ),
            DeclareLaunchArgument(
                "use_localizer_rviz",
                default_value="true",
                description="Start the standalone localizer RViz view.",
            ),
            OpaqueFunction(function=_launch_localization_nodes),
            rviz_node,
        ]
    )
