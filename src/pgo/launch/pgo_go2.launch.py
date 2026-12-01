from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_lio = LaunchConfiguration("use_lio")
    rviz = LaunchConfiguration("rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")

    lio_namespace = LaunchConfiguration("lio_namespace")
    config_file = LaunchConfiguration("config_file")
    lio_config_file = LaunchConfiguration("lio_config_file")
    pgo_config_file = LaunchConfiguration("pgo_config_file")

    fastlio_file = PathJoinSubstitution(
        [FindPackageShare("fastlio2"), "launch", "fastlio_go2.launch.py"]
    )

    pgo_config_path = PathJoinSubstitution(
        [FindPackageShare("pgo"), "config", pgo_config_file]
    )

    rviz_cfg = PathJoinSubstitution(
        [FindPackageShare("pgo"), "rviz", "pgo.rviz"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_lio",
                default_value="true",
                description="Whether to start fastlio2 together with pgo.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Start RViz2 or not.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulated time from /clock.",
            ),
            DeclareLaunchArgument(
                "lio_namespace",
                default_value="fastlio2",
                description="Namespace of fastlio2 node.",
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
                "pgo_config_file",
                default_value="pgo_go2.yaml",
                description="PGO config yaml under pgo/config.",
            ),

            GroupAction(
                scoped=True,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(fastlio_file),
                        launch_arguments={
                            "namespace": lio_namespace,
                            "config_file": config_file,
                            "lio_config_file": lio_config_file,
                            "rviz": "false",
                            "use_sim_time": use_sim_time,
                        }.items(),
                    ),
                ],
                condition=IfCondition(use_lio),
            ),

            Node(
                package="pgo",
                namespace="pgo",
                executable="pgo_node",
                name="pgo_node",
                output="screen",
                parameters=[
                    {"config_path": pgo_config_path},
                    {"use_sim_time": use_sim_time},
                ],
            ),

            Node(
                package="rviz2",
                namespace="pgo",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_cfg],
                parameters=[
                    {"use_sim_time": use_sim_time},
                ],
                condition=IfCondition(rviz),
            ),
        ]
    )
