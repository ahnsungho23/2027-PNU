"""Launch the IFAC autonomy stack after the external gym bridge is running."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def package_launch(package, filename, arguments=None, condition=None):
    path = os.path.join(get_package_share_directory(package), "launch", filename)
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=(arguments or {}).items()
    )
    return GroupAction(
        actions=[include],
        scoped=True,
        condition=condition,
    )


def generate_launch_description():
    map_name = LaunchConfiguration("map_name")
    use_sim_time = LaunchConfiguration("use_sim_time")
    workspace_root = Path(get_package_prefix("ifac_bringup")).parent.parent
    default_raceline_dir = os.environ.get(
        "IFAC_RACELINE_DIR", str(workspace_root / "resources" / "raceline")
    )

    localization = package_launch(
        "kinematic_localization",
        "kinematic_localization.launch.py",
        {
            "map_name": map_name,
            "use_sim_time": use_sim_time,
            "odom_topic": LaunchConfiguration("localization_odom_topic"),
            "base_frame": LaunchConfiguration("localization_base_frame"),
        },
    )
    global_planning = package_launch(
        "global_planning",
        "global_planning.launch.py",
        {
            "map_name": map_name,
            "output_base_dir": LaunchConfiguration("raceline_dir"),
        },
    )
    local_planning = package_launch(
        "local_planning",
        "local_planning.launch.py",
        {
            "simulator": "true",
            "use_sim_time": use_sim_time,
            "start_obstacle_detector": LaunchConfiguration("start_obstacle_detector"),
        },
    )
    state_machine = package_launch("state_machine", "state_machine.launch.py")
    control = package_launch(
        "f1tenth_control",
        "control_sim.launch.py",
        condition=IfCondition(LaunchConfiguration("start_control")),
    )
    opponent = package_launch(
        "new_map_con",
        "opponent_simulator.launch.py",
        condition=IfCondition(LaunchConfiguration("with_opponent")),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "map_name",
            default_value=os.environ.get("F1_MAP", "map"),
            description="Map and raceline bundle name",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use /clock; the installed gym bridge uses wall time",
        ),
        DeclareLaunchArgument(
            "localization_odom_topic",
            default_value="/ego_racecar/odom",
            description="Simulator odometry input for localization",
        ),
        DeclareLaunchArgument(
            "localization_base_frame",
            default_value="ego_racecar/base_link",
            description="Simulator base TF frame for localization",
        ),
        DeclareLaunchArgument(
            "raceline_dir",
            default_value=default_raceline_dir,
            description="Absolute directory containing raceline map bundles",
        ),
        DeclareLaunchArgument("start_obstacle_detector", default_value="true"),
        DeclareLaunchArgument("start_control", default_value="true"),
        DeclareLaunchArgument("with_opponent", default_value="false"),
        localization,
        TimerAction(period=2.0, actions=[global_planning]),
        TimerAction(period=4.0, actions=[local_planning]),
        TimerAction(period=6.0, actions=[state_machine]),
        TimerAction(period=8.0, actions=[control]),
        TimerAction(period=10.0, actions=[opponent]),
    ])
