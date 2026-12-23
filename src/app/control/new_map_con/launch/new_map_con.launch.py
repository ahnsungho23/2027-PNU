from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    package_share = get_package_share_directory("new_map_con")
    default_params = os.path.join(package_share, "config", "config.yaml")
    package_resource_root = package_share

    params_file = LaunchConfiguration("params_file")
    simulator = LaunchConfiguration("simulator")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Path to the new_map_con parameter YAML file.",
            ),
            DeclareLaunchArgument(
                "simulator",
                default_value="false",
                description="Use simulator topic profile when true.",
            ),
            Node(
                package="new_map_con",
                executable="map_controller",
                name="map_controller",
                output="screen",
                parameters=[
                    params_file,
                    {
                        "simulator": ParameterValue(simulator, value_type=bool),
                        "package_resource_root": package_resource_root,
                    },
                ],
            ),
        ]
    )
