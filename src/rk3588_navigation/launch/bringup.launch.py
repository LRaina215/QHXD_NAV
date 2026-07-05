import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_dir = get_package_share_directory("rk3588_navigation")
    map_file = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")

    return LaunchDescription([
        DeclareLaunchArgument(
            "map",
            default_value=os.path.expanduser("~/livox_ws/maps/sentinel_map.yaml"),
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(package_dir, "config", "nav2_params.yaml"),
        ),
        DeclareLaunchArgument("autostart", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(package_dir, "launch", "localization.launch.py")
            ),
            launch_arguments={
                "map": map_file,
                "params_file": params_file,
                "autostart": autostart,
            }.items(),
        ),
        TimerAction(
            period=4.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(package_dir, "launch", "navigation.launch.py")
                    ),
                    launch_arguments={
                        "params_file": params_file,
                        "autostart": autostart,
                    }.items(),
                )
            ],
        ),
    ])
