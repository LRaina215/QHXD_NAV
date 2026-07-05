import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_dir = get_package_share_directory("rk3588_navigation")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(package_dir, "config", "nav2_params.yaml"),
        ),
        DeclareLaunchArgument("autostart", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(package_dir, "launch", "nav2_navigation_launch.py")
            ),
            launch_arguments={
                "params_file": params_file,
                "use_sim_time": "false",
                "autostart": autostart,
                "use_composition": "False",
                "use_respawn": "False",
            }.items(),
        ),
    ])
