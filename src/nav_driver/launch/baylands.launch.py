"""Load the PX4 Baylands world and place a traffic signal beside the route."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('nav_driver'))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(share / 'model' / 'baylands' / 'baylands.sdf')),
        DeclareLaunchArgument('pose', default_value='-59 23 2.21 0 0 2.35'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'traffic_light.launch.py')),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'pose': LaunchConfiguration('pose'),
            }.items(),
        ),
    ])
