"""Spawn one Prius and display a precomputed route on Island V0.6."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from nav_driver.prius_lateral_tracking import TRACKING_METHODS


def generate_launch_description():
    share = Path(get_package_share_directory('nav_driver'))
    return LaunchDescription([
        DeclareLaunchArgument('route_file', description='Island V0.6 route JSON'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('autonomous', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('drive_log', default_value=''),
        DeclareLaunchArgument('tracking_method', default_value='pure_pursuit', choices=TRACKING_METHODS),
        DeclareLaunchArgument('session', default_value='',
                              description='Optional isolated Gazebo partition and ROS prefix'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'traffic_light.launch.py')),
            launch_arguments={
                'world': str(share / 'model' / 'island_v06' / 'island_v06.sdf'),
                'prius_sensors': str(share / 'model' / 'prius' / 'model.sdf'),
                'prius_cameras': 'none',
                'traffic_signal': 'false',
                'route_file': LaunchConfiguration('route_file'),
                'gui': LaunchConfiguration('gui'),
                'autonomous': LaunchConfiguration('autonomous'),
                'drive_log': LaunchConfiguration('drive_log'),
                'tracking_method': LaunchConfiguration('tracking_method'),
                'session': LaunchConfiguration('session'),
            }.items(),
        ),
    ])
