"""Drive the Prius in a flat test scene with the ROS traffic signal."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('nav_driver'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'prius_sensors', default_value=str(share / 'model' / 'prius' / 'model.sdf'),
            description='Path to the Prius Hybrid with sensors model.sdf',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'traffic_light.launch.py')),
            launch_arguments={
                'world': str(share / 'model' / 'traffic_light' / 'signal_demo.sdf'),
                'pose': '5 1.3 1.5 0 0 1.57079632679',
                'prius_sensors': LaunchConfiguration('prius_sensors'),
            }.items(),
        ),
    ])
