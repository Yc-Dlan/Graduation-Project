"""Drive the Prius on the Baylands road with a live forward camera."""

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
            'prius_pose', default_value='-48 17.7 1.1 0 0 0.48',
            description='Baylands Prius spawn pose: x y z roll pitch yaw',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'baylands.launch.py')),
            launch_arguments={
                'prius_sensors': str(share / 'model' / 'prius' / 'model.sdf'),
                'prius_pose': LaunchConfiguration('prius_pose'),
                'prius_cameras': 'front',
            }.items(),
        ),
    ])
