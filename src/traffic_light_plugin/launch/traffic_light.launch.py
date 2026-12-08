"""Forward the legacy traffic_light_plugin command to nav_driver."""

from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    try:
        launch_dir = Path(get_package_share_directory('nav_driver')) / 'launch'
    except PackageNotFoundError as exc:
        raise RuntimeError('Build and source nav_driver to run this simulation.') from exc
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / Path(__file__).name)),
        ),
    ])
