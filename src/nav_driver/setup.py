from pathlib import Path

from setuptools import find_packages, setup


package_name = 'nav_driver'
share = Path('share') / package_name
model_root = Path('model')
model_directories = [model_root, *(entry for entry in sorted(model_root.rglob('*')) if entry.is_dir())]
model_files = [
    (str(share / directory), [str(file) for file in sorted(directory.iterdir()) if file.is_file()])
    for directory in model_directories
]

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (str(share), ['package.xml', 'LICENSE']),
        (str(share / 'launch'), sorted(map(str, Path('launch').glob('*.launch.py')))),
        (str(share / 'map' / 'island_v06'), [
            'map/island_v06/partitions.geojson', 'map/island_v06/turn-reviews.json',
        ]),
        *model_files,
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    entry_points={'console_scripts': [
        'island_route = nav_driver.island_route:main',
        'island_llm_route = nav_driver.island_llm_route:main',
        'island_vlm_route = nav_driver.island_vlm_route:main',
        'island_route_view = nav_driver.island_route_view:main',
        'island_trajectory = nav_driver.island_trajectory:main',
        'prius_speed_profile = nav_driver.prius_speed_profile:main',
        'island_turn_review = nav_driver.island_turn_review:main',
        'prius_route_controller = nav_driver.prius_autonomy:controller_main',
        'prius_command_guard = nav_driver.prius_autonomy:guard_main',
        'lidar_viewer = nav_driver.demo.lidar_viewer:main',
    ]},
    maintainer='Chen Cheng',
    maintainer_email='1940275781@qq.com',
    description='Gazebo vehicle and traffic-signal simulation entry points.',
    license='Apache-2.0',
)
