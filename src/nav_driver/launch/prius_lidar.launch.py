"""Run the Prius lidar against two construction cones on a flat Gazebo world."""

from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from nav_driver.simulation import add_floating_gui_plugins, prepare_prius


SCAN = '/prius/lidar/scan'


def start(context):
    model = Path(get_package_share_directory('nav_driver')) / 'model'
    tree = ET.parse(model / 'traffic_light' / 'signal_demo.sdf')
    world = tree.getroot().find('world')
    world.set('name', 'prius_lidar')
    for system, filename in (('Physics', 'physics'), ('SceneBroadcaster', 'scene-broadcaster')):
        ET.SubElement(world, 'plugin', {
            'name': f'ignition::gazebo::systems::{system}',
            'filename': f'ignition-gazebo-{filename}-system',
        })
    prepare_prius(world, model / 'prius' / 'model.sdf', (-6, 0, 0.03, 0, 0, 0), (), SCAN)
    assets = model / 'Construction Cone'
    for side, x, y in (('left', 2, 1.25), ('right', 4, -1.25)):
        cone = ET.parse(assets / 'model.sdf').getroot().find('model')
        cone.set('name', f'cone_{side}')
        ET.SubElement(cone, 'pose').text = f'{x} {y} 0 0 0 0'
        ET.SubElement(cone, 'static').text = 'true'
        for uri in cone.iter('uri'):
            uri.text = str(assets / 'meshes' / Path(uri.text).name)
        world.append(cone)

    gui = LaunchConfiguration('gui').perform(context) == 'true'
    if gui:
        layout = ET.SubElement(world, 'gui')
        scene = ET.SubElement(layout, 'plugin', {'filename': 'MinimalScene', 'name': '3D View'})
        settings = ET.SubElement(scene, 'ignition-gui')
        ET.SubElement(settings, 'property', {'type': 'string', 'key': 'state'}).text = 'docked'
        ET.SubElement(scene, 'engine').text = 'ogre2'
        ET.SubElement(scene, 'scene').text = 'scene'
        ET.SubElement(scene, 'camera_pose').text = '-11 -8 6 0 0.44 0.67'
        add_floating_gui_plugins(layout, 'GzSceneManager', 'InteractiveViewControl', 'KeyPublisher')

    directory = TemporaryDirectory(prefix='prius-lidar-')
    world_path = Path(directory.name) / 'prius_lidar.sdf'
    tree.write(world_path, encoding='utf-8', xml_declaration=True)
    headless = [] if gui else ['-s']
    gazebo = ExecuteProcess(cmd=['ign', 'gazebo', '-r', '-v', '3', *headless, str(world_path)],
                            output='screen')
    return [
        RegisterEventHandler(OnProcessExit(target_action=gazebo, on_exit=[
            OpaqueFunction(function=lambda _: directory.cleanup()),
            EmitEvent(event=Shutdown(reason='Gazebo exited')),
        ])),
        gazebo,
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', arguments=[
            f'{SCAN}@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            f'{SCAN}/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
        ]),
        Node(package='nav_driver', executable='lidar_viewer', output='screen',
             additional_env={} if gui else {'QT_QPA_PLATFORM': 'offscreen'}),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=start),
    ])
