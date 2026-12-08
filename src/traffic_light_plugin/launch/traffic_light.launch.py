"""Run the traffic signal in an empty scene or in a supplied SDF world."""

import math
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from urllib.parse import unquote, urlparse
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent, ExecuteProcess,
    OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def prepare_baylands_assets(world, directory):
    """Resolve the PX4 world's two Fuel models with Fortress-compatible SDF."""
    cache = Path(os.environ.get('IGN_FUEL_CACHE_PATH') or Path.home() / '.ignition' / 'fuel')
    logger = get_logger('traffic_light_plugin')
    download_timeout = 300
    for include in world.findall('include'):
        uri = include.find('uri')
        if uri is None or not uri.text:
            continue
        url = urlparse(uri.text.strip())
        model = unquote(url.path).lower().removeprefix('/1.0/openrobotics/models/')
        if url.hostname != 'fuel.gazebosim.org' or model not in ('baylands', 'coast water'):
            continue

        cache_model = cache / url.hostname / 'openrobotics' / 'models' / model
        versions = [path for path in cache_model.glob('*/model.sdf') if path.parent.name.isdecimal()]
        if not versions:
            logger.info(f'Downloading {model} from Gazebo Fuel (timeout: {download_timeout} seconds)')
            cache.mkdir(parents=True, exist_ok=True)
            try:
                subprocess.run(
                    ['ign', 'fuel', 'download', '-u', url.geturl()],
                    check=True, timeout=download_timeout,
                )
            except subprocess.TimeoutExpired as exc:
                raise RuntimeError(
                    f'Gazebo Fuel download timed out for {model}. '
                    f'Check access to {url.hostname} or set IGN_FUEL_CACHE_PATH to a populated cache.'
                ) from exc
            except subprocess.CalledProcessError as exc:
                raise RuntimeError(
                    f'Gazebo Fuel download failed for {model} (exit code {exc.returncode}). '
                    f'Check access to {url.hostname} or set IGN_FUEL_CACHE_PATH to a populated cache.'
                ) from exc
            versions = [path for path in cache_model.glob('*/model.sdf')
                        if path.parent.name.isdecimal()]
        if not versions:
            raise RuntimeError(
                f'Could not locate {model} in the Gazebo Fuel cache at {cache}. '
                f'Check the download output and access to {url.hostname}.'
            )

        source = max(versions, key=lambda path: int(path.parent.name)).resolve()
        asset = ET.parse(source)
        if model == 'baylands':
            # Fortress does not resolve self-references in this Fuel mesh.
            for resource in asset.iter('uri'):
                prefix = 'model://baylands/'
                if resource.text and resource.text.startswith(prefix):
                    resource.text = str(source.parent / resource.text.removeprefix(prefix))
        else:
            for plugin in asset.iter('plugin'):
                if plugin.get('name') == 'gz::sim::systems::ShaderParam':
                    plugin.set('name', 'ignition::gazebo::systems::ShaderParam')
                    plugin.set('filename', 'ignition-gazebo-shader-param-system')

        local = directory / model.replace(' ', '_')
        local.mkdir()
        for entry in source.parent.iterdir():
            if entry.name != source.name:
                (local / entry.name).symlink_to(entry, target_is_directory=entry.is_dir())
        asset.write(local / source.name, encoding='utf-8', xml_declaration=True)
        uri.text = str(local)


def start_simulation(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    source = Path(argument('world')).expanduser().resolve()
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    if world is None or not world.get('name'):
        raise ValueError(f'{source} must contain a named SDF world')
    world_name = world.attrib['name']
    pose = [float(value) for value in argument('pose').split()]
    if len(pose) != 6 or not all(math.isfinite(value) for value in pose):
        raise ValueError('pose requires six finite values: x y z roll pitch yaw')

    for system, library in (
        ('Physics', 'physics'), ('UserCommands', 'user-commands'),
        ('SceneBroadcaster', 'scene-broadcaster'),
    ):
        name = f'ignition::gazebo::systems::{system}'
        aliases = {name, f'gz::sim::systems::{system}'}
        if not any(plugin.get('name') in aliases for plugin in world.findall('plugin')):
            ET.SubElement(world, 'plugin', {
                'name': name, 'filename': f'ignition-gazebo-{library}-system',
            })

    model_name = 'road_signal'
    include = ET.SubElement(world, 'include')
    ET.SubElement(include, 'uri').text = 'model://simple_traffic_light'
    ET.SubElement(include, 'name').text = model_name
    ET.SubElement(include, 'pose').text = ' '.join(map(str, pose))

    plugin = ET.SubElement(world, 'plugin', {
        'name': 'TrafficLightPlugin', 'filename': 'traffic_light_plugin',
    })
    signal = ET.SubElement(plugin, 'traffic_light', {'name': model_name})
    for color in ('red', 'green', 'yellow'):
        duration = float(argument(f'{color}_seconds'))
        if not math.isfinite(duration) or not 1e-9 <= duration < 9e9:
            raise ValueError(f'{color}_seconds is outside the valid duration range')
        ET.SubElement(signal, color).text = str(duration)

    if world.find('gui') is None:
        x, y, z, _, _, yaw = pose
        gui = ET.SubElement(world, 'gui')
        scene = ET.SubElement(gui, 'plugin', {'filename': 'MinimalScene', 'name': '3D View'})
        settings = ET.SubElement(scene, 'ignition-gui')
        ET.SubElement(settings, 'property', {'type': 'string', 'key': 'state'}).text = 'docked'
        ET.SubElement(scene, 'engine').text = 'ogre2'
        ET.SubElement(scene, 'scene').text = 'scene'
        dx = -6 * math.sin(yaw) - 3 * math.cos(yaw)
        dy = 6 * math.cos(yaw) - 3 * math.sin(yaw)
        camera_pose = (x + dx, y + dy, z + 3, 0,
                       math.atan2(3, math.hypot(dx, dy)), math.atan2(-dy, -dx))
        ET.SubElement(scene, 'camera_pose').text = ' '.join(map(str, camera_pose))
        for filename in ('GzSceneManager', 'InteractiveViewControl'):
            component = ET.SubElement(gui, 'plugin', {'filename': filename, 'name': filename})
            settings = ET.SubElement(component, 'ignition-gui')
            ET.SubElement(settings, 'property', {'type': 'string', 'key': 'state'}).text = 'floating'
            ET.SubElement(settings, 'property', {'type': 'bool', 'key': 'showTitleBar'}).text = 'false'
            for dimension in ('width', 'height'):
                ET.SubElement(settings, 'property', {'type': 'double', 'key': dimension}).text = '5'

    directory = TemporaryDirectory(prefix='traffic-light-')
    prepare_baylands_assets(world, Path(directory.name))
    generated = Path(directory.name) / source.name
    tree.write(generated, encoding='utf-8', xml_declaration=True)

    options = ['ign', 'gazebo', '-r', '-v', '3']
    if argument('gui').lower() == 'false':
        options.append('-s')
    gazebo = ExecuteProcess(cmd=[*options, str(generated)], output='screen')
    phase = f'/world/{world_name}/traffic_lights/{model_name}/phase'
    namespace = '/traffic_lights/road_signal'
    return [
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', str(source.parent)),
        RegisterEventHandler(OnProcessExit(target_action=gazebo, on_exit=[
            OpaqueFunction(function=lambda _: directory.cleanup()),
            EmitEvent(event=Shutdown(reason='Gazebo exited')),
        ])),
        gazebo,
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            arguments=[
                f'{phase}@std_msgs/msg/String[ignition.msgs.StringMsg',
                f'/world/{world_name}/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            ],
            remappings=[(phase, f'{namespace}/phase'), (f'/world/{world_name}/clock', '/clock')],
        ),
        Node(
            package='traffic_light_plugin', executable='traffic_light_state',
            namespace=namespace, output='screen',
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('traffic_light_plugin'))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(share / 'worlds' / 'signal_demo.sdf')),
        DeclareLaunchArgument('pose', default_value='0 0 1.5 0 0 0'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('red_seconds', default_value='10'),
        DeclareLaunchArgument('green_seconds', default_value='10'),
        DeclareLaunchArgument('yellow_seconds', default_value='3'),
        OpaqueFunction(function=start_simulation),
    ])
