"""Run the traffic signal in an empty scene or in a supplied SDF world."""

import json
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
    OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from .baylands_terrain import BaylandsTerrain
from .prius_autonomy import COMMAND_TOPIC, ODOMETRY, REQUEST_TOPIC, START_SERVICE, STATUS_TOPIC, STOP_SERVICE
from .prius_trajectory import STEERING_LIMIT, WHEELBASE


def fuel_model(model, url):
    cache = Path(os.environ.get('IGN_FUEL_CACHE_PATH') or Path.home() / '.ignition' / 'fuel')
    logger = get_logger('nav_driver')
    download_timeout = 300
    hostname = urlparse(url).hostname
    cache_model = cache / hostname / 'openrobotics' / 'models' / model
    versions = [path for path in cache_model.glob('*/model.sdf') if path.parent.name.isdecimal()]
    if not versions:
        logger.info(f'Downloading {model} from Gazebo Fuel (timeout: {download_timeout} seconds)')
        cache.mkdir(parents=True, exist_ok=True)
        try:
            subprocess.run(
                ['ign', 'fuel', 'download', '-u', url],
                check=True, timeout=download_timeout,
            )
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError(
                f'Gazebo Fuel download timed out for {model}. '
                f'Check access to {hostname} or set IGN_FUEL_CACHE_PATH to a populated cache.'
            ) from exc
        except subprocess.CalledProcessError as exc:
            raise RuntimeError(
                f'Gazebo Fuel download failed for {model} (exit code {exc.returncode}). '
                f'Check access to {hostname} or set IGN_FUEL_CACHE_PATH to a populated cache.'
            ) from exc
        versions = [path for path in cache_model.glob('*/model.sdf')
                    if path.parent.name.isdecimal()]
    if not versions:
        raise RuntimeError(
            f'Could not locate {model} in the Gazebo Fuel cache at {cache}. '
            f'Check the download output and access to {hostname}.'
        )

    return max(versions, key=lambda path: int(path.parent.name)).resolve()


def prepare_baylands_assets(world, directory):
    """Resolve the PX4 world's two Fuel models with Fortress-compatible SDF."""
    terrain_source = None
    for include in world.findall('include'):
        uri = include.find('uri')
        if uri is None or not uri.text:
            continue
        url = urlparse(uri.text.strip())
        model = unquote(url.path).lower().removeprefix('/1.0/openrobotics/models/')
        if url.hostname != 'fuel.gazebosim.org' or model not in ('baylands', 'coast water'):
            continue

        source = fuel_model(model, url.geturl())
        asset = ET.parse(source)
        if model == 'baylands':
            offset = tuple(map(float, include.findtext('pose', '0 0 0').split()[:3]))
            terrain_source = source.parent / 'media' / 'baylands_03.DAE', offset
            # Fortress does not resolve self-references in this Fuel mesh.
            for resource in asset.iter('uri'):
                prefix = 'model://baylands/'
                resource_uri = (resource.text or '').strip()
                if resource_uri.startswith(prefix):
                    resource.text = str(source.parent / resource_uri.removeprefix(prefix))
                elif urlparse(resource_uri).hostname == url.hostname and '/files/' in resource_uri:
                    resource.text = str(source.parent / unquote(resource_uri.split('/files/', 1)[1]))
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
    return terrain_source


def add_baylands_centerlines(world):
    share = Path(get_package_share_directory('nav_driver'))
    meshes = share / 'model' / 'baylands' / 'centerlines'
    model = ET.SubElement(world, 'model', {'name': 'baylands_centerlines'})
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', {'name': 'markings'})
    for surface in ('road', 'path'):
        visual = ET.SubElement(link, 'visual', {'name': surface})
        ET.SubElement(visual, 'cast_shadows').text = 'false'
        mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
        ET.SubElement(mesh, 'uri').text = str(meshes / f'{surface}.obj')


def add_route_overlay(world, route_file, terrain, autonomous=False):
    route = json.loads(Path(route_file).expanduser().read_text())
    trajectory = route['trajectory'] if autonomous else None
    points = [sample[1:3] for sample in trajectory] if autonomous else route['points']
    if (route.get('frame_id') != 'baylands' or route.get('vehicle') != 'prius'
            or len(points) < 2
            or any(len(point) != 2 or not all(math.isfinite(v) for v in point) for point in points)):
        raise ValueError('Expected a Baylands Prius route with at least two finite XY points')
    spawn = route['spawn']
    pose = [spawn['x'], spawn['y'], spawn['z'], 0, 0, spawn['yaw_rad']]
    if not all(math.isfinite(v) for v in pose) or list(points[0]) != pose[:2]:
        raise ValueError('The Prius spawn must be finite and match the first route point')

    model = ET.SubElement(world, 'model', {'name': 'prius_planned_route'})
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', {'name': 'markers'})

    def marker(name, x, y, z, yaw, size, color, pitch=0):
        visual = ET.SubElement(link, 'visual', {'name': name})
        ET.SubElement(visual, 'pose').text = f'{x} {y} {z} 0 {pitch} {yaw}'
        ET.SubElement(visual, 'cast_shadows').text = 'false'
        box = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
        ET.SubElement(box, 'size').text = size
        material = ET.SubElement(visual, 'material')
        for field in ('ambient', 'diffuse', 'emissive'):
            ET.SubElement(material, field).text = color

    for i, ((x, y), (nx, ny)) in enumerate(zip(points, points[1:])):
        length = math.hypot(nx - x, ny - y)
        if length <= 0.001:
            continue
        samples = math.ceil(length / 2)
        dx, dy = (nx - x) / samples, (ny - y) / samples
        yaw = math.atan2(dy, dx)
        z = terrain.height((x, y))
        for j in range(samples):
            end_z = terrain.height((x + (j + 1) * dx, y + (j + 1) * dy))
            size = math.hypot(length / samples, end_z - z)
            marker(f'route_{i}_{j}', x + (j + 0.5) * dx, y + (j + 0.5) * dy,
                   (z + end_z) / 2 + 0.09, yaw, f'{size} 0.28 0.04', '0.10 0.85 0.64 1',
                   pitch=math.atan2(z - end_z, length / samples))
            z = end_z
    marker('start', *points[0], terrain.height(points[0]) + 0.10, 0, '1.2 1.2 0.06', '0.10 0.85 0.64 1')
    marker('goal', *points[-1], terrain.height(points[-1]) + 0.60, 0, '0.32 0.32 1.2', '1 0.55 0.10 1')
    return pose


def prepare_prius(world, sensors_path, pose, directions, lidar_topic=None, autonomous=False):
    """Adapt the supplied Prius to Fortress's revolute-joint steering system."""
    sensors = ET.parse(Path(sensors_path).expanduser()).getroot().find('model/link')
    base_url = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Prius Hybrid'
    source = fuel_model('prius hybrid', base_url)
    car = ET.parse(source).getroot().find('model')
    car.set('name', 'prius')
    car.find('pose').text = ' '.join(map(str, pose))
    chassis = car.find("link[@name='chassis']")

    # The Fuel model faces -Y. Rotate its link frames so Ackermann uses +X forward.
    for link in car.findall('link'):
        pose = link.find('pose')
        if pose is None:
            pose = ET.SubElement(link, 'pose')
            pose.text = '0 0 0 0 0 0'
        for duplicate_pose in link.findall('pose')[1:]:
            link.remove(duplicate_pose)
        x, y, z, roll, pitch, yaw = map(float, pose.text.split())
        pose.text = f'{-y} {x} {z} {roll} {pitch} {yaw + math.pi / 2}'
    for mesh in car.iter('mesh'):
        uri = mesh.find('uri')
        uri.text = str(source.parent / 'meshes' / Path(uri.text).name)
    for visual in car.iter('visual'):
        script = visual.find('material/script')
        if script is not None:
            visual.find('material').remove(script)

    # Split the front universal joints into separate steering and rolling joints.
    steering = ET.SubElement(car, 'plugin', {
        'filename': 'ignition-gazebo-ackermann-steering-system',
        'name': 'ignition::gazebo::systems::AckermannSteering',
    })
    for side in ('left', 'right'):
        wheel = f'front_{side}_wheel'
        knuckle = f'{wheel}_knuckle'
        combined = car.find(f"joint[@name='front_{side}_combined_joint']")
        car.remove(combined)
        link = ET.SubElement(car, 'link', {'name': knuckle})
        ET.SubElement(link, 'pose').text = car.find(f"link[@name='{wheel}']/pose").text
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass').text = '1'
        inertia = ET.SubElement(inertial, 'inertia')
        for diagonal in ('ixx', 'iyy', 'izz'):
            ET.SubElement(inertia, diagonal).text = '0.01'
        steering_joint = f'front_{side}_steering_joint'
        for name, parent, child, axis_vector in (
            (steering_joint, 'chassis', knuckle, '0 0 1'),
            (f'{wheel}_joint', knuckle, wheel, '1 0 0'),
        ):
            joint = ET.SubElement(car, 'joint', {'name': name, 'type': 'revolute'})
            ET.SubElement(joint, 'parent').text = parent
            ET.SubElement(joint, 'child').text = child
            axis = ET.SubElement(joint, 'axis')
            ET.SubElement(axis, 'xyz').text = axis_vector
            if name == steering_joint:
                limit = ET.SubElement(axis, 'limit')
                ET.SubElement(limit, 'lower').text = str(-STEERING_LIMIT)
                ET.SubElement(limit, 'upper').text = str(STEERING_LIMIT)
                ET.SubElement(limit, 'effort').text = '1000000'
        ET.SubElement(steering, f'{side}_joint').text = f'rear_{side}_wheel_joint'
        ET.SubElement(steering, f'{side}_steering_joint').text = steering_joint

    for name, value in {
        'wheel_base': str(WHEELBASE), 'wheel_separation': '1.572', 'kingpin_width': '1.52',
        'wheel_radius': '0.31265', 'steering_limit': str(STEERING_LIMIT),
        'min_acceleration': '-2', 'max_acceleration': '2',
    }.items():
        ET.SubElement(steering, name).text = value

    image_topics = []
    for direction in directions:
        camera = sensors.find(f"sensor[@name='{direction}_camera_sensor']")
        topic = f'/prius/camera/{direction}/image_raw'
        ET.SubElement(camera, 'topic').text = topic
        camera.find('update_rate').text = '15'
        camera.find('pose').attrib.pop('frame', None)
        if direction == 'front':
            # Place the existing front camera ahead of the opaque Fuel body mesh.
            camera.find('pose').text = '0 -2.45 1.35 0 0.02 -1.57079632679'
        chassis.append(camera)
        image_topics.append(topic)
    if lidar_topic:
        lidar = sensors.find("sensor[@name='center_laser_sensor']")
        lidar.set('type', 'gpu_lidar')
        lidar.find('ray').tag = 'lidar'
        ET.SubElement(lidar, 'topic').text = lidar_topic
        # Move the scanner ahead of the body so forward rays have a clear view.
        lidar.find('pose').attrib.pop('frame', None)
        lidar.find('pose').text = '0 -2.55 1.25 0 0 -1.57079632679'
        lidar.find('update_rate').text = '10'
        chassis.append(lidar)
    world.append(car)
    if autonomous:
        odometry = ET.SubElement(car, 'plugin', {
            'filename': 'ignition-gazebo-odometry-publisher-system',
            'name': 'ignition::gazebo::systems::OdometryPublisher',
        })
        for field, value in {
            'odom_frame': 'baylands', 'robot_base_frame': 'prius',
            'odom_topic': '/model/prius/ground_truth',
            'odom_publish_frequency': '30', 'dimensions': '3',
        }.items():
            ET.SubElement(odometry, field).text = value
    if image_topics or lidar_topic:
        sensor_system = ET.SubElement(world, 'plugin', {
            'filename': 'ignition-gazebo-sensors-system',
            'name': 'ignition::gazebo::systems::Sensors',
        })
        ET.SubElement(sensor_system, 'render_engine').text = 'ogre2'

    if autonomous:
        return image_topics

    # Gazebo's KeyPublisher sends ASCII for letter keys and Qt codes for arrows.
    for keys, velocity, yaw_rate in (
        ((87, 16777235), 2.0, 0.0), ((83, 16777237), -1.0, 0.0),
        ((65, 16777234), 1.5, 0.23), ((68, 16777236), 1.5, -0.23),
        ((32,), 0.0, 0.0),
    ):
        for key in keys:
            trigger = ET.SubElement(world, 'plugin', {
                'filename': 'ignition-gazebo-triggered-publisher-system',
                'name': 'ignition::gazebo::systems::TriggeredPublisher',
            })
            keyboard = ET.SubElement(trigger, 'input', {
                'type': 'ignition.msgs.Int32', 'topic': '/keyboard/keypress',
            })
            ET.SubElement(keyboard, 'match', {'field': 'data'}).text = str(key)
            command = ET.SubElement(trigger, 'output', {
                'type': 'ignition.msgs.Twist', 'topic': '/model/prius/cmd_vel',
            })
            command.text = f'linear: {{x: {velocity}}}, angular: {{z: {yaw_rate}}}'
    return image_topics


def add_floating_gui_plugins(gui, *filenames):
    for filename in filenames:
        plugin = ET.SubElement(gui, 'plugin', {'filename': filename, 'name': filename})
        settings = ET.SubElement(plugin, 'ignition-gui')
        for key, kind, value in (
            ('state', 'string', 'floating'), ('showTitleBar', 'bool', 'false'),
            ('width', 'double', '5'), ('height', 'double', '5'),
        ):
            ET.SubElement(settings, 'property', {'type': kind, 'key': key}).text = value


def parse_pose(name, value):
    pose = [float(part) for part in value.split()]
    if len(pose) != 6 or not all(math.isfinite(part) for part in pose):
        raise ValueError(f'{name} requires six finite values: x y z roll pitch yaw')
    return pose


def add_traffic_signal(world, model_name, pose, argument):
def add_traffic_signal(world, pose, argument):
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


def start_simulation(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    source = Path(argument('world')).expanduser().resolve()
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    if world is None or not world.get('name'):
        raise ValueError(f'{source} must contain a named SDF world')
    world_name = world.attrib['name']
    pose = parse_pose('pose', argument('pose'))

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
    traffic_signal = argument('traffic_signal') == 'true'
    if traffic_signal:
        add_traffic_signal(world, model_name, pose, argument)
    traffic_signal = argument('traffic_signal') == 'true'
    if traffic_signal:
        add_traffic_signal(world, pose, argument)

    prius_sensors = argument('prius_sensors')
    route_file = argument('route_file')
    autonomous = argument('autonomous') == 'true'
    session = argument('session')
    if session and (not session.isidentifier() or not session.isascii() or session[0] == '_'):
        raise ValueError('session requires an ASCII ROS name starting with a letter')

    def ros_name(topic):
        return f'/{session}{topic}' if session else topic
    if autonomous and not route_file:
        raise ValueError('Autonomous Prius mode requires a route file')
    if route_file and (world_name != 'baylands' or not prius_sensors):
        raise ValueError('A route file requires a Prius in the Baylands world')
    directory = TemporaryDirectory(prefix='nav-driver-')
    terrain_source = prepare_baylands_assets(world, Path(directory.name))
    image_topics = []
    if prius_sensors:
        if route_file:
            if terrain_source is None:
                raise ValueError('The route preview requires the Baylands Fuel terrain')
            prius_pose = add_route_overlay(world, route_file, BaylandsTerrain(*terrain_source), autonomous)
        else:
            prius_pose = parse_pose('prius_pose', argument('prius_pose'))
        directions = {'none': (), 'front': ('front',), 'all': ('front', 'back', 'left', 'right')}[
            argument('prius_cameras')]
        image_topics = prepare_prius(world, prius_sensors, prius_pose, directions, autonomous=autonomous)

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
        if prius_sensors:
            x, y, z, _, _, yaw = prius_pose
            dx = -6 * math.cos(yaw) + 4 * math.sin(yaw)
            dy = -6 * math.sin(yaw) - 4 * math.cos(yaw)
            camera_pose = (x + dx, y + dy, z + 4.5, 0,
                           math.atan2(3.6, math.hypot(dx, dy)), math.atan2(-dy, -dx))
        ET.SubElement(scene, 'camera_pose').text = ' '.join(map(str, camera_pose))
        add_floating_gui_plugins(gui, 'GzSceneManager', 'InteractiveViewControl')
        if prius_sensors and not autonomous:
            add_floating_gui_plugins(gui, 'KeyPublisher')
        if image_topics:
            display = ET.SubElement(gui, 'plugin', {'filename': 'ImageDisplay', 'name': 'Front camera'})
            ET.SubElement(display, 'topic').text = image_topics[0]
            settings = ET.SubElement(display, 'ignition-gui')
            ET.SubElement(settings, 'property', {'type': 'string', 'key': 'state'}).text = 'docked'

    if argument('centerlines') == 'true':
        if world_name != 'baylands':
            raise ValueError('centerlines:=true requires the Baylands world')
        add_baylands_centerlines(world)
    generated = Path(directory.name) / source.name
    tree.write(generated, encoding='utf-8', xml_declaration=True)

    options = ['ign', 'gazebo', '-r', '-v', '3']
    if argument('gui').lower() == 'false':
        options.append('-s')
    gazebo = ExecuteProcess(cmd=[*options, str(generated)], output='screen')
    phase = f'/world/{world_name}/traffic_lights/road_signal/phase'
    namespace = '/traffic_lights/road_signal'
    actions = [
        *([SetEnvironmentVariable('IGN_PARTITION', session)] if session else []),
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', str(source.parent)),
        RegisterEventHandler(OnProcessExit(target_action=gazebo, on_exit=[
            OpaqueFunction(function=lambda _: directory.cleanup()),
            EmitEvent(event=Shutdown(reason='Gazebo exited')),
        ])),
        gazebo,
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            arguments=[
                *([f'{phase}@std_msgs/msg/String[ignition.msgs.StringMsg'] if traffic_signal else []),
                f'/world/{world_name}/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                *(f'{topic}@sensor_msgs/msg/Image[ignition.msgs.Image' for topic in image_topics),
                *([f'{phase}@std_msgs/msg/String[ignition.msgs.StringMsg'] if traffic_signal else []),
            ],
            remappings=[*([(phase, f'{namespace}/phase')] if traffic_signal else []),
                        (f'/world/{world_name}/clock', '/clock')],
            remappings=[(f'/world/{world_name}/clock', ros_name('/clock')),
                        *([(phase, f'{namespace}/phase')] if traffic_signal else [])],
        ),
    ]
    if traffic_signal:
        actions.append(Node(
            package='traffic_light_plugin', executable='traffic_light_state',
            namespace=namespace, output='screen',
        ))
    if autonomous:
        actions.extend([
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='prius_feedback_bridge',
                 output='screen', arguments=[
                     f'{ODOMETRY}@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                 ], remappings=[(ODOMETRY, ros_name(ODOMETRY))] if session else []),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='prius_command_bridge',
                 output='screen', arguments=[
                     f'{COMMAND_TOPIC}@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                 ], remappings=[(COMMAND_TOPIC, ros_name(COMMAND_TOPIC))] if session else []),
            Node(package='nav_driver', executable='prius_command_guard', output='screen',
                 remappings=[(topic, ros_name(topic)) for topic in
                             (ODOMETRY, COMMAND_TOPIC, REQUEST_TOPIC)] if session else []),
            Node(package='nav_driver', executable='prius_route_controller', output='screen',
                 arguments=[route_file, argument('drive_log')],
                 remappings=[(topic, ros_name(topic)) for topic in
                             (ODOMETRY, REQUEST_TOPIC, START_SERVICE, STOP_SERVICE, STATUS_TOPIC)] if session else []),
        ])
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('nav_driver'))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(share / 'model' / 'traffic_light' / 'signal_demo.sdf')),
        DeclareLaunchArgument('prius_sensors', default_value=''),
        DeclareLaunchArgument('prius_pose', default_value='-6 0 0.03 0 0 0'),
        DeclareLaunchArgument('prius_cameras', default_value='all', choices=['all', 'front']),
        DeclareLaunchArgument('traffic_signal', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('prius_cameras', default_value='all', choices=['all', 'front', 'none']),
        DeclareLaunchArgument('traffic_signal', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('route_file', default_value=''),
        DeclareLaunchArgument('autonomous', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('drive_log', default_value=''),
        DeclareLaunchArgument('session', default_value=''),
        DeclareLaunchArgument('pose', default_value='0 0 1.5 0 0 0'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('centerlines', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('red_seconds', default_value='10'),
        DeclareLaunchArgument('green_seconds', default_value='10'),
        DeclareLaunchArgument('yellow_seconds', default_value='3'),
        OpaqueFunction(function=start_simulation),
    ])
