"""Show the construction cone, road signs and cycling traffic light together."""

from pathlib import Path
from shutil import copyfile
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource

from nav_driver.simulation import add_floating_gui_plugins


def textured_stop_sign(mesh, directory):
    """Use the original STOP texture through Collada on Fortress."""
    tree = ET.parse(mesh)
    root = tree.getroot()
    namespace = root.tag.split('}')[0][1:]
    ET.register_namespace('', namespace)
    ns = f'{{{namespace}}}'
    images = ET.Element(ns + 'library_images')
    root.insert(1, images)
    image = ET.SubElement(images, ns + 'image', id='StopColor')
    texture = 'StopSign_Diffuse.png'
    ET.SubElement(image, ns + 'init_from').text = texture
    profile = root.find(f'.//{ns}profile_COMMON')
    sampler = ET.Element(ns + 'newparam', sid='stop_sampler')
    ET.SubElement(ET.SubElement(sampler, ns + 'sampler2D'), ns + 'source').text = 'stop_surface'
    surface = ET.Element(ns + 'newparam', sid='stop_surface')
    ET.SubElement(ET.SubElement(surface, ns + 'surface', type='2D'),
                  ns + 'init_from').text = 'StopColor'
    profile.insert(0, surface)
    profile.insert(1, sampler)
    diffuse = profile.find(f'.//{ns}diffuse')
    diffuse.clear()
    ET.SubElement(diffuse, ns + 'texture', texture='stop_sampler', texcoord='CHANNEL0')
    copyfile(mesh.parent.parent / 'materials' / 'textures' / texture, directory / texture)
    output = directory / mesh.name
    tree.write(output, encoding='utf-8', xml_declaration=True)
    return output


def preview(_context):
    share = Path(get_package_share_directory('nav_driver'))
    models = share / 'model'
    directory = TemporaryDirectory(prefix='nav-driver-props-')
    temporary = Path(directory.name)
    tree = ET.parse(models / 'traffic_light' / 'signal_demo.sdf')
    world = tree.getroot().find('world')
    world.set('name', 'props_demo')
    world.find('light/direction').text = '-0.3 0.7 -0.65'
    for folder, name, pose in (
        ('Stop Sign', 'stop_sign', '-2.9 0 0 0 0 0'),
        ('Speed limit sign', 'speed_limit_sign', '-0.95 0 0 0 0 3.14159265359'),
        ('Construction Cone', 'construction_cone', '0.9 0 0 0 0 0'),
    ):
        assets = models / folder
        prop = ET.parse(assets / 'model.sdf').getroot().find('model')
        prop.set('name', name)
        ET.SubElement(prop, 'pose').text = pose
        if prop.find('static') is None:
            ET.SubElement(prop, 'static').text = 'true'
        for uri in prop.findall('.//mesh/uri'):
            uri.text = str(assets / 'meshes' / Path(uri.text).name)
        if name == 'stop_sign':
            visual = prop.find('link/visual')
            visual.remove(visual.find('material'))
            uri = visual.find('geometry/mesh/uri')
            uri.text = str(textured_stop_sign(Path(uri.text), temporary))
        world.append(prop)

    gui = ET.SubElement(world, 'gui')
    view = ET.SubElement(gui, 'plugin', filename='MinimalScene', name='3D View')
    properties = ET.SubElement(view, 'ignition-gui')
    ET.SubElement(properties, 'property', type='string', key='state').text = 'docked'
    ET.SubElement(view, 'engine').text = 'ogre2'
    ET.SubElement(view, 'scene').text = 'scene'
    ET.SubElement(view, 'background_color').text = '0.7 0.78 0.85'
    ET.SubElement(view, 'camera_pose').text = '0 -7 3.0 0 0.27 1.57079632679'
    add_floating_gui_plugins(gui, 'GzSceneManager', 'InteractiveViewControl')
    world_path = temporary / 'props_demo.sdf'
    tree.write(world_path, encoding='utf-8', xml_declaration=True)
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: directory.cleanup()),
        ])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'traffic_light.launch.py')),
            launch_arguments={
                'world': str(world_path), 'pose': '2.75 0 1.5 0 0 3.14159265359',
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=preview)])
