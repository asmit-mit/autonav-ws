#!/usr/bin/env python3
"""Derive Gazebo Harmonic assets without editing the ROS 1 submodules."""
import argparse
import copy
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET


def add_text(parent, name, value):
    element = ET.SubElement(parent, name)
    element.text = str(value)
    return element


def make_robot(source, output, camera_width=640, camera_height=360):
    root = ET.parse(source / 'robot_description/urdf/assembly.urdf').getroot()
    meshes = (source / 'robot_description/meshes').resolve()
    for mesh in root.findall('.//mesh'):
        filename = mesh.get('filename', '')
        if filename.startswith('package://robot_description/meshes/'):
            mesh.set('filename', (meshes / Path(filename).name).as_uri())
    for material in root.findall('.//material'):
        if material.get('name') == '':
            material.set('name', 'vehicle_grey')
    # Keep visual meshes and inertia, but use simple collision solids. DART's
    # ODE collision backend can crash on the original competition mesh files.
    for link in root.findall('link'):
        old = link.find('collision')
        if old is not None:
            link.remove(old)
        name = link.get('name')
        if name == 'base_link':
            add_urdf_collision(link, 'box', '0.98 0.716 0.40', '-0.282 0 0.12')
        elif name in ('left_wheel', 'right_wheel'):
            z = '-0.053' if name == 'left_wheel' else '0.053'
            add_urdf_collision(link, 'cylinder', ('0.195', '0.095'), f'0 0 {z}')
        elif name == 'caster_part':
            add_urdf_collision(link, 'box', '0.09 0.17 0.14', '0 0.08 0')
        elif name == 'caster_wheel':
            add_urdf_collision(link, 'cylinder', ('0.10', '0.05'), '0 0 0')

    # Reproduce the ROS 1 camera chain: zed2i_cam -> camera_center -> left lens.
    legacy = ET.parse(source / 'robot_description/urdf/robot.urdf.xacro').getroot()
    center = legacy.find("joint[@name='zed2i_camera_center_joint']/origin")
    left = legacy.find("joint[@name='zed2i_left_camera_joint']/origin")
    roll, pitch, yaw = map(float, center.get('rpy').split())
    lx, ly, lz = map(float, left.get('xyz').split())
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    offset = (
        cy * cp * lx + (cy * sp * sr - sy * cr) * ly + (cy * sp * cr + sy * sr) * lz,
        sy * cp * lx + (sy * sp * sr + cy * cr) * ly + (sy * sp * cr - cy * sr) * lz,
        -sp * lx + cp * sr * ly + cp * cr * lz,
    )
    cx, cy0, cz = map(float, center.get('xyz').split())
    camera_xyz = ' '.join(f'{v:.9g}' for v in (cx + offset[0], cy0 + offset[1], cz + offset[2]))
    camera_link = ET.SubElement(root, 'link', name='camera_link')
    inertial = ET.SubElement(camera_link, 'inertial')
    ET.SubElement(inertial, 'mass', value='0.01')
    ET.SubElement(inertial, 'inertia', ixx='0.0001', ixy='0', ixz='0',
                  iyy='0.0001', iyz='0', izz='0.0001')
    joint = ET.SubElement(root, 'joint', name='base_to_camera', type='fixed')
    ET.SubElement(joint, 'parent', link='zed2i_cam')
    ET.SubElement(joint, 'child', link='camera_link')
    ET.SubElement(joint, 'origin', xyz=camera_xyz, rpy=center.get('rpy'))

    gazebo = ET.SubElement(root, 'gazebo')
    plugin = ET.SubElement(gazebo, 'plugin', filename='gz-sim-diff-drive-system',
                           name='gz::sim::systems::DiffDrive')
    for name, value in [('left_joint', 'base_link_to_left_wheel'),
                        ('right_joint', 'base_link_to_right_wheel'),
                        ('wheel_separation', '0.6'), ('wheel_radius', '0.19'),
                        ('topic', '/cmd_vel'), ('odom_topic', '/odom'),
                        ('tf_topic', '/tf'), ('frame_id', 'odom'),
                        ('child_frame_id', 'base_link'),
                        ('odom_publish_frequency', '30')]:
        add_text(plugin, name, value)

    body_gazebo = ET.SubElement(root, 'gazebo', reference='base_link')
    body_contact = ET.SubElement(body_gazebo, 'sensor', name='body_contact', type='contact')
    contact = ET.SubElement(body_contact, 'contact')
    add_text(contact, 'collision', 'base_link_collision')
    add_text(contact, 'topic', '/evaluation/robot_contacts')
    add_text(body_contact, 'always_on', '1')
    add_text(body_contact, 'update_rate', '30')

    camera_gazebo = ET.SubElement(root, 'gazebo', reference='camera_link')
    sensor = ET.SubElement(camera_gazebo, 'sensor', name='rgbd_camera',
                           type='rgbd_camera')
    for name, value in [('always_on', '1'), ('update_rate', '10'),
                        ('visualize', 'false'), ('topic', '/rgbd_camera'),
                        ('gz_frame_id', 'camera_link')]:
        add_text(sensor, name, value)
    camera = ET.SubElement(sensor, 'camera')
    add_text(camera, 'horizontal_fov', '1.9')
    image = ET.SubElement(camera, 'image')
    add_text(image, 'width', str(camera_width))
    add_text(image, 'height', str(camera_height))
    clip = ET.SubElement(camera, 'clip')
    add_text(clip, 'near', '0.5')
    add_text(clip, 'far', '20')
    depth_clip = ET.SubElement(ET.SubElement(camera, 'depth_camera'), 'clip')
    add_text(depth_clip, 'near', '0.5')
    add_text(depth_clip, 'far', '20')
    legacy_sensor = ET.parse(source / 'robot_description/urdf/plugins/zed_plugin.xacro').getroot().find('.//sensor')
    camera.append(copy.deepcopy(legacy_sensor.find('camera/noise')))

    ET.indent(root)
    ET.ElementTree(root).write(output / 'robot.urdf', encoding='unicode',
                               xml_declaration=True)


def add_urdf_collision(link, shape, dimensions, xyz):
    collision = ET.SubElement(link, 'collision')
    ET.SubElement(collision, 'origin', xyz=xyz, rpy='0 0 0')
    geometry = ET.SubElement(collision, 'geometry')
    if shape == 'box':
        ET.SubElement(geometry, 'box', size=dimensions)
    else:
        radius, length = dimensions
        ET.SubElement(geometry, 'cylinder', radius=radius, length=length)


def make_world(source, output, potholes, minimal=False, render_engine='ogre'):
    filename = ('igvc_course_map_with_potholes.world' if potholes
                else 'igvc_course_map.world')
    root = ET.parse(source / 'IGVC_sim/worlds' / filename).getroot()
    root.set('version', '1.9')
    world = root.find('world')
    if minimal:
        for include in list(world.findall('include')):
            if include.findtext('uri') != 'model://igvc_ground':
                world.remove(include)
    physics = world.find('physics')
    if physics is not None:
        # Gazebo Sim chooses its physics engine through the Physics system.
        physics.set('type', 'ignored')
        gravity = physics.find('gravity')
        if gravity is not None:
            physics.remove(gravity)
            world.insert(0, gravity)
    for index, filename, name in [
        (0, 'gz-sim-physics-system', 'gz::sim::systems::Physics'),
        # Contact must observe models created by UserCommands in the same tick.
        (1, 'gz-sim-user-commands-system', 'gz::sim::systems::UserCommands'),
        (2, 'gz-sim-contact-system', 'gz::sim::systems::Contact'),
        (3, 'gz-sim-scene-broadcaster-system', 'gz::sim::systems::SceneBroadcaster'),
        (4, 'gz-sim-sensors-system', 'gz::sim::systems::Sensors'),
    ]:
        plugin = ET.Element('plugin', filename=filename, name=name)
        if name.endswith('Sensors'):
            add_text(plugin, 'render_engine', render_engine)
        world.insert(index, plugin)
    for include in list(world.findall('include')):
        if include.findtext('uri') == 'model://sun':
            world.remove(include)
    for include in list(world.findall('include')):
        uri = include.findtext('uri', '')
        if not uri.startswith('model://'):
            raise ValueError(f'Unexpected course model URI: {uri}')
        model_name = uri.removeprefix('model://')
        model_file = output / 'models' / model_name / 'model.sdf'
        model = copy.deepcopy(ET.parse(model_file).getroot().find('model'))
        model.set('name', include.findtext('name') or model_name)
        pose = include.findtext('pose')
        if pose is not None:
            add_text(model, 'pose', pose)
        index = list(world).index(include)
        world.remove(include)
        world.insert(index, model)
    sun = ET.SubElement(world, 'light', name='sun', type='directional')
    add_text(sun, 'pose', '0 0 10 0 0 0')
    add_text(sun, 'diffuse', '0.8 0.8 0.8 1')
    add_text(sun, 'specular', '0.2 0.2 0.2 1')
    add_text(sun, 'direction', '-0.5 -0.5 -1')
    ET.indent(root)
    ET.ElementTree(root).write(output / 'course.sdf', encoding='unicode',
                               xml_declaration=True)


def make_models(source, output):
    shutil.copytree(source / 'IGVC_sim/models', output / 'models',
                    dirs_exist_ok=True)
    make_textured_ground_mesh(output)
    for model, texture in [('potholes', 'potholes.png')]:
        path = output / 'models' / model / 'model.sdf'
        root = ET.parse(path).getroot()
        root.set('version', '1.9')
        material = root.find('.//visual/material')
        if material is not None:
            material.clear()
            pbr = ET.SubElement(material, 'pbr')
            metal = ET.SubElement(pbr, 'metal')
            add_text(metal, 'albedo_map',
                     (output / 'models' / model / 'materials' / 'textures' / texture)
                     .resolve().as_uri())
            add_text(metal, 'roughness', '1.0')
            add_text(metal, 'metalness', '0.0')
        ET.indent(root)
        ET.ElementTree(root).write(path, encoding='unicode', xml_declaration=True)
        config_path = output / 'models' / model / 'model.config'
        config = ET.parse(config_path).getroot()
        config.find('sdf').set('version', '1.9')
        ET.indent(config)
        ET.ElementTree(config).write(config_path, encoding='unicode',
                                     xml_declaration=True)


def make_textured_ground_mesh(output):
    """Replace the PBR plane with an OBJ material usable by the Ogre1 renderer.

    Gazebo Sim ignores the legacy Ogre material script and PBR textures require
    Ogre2. OBJ with an MTL file carries its texture independently of either SDF
    material mechanism.
    """
    model_root = output / 'models' / 'igvc_ground'
    mesh_root = model_root / 'meshes'
    mesh_root.mkdir(parents=True, exist_ok=True)
    obj = mesh_root / 'course_ground.obj'
    mtl = mesh_root / 'course_ground.mtl'
    # These dimensions are copied from the source model's visual and collision
    # plane. Lift the visual by 1 mm to avoid z fighting with the collision plane.
    obj.write_text("""mtllib course_ground.mtl
o course_ground
v -70.514 -50.606 0
v 70.514 -50.606 0
v 70.514 50.606 0
v -70.514 50.606 0
vt 0 1
vt 1 1
vt 1 0
vt 0 0
vn 0 0 1
usemtl course_surface
f 1/1/1 2/2/1 3/3/1
f 1/1/1 3/3/1 4/4/1
""")
    mtl.write_text("""newmtl course_surface
Ka 0.55 0.55 0.55
Kd 1.0 1.0 1.0
Ks 0.0 0.0 0.0
illum 1
map_Kd ../materials/textures/asphalt_potholes.png
""")
    path = model_root / 'model.sdf'
    root = ET.parse(path).getroot()
    root.set('version', '1.9')
    visual = root.find('.//visual')
    visual.find('geometry').clear()
    mesh = ET.SubElement(visual.find('geometry'), 'mesh')
    add_text(mesh, 'uri', obj.resolve().as_uri())
    old_pose = visual.find('pose')
    if old_pose is not None:
        visual.remove(old_pose)
    visual.insert(0, ET.Element('pose'))
    visual.find('pose').text = '0 0 0.001 0 0 0'
    material = visual.find('material')
    if material is not None:
        visual.remove(material)
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding='unicode', xml_declaration=True)
    # The SketchUp barrel DAE has submeshes with zero normals. DART 6.13's ODE
    # collision backend segfaults on it, and 100+ repeated Collada visuals make
    # world startup slow. Use explicit lightweight shapes in the derived course.
    for model in ('traffic_barrel', 'tree', 'ramp'):
        path = output / 'models' / model / 'model.sdf'
        root = ET.parse(path).getroot()
        root.set('version', '1.9')
        root.find('model').set('name', model)
        link = root.find('.//link')
        for collision in list(link.findall('collision')):
            link.remove(collision)
        for visual in list(link.findall('visual')):
            link.remove(visual)
        if model == 'traffic_barrel':
            add_sdf_collision(link, 'collision', 'cylinder', ('0.24', '0.99'),
                              '0 0 0.495 0 0 0')
            add_sdf_visual(link, 'orange_body', 'cylinder', ('0.24', '0.99'),
                           '0 0 0.495 0 0 0', '0.94 0.33 0.02 1')
            for i, z in enumerate(('0.30', '0.70')):
                add_sdf_visual(link, f'white_band_{i}', 'cylinder', ('0.242', '0.09'),
                               f'0 0 {z} 0 0 0', '0.95 0.95 0.92 1')
        elif model == 'tree':
            add_sdf_collision(link, 'trunk', 'cylinder', ('0.35', '4.0'),
                              '0 0 2.0 0 0 0')
            add_sdf_visual(link, 'trunk_visual', 'cylinder', ('0.35', '4.0'),
                           '0 0 2.0 0 0 0', '0.32 0.18 0.08 1')
            add_sdf_visual(link, 'canopy', 'sphere', '2.0',
                           '0 0 5.8 0 0 0', '0.07 0.35 0.09 1')
        else:
            # The ramp is a triangular speed bump: two shallow sloped surfaces.
            add_sdf_collision(link, 'left_slope', 'box', '4.05 4.0 0.05',
                              '-2 0 0.297 0 -0.147 0')
            add_sdf_collision(link, 'right_slope', 'box', '4.05 4.0 0.05',
                              '2 0 0.297 0 0.147 0')
            add_sdf_visual(link, 'left_slope_visual', 'box', '4.05 4.0 0.05',
                           '-2 0 0.297 0 -0.147 0', '0.34 0.34 0.34 1')
            add_sdf_visual(link, 'right_slope_visual', 'box', '4.05 4.0 0.05',
                           '2 0 0.297 0 0.147 0', '0.34 0.34 0.34 1')
        ET.indent(root)
        ET.ElementTree(root).write(path, encoding='unicode', xml_declaration=True)
        config_path = output / 'models' / model / 'model.config'
        config = ET.parse(config_path).getroot()
        config.find('sdf').set('version', '1.9')
        ET.ElementTree(config).write(config_path, encoding='unicode',
                                     xml_declaration=True)


def add_sdf_collision(link, name, shape, dimensions, pose):
    collision = ET.SubElement(link, 'collision', name=name)
    add_text(collision, 'pose', pose)
    geometry = ET.SubElement(collision, 'geometry')
    if shape == 'box':
        add_text(ET.SubElement(geometry, 'box'), 'size', dimensions)
    else:
        cylinder = ET.SubElement(geometry, 'cylinder')
        add_text(cylinder, 'radius', dimensions[0])
        add_text(cylinder, 'length', dimensions[1])


def add_sdf_visual(link, name, shape, dimensions, pose, color):
    visual = ET.SubElement(link, 'visual', name=name)
    add_text(visual, 'pose', pose)
    geometry = ET.SubElement(visual, 'geometry')
    if shape == 'box':
        add_text(ET.SubElement(geometry, 'box'), 'size', dimensions)
    elif shape == 'cylinder':
        cylinder = ET.SubElement(geometry, 'cylinder')
        add_text(cylinder, 'radius', dimensions[0])
        add_text(cylinder, 'length', dimensions[1])
    else:
        add_text(ET.SubElement(geometry, 'sphere'), 'radius', dimensions)
    material = ET.SubElement(visual, 'material')
    add_text(material, 'ambient', color)
    add_text(material, 'diffuse', color)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--repo-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--potholes', action='store_true')
    parser.add_argument('--minimal', action='store_true',
                        help='Load only the course ground, to isolate startup problems')
    parser.add_argument('--render-engine', choices=('ogre', 'ogre2'), default='ogre',
                        help='Gazebo sensor renderer (default: ogre for GPU compatibility)')
    parser.add_argument('--camera-width', type=int, default=640)
    parser.add_argument('--camera-height', type=int, default=360)
    args = parser.parse_args()
    source = args.repo_root.resolve() / 'src'
    if not (source / 'IGVC_sim/worlds/igvc_course_map.world').exists():
        parser.error('src/IGVC_sim is missing')
    if not (source / 'robot_description/urdf/assembly.urdf').exists():
        parser.error('src/robot_description is missing')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    make_models(source, output)
    if args.camera_width < 1 or args.camera_height < 1:
        parser.error('camera dimensions must be positive')
    make_robot(source, output, args.camera_width, args.camera_height)
    make_world(source, output, args.potholes, args.minimal, args.render_engine)
    print(f'Prepared Gazebo Harmonic assets in {output}')


if __name__ == '__main__':
    main()
