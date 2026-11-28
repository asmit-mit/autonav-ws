"""Check the derived Harmonic assets without needing ROS or Gazebo installed."""
import importlib.util
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET


root = Path(__file__).resolve().parents[2]
source = root / 'ros2_ws/src/igvc_sim_jazzy/scripts/prepare_assets.py'
spec = importlib.util.spec_from_file_location('prepare_assets', source)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

with tempfile.TemporaryDirectory() as directory:
    output = Path(directory)
    module.make_models(root / 'src', output)
    module.make_robot(root / 'src', output)
    robot = ET.parse(output / 'robot.urdf').getroot()
    assert robot.find("joint[@name='base_to_camera']") is not None
    camera_joint = robot.find("joint[@name='base_to_camera']")
    assert camera_joint.find('parent').get('link') == 'zed2i_cam'
    assert camera_joint.find('origin').get('rpy') == '1.57 -1.57 3.14'
    assert robot.find(".//sensor[@type='rgbd_camera']") is not None
    camera = robot.find(".//sensor[@type='rgbd_camera']/camera")
    assert camera.findtext('noise/stddev') == '0.05'
    assert camera.findtext('depth_camera/clip/far') == '20'
    assert robot.find(".//plugin[@filename='gz-sim-diff-drive-system']") is not None
    assert all('package://' not in mesh.get('filename', '')
               for mesh in robot.findall('.//mesh'))
    assert not robot.findall('.//collision/geometry/mesh')

    for potholes in (False, True):
        module.make_world(root / 'src', output, potholes)
        world = ET.parse(output / 'course.sdf').getroot()
        names = [x.get('name') for x in world.findall('.//world/plugin')]
        assert 'gz::sim::systems::Physics' in names
        assert 'gz::sim::systems::Sensors' in names
        assert world.find(".//world/plugin[@name='gz::sim::systems::Sensors']/render_engine").text == 'ogre'
        assert world.find('.//world/physics').get('type') == 'ignored'
        assert world.find('.//world/gravity') is not None
        assert world.find(".//world/model[@name='igvc_ground']") is not None
        assert not world.findall('.//world/include')
    module.make_world(root / 'src', output, False, minimal=True)
    minimal = ET.parse(output / 'course.sdf').getroot()
    assert [model.get('name') for model in minimal.findall('.//world/model')] == ['igvc_ground']
    ground = ET.parse(output / 'models/igvc_ground/model.sdf').getroot()
    ground_uri = ground.findtext('.//visual/geometry/mesh/uri')
    assert ground_uri.startswith('file:')
    ground_mesh = Path(ground_uri.removeprefix('file://'))
    assert ground_mesh.read_text().startswith('mtllib course_ground.mtl')
    assert 'map_Kd ../materials/textures/asphalt_potholes.png' in \
        ground_mesh.with_suffix('.mtl').read_text()
    assert ground.find('.//visual/material') is None
    for model in ('traffic_barrel', 'tree', 'ramp'):
        generated = ET.parse(output / 'models' / model / 'model.sdf').getroot()
        assert not generated.findall('.//collision/geometry/mesh')
        assert not generated.findall('.//visual/geometry/mesh')
        assert generated.findall('.//visual')
        assert generated.find('model').get('name') == model
