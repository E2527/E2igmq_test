"""robot_gazebo の世界づくり(sdf.py)と、Gazebo に送る文字(gz_commands.py)のテスト."""

import math
import os
import xml.etree.ElementTree as ET

from field_map import field as fm
import pytest
from robot_gazebo import gz_commands as gc
from robot_gazebo import sdf

EXAMPLE = os.path.join(os.path.dirname(__file__), '..', '..', 'field_map', 'fields',
                       'example.yaml')


def load_example():
    return fm.load_field(EXAMPLE)


def models(root):
    return {m.get('name'): m for m in root.iter('model')}


def test_example_world_is_valid_xml_with_all_shapes():
    field = load_example()
    text = sdf.world_sdf(field, sdf.start_pose(field))
    root = ET.fromstring(text)
    world = root.find('world')
    assert world.get('name') == sdf.WORLD
    found = models(root)
    assert sdf.ROBOT in found and 'ground' in found
    assert {'wall_bottom', 'wall_top', 'wall_left', 'wall_right'} <= set(found)
    assert sum(1 for n in found if n.startswith('shape_')) == len(field.shapes)
    plugins = {p.get('name') for p in world.iter('plugin')}
    assert 'gz::sim::systems::UserCommands' in plugins     # set_pose / create / remove
    assert 'gz::sim::systems::VelocityControl' in plugins
    assert 'gz::sim::systems::OdometryPublisher' in plugins


def test_robot_starts_at_red_and_lidar_height():
    field = load_example()
    root = ET.fromstring(sdf.world_sdf(field, sdf.start_pose(field)))
    robot = models(root)[sdf.ROBOT]
    x, y, z, _, _, yaw = (float(v) for v in robot.find('pose').text.split())
    rx, ry, ryaw = field.start_poses['red']
    assert (x, y, yaw) == pytest.approx((rx, ry, math.radians(ryaw)))
    link = robot.find('link')
    lidar = link.find('sensor')
    assert lidar.get('type') == 'gpu_lidar' and lidar.find('topic').text == sdf.LIDAR_TOPIC
    link_z = float(link.find('pose').text.split()[2])
    sensor_z = float(lidar.find('pose').text.split()[2])
    assert link_z + sensor_z == pytest.approx(field.lidar_heights[0], abs=1e-3)
    # 床との摩擦は 0(VelocityControl ですべらせる)
    assert link.find('collision/surface/friction/ode/mu').text == '0'


def test_box_from_corners_and_rotated_box():
    shape = fm.parse_field({'field': {'x_range': [-1, 1], 'y_range': [-1, 1]},
                            'shapes': [{'type': 'box', 'x': 0.5, 'y': -0.2, 'size_x': 0.4,
                                        'size_y': 0.1, 'yaw_deg': 30, 'height': 0.3}]}).shapes[0]
    cx, cy, sx, sy, yaw = sdf.box_from_corners(shape.points)
    assert (cx, cy, sx, sy) == pytest.approx((0.5, -0.2, 0.4, 0.1))
    assert yaw == pytest.approx(math.radians(30))
    model = ET.fromstring(sdf.shape_model(shape, 0))
    size = [float(v) for v in model.find('link/collision/geometry/box/size').text.split()]
    assert size == pytest.approx([0.4, 0.1, 0.3])
    pose = [float(v) for v in model.find('pose').text.split()]
    assert pose[2] == pytest.approx(0.15) and pose[5] == pytest.approx(math.radians(30))
    assert sdf.box_from_corners([(0, 0), (1, 0), (1.5, 1), (0, 1)]) is None


def test_circle_polygon_and_floating_shapes():
    field = fm.parse_field({'field': {'x_range': [-1, 1], 'y_range': [-1, 1]}, 'shapes': [
        {'type': 'circle', 'x': 0.1, 'y': 0.2, 'radius': 0.15},
        {'type': 'polygon', 'points': [[0, 0], [0.5, 0], [0.5, 0.4]], 'height': 0.25},
        {'type': 'box', 'x': 0, 'y': 0, 'size_x': 0.2, 'size_y': 0.2, 'z_min': 0.7,
         'z_max': 0.75}]})
    circle, poly, shelf = (ET.fromstring(sdf.shape_model(s, i))
                           for i, s in enumerate(field.shapes))
    assert float(circle.find('link/collision/geometry/cylinder/length').text) == sdf.CEILING
    assert len(poly.findall('link/collision/geometry/polyline/point')) == 3
    assert float(poly.find('link/collision/geometry/polyline/height').text) == 0.25
    z = float(shelf.find('pose').text.split()[2])
    assert z == pytest.approx(0.725)        # 浮いている棚は、その高さに


def test_obstacle_sdf_has_no_double_quotes():
    text = sdf.obstacle_sdf('obstacle_1', 0.15)
    assert '"' not in text
    assert ET.fromstring(text).find('model').get('name') == 'obstacle_1'


def test_body_command_slip_and_drift():
    assert gc.body_command(1.0, 0.5, 0.2) == pytest.approx((1.0, 0.5, 0.2))
    assert gc.body_command(1.0, 0.0, 0.0, slip=0.2) == pytest.approx((0.8, 0.0, 0.0))
    assert gc.body_command(0.0, 0.0, 0.0, drift_rad_s=0.1) == pytest.approx((0.0, 0.0, 0.1))
    assert gc.body_command(1.0, 0.0, 0.0, slip=5.0)[0] == pytest.approx(0.1)


def test_service_requests():
    req = gc.pose_request('robot', 1.0, -2.0, math.pi / 2)
    assert 'name: "robot"' in req and 'x: 1.0000' in req and 'y: -2.0000' in req
    assert f'z: {math.sin(math.pi / 4):.6f}' in req
    create = gc.create_request('obstacle_3', 0.5, 0.25, 0.1)
    assert create.count('"') == 4           # sdf: "..." と name: "..." だけ
    assert gc.remove_request('obstacle_3') == 'name: "obstacle_3", type: MODEL'
    cmd = gc.gz_service_command('field', 'set_pose', 'gz.msgs.Pose', req)
    assert cmd[:4] == ['gz', 'service', '-s', '/world/field/set_pose'] and cmd[-1] == req
