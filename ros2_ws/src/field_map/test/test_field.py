import json
import os

from field_map import field as fm
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
FIELDS = os.path.join(HERE, '..', 'fields')


def make(shapes, x=(-1.0, 1.0), y=(-1.0, 1.0), resolution=0.1, border=0.0):
    data = {'field': {'x_range': list(x), 'y_range': list(y), 'resolution': resolution,
                      'border': border}, 'shapes': shapes}
    return fm.parse_field(data)


def occupied(field, cells, x, y):
    """座標 (x, y) のマスがふさがっているか."""
    col = int((x - field.x_min) / field.resolution)
    row = int((y - field.y_min) / field.resolution)
    return cells[row * field.width + col] == fm.OCCUPIED


def test_empty_field_is_free_and_has_the_right_size():
    field = make([], x=(-1.0, 1.0), y=(0.0, 0.5))
    cells = fm.rasterize(field)
    assert (field.width, field.height) == (20, 5)
    assert cells == [fm.FREE] * 100


def test_border_walls():
    field = make([], border=0.1)
    cells = fm.rasterize(field)
    assert occupied(field, cells, -0.95, 0.0) and occupied(field, cells, 0.0, 0.95)
    assert not occupied(field, cells, -0.85, 0.0) and not occupied(field, cells, 0.0, 0.0)


def test_box_marks_only_its_cells():
    field = make([{'type': 'box', 'x': 0.25, 'y': -0.25, 'size_x': 0.2, 'size_y': 0.2}])
    cells = fm.rasterize(field)
    assert occupied(field, cells, 0.25, -0.25)
    assert not occupied(field, cells, -0.5, 0.5) and not occupied(field, cells, 0.55, -0.25)


def test_thin_wall_is_not_lost():
    # マス(10 cm)より薄い 2 cm の壁も、地図からぬけない
    field = make([{'type': 'box', 'x': 0.03, 'y': 0.0, 'size_x': 0.02, 'size_y': 1.0}])
    cells = fm.rasterize(field)
    assert occupied(field, cells, 0.05, 0.0)


def test_rotated_box():
    # 45° 回した細長い箱は、ななめの線になる
    field = make([{'type': 'box', 'x': 0.0, 'y': 0.0, 'size_x': 1.6, 'size_y': 0.05,
                   'yaw_deg': 45}])
    cells = fm.rasterize(field)
    assert occupied(field, cells, 0.45, 0.45) and occupied(field, cells, -0.45, -0.45)
    assert not occupied(field, cells, 0.45, -0.45) and not occupied(field, cells, -0.45, 0.45)


def test_circle_and_polygon():
    field = make([{'type': 'circle', 'x': -0.5, 'y': 0.5, 'radius': 0.15},
                  {'type': 'polygon', 'points': [[0.2, -0.9], [0.9, -0.9], [0.9, -0.2]]}])
    cells = fm.rasterize(field)
    assert occupied(field, cells, -0.5, 0.5) and not occupied(field, cells, -0.5, 0.0)
    assert occupied(field, cells, 0.8, -0.8) and not occupied(field, cells, 0.25, -0.35)


def test_passable_shapes_are_skipped():
    field = make([{'type': 'box', 'x': 0, 'y': 0, 'size_x': 0.5, 'size_y': 0.5,
                   'passable': True}])
    assert fm.rasterize(field) == [fm.FREE] * (field.width * field.height)


def test_shapes_outside_the_field_are_clipped():
    field = make([{'type': 'circle', 'x': 5.0, 'y': 5.0, 'radius': 0.5},
                  {'type': 'box', 'x': 1.0, 'y': 0.0, 'size_x': 0.4, 'size_y': 0.4}])
    cells = fm.rasterize(field)
    assert len(cells) == field.width * field.height
    assert occupied(field, cells, 0.95, 0.0)


def test_gn10_json_format(tmp_path):
    # ほかの高専の gn10-pointcloud-localization の JSON(図形の並びだけ)も読める
    path = tmp_path / 'gn10.json'
    path.write_text(json.dumps([
        {'type': 'VISUAL_BOX', 'x': 0, 'y': 0, 'half_x': 2, 'half_y': 2, 'passable': True},
        {'type': 'BOX', 'x': 0.0, 'y': 1.0, 'half_x': 1.0, 'half_y': 0.012, 'cost': 120},
        {'type': 'CYLINDER', 'x': 0.5, 'y': -0.5, 'radius': 0.14, 'z_min': 0, 'z_max': 0.3},
    ]), encoding='utf-8')
    field = fm.load_field(str(path))
    assert len(field.shapes) == 2 and field.name == 'gn10'
    # 広さを書いていないときは、図形が全部入る広さ(まわりに 0.5 m)
    assert field.x_min == pytest.approx(-1.5) and field.y_max == pytest.approx(1.512)
    cells = fm.rasterize(field)
    assert occupied(field, cells, 0.0, 1.0) and occupied(field, cells, 0.5, -0.5)


@pytest.mark.parametrize('data', [
    {'field': {'x_range': [1, -1], 'y_range': [-1, 1]}},                     # 逆
    {'field': {'x_range': [-1, 1], 'y_range': [-1, 1], 'resolution': 0}},
    {'field': {'x_range': [-1, 1], 'y_range': [-1, 1]}, 'shapes': [{'type': 'star'}]},
    {'field': {'x_range': [-1, 1], 'y_range': [-1, 1]},
     'shapes': [{'type': 'box', 'x': 0, 'y': 0, 'size_x': -1, 'size_y': 1}]},
    {'field': {'x_range': [-1, 1], 'y_range': [-1, 1]},
     'shapes': [{'type': 'polygon', 'points': [[0, 0], [1, 1]]}]},
    {'field': {}},                                                            # 広さも図形もない
    'ただの文字',
])
def test_bad_files_give_a_clear_error(data):
    with pytest.raises(fm.FieldError):
        fm.parse_field(data)


def test_unreadable_file(tmp_path):
    with pytest.raises(fm.FieldError):
        fm.load_field(str(tmp_path / 'none.yaml'))
    broken = tmp_path / 'broken.yaml'
    broken.write_text('field: [', encoding='utf-8')
    with pytest.raises(fm.FieldError):
        fm.load_field(str(broken))


def test_write_map_files(tmp_path):
    field = make([{'type': 'box', 'x': -0.95, 'y': 0.95, 'size_x': 0.05, 'size_y': 0.05}],
                 x=(-1.0, 1.0), y=(0.0, 1.0))
    cells = fm.rasterize(field)
    pgm, meta = fm.write_map_files(field, cells, str(tmp_path / 'out' / 'field'))
    data = open(pgm, 'rb').read()
    header = b'P5\n20 10\n255\n'
    assert data.startswith(header) and len(data) == len(header) + 200
    pixels = data[len(header):]
    assert pixels[0] == 0 and pixels[-1] == 254       # 左上(-x, +y)が黒、右下が白
    text = open(meta, encoding='utf-8').read()
    assert 'image: field.pgm' in text and 'origin:' in text and 'mode: trinary' in text


def test_preview_shows_the_shapes():
    field = make([], border=0.1)
    lines = fm.preview(field, fm.rasterize(field), columns=10).split('\n')
    assert lines[0] == '#' * 10 and lines[-1] == '#' * 10
    assert set(lines[len(lines) // 2]) == {'#', '.'}


def test_example_field_is_valid():
    field = fm.load_field(os.path.join(FIELDS, 'example.yaml'))
    cells = fm.rasterize(field)
    assert field.shapes and fm.OCCUPIED in cells and fm.FREE in cells


def test_resolve_field_path(tmp_path):
    (tmp_path / 'a.yaml').write_text('', encoding='utf-8')
    (tmp_path / 'b.json').write_text('', encoding='utf-8')
    assert fm.resolve_field_path('a', [str(tmp_path)]) == str(tmp_path / 'a.yaml')
    assert fm.resolve_field_path('b', [str(tmp_path)]) == str(tmp_path / 'b.json')
    assert fm.resolve_field_path('/x/y.yaml') == '/x/y.yaml'          # パスはそのまま
    # 見つからなければ、最後の候補を返す(エラーの知らせに場所が出るように)
    assert fm.resolve_field_path('none', [str(tmp_path)]).startswith(str(tmp_path / 'none'))


def test_heights_split_the_two_maps():
    # LiDAR 0.2 m、ロボット 0.6 m、0.01 m までは乗り越えられる
    field = make([{'type': 'box', 'x': -0.5, 'y': 0.5, 'size_x': 0.2, 'size_y': 0.2,
                   'height': 0.5},                                   # 高い台: どちらにも入る
                  {'type': 'box', 'x': 0.5, 'y': 0.5, 'size_x': 0.2, 'size_y': 0.2,
                   'height': 0.1},                                   # 低いボックス: LiDAR に映らない
                  {'type': 'box', 'x': -0.5, 'y': -0.5, 'size_x': 0.2, 'size_y': 0.2,
                   'z_min': 0.7, 'z_max': 0.8},                      # 上の棚: くぐれる、映らない
                  {'type': 'box', 'x': 0.5, 'y': -0.5, 'size_x': 0.2, 'size_y': 0.2,
                   'height': 0.005}])                                # テープ: 通れる
    field.lidar_heights, field.robot_height, field.step_height = (0.2,), 0.6, 0.01
    nav = fm.rasterize(field, fm.NAV)
    lidar = fm.rasterize(field, fm.LIDAR)
    assert occupied(field, nav, -0.5, 0.5) and occupied(field, lidar, -0.5, 0.5)
    assert occupied(field, nav, 0.5, 0.5) and not occupied(field, lidar, 0.5, 0.5)
    assert not occupied(field, nav, -0.5, -0.5) and not occupied(field, lidar, -0.5, -0.5)
    assert not occupied(field, nav, 0.5, -0.5) and not occupied(field, lidar, 0.5, -0.5)
    picture = fm.preview(field, nav, lidar, columns=20)
    assert '#' in picture and '+' in picture


def test_shelf_seen_by_a_high_lidar_but_passable():
    # LiDAR がロボットより上(0.75 m)にあると、上の棚は映るが下はくぐれる → ^
    field = make([{'type': 'box', 'x': 0.0, 'y': 0.0, 'size_x': 0.4, 'size_y': 0.4,
                   'z_min': 0.7, 'z_max': 0.8}])
    field.lidar_heights, field.robot_height = (0.75,), 0.6
    nav, lidar = fm.rasterize(field, fm.NAV), fm.rasterize(field, fm.LIDAR)
    assert not occupied(field, nav, 0.0, 0.0) and occupied(field, lidar, 0.0, 0.0)
    assert '^' in fm.preview(field, nav, lidar, columns=20)


def test_without_heights_both_maps_are_the_same():
    field = make([{'type': 'box', 'x': 0.0, 'y': 0.0, 'size_x': 0.4, 'size_y': 0.4,
                   'height': 0.1}], border=0.1)
    assert fm.rasterize(field, fm.NAV) == fm.rasterize(field, fm.LIDAR)


def test_height_settings_are_read_and_checked():
    data = {'field': {'x_range': [-1, 1], 'y_range': [-1, 1], 'lidar_height': [0.2, 0.5],
                      'robot_height': 0.6, 'step_height': 0.01},
            'shapes': [{'type': 'circle', 'x': 0, 'y': 0, 'radius': 0.1, 'z_min': 0.1,
                        'z_max': 0.3}]}
    field = fm.parse_field(data)
    assert field.lidar_heights == (0.2, 0.5) and field.robot_height == 0.6
    assert (field.shapes[0].z_min, field.shapes[0].z_max) == (0.1, 0.3)
    one = fm.parse_field({'field': {'x_range': [-1, 1], 'y_range': [-1, 1],
                                    'lidar_height': 0.3}})
    assert one.lidar_heights == (0.3,)


@pytest.mark.parametrize('field_info,shape', [
    ({'robot_height': 0}, None),
    ({'step_height': -0.1}, None),
    ({'lidar_height': -1}, None),
    ({'robot_height': 0.3, 'step_height': 0.3}, None),
    ({}, {'type': 'box', 'x': 0, 'y': 0, 'size_x': 1, 'size_y': 1, 'z_min': 0.5, 'z_max': 0.2}),
    ({}, {'type': 'box', 'x': 0, 'y': 0, 'size_x': 1, 'size_y': 1, 'height': 0.5, 'z_max': 1}),
])
def test_bad_height_settings(field_info, shape):
    data = {'field': dict({'x_range': [-1, 1], 'y_range': [-1, 1]}, **field_info),
            'shapes': [shape] if shape else []}
    with pytest.raises(fm.FieldError):
        fm.parse_field(data)


def test_gn10_heights_are_used(tmp_path):
    path = tmp_path / 'gn10.json'
    path.write_text(json.dumps([
        {'type': 'BOX', 'x': 0.0, 'y': 0.0, 'half_x': 0.3, 'half_y': 0.3, 'z_min': 0.0,
         'z_max': 0.2},
        {'type': 'CYLINDER', 'x': 0.0, 'y': 1.0, 'radius': 0.1, 'z_min': 0.6, 'z_max': 0.86},
    ]), encoding='utf-8')
    field = fm.load_field(str(path))
    assert [(s.z_min, s.z_max) for s in field.shapes] == [(0.0, 0.2), (0.6, 0.86)]


def test_match_info():
    field = fm.parse_field({'field': {
        'x_range': [-3, 3], 'y_range': [-2, 2],
        'start_poses': {'red': {'x': -2.5, 'y': -1.5, 'yaw_deg': 0},
                        'blue': {'x': -2.5, 'y': 1.5}},
        'match': {'duration_s': 150, 'mirror': 'y'}}})
    assert field.start_poses['blue'] == (-2.5, 1.5, 0.0)
    assert field.match_duration_s == 150 and field.mirror == 'y'
    info = fm.field_info(field)
    assert info['start_poses']['red'] == [-2.5, -1.5, 0.0] and info['mirror'] == 'y'
    plain = fm.parse_field({'field': {'x_range': [-1, 1], 'y_range': [-1, 1]}})
    assert plain.start_poses == {} and plain.match_duration_s == 180 and plain.mirror == ''
    with pytest.raises(fm.FieldError):
        fm.parse_field({'field': {'x_range': [-1, 1], 'y_range': [-1, 1],
                                  'match': {'mirror': 'z'}}})


def test_example_field_has_match():
    import os
    field = fm.load_field(os.path.join(os.path.dirname(__file__), '..', 'fields', 'example.yaml'))
    assert set(field.start_poses) >= {'red', 'blue'} and field.mirror == 'y'


def test_field_info_has_size_and_obstacles():
    """/field/info に、広さと通れない物(LLM が手順を作るときに使う)が入るか."""
    field = fm.parse_field({
        'field': {'x_range': [-3, 3], 'y_range': [-2, 2], 'border': 0.05, 'step_height': 0.01},
        'shapes': [{'type': 'box', 'name': '台', 'x': -1.2, 'y': 0.5, 'size_x': 0.6, 'size_y': 0.4},
                   {'type': 'circle', 'name': '柱', 'x': 1.5, 'y': 0.6, 'radius': 0.15},
                   {'type': 'box', 'name': 'テープ', 'x': 0, 'y': 0, 'size_x': 1, 'size_y': 0.05,
                    'height': 0.002}]})
    info = fm.field_info(field)
    assert info['x_range'] == [-3.0, 3.0] and info['y_range'] == [-2.0, 2.0]
    assert info['border'] == 0.05
    assert [s['name'] for s in info['shapes']] == ['台', '柱']      # 通れるテープは入れない
    table, pillar = info['shapes']
    assert table['kind'] == 'box' and table['x_range'] == pytest.approx([-1.5, -0.9])
    assert table['y_range'] == pytest.approx([0.3, 0.7])
    assert pillar['radius'] == 0.15 and pillar['x_range'] == pytest.approx([1.35, 1.65])
    assert json.loads(json.dumps(info)) == info                    # JSON にして送れる
