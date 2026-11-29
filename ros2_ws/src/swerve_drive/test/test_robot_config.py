import pytest
from swerve_drive import robot_config as rc


def test_overrides_roundtrip(tmp_path):
    values = {'max_wheel_speed': 10.0, 'scale_linear.x': 0.8, 'scale_linear.y': 0.6,
              'device_ids': [1, 2, 3, 4], 'cosine_scale': False}
    text = rc.dump_overrides('teleop_twist_joy_node', values)
    assert 'scale_linear:' in text                  # 入れ子の形で書く(ROS のパラメーターのファイル)
    assert rc.load_overrides('teleop_twist_joy_node', text) == values
    assert rc.override_params('swerve_drive', str(tmp_path)) == []
    path = tmp_path / 'swerve_drive.yaml'
    path.write_text(rc.dump_overrides('swerve_drive', {'wheel_radius': 0.06}))
    assert rc.override_params('swerve_drive', str(tmp_path)) == [str(path)]


def test_parse_value_keeps_type():
    assert rc.parse_value('8', 12.0) == 8.0 and isinstance(rc.parse_value('8', 12.0), float)
    assert rc.parse_value('3', 9) == 3
    assert rc.parse_value('true', False) is True
    assert rc.parse_value('[1, -1, 1, 1]', [1, 1, 1, 1]) == [1, -1, 1, 1]
    assert rc.parse_value('[0.3, -0.3]', [0.25, -0.25]) == [0.3, -0.3]
    assert rc.parse_value('can0', 'serial:/dev/ttyACM0') == 'can0'
    for text, current in (('abc', 1.0), ('1.5', 3), ('1', True), ('5', [1, 2])):
        with pytest.raises(ValueError):
            rc.parse_value(text, current)
    assert rc.format_value([0.25, -0.25]) == '[0.25, -0.25]' and rc.format_value(True) == 'true'


def test_catalog():
    assert set(rc.ROBOT_NODES + rc.GAMEPAD_NODES) == set(rc.SETTINGS)
    assert rc.find_setting('swerve_drive', 'max_wheel_speed').live
    assert not rc.find_setting('swerve_drive', 'module_x').live
    assert 'scale_linear.x' in rc.setting_names('teleop_twist_joy_node')
    assert rc.find_setting('swerve_drive', 'nothing') is None


def test_config_dir_from_env(monkeypatch, tmp_path):
    monkeypatch.setenv('ROBOT_CONFIG_DIR', str(tmp_path))
    assert rc.config_dir() == str(tmp_path)
    assert rc.override_path('joy_node') == str(tmp_path / 'joy_node.yaml')
