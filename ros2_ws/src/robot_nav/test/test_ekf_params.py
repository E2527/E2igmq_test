"""config/ekf.yaml(robot_localization)の書きまちがいを見つけるテスト."""

import os

import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'ekf.yaml')
VYAW = 11       # *_config の並びで、回る速さの場所


def load():
    with open(CONFIG, encoding='utf-8') as f:
        return yaml.safe_load(f)['ekf_filter_node']['ros__parameters']


def test_configs_have_15_flags():
    p = load()
    for name in ('odom0_config', 'imu0_config'):
        assert len(p[name]) == 15, name
        assert all(isinstance(v, bool) for v in p[name]), name


def test_imu_gives_turn_rate_and_wheels_give_speed():
    p = load()
    assert p['imu0_config'][VYAW] and p['odom0_config'][VYAW]
    assert p['odom0_config'][6] and p['odom0_config'][7]       # 前後・左右の速さ
    assert not any(p['odom0_config'][:6])                     # 位置はタイヤから使わない(ずれるので)


def test_frames_match_the_drive():
    p = load()
    assert p['two_d_mode'] and p['publish_tf']
    assert (p['odom_frame'], p['base_link_frame'], p['world_frame']) == \
        ('odom', 'base_link', 'odom')
    assert p['odom0'] == 'odom' and p['imu0'] == 'imu'
