"""config/nav2_params.yaml の書きまちがいを見つけるテスト(Nav2 がなくても動く)."""

import os

import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'nav2_params.yaml')


def load():
    with open(CONFIG, encoding='utf-8') as f:
        return yaml.safe_load(f)


def params(doc, *names):
    for name in names:
        doc = doc[name]
    return doc['ros__parameters']


def test_plugin_names_match_behavior_tree():
    """標準のビヘイビアツリーは GridBased と FollowPath という名前で部品を呼ぶ."""
    doc = load()
    assert params(doc, 'planner_server')['planner_plugins'] == ['GridBased']
    controller = params(doc, 'controller_server')
    # FollowPath は標準のビヘイビアツリーの名前。FollowPathTurning はロボットコンソールが選ぶ
    # (swerve_drive の console_state.py の CONTROLLER_KEEP / CONTROLLER_TURNING と同じ名前)
    assert controller['controller_plugins'] == ['FollowPath', 'FollowPathTurning']
    for key in ('progress_checker_plugins', 'goal_checker_plugins', 'controller_plugins'):
        for name in controller[key]:
            assert 'plugin' in controller[name], name


def test_turning_controller_matches_the_normal_one():
    """2 つの走り方は、速さの上限などがそろっていて、向きの気にし方だけが違う."""
    controller = params(load(), 'controller_server')
    keep, turning = controller['FollowPath'], controller['FollowPathTurning']
    for key in ('motion_model', 'vx_max', 'vx_min', 'vy_max', 'wz_max', 'ax_max', 'ay_max',
                'az_max'):
        assert keep[key] == turning[key], key
    assert keep['GoalAngleCritic']['threshold_to_consider'] < 1.0
    # 道の途中の点には向きが入っていない(0°)ので、ゴールが MPPI の見ている道の中に入ってから回る。
    # 見ている道は prune_distance の長さで、ローカルのコストマップの外で切れる
    reach = turning['GoalAngleCritic']['threshold_to_consider']
    local = params(load(), 'local_costmap', 'local_costmap')
    assert 1.0 <= reach < turning['prune_distance']
    assert reach < min(local['width'], local['height']) / 2.0
    assert 'TwirlingCritic' not in turning['critics']     # 走りながら回るのをじゃましない


def test_robot_radius_is_the_same_everywhere():
    doc = load()
    local = params(doc, 'local_costmap', 'local_costmap')
    world = params(doc, 'global_costmap', 'global_costmap')
    assert local['robot_radius'] == world['robot_radius']
    for costmap in (local, world):
        # 壁から十分離れた道を好むように(近いと、自動操縦が障害物のそばで安定しない)
        assert costmap['inflation_layer']['inflation_radius'] >= costmap['robot_radius'] + 0.3
        for name in costmap['plugins']:
            assert 'plugin' in costmap[name], name


def test_holonomic_and_field_maps():
    doc = load()
    controller = params(doc, 'controller_server')
    for name in controller['controller_plugins']:
        assert controller[name]['motion_model'] == 'Omni'
    amcl = params(doc, 'amcl')
    assert amcl['robot_model_type'] == 'nav2_amcl::OmniMotionModel'
    assert amcl['map_topic'] == '/lidar_map'        # LiDAR に映る物だけの地図
    for name in ('local_costmap', 'global_costmap'):
        assert params(doc, name, name)['static_layer']['map_topic'] == '/map'
    behaviors = params(doc, 'behavior_server')
    # assisted_teleop は cmd_vel_teleop を購読するので、手で操縦する指令と混ざらないように使わない
    assert 'assisted_teleop' not in behaviors['behavior_plugins']
    for name in behaviors['behavior_plugins']:
        assert 'plugin' in behaviors[name], name


def test_near_goal_thresholds_are_small_for_waypoints():
    """
    「ゴールの近く」は、ゴールまでのまっすぐの距離で決まる(MPPI の critics).

    経由地点を通る道が途中でゴールの近くを通っても、経由地点を無視してゴールに向かわないように小さくする。
    """
    controller = params(load(), 'controller_server')
    for name in controller['controller_plugins']:
        c = controller[name]
        assert c['GoalCritic']['threshold_to_consider'] <= 0.8, name
        assert c['PathFollowCritic']['threshold_to_consider'] == \
            c['GoalCritic']['threshold_to_consider'], name
        assert c['CostCritic']['near_goal_distance'] <= c['GoalCritic']['threshold_to_consider']


def test_example_route_is_readable():
    """routes/ の手順のファイルが、書き方どおりか(読み込みは swerve_drive の routes.py)."""
    folder = os.path.join(os.path.dirname(__file__), '..', 'routes')
    for name in os.listdir(folder):
        if not name.endswith('.yaml'):
            continue
        with open(os.path.join(folder, name), encoding='utf-8') as f:
            data = yaml.safe_load(f)
        assert data['route']['team'] in ('red', 'blue'), name
        for step in data['steps']:
            assert step['type'] in ('go', 'wait', 'signal'), name
            if step['type'] == 'go':
                assert step['points'] and all(len(p) == 3 for p in step['points']), name


def test_paths_that_pass_twice_are_split_at_turnarounds():
    """行って戻る道で行ったり来たりしないように、折り返す点で道を区切る(向きは気にしない)."""
    import math
    controller = params(load(), 'controller_server')
    for name in controller['controller_plugins']:
        c = controller[name]
        assert c['enforce_path_inversion'] is True, name
        # 道の途中の点の向きは 0° なので、向きで待たない(待つと、折り返す点で止まってしまう)
        assert c['inversion_yaw_tolerance'] > math.pi, name
        assert 0.05 <= c['inversion_xy_tolerance'] <= 0.5, name
