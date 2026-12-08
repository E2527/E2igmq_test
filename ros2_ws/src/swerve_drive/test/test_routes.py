import math

import pytest
from swerve_drive import routes as rt


ROUTE_TEXT = """
route: {name: 1 本目, team: red, turn: arrival}
steps:
  - {type: go, points: [[-2.0, -1.5, 0], [-1.0, -0.5, 90]]}
  - {type: wait, seconds: 1.5}
  - {type: signal, text: arm_open}
  - {type: go, points: [[0.5, 0.5, 180]]}
"""


def test_load_dump_roundtrip():
    route = rt.load_route(ROUTE_TEXT)
    assert route.name == '1 本目' and route.team == 'red' and route.turn == 'arrival'
    assert [s['type'] for s in route.steps] == [rt.GO, rt.WAIT, rt.SIGNAL, rt.GO]
    assert route.steps[0]['points'][1] == pytest.approx((-1.0, -0.5, math.pi / 2))
    assert route.waypoints == 'pass'                    # 書いていなければ、止まらずに通る
    route.waypoints = 'stop'
    again = rt.load_route(rt.dump_route(route))
    assert again.waypoints == 'stop'
    assert again.steps[1] == {'type': rt.WAIT, 'seconds': 1.5}
    assert again.steps[0]['points'][1] == pytest.approx(route.steps[0]['points'][1])
    assert '走る: 2 か所' in rt.step_text(route.steps[0])


@pytest.mark.parametrize('text', [
    'steps: [{type: jump}]',
    'steps: [{type: go, points: []}]',
    'steps: [{type: wait, seconds: -1}]',
    'route: {team: green}',
    'route: {waypoints: fly}',
    # nan・inf は Nav2 の planner_server を落とすので、読むときに断る
    'steps: [{type: go, points: [[nan, 0.0, 0]]}]',
    'steps: [{type: go, points: [[0.0, .inf, 0]]}]',
    'steps: [{type: go, points: [[0.0, 0.0, -.inf]]}]',
    'steps: [{type: wait, seconds: .nan}]',
])
def test_bad_routes(text):
    with pytest.raises(rt.RouteError):
        rt.load_route(text)


def test_points_are_finite():
    assert rt.points_are_finite([(1.0, -0.5, 0.0), (0.0, 0.0, math.pi)])
    assert not rt.points_are_finite([(1.0, -0.5, 0.0), (float('nan'), 0.0, 0.0)])
    assert not rt.points_are_finite([(0.0, float('inf'), 0.0)])


def test_mirror_for_the_other_team():
    route = rt.load_route(ROUTE_TEXT)
    blue = rt.steps_for_team(route, 'blue', 'y')
    assert blue[0]['points'][0] == pytest.approx((-2.0, 1.5, 0.0))
    assert blue[0]['points'][1] == pytest.approx((-1.0, 0.5, -math.pi / 2))
    assert blue[2] == {'type': rt.SIGNAL, 'text': 'arm_open'}       # 合図はそのまま
    assert rt.steps_for_team(route, 'red', 'y')[0] == route.steps[0]  # 同じチームなら反転しない
    assert rt.mirror_pose((1.0, 2.0, 0.0), 'x') == pytest.approx((-1.0, 2.0, math.pi))


def test_runner_walks_through_steps():
    runner = rt.RouteRunner()
    runner.start(rt.load_route(ROUTE_TEXT).steps)
    actions = runner.update(0.0, 'idle')
    assert actions[0][0] == 'go' and runner.progress() == (1, 4)
    assert runner.update(0.1, 'succeeded') == []        # 前のゴールの「着いた」は数えない
    assert runner.update(0.2, 'running') == []
    assert runner.update(3.0, 'succeeded') == []         # 着いた → 待つ(1.5 秒)
    assert runner.update(4.0, 'succeeded') == []
    actions = runner.update(4.6, 'succeeded')            # 待ち終わり → 合図 → 次の go
    assert [a[0] for a in actions] == ['signal', 'go'] and actions[0][1] == 'arm_open'
    runner.update(4.7, 'sending')
    assert runner.update(6.0, 'succeeded') == [('done', '')]
    assert not runner.active


def test_runner_stops_when_navigation_fails():
    runner = rt.RouteRunner()
    runner.start(rt.load_route(ROUTE_TEXT).steps)
    runner.update(0.0, 'idle')
    runner.update(0.1, 'running')
    actions = runner.update(0.2, 'failed')
    assert actions[0][0] == 'failed' and not runner.active


def test_match_timer():
    timer = rt.MatchTimer(180)
    assert timer.remaining(5.0) == 180 and not timer.running
    timer.start(10.0)
    assert timer.remaining(70.0) == 120
    timer.pause(70.0)
    assert timer.remaining(100.0) == 120                # 止めている間は減らない
    timer.start(100.0)
    assert timer.remaining(300.0) == 0
    assert rt.format_time(119.2) == '2:00' and rt.format_time(9.0) == '0:09'
    assert rt.time_level(120, False) == 'ready' and rt.time_level(25, True) == 'last30'
    assert rt.time_level(5, True) == 'last10' and rt.time_level(0, True) == 'over'
    timer.reset(90)
    assert timer.remaining(0.0) == 90 and not timer.running


def test_route_files(tmp_path):
    assert rt.list_routes(str(tmp_path)) == []
    path = rt.route_path('赤の 1 本目/テスト', str(tmp_path))
    assert path.endswith('赤の 1 本目テスト.yaml')
    open(path, 'w', encoding='utf-8').write(rt.dump_route(rt.Route(name='x')))
    assert rt.list_routes(str(tmp_path)) == ['赤の 1 本目テスト']


def test_example_route_is_clear_for_both_teams():
    """robot_nav/routes/example.yaml の点が、どちらのチームでも壁や障害物から離れているか."""
    import os
    import sys
    src = os.path.join(os.path.dirname(__file__), '..', '..')
    field_file = os.path.join(src, 'field_map', 'fields', 'example.yaml')
    route_file = os.path.join(src, 'robot_nav', 'routes', 'example.yaml')
    if not (os.path.exists(field_file) and os.path.exists(route_file)):
        pytest.skip('field_map / robot_nav のソースがない')
    sys.path.insert(0, os.path.join(src, 'field_map'))
    from field_map import field as fm
    from swerve_drive import console_state as cs
    f = fm.load_field(field_file)
    cells = fm.rasterize(f, fm.NAV)
    grid = cs.MapData(f.width, f.height, f.resolution, f.x_min, f.y_min,
                      bytes(v & 0xFF for v in cells))
    with open(route_file, encoding='utf-8') as fp:
        route = rt.load_route(fp.read())
    for team in rt.TEAMS:
        for step in rt.steps_for_team(route, team, f.mirror):
            for x, y, _ in step.get('points', []):
                assert grid.clearance(x, y, 1.0) > 0.4, (team, x, y)    # ロボットの半径 0.35 m より
