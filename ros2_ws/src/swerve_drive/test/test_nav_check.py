"""nav_check(自動操縦の動作チェック)のテスト。ROS なしで、ロボットのふりを動かして確かめる."""

from dataclasses import dataclass
import math

import pytest

from swerve_drive import nav_check as nc
from swerve_drive import routes as rt
from swerve_drive.console_state import MapData


def make_grid(width_m=6.0, height_m=4.0, res=0.05, boxes=()):
    """まわりが壁の地図。boxes は ふさぐ四角 [(x_min, x_max, y_min, y_max)]."""
    w, h = int(width_m / res), int(height_m / res)
    ox, oy = -width_m / 2, -height_m / 2
    cells = bytearray(w * h)
    for r in range(h):
        for c in range(w):
            x, y = ox + (c + 0.5) * res, oy + (r + 0.5) * res
            wall = c == 0 or r == 0 or c == w - 1 or r == h - 1
            if wall or any(x0 <= x <= x1 and y0 <= y <= y1 for x0, x1, y0, y1 in boxes):
                cells[r * w + c] = 100
    return MapData(w, h, res, ox, oy, bytes(cells), 1)


def test_clearance_distance():
    grid = make_grid()
    cl = nc.Clearance(grid)
    assert cl.at(0.0, 0.0) == pytest.approx(1.95, abs=0.06)    # 上下の壁まで 2 m
    assert cl.at(-2.8, 0.0) == pytest.approx(0.15, abs=0.06)
    assert cl.at(10.0, 0.0) == 0.0                              # 地図の外
    assert cl.along([(0, 0), (-2.8, 0)]) == pytest.approx(0.15, abs=0.06)


def test_place_finds_free_space_and_respects_walls():
    grid = make_grid(boxes=[(-0.5, 0.5, -2.0, 0.5)])   # 下半分のまん中をふさぐ
    cl = nc.Clearance(grid)
    case = nc.CASES[0]
    frame = nc.place(case, cl)
    assert frame is not None
    pts = [nc.to_map(frame, p)[:2] for p in nc.all_points(case)]
    assert cl.along(pts) >= nc.NEED


def test_place_none_when_too_small():
    grid = make_grid(width_m=1.5, height_m=1.5)
    assert nc.place(nc.CASES[0], nc.Clearance(grid)) is None


def test_near_wall_case_puts_turn_point_near_wall():
    cl = nc.Clearance(make_grid())
    case = next(c for c in nc.CASES if c.near_wall)
    frame = nc.place(case, cl)
    assert frame is not None
    b = nc.to_map(frame, case.points[0])
    assert nc.NEED <= cl.at(b[0], b[1]) < nc.NEAR_WALL


def test_to_map_and_mirror():
    frame = (1.0, 0.5, math.pi / 2)
    x, y, yaw = nc.to_map(frame, (2.0, 0.0, 90))
    assert (x, y) == pytest.approx((1.0, 2.5))
    assert yaw == pytest.approx(math.pi) or yaw == pytest.approx(-math.pi)
    # 反転した場所 + 左右逆の点 = 赤の点を反転したもの
    red = nc.case_steps(nc.CASES[3], frame)[0]['points']
    blue = nc.case_steps(nc.CASES[3], nc.mirror_frame(frame, 'y'), mirrored=True)[0]['points']
    for r, b in zip(red, blue):
        m = rt.mirror_pose(r, 'y')
        assert b[:2] == pytest.approx(m[:2])
        assert nc.angle_diff(b[2], m[2]) == pytest.approx(0.0, abs=1e-9)


def test_case_steps_with_wait_and_signal():
    case = next(c for c in nc.CASES if c.number == 16)
    steps = nc.case_steps(case, (0.0, 0.0, 0.0))
    assert [s['type'] for s in steps] == [rt.GO, rt.WAIT, rt.SIGNAL, rt.GO]


def test_judge_counts_reversals_and_visits():
    targets = [(2.0, 0.0, 0.0), (0.0, 0.0, math.pi)]
    judge = nc.MotionJudge(targets)
    t = 0.0
    for i in range(41):                 # 0 → 2 m → 0
        x = i * 0.05
        judge.update(t, (x, 0.0, 0.0))
        t += 0.1
    for i in range(41):
        judge.update(t, (2.0 - i * 0.05, 0.0, 0.0))
        t += 0.1
    assert judge.reversals == 1
    assert judge.missed() == []
    assert nc.final_problems(nc.CASES[0], judge, (0.0, 0.0, math.pi), targets[-1]) == []


def test_judge_detects_back_and_forth():
    judge = nc.MotionJudge([(2.0, 0.0, 0.0), (0.0, 0.0, 0.0)])
    t = 0.0
    for k in range(12):                 # 0.3 m を行ったり来たり
        for i in range(7):
            x = 1.0 + (i * 0.05 if k % 2 == 0 else 0.3 - i * 0.05)
            judge.update(t, (x, 0.0, 0.0))
            t += 0.05
    assert judge.reversals > nc.CASES[0].max_reversals
    problems = nc.final_problems(nc.CASES[0], judge, (1.0, 0, 0), (0.0, 0.0, 0.0))
    assert any('行ったり来たり' in p for p in problems)
    assert any('通らなかった' in p for p in problems)


def test_judge_stuck_and_stop():
    judge = nc.MotionJudge([(1.0, 0.0, 0.0), (0.0, 0.0, 0.0)], first_turn=(1.0, 0.0))
    for i in range(100):
        judge.update(i * 0.1, (1.0, 0.0, 0.0))
    assert judge.stuck()
    assert judge.max_stopped_s > nc.STOP_S
    judge.clear_history()
    assert not judge.stuck()
    # 回っているだけなら立ち往生ではない
    judge = nc.MotionJudge([(1.0, 0.0, 0.0)])
    for i in range(100):
        judge.update(i * 0.1, (0.0, 0.0, i * 0.05))
    assert not judge.stuck()


def test_final_problems_yaw_and_drift():
    case = nc.Case(9, 'yaw', [(1, 0, 0)], check_yaw=True, slip=0.2)
    judge = nc.MotionJudge([(1.0, 0.0, 0.0)])
    problems = nc.final_problems(case, judge, (1.0, 0.0, math.radians(30)), (1.0, 0.0, 0.0),
                                 map_pose=(1.5, 0.0, 0.0))
    assert any('向き' in p for p in problems)
    assert any('ずれ' in p for p in problems)


# ---- ロボットと Nav2 のふりで、最初から最後まで ----

@dataclass
class Snap:
    truth: tuple = (0.0, 0.0, 0.0)
    nav_phase: str = 'idle'
    nav_ready: bool = True
    grid: MapData = None
    drive: str = 'swerve'
    nav_text: str = ''

    lost_at: float = None       # この時刻から、地図上の位置が 1 m ずれる(AMCL の失敗のふり)
    now: float = 0.0

    @property
    def map_pose(self):
        x, y, yaw = self.truth
        if self.lost_at is not None and self.now >= self.lost_at:
            return (x + 1.0, y, yaw)
        return self.truth

    @property
    def navigating(self):
        return self.nav_phase in ('sending', 'running', 'canceling')


class FakeWorld:
    """頼みごとを受けて、ロボットをまっすぐ動かす(経由地点は 0.2 m で通過)."""

    def __init__(self, grid, oscillate=False):
        self.snap = Snap(grid=grid)
        self.points = []
        self.oscillate = oscillate
        self.signals = []
        self.faults = []
        self.obstacles = []
        self.ticks = 0

    def apply(self, actions):
        for action in actions:
            kind = action[0]
            if kind == 'teleport':
                self.snap.truth = tuple(action[1])
            elif kind == 'go':
                self.points = list(action[1])
                self.snap.nav_phase = 'sending'
            elif kind == 'cancel':
                if self.snap.navigating:
                    self.snap.nav_phase = 'canceled'
                self.points = []
            elif kind == 'signal':
                self.signals.append(action[1])
            elif kind == 'faults':
                self.faults.append(action[1])
            elif kind == 'obstacles':
                self.obstacles.append(action[1])

    def step(self, dt):
        self.ticks += 1
        if not self.points:
            return
        self.snap.nav_phase = 'running'
        x, y, yaw = self.snap.truth
        if self.oscillate:
            dx = 0.05 if (self.ticks // 6) % 2 == 0 else -0.05
            self.snap.truth = (x + dx * math.cos(yaw), y + dx * math.sin(yaw), yaw)
            return
        tx, ty, tyaw = self.points[0]
        d = math.hypot(tx - x, ty - y)
        last = len(self.points) == 1
        if d < (0.02 if last else 0.2):
            self.points.pop(0)
            if last:
                self.snap.truth = (tx, ty, tyaw)
                self.snap.nav_phase = 'succeeded'
            return
        v = min(1.0 * dt, d)
        self.snap.truth = (x + (tx - x) / d * v, y + (ty - y) / d * v, yaw)


def run_all(world, cases, limit_s=2000.0, **kwargs):
    runner = nc.CheckRunner(**kwargs)
    runner.start(cases)
    t, dt = 0.0, 0.1
    finished = []
    while runner.active and t < limit_s:
        actions = runner.update(t, world.snap, team_start=(-2.0, -1.0, 0.0), mirror_axis='y')
        finished += [a[1] for a in actions if a[0] == 'result']
        world.apply(actions)
        world.step(dt)
        t += dt
        world.snap.now = t
        world.last_actions = actions or getattr(world, 'last_actions', [])
    assert not runner.active
    return runner, finished


def test_runner_all_cases_pass_with_good_robot():
    world = FakeWorld(make_grid())
    runner, results = run_all(world, nc.CASES)
    by_name = {r.name: r for r in results}
    assert len(results) == len(nc.CASES)
    for r in results:
        if r.number == 2:
            assert r.result == nc.SKIP          # 保存した手順がない
        elif r.number == 12:
            assert r.result == nc.SKIP          # スワーブで動いている
        elif r.number == 11:
            assert r.result in (nc.PASS, nc.SKIP)  # 反転した場所が空いていれば合格
        else:
            assert r.result == nc.PASS, (r.number, r.name, r.reason)
    assert 'check16' in world.signals
    assert any(f['slip'] == pytest.approx(0.2) for f in world.faults)
    assert any(world.obstacles)                 # せまい通路の障害物
    assert world.faults[-1]['slip'] == 0.0      # 最後は故障をなくす
    assert world.obstacles[-1] == []
    assert by_name['途中で止めて、もう一度'].result == nc.PASS
    text = nc.report_text(results, 'swerve', stamp='x')
    assert '合格' in text and text.count('\n') >= len(results)


def test_runner_fails_on_back_and_forth():
    world = FakeWorld(make_grid(), oscillate=True)
    _, results = run_all(world, [nc.CASES[0]])
    assert results[0].result == nc.FAIL


def test_runner_uses_saved_route_and_omni():
    route = rt.Route('inv', 'red', 'arrival',
                     [{'type': rt.GO, 'points': [(-0.5, -1.0, 0.0), (-2.0, -1.0, math.pi)]}])
    world = FakeWorld(make_grid())
    world.snap.drive = 'omni'
    cases = [c for c in nc.CASES if c.number in (1, 2, 3, 7, 12)]
    _, results = run_all(world, cases, load_route=lambda name: route)
    assert [r.result for r in results] == [nc.PASS] * 5


def test_runner_aborts_without_nav_or_truth():
    world = FakeWorld(make_grid())
    world.snap.nav_ready = False
    runner = nc.CheckRunner()
    runner.start(nc.CASES)
    actions = runner.update(1.0, world.snap)
    assert actions[-1][0] == 'done' and 'Nav2' in actions[-1][1]
    world.snap.truth = None
    runner.start(nc.CASES)
    actions = runner.update(1.0, world.snap)
    assert actions[-1][0] == 'done' and 'sim/truth' in actions[-1][1]


def test_status_progress_goes_up_and_remaining_goes_down():
    world = FakeWorld(make_grid())
    runner = nc.CheckRunner()
    cases = nc.CASES[:3]
    runner.start(cases)
    assert runner.status(0.0).text().startswith('1 / 3')
    t, fractions, remaining = 0.0, [], []
    while runner.active and t < 1000:
        world.apply(runner.update(t, world.snap, team_start=(-2.0, -1.0, 0.0)))
        world.step(0.1)
        st = runner.status(t)
        if runner.active:
            fractions.append(st.fraction)
            remaining.append(st.remaining_s)
            assert 1 <= st.index <= 3 and st.text().count('\n') == 1
        t += 0.1
    assert fractions == sorted(fractions)
    assert remaining == sorted(remaining, reverse=True)
    assert remaining[0] == pytest.approx(sum(c.estimate_s for c in cases), abs=1.0)
    final = runner.status(t)
    assert final.fraction == 1.0 and final.passed + final.skipped == 3


def test_format_duration():
    assert nc.format_duration(42.4) == '42 秒'
    assert nc.format_duration(130) == '2 分 10 秒'


def test_runner_fails_when_localization_is_lost_and_goes_home():
    world = FakeWorld(make_grid())
    world.snap.lost_at = 2.5            # 走り出してすぐ
    _, results = run_all(world, [nc.CASES[0]])
    assert results[0].result == nc.FAIL
    assert '位置を見失った' in results[0].reason
    assert '位置のずれ' in results[0].row()[4]
    # 終わったら、スタート位置に戻す
    assert world.snap.truth == pytest.approx((-2.0, -1.0, 0.0))


# ---- ケースを選ぶ・くり返す(./sim.sh check 15 x5) ----

def test_parse_case_numbers():
    assert [c.number for c in nc.parse_case_numbers('15')] == [15]
    assert [c.number for c in nc.parse_case_numbers('3,15')] == [3, 15]
    assert [c.number for c in nc.parse_case_numbers(' 15 3 ')] == [15, 3]
    # 9 番は 2 つある(着いてから回る・走りながら回る)ので、両方
    assert [c.number for c in nc.parse_case_numbers('9')] == [9, 9]
    for bad in ('', '99', '3,abc'):
        with pytest.raises(ValueError):
            nc.parse_case_numbers(bad)


def test_repeat_cases_goes_round_and_limits_times():
    a, b = nc.CASES[0], nc.CASES[2]
    assert nc.repeat_cases([a, b], 3) == [a, b, a, b, a, b]
    assert nc.repeat_cases([a], 0) == [a]           # 0 回は 1 回にする
    assert len(nc.repeat_cases([a], 1000)) == nc.MAX_TIMES


def test_preset_from_env():
    assert nc.preset_from_env({}) == (None, 1, '')
    cases, times, error = nc.preset_from_env({'SIM_CHECK_CASES': '15', 'SIM_CHECK_TIMES': '5'})
    assert [c.number for c in cases] == [15] and times == 5 and error == ''
    # まちがっていても例外にしない(シミュレーターは開く)
    cases, times, error = nc.preset_from_env({'SIM_CHECK_CASES': '99', 'SIM_CHECK_TIMES': 'x'})
    assert cases is None and times == 1 and '99' in error


def test_report_text_shows_attempts_and_repeat_summary():
    results = [nc.CaseResult(15, '滑り', nc.PASS, seconds=20.0, drift=0.19),
               nc.CaseResult(15, '滑り', nc.FAIL, '1 番目の経由地点を通らなかった', 20.0,
                             drift=0.26),
               nc.CaseResult(15, '滑り', nc.PASS, seconds=20.0, drift=0.22)]
    assert nc.attempt_numbers(results) == [1, 2, 3]
    text = nc.report_text(results, 'swerve', stamp='2026-01-01 00:00:00')
    assert '15. 滑り  合格 2 / 3  位置のずれ 最大 0.19〜0.26 m' in text
    assert '滑り(2 回目)' in text
    # 1 回ずつなら、まとめも「何回目」も出さない(今までと同じ形)
    once = nc.report_text(results[:1], 'swerve', stamp='2026-01-01 00:00:00')
    assert 'まとめ' not in once and '回目' not in once


def test_exit_code_for_ci():
    ok = nc.CaseResult(1, 'a', nc.PASS)
    ng = nc.CaseResult(3, 'b', nc.FAIL, '行ったり来たり')
    skip = nc.CaseResult(2, 'c', nc.SKIP, '手順がありません')
    assert nc.exit_code([ok, skip]) == nc.EXIT_PASSED       # 飛ばしたものはあってよい
    assert nc.exit_code([ok, ng]) == nc.EXIT_FAILED
    # 1 つも合格していない(全部飛ばした・何も走らなかった)のは、合格にしない
    assert nc.exit_code([skip]) == nc.EXIT_FAILED
    assert nc.exit_code([]) == nc.EXIT_FAILED


def test_visited_by_map_pose_when_slipping():
    # タイヤが滑って、本当の位置は経由地点から 0.4 m 外を通ったが、地図上の位置(AMCL)は
    # 0.1 m を通った(コンソールは地図上の位置で次へ進む)→ 通ったと数える(ケース 15)
    targets = [(2.0, 0.0, 0.0), (0.0, 0.0, math.pi)]
    judge = nc.MotionJudge(targets)
    judge.update(0.0, (2.0, 0.4, 0.0), (2.0, 0.1, 0.0))
    assert judge.missed() == []


def test_not_visited_when_far_even_if_map_says_so():
    # 本当の位置が VISIT_TRUTH_MAX_M より遠ければ、地図上の位置が近くても数えない
    targets = [(2.0, 0.0, 0.0), (0.0, 0.0, math.pi)]
    judge = nc.MotionJudge(targets)
    judge.update(0.0, (2.0, nc.VISIT_TRUTH_MAX_M + 0.05, 0.0), (2.0, 0.0, 0.0))
    assert judge.missed() == [1]
    judge.update(0.1, (2.0, 0.4, 0.0))      # 地図上の位置がなければ、本当の位置だけで見る
    assert judge.missed() == [1]


def test_visited_helper():
    assert nc.visited(0.2, None, (0.0, 0.0))
    assert not nc.visited(0.4, None, (0.0, 0.0))
    assert nc.visited(0.4, (0.25, 0.0, 0.0), (0.0, 0.0))
    assert not nc.visited(0.4, (0.35, 0.0, 0.0), (0.0, 0.0))
