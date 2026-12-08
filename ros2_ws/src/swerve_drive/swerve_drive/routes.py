"""
自動の手順(ルート)と試合のタイマーの計算(ROS にも画面にも依存しない。test/test_routes.py).

手順のファイル(robot_nav/routes/<名前>.yaml):

    route:
      name: 1 本目
      team: red            # どちらのチームのつもりで作ったか。もう片方で走るときは左右反転する
      turn: moving         # 向きを変える: moving(走りながら)/ arrival(着いてから)
      waypoints: pass      # 経由地点: pass(近くを通ったら止まらずに次へ)/ stop(止まってから次へ)
    steps:
      - {type: go, points: [[-2.0, -1.5, 0], [-1.0, -0.5, 90]]}   # 経由地点 [x, y, 向き(度)]。最後がゴール
      - {type: wait, seconds: 1.5}                                # 待つ
      - {type: signal, text: arm_open}                            # 合図(/route/signal に出す。機構が受け取る)

ロボットコンソールの「自動操縦」タブで作って保存し、「実行」か試合の開始で走る(RouteRunner)。
赤・青の反転は、フィールドのファイルの match: mirror(y なら y を反転)で決める。
"""

from dataclasses import dataclass, field
import math
import os

import yaml

GO, WAIT, SIGNAL = 'go', 'wait', 'signal'
STEP_TEXT = {GO: '走る', WAIT: '待つ', SIGNAL: '合図'}
TEAMS = ('red', 'blue')
TEAM_TEXT = {'red': '赤', 'blue': '青'}
SIGNAL_TOPIC = '/route/signal'      # std_msgs/String。合図の文字を出す


class RouteError(ValueError):
    """手順のファイルの書き方がおかしい."""


@dataclass
class Route:
    """試合の手順 1 つ(名前・チーム・回り方・やることの並び)."""

    name: str = '新しい手順'
    team: str = 'red'
    turn: str = 'moving'
    steps: list = field(default_factory=list)   # [{'type': GO, 'points': [(x, y, 向き rad)]} など]
    waypoints: str = 'pass'     # 経由地点の通り方: pass / stop


# ---- 読み書き ----

def points_are_finite(points):
    """経由地点 [(x, y, 向き)] が、全部ふつうの数(nan・inf でない)なら True."""
    return all(math.isfinite(v) for point in points for v in point)


def _step_from_yaml(item):
    """ファイルの 1 つのやること(go / wait / signal)を読む。おかしければ RouteError."""
    kind = item.get('type')
    if kind == GO:
        points = [(float(p[0]), float(p[1]), math.radians(float(p[2]) if len(p) > 2 else 0.0))
                  for p in item['points']]
        if not points:
            raise RouteError('go の points が空です')
        if not points_are_finite(points):
            # nan や inf のゴールを Nav2 に送ると、planner_server が落ちて自動操縦が全部止まる
            raise RouteError('go の points に、数でない値(nan / inf)があります')
        return {'type': GO, 'points': points}
    if kind == WAIT:
        seconds = float(item['seconds'])
        if not math.isfinite(seconds):
            # nan は「マイナスか」の確かめをすり抜けて、いつまでも待ってしまう
            raise RouteError('wait の seconds が、数でない値(nan / inf)です')
        if seconds < 0:
            raise RouteError('wait の seconds はマイナスにできません')
        return {'type': WAIT, 'seconds': seconds}
    if kind == SIGNAL:
        return {'type': SIGNAL, 'text': str(item['text'])}
    raise RouteError(f'type は go / wait / signal のどれかです({kind})')


def load_route(text):
    """手順のファイルの中身を Route にする。おかしければ RouteError."""
    try:
        data = yaml.safe_load(text) or {}
        info = data.get('route') or {}
        steps = [_step_from_yaml(item) for item in (data.get('steps') or [])]
    except (AttributeError, KeyError, IndexError, TypeError, ValueError, yaml.YAMLError) as e:
        raise RouteError(f'手順のファイルの書き方がおかしい: {e}')
    team = str(info.get('team', 'red'))
    if team not in TEAMS:
        raise RouteError(f'team は red か blue です({team})')
    waypoints = str(info.get('waypoints', 'pass'))
    if waypoints not in ('pass', 'stop'):
        raise RouteError(f'waypoints は pass か stop です({waypoints})')
    return Route(str(info.get('name', '手順')), team, str(info.get('turn', 'moving')), steps,
                 waypoints)


def dump_route(route):
    """手順を、ファイルに書く形(角度は度、小数は丸める)にする."""
    steps = []
    for step in route.steps:
        if step['type'] == GO:
            steps.append({'type': GO, 'points': [[round(x, 3), round(y, 3),
                                                  round(math.degrees(yaw), 1)]
                                                 for x, y, yaw in step['points']]})
        elif step['type'] == WAIT:
            steps.append({'type': WAIT, 'seconds': step['seconds']})
        else:
            steps.append({'type': SIGNAL, 'text': step['text']})
    header = ('# 自動の手順(ロボットコンソールの「自動操縦」タブで保存)。\n'
              '# points は [x, y, 向き(度)]。最後の点がゴール。team と違うチームで走るときは左右反転する\n')
    return header + yaml.safe_dump({'route': {'name': route.name, 'team': route.team,
                                              'turn': route.turn, 'waypoints': route.waypoints},
                                    'steps': steps},
                                   allow_unicode=True, sort_keys=False, default_flow_style=None)


def step_text(step):
    """手順の 1 行の説明(画面の一覧に出す)."""
    if step['type'] == GO:
        x, y, yaw = step['points'][-1]
        return (f'走る: {len(step["points"])} か所 → ゴール ({x:+.2f}, {y:+.2f}) '
                f'{math.degrees(yaw):+.0f}°')
    if step['type'] == WAIT:
        return f'待つ: {step["seconds"]:g} 秒'
    return f'合図: {step["text"]}'


# ---- 赤・青の反転 ----

def mirror_pose(pose, axis):
    """位置と向きを反転する。axis が 'y' なら y を反転(x 軸に対して対称)、'x' なら x を反転."""
    x, y, yaw = pose
    if axis == 'y':
        return (x, -y, -yaw)
    if axis == 'x':
        return (-x, y, math.atan2(math.sin(math.pi - yaw), math.cos(math.pi - yaw)))
    return (x, y, yaw)


def steps_for_team(route, team, axis):
    """そのチームで走るときの手順(作ったチームと違えば、走る点を反転する)."""
    if team == route.team or not axis:
        return [dict(s) for s in route.steps]
    out = []
    for step in route.steps:
        if step['type'] == GO:
            out.append({'type': GO, 'points': [mirror_pose(p, axis) for p in step['points']]})
        else:
            out.append(dict(step))
    return out


# ---- 保存するところ ----

SOURCE_ROUTES = os.path.expanduser('~/ros2_ws/src/robot_nav/routes')


def routes_dir():
    """手順のファイルを置くところ(環境変数 ROUTES_DIR、なければ robot_nav のソースの routes/)."""
    return os.environ.get('ROUTES_DIR') or SOURCE_ROUTES


def list_routes(directory=None):
    """保存した手順の名前(ファイルの名前から .yaml を取ったもの)の並び."""
    directory = directory or routes_dir()
    try:
        names = os.listdir(directory)
    except OSError:
        return []
    return sorted(n[:-5] for n in names if n.endswith('.yaml'))


def route_path(name, directory=None):
    """手順の名前から、保存するファイルのパスを作る(使えない文字は取る)."""
    safe = ''.join(ch for ch in name if ch not in '/\\:*?"<>|').strip() or 'route'
    return os.path.join(directory or routes_dir(), safe + '.yaml')


# ---- 実行 ----

class RouteRunner:
    """
    手順を 1 つずつ進める。画面が update() を定期的に呼び、返ってきた頼みごとをする.

        ('go', 点の並び)  … 自動操縦で走らせる(終わったかは nav_phase で見る)
        ('signal', 文字)  … 合図を出す
        ('done', '')      … 全部終わった
        ('failed', 理由)  … 走れなかったので止めた
    """

    RUNNING_PHASES = ('sending', 'running', 'canceling')

    def __init__(self):
        """何も走らせていない状態から始める."""
        self.steps = []
        self.index = -1
        self.active = False
        self.waiting_nav = False
        self.seen_running = False
        self.wait_until = None

    def start(self, steps):
        """やることの並びを、1 つ目から順に始める."""
        self.steps = list(steps)
        self.index = -1
        self.active = bool(self.steps)
        self.waiting_nav = False
        self.wait_until = None

    def stop(self):
        """途中でやめる."""
        self.active = False
        self.waiting_nav = False

    def progress(self):
        """(今の番号(1 から), 全部の数)。動いていなければ (0, 数)."""
        return (self.index + 1 if self.active else 0), len(self.steps)

    def update(self, now, nav_phase):
        """1 回分進める。返すのは、してほしいことの一覧(goal を送る・合図を出すなど)."""
        actions = []
        if not self.active:
            return actions
        if self.waiting_nav:
            if nav_phase in self.RUNNING_PHASES:
                self.seen_running = True
                return actions
            if nav_phase == 'succeeded' and self.seen_running:
                self.waiting_nav = False
            elif nav_phase in ('failed', 'canceled'):
                self.active = False
                return [('failed', f'{self.index + 1} 番目(走る)で止まりました')]
            else:
                return actions
        if self.wait_until is not None:
            if now < self.wait_until:
                return actions
            self.wait_until = None
        while True:                     # 次の手順へ(合図は待たずに続ける)
            self.index += 1
            if self.index >= len(self.steps):
                self.active = False
                actions.append(('done', ''))
                return actions
            step = self.steps[self.index]
            if step['type'] == GO:
                self.waiting_nav, self.seen_running = True, False
                actions.append(('go', list(step['points'])))
                return actions
            if step['type'] == WAIT:
                self.wait_until = now + step['seconds']
                return actions
            actions.append(('signal', step['text']))


# ---- 試合のタイマー ----

class MatchTimer:
    """試合の残り時間のタイマー(止めたり、また動かしたりできる)."""

    def __init__(self, duration_s=180.0):
        """試合の時間 duration_s 秒のタイマーを、止めた状態で作る."""
        self.duration_s = float(duration_s)
        self.started = None         # 動かし始めた時刻(止まっていれば None)
        self.used = 0.0             # 止めるまでに使った時間 [s]

    @property
    def running(self):
        """動いているなら True."""
        return self.started is not None

    def start(self, now):
        """動かす(もう動いていれば何もしない)."""
        if self.started is None:
            self.started = now

    def pause(self, now):
        """止める(使った時間は覚えておく)."""
        if self.started is not None:
            self.used += now - self.started
            self.started = None

    def reset(self, duration_s=None):
        """はじめに戻す(duration_s があれば時間も変える)."""
        if duration_s is not None:
            self.duration_s = float(duration_s)
        self.started, self.used = None, 0.0

    def remaining(self, now):
        """残り時間 [s](0 より小さくはならない)."""
        used = self.used + (now - self.started if self.started is not None else 0.0)
        return max(0.0, self.duration_s - used)


def format_time(seconds):
    """残り時間を m:ss にする(切り上げ。0.2 秒残っていれば 0:01)."""
    whole = int(math.ceil(seconds - 1e-9))
    return f'{whole // 60}:{whole % 60:02d}'


def time_level(seconds, running):
    """残り時間の色の段階: 'ready'(始める前)/ 'run' / 'last30' / 'last10' / 'over'."""
    if seconds <= 0:
        return 'over'
    if not running:
        return 'ready'
    if seconds <= 10:
        return 'last10'
    if seconds <= 30:
        return 'last30'
    return 'run'
