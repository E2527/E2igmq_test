"""
自動操縦の動作チェック(シミュレーターの「動作チェック」で、16 ケースを自動で走らせて合否を出す).

    robot_nav の README「折り返しの確認(16 ケース)」を、人の代わりに試すもの。
    ケースごとに: 地図の空いている場所を探して置き直す → 走らせる → 本当の位置(/sim/truth)で見分ける。

点の並びは「A を原点、A から B へ向かう向きを +x」とした座標で書いてある(CASES)。
地図(/map)の中で、道のまわりにロボットの半径 + 余裕だけ空いている場所と向きを探して当てはめる(place)。
そのため、フィールドのファイルを書き換えても、そのまま使える。

ROS にも Qt にも依存しないので、PC だけでテストできる(test/test_nav_check.py)。
画面は CheckRunner.update() を定期的に呼び、返ってきた頼みごと(下)をする:

    ('faults', 辞書)                 … わざと故障させる設定(sim_faults の形)を送る
    ('obstacles', [(x, y, 半径)])    … 障害物を置く
    ('teleport', (x, y, 向き))       … ロボットを置き直す
    ('go', 点の並び, 回り方, 止まるか) … 自動操縦で走らせる
    ('signal', 文字)                 … 合図を出す
    ('cancel', '')                   … 自動操縦をやめる
    ('result', CaseResult)           … 1 ケース終わった
    ('done', まとめの文)              … 全部終わった
"""

from dataclasses import dataclass, field
import math
import time

from . import routes as rt
from . import sim_faults as sf

# 置き場所の探し方と、14 番のせまい通路の幅に使う半径 [m]。nav2_params.yaml の robot_radius(3 輪の
# 車体で 0.27)より大きいが、0.27 にすると通路が 0.85 → 0.69 m にせまくなり、CI で 14 番が立ち往生した。
# どちらに合わせるか(チェックを実機の大きさに合わせてきびしくするか)は、まだ決めていない
ROBOT_RADIUS = 0.35
MARGIN = 0.10               # 道のまわりに、さらにこれだけ空いている場所を探す [m]
NEED = ROBOT_RADIUS + MARGIN
NEAR_WALL = NEED + 0.15     # 「壁ぎわ」のケース: 折り返す点の空きがこれより小さい場所を探す

REVERSE_STEP = 0.15         # この距離ごとに進む向きを見る [m]
REVERSE_ANGLE = math.radians(120)   # 向きがこれ以上変わったら「折り返した」と数える
STUCK_S = 8.0               # この時間 …
STUCK_M = 0.15              # … これしか動かず、
STUCK_RAD = 0.3             # … これしか回らなければ「立ち往生」
VISIT_M = 0.30              # 経由地点をこの距離まで通ったら「通った」
# 地図上の位置(AMCL)で通ったときも「通った」とする。ただし本当の位置がこれより遠ければ数えない。
# コンソールは地図上の位置で「通った」と決めて次の点へ進む(console_state.PASS_RADIUS)ので、本当の位置
# だけで見ると、タイヤが滑って位置が 0.2〜0.3 m ずれたとき(ケース 15)に「通らなかった」と判定していた。
# 位置のずれそのものは、DRIFT_M・LOST_M で別に見ている
VISIT_TRUTH_MAX_M = 0.60
GOAL_M = 0.30               # 最後に、ゴールからこれ以内なら合格
GOAL_DEG = 10.0             # 向きも見るケースは、これ以内なら合格
STOP_S = 1.0                # 「止まらない」ケース: 折り返す点の近くで、これ以上止まったら不合格
STOP_NEAR_M = 0.5
SLOW_MPS = 0.03
LOST_M = 0.5                # 本当の位置と地図上の位置が、これ以上 …
LOST_RAD = math.radians(20)  # … か、向きがこれ以上ずれて …
LOST_S = 2.0                # … この時間続いたら「位置を見失った」(AMCL の失敗)
DRIFT_M = 0.30              # 滑りのケース: 最後の「ずれ」(本当の位置と地図上の位置)がこれ以内
SETTLE_S = 2.0              # 置き直してから走り出すまで待つ [s](AMCL が位置を合わせる)
PLACE_TIMEOUT_S = 8.0
BETWEEN_S = 1.0             # ケースの間に待つ [s]
BLUE_RATIO = 1.5            # 青で走るケース: 赤の時間のこれ倍 + 3 秒以内なら合格

PASS, FAIL, SKIP = 'pass', 'fail', 'skip'
RESULT_TEXT = {PASS: '合格', FAIL: '不合格', SKIP: '飛ばした'}


@dataclass
class Case:
    """1 つのケース。点は (x, y, 向き 度)。A(原点、+x 向き)から走り出す."""

    number: int
    name: str
    points: list = field(default_factory=list)  # 1 回目の「走る」の点(最後がゴール)
    turn: str = 'arrival'           # 'arrival'(着いてから回る) / 'moving'(走りながら回る)
    waypoints: str = 'pass'         # 'pass'(通り過ぎる) / 'stop'(止まって通る)
    steps: list = None              # 手順(待つ・合図を入れるとき)。None なら points を 1 回走る
    max_reversals: int = 2          # 折り返しの回数がこれ以下なら合格(行ったり来たりは多くなる)
    check_yaw: bool = False
    no_stop: bool = False           # 折り返す点(1 つ目の点)で止まらない
    near_wall: bool = False         # 1 つ目の点を壁ぎわに置く
    obstacles: list = field(default_factory=list)   # 置く障害物 [(x, y, 半径)](A の座標)
    slip: float = 0.0               # タイヤの滑り(0〜0.9)
    resend: bool = False            # 折り返した直後にやめて、もう一度送る
    blue: bool = False              # ケース 1 の場所を反転して(青で)走る
    route_file: str = ''            # 保存した手順を走る(なければ飛ばす)
    omni_only: bool = False         # オムニで動いているときだけ(ほかのケースの結果を見る)
    timeout_s: float = 60.0
    note: str = ''
    estimate_s: float = 25.0        # だいたいかかる時間 [s](置き直す時間も入れて。残りの時間の目安に使う)


def _corridor(length, width):
    """幅 width のせまい通路(x = 0.6 〜 length + 0.4、奥はふさぐ)を作る小さい円の並び."""
    r = 0.05
    side = width / 2 + r
    out = []
    x = 0.6
    while x <= length + 0.45:
        out += [(x, side, r), (x, -side, r)]
        x += 0.15
    y = -side
    while y <= side:
        out.append((length + 0.45, y, r))
        y += 0.15
    return out


L = 2.0     # ふつうの往復の長さ [m]
C45 = math.cos(math.radians(45))
CASES = [
    Case(1, '行って戻る(本命)', [(L, 0, 0), (0, 0, 180)], max_reversals=2),
    Case(2, '前にバグが出た並べ方', route_file='inversion_2',
         note='「自動の手順」で inversion_2 という名前で保存しておくと走る'),
    Case(3, '折り返し 3 回', [(L, 0, 0), (0, 0, 180), (L, 0, 0), (0, 0, 180)],
         max_reversals=4, timeout_s=90, estimate_s=40),
    Case(4, '0.3 m ずれた U ターン', [(L, 0, 0), (L, 0.3, 90), (0, 0.3, 180)], max_reversals=2),
    Case(5, '折り返す点で止まらない', [(L, 0, 0), (0, 0, 180)], no_stop=True),
    Case(6, '壁ぎわの折り返し', [(1.6, 0, 0), (0, 0, 180)], near_wall=True, max_reversals=5,
         timeout_s=90, estimate_s=22),
    Case(7, '135° の V の字', [(1.5, 0, 0), (1.5 - 1.2 * C45, 1.2 * C45, 135)], max_reversals=2,
         estimate_s=18),
    Case(8, 'L 字(折り返しなし)', [(1.5, 0, 0), (1.5, 1.2, 90)], max_reversals=0,
         estimate_s=18),
    Case(9, 'ゴールの向き 90°(着いてから回る)', [(L, 0, 0), (0, 0, 90)], check_yaw=True),
    Case(9, 'ゴールの向き 90°(走りながら回る)', [(L, 0, 0), (0, 0, 90)], turn='moving',
         check_yaw=True),
    Case(10, '途中で止めて、もう一度', [(L, 0, 0), (0, 0, 180)], resend=True, max_reversals=4,
         timeout_s=90, estimate_s=32),
    Case(11, '青で走る(ケース 1 を反転)', [(L, 0, 0), (0, 0, 180)], blue=True),
    Case(12, 'オムニで', omni_only=True, note='./sim.sh omni nav で開いて、もう一度チェックする',
         estimate_s=0),
    Case(13, 'とても短い往復(0.4 m)', [(0.4, 0, 0), (0, 0, 180)], max_reversals=2,
         estimate_s=12),
    Case(14, 'せまい通路(幅 + 15 cm)', [(1.8, 0, 0), (0, 0, 180)],
         obstacles=_corridor(1.8, 2 * ROBOT_RADIUS + 0.15), max_reversals=5, timeout_s=90),
    Case(15, 'タイヤの滑り 20 %', [(L, 0, 0), (0, 0, 180)], slip=0.2),
    Case(16, '折り返し点で待つ・合図', [(L, 0, 0), (0, 0, 180)],
         steps=[[(L, 0, 0)], 2.0, 'check16', [(0, 0, 180)]], estimate_s=28),
]


@dataclass
class CheckStatus:
    """今どこまで進んだか(画面の進み具合の表示用)."""

    index: int = 0              # 今のケースの番号(1 から。動いていなければ 0)
    count: int = 0              # 全部のケースの数
    case: str = ''              # 今のケースの名前(「3. 折り返し 3 回」)
    phase: str = ''             # 今していること(置き直し中 / 走っています など)
    case_s: float = 0.0         # 今のケースで走っている時間 [s]
    timeout_s: float = 0.0      # 今のケースの時間切れ [s]
    points: tuple = (0, 0)      # (通った経由地点の数, 経由地点の数)
    fraction: float = 0.0       # 全体の進み具合(0〜1、だいたい)
    remaining_s: float = 0.0    # 残りの時間の目安 [s]
    passed: int = 0
    failed: int = 0
    skipped: int = 0

    def text(self):
        """2 行の説明."""
        if not self.count:
            return ''
        line1 = (f'{self.index} / {self.count} ケース目: {self.case}  '
                 f'(残り約 {format_duration(self.remaining_s)})')
        line2 = self.phase
        if self.timeout_s:
            line2 += f' {self.case_s:.0f} 秒(最大 {self.timeout_s:.0f} 秒)'
        if self.points[1]:
            line2 += f'、経由地点 {self.points[0]} / {self.points[1]} を通過'
        line2 += f'  ― ここまで 合格 {self.passed}・不合格 {self.failed}・飛ばした {self.skipped}'
        return line1 + '\n' + line2


def format_duration(seconds):
    """「2 分 10 秒」「40 秒」の形."""
    seconds = max(0, int(round(seconds)))
    if seconds < 60:
        return f'{seconds} 秒'
    return f'{seconds // 60} 分 {seconds % 60:02d} 秒'


@dataclass
class CaseResult:
    """ケース 1 つの結果(表の 1 行)."""

    number: int
    name: str
    result: str                 # PASS / FAIL / SKIP
    reason: str = ''
    seconds: float = None       # 走った時間 [s]
    reversals: int = None
    drift: float = None         # 走っている間の、位置のずれの最大 [m]

    def row(self):
        """画面の表の 1 行 (番号, 名前, 結果, 時間, 理由)."""
        reason = self.reason
        if self.drift is not None:
            reason += ('。' if reason else '') + f'位置のずれ 最大 {self.drift:.2f} m'
        return (str(self.number), self.name, RESULT_TEXT[self.result],
                '' if self.seconds is None else f'{self.seconds:.1f} 秒', reason)


# ---- 地図の空き ----

class Clearance:
    """地図(console_state.MapData)の各マスから、いちばん近いふさがっているマスまでの距離 [m]."""

    def __init__(self, grid):
        """地図の全部のマスについて、いちばん近い壁までの距離 [m] を求めておく."""
        self.grid = grid
        w, h, res = grid.width, grid.height, grid.resolution
        big = 1e9
        d = [0.0 if 50 <= v <= 100 else big for v in grid.cells]
        diag = math.sqrt(2.0)
        # 2 回なめる距離変換(斜めは √2 マス)。地図の外はふさがっているとみなす
        for r in range(h):
            for c in range(w):
                i = r * w + c
                if d[i] == 0.0:
                    continue
                best = min(d[i], 1.0 if c == 0 or r == 0 else big)
                if c > 0:
                    best = min(best, d[i - 1] + 1)
                if r > 0:
                    best = min(best, d[i - w] + 1)
                    if c > 0:
                        best = min(best, d[i - w - 1] + diag)
                    if c < w - 1:
                        best = min(best, d[i - w + 1] + diag)
                d[i] = best
        for r in range(h - 1, -1, -1):
            for c in range(w - 1, -1, -1):
                i = r * w + c
                if d[i] == 0.0:
                    continue
                best = min(d[i], 1.0 if c == w - 1 or r == h - 1 else big)
                if c < w - 1:
                    best = min(best, d[i + 1] + 1)
                if r < h - 1:
                    best = min(best, d[i + w] + 1)
                    if c < w - 1:
                        best = min(best, d[i + w + 1] + diag)
                    if c > 0:
                        best = min(best, d[i + w - 1] + diag)
                d[i] = best
        # マスの中心どうしの距離なので、マスの大きさの半分を引く(少し厳しめ)
        self.dist = [max(0.0, (v - 0.5) * res) for v in d]

    def at(self, x, y):
        """点 (x, y) から、いちばん近い壁までの距離 [m](地図の外は 0)."""
        g = self.grid
        c = math.floor((x - g.origin_x) / g.resolution)
        r = math.floor((y - g.origin_y) / g.resolution)
        if not (0 <= c < g.width and 0 <= r < g.height):
            return 0.0
        return self.dist[r * g.width + c]

    def along(self, points, step=0.1):
        """折れ線の上(点と点の間も)で、いちばん小さい空き [m]."""
        best = math.inf
        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
            for k in range(n + 1):
                t = k / n
                best = min(best, self.at(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
        if len(points) == 1:
            best = self.at(*points[0])
        return best


def to_map(frame, point):
    """地図の座標にする: A の座標の点 (x, y, 向き 度) → 地図の (x, y, 向き rad)."""
    fx, fy, fyaw = frame
    x, y, yaw_deg = point
    c, s = math.cos(fyaw), math.sin(fyaw)
    yaw = fyaw + math.radians(yaw_deg)
    return (fx + c * x - s * y, fy + s * x + c * y, math.atan2(math.sin(yaw), math.cos(yaw)))


def all_points(case):
    """走る点全部(A の座標。最初が A 自身)."""
    pts = [(0.0, 0.0, 0.0)] + list(case.points)
    if case.steps:
        pts = [(0.0, 0.0, 0.0)] + [p for s in case.steps if isinstance(s, list) for p in s]
    return pts


def place(case, clearance, prefer=None, step=0.25, headings=16):
    """
    ケースの点を当てはめる場所 (x, y, 向き rad) を探す。見つからなければ None.

    道の上で空きが NEED 以上の場所のうち、空きがいちばん大きい(NEED + 0.3 で頭打ち)ところ。
    同じくらいなら prefer(スタート位置など)に近いところ。
    """
    g = clearance.grid
    x_min, x_max, y_min, y_max = g.bounds
    pts = all_points(case)
    best, best_score = None, -math.inf
    y = y_min + step / 2
    while y < y_max:
        x = x_min + step / 2
        while x < x_max:
            if clearance.at(x, y) >= NEED:
                for k in range(headings):
                    frame = (x, y, 2 * math.pi * k / headings)
                    score = _score(case, clearance, frame, pts)
                    if score is None:
                        continue
                    if prefer is not None:
                        score -= 0.02 * math.hypot(x - prefer[0], y - prefer[1])
                    if score > best_score:
                        best, best_score = frame, score
            x += step
        y += step
    return best


def _score(case, clearance, frame, pts):
    """置き方の点数(大きいほどよい)。点の並びが壁から十分離れていなければ None."""
    xy = [to_map(frame, p)[:2] for p in pts]
    free = clearance.along(xy)
    if free < NEED:
        return None
    if case.near_wall:      # 折り返す点だけは壁に近い場所
        b = clearance.at(*xy[1])
        if b >= NEAR_WALL:
            return None
        return 1.0 - b + 0.1 * min(free, NEED + 0.3)
    if case.obstacles:      # 通路を作るので、まわりも少し空いている場所
        side = clearance.along(xy[:2])
        if side < NEED + 0.1:
            return None
    return min(free, NEED + 0.3)


def placement_ok(case, clearance, frame):
    """ケースを、この置き方(frame)で走らせられるなら True."""
    return _score(case, clearance, frame, all_points(case)) is not None


def mirror_frame(frame, axis):
    """反転した場所。点を反転すると左右も逆になるので、y を反転した点の並びと組にして使う."""
    return rt.mirror_pose(frame, axis)


def case_steps(case, frame, mirrored=False):
    """ケースの手順(routes の形)を、地図の座標で作る."""
    def conv(pts):
        """ケースの点(スタートからの相対)を、地図の座標にする(反転していれば左右を入れ替える)."""
        out = []
        for x, y, yaw in pts:
            if mirrored:        # 反転すると左右が入れ替わる
                y, yaw = -y, -yaw
            out.append(to_map(frame, (x, y, yaw)))
        return out
    if not case.steps:
        return [{'type': rt.GO, 'points': conv(case.points)}]
    steps = []
    for item in case.steps:
        if isinstance(item, list):
            steps.append({'type': rt.GO, 'points': conv(item)})
        elif isinstance(item, (int, float)):
            steps.append({'type': rt.WAIT, 'seconds': float(item)})
        else:
            steps.append({'type': rt.SIGNAL, 'text': str(item)})
    return steps


def angle_diff(a, b):
    """角度の差 a - b を -π〜+π で."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


# ---- 動きの見分け ----

def visited(truth_dist, map_pose, target):
    """
    経由地点を「通った」か.

    本当の位置で VISIT_M 以内、または、地図上の位置で VISIT_M 以内(本当の位置も VISIT_TRUTH_MAX_M
    以内)なら通った。地図上の位置で見るのは、コンソールが地図上の位置で次の点へ進むため(VISIT_M の説明)。
    """
    if truth_dist <= VISIT_M:
        return True
    if map_pose is None or truth_dist > VISIT_TRUTH_MAX_M:
        return False
    return math.hypot(map_pose[0] - target[0], map_pose[1] - target[1]) <= VISIT_M


class MotionJudge:
    """本当の位置を受け取り、折り返しの回数・立ち往生・経由地点を通ったかを数える."""

    def __init__(self, targets, first_turn=None):
        """通るはずの点の一覧と、止まってはいけない点を覚えて、判定を始める."""
        self.targets = list(targets)        # 通るはずの点 [(x, y, 向き)](最後がゴール)
        self.first_turn = first_turn        # 止まってはいけない点 (x, y)。なければ None
        self.reset_route()
        self.reversals = 0
        self.anchor = None
        self.heading = None
        self.history = []                   # [(t, x, y, yaw)](STUCK_S 秒分)
        self.stopped_s = 0.0
        self.max_stopped_s = 0.0
        self.last = None
        self.yaw_moved = 0.0

    def reset_route(self):
        """もう一度送ったとき: 経由地点を最初から数え直す."""
        self.next_target = 0
        self.min_dist = [math.inf] * len(self.targets)

    def update(self, t, pose, map_pose=None):
        """本当の位置(と地図上の位置)を 1 回分入れて、経由地点・反転・止まり・行き詰まりを数える."""
        x, y, yaw = pose
        # 経由地点を順に通ったか(最後のゴールは、終わったときに見る)
        while self.next_target < len(self.targets) - 1:
            tx, ty, _ = self.targets[self.next_target]
            d = math.hypot(x - tx, y - ty)
            self.min_dist[self.next_target] = min(self.min_dist[self.next_target], d)
            if not visited(d, map_pose, (tx, ty)):
                break
            self.next_target += 1
        # 進む向きが反対になった回数
        if self.anchor is None:
            self.anchor = (x, y)
        dx, dy = x - self.anchor[0], y - self.anchor[1]
        if math.hypot(dx, dy) >= REVERSE_STEP:
            heading = math.atan2(dy, dx)
            if self.heading is not None and abs(angle_diff(heading, self.heading)) > REVERSE_ANGLE:
                self.reversals += 1
            self.heading = heading
            self.anchor = (x, y)
        # 止まっている時間(折り返す点の近くだけ)
        if self.last is not None:
            lt, lx, ly, _ = self.last
            dt = t - lt
            if dt > 0:
                speed = math.hypot(x - lx, y - ly) / dt
                near = (self.first_turn is not None and
                        math.hypot(x - self.first_turn[0], y - self.first_turn[1]) < STOP_NEAR_M)
                if near and speed < SLOW_MPS:
                    self.stopped_s += dt
                    self.max_stopped_s = max(self.max_stopped_s, self.stopped_s)
                else:
                    self.stopped_s = 0.0
        self.last = (t, x, y, yaw)
        self.history.append((t, x, y, yaw))
        while self.history and t - self.history[0][0] > STUCK_S:
            self.history.pop(0)

    def stuck(self):
        """STUCK_S 秒の間、ほとんど動かず回りもしていない."""
        if len(self.history) < 2 or self.history[-1][0] - self.history[0][0] < STUCK_S * 0.95:
            return False
        t0, x0, y0, yaw0 = self.history[0]
        moved = max(math.hypot(x - x0, y - y0) for _t, x, y, _yaw in self.history)
        turned = max(abs(angle_diff(yaw, yaw0)) for _t, _x, _y, yaw in self.history)
        return moved < STUCK_M and turned < STUCK_RAD

    def clear_history(self):
        """待っている間などは立ち往生と数えない."""
        self.history = []
        self.stopped_s = 0.0
        self.last = None

    def missed(self):
        """通らなかった経由地点の番号(1 から)の並び."""
        return [i + 1 for i in range(len(self.targets) - 1) if i >= self.next_target]


def final_problems(case, judge, pose, goal, map_pose=None):
    """終わったときの不合格の理由の並び(空なら合格)."""
    problems = []
    x, y, yaw = pose
    gx, gy, gyaw = goal
    d = math.hypot(x - gx, y - gy)
    if d > GOAL_M:
        problems.append(f'ゴールから {d:.2f} m 離れて止まった')
    if case.check_yaw:
        err = abs(math.degrees(angle_diff(yaw, gyaw)))
        if err > GOAL_DEG:
            problems.append(f'ゴールの向きが {err:.0f}° ずれた')
    missed = judge.missed()
    if missed:
        problems.append(f'{", ".join(map(str, missed))} 番目の経由地点を通らなかった')
    if judge.reversals > case.max_reversals:
        problems.append(f'行ったり来たり(折り返し {judge.reversals} 回、'
                        f'{case.max_reversals} 回まで)')
    if case.no_stop and judge.max_stopped_s > STOP_S:
        problems.append(f'折り返す点で {judge.max_stopped_s:.1f} 秒止まった')
    if case.slip and map_pose is not None:
        drift = math.hypot(map_pose[0] - x, map_pose[1] - y)
        if drift > DRIFT_M:
            problems.append(f'ずれが {drift:.2f} m(AMCL が直しきれていない)')
    return problems


# ---- 進め方 ----

class CheckRunner:
    """ケースを 1 つずつ走らせる(RouteRunner と同じく、画面が update() を定期的に呼ぶ)."""

    IDLE, PLACE, SETTLE, RUN, RESEND_WAIT, CLEANUP = range(6)

    def __init__(self, load_route=None):
        """何も走らせていない状態から始める(load_route は手順の名前 → Route)."""
        self.load_route = load_route        # 名前 → routes.Route(なければ None)
        self.cases = []
        self.index = -1
        self.results = []
        self.active = False
        self.state = self.IDLE
        self.runner = rt.RouteRunner()
        self.message = ''

    # ---- 外から ----

    def start(self, cases):
        """選んだケースを、1 つ目から順に走らせ始める."""
        self.cases = list(cases)
        self.index = -1
        self.results = []
        self.active = bool(self.cases)
        self.state = self.CLEANUP
        self.until = 0.0
        self.clearance = None
        self.grid_version = None
        self.red_frame = None
        self.message = '始めます'

    def stop(self):
        """途中で止める。返すのは、シミュレーターにしてほしいこと(止める・元に戻す・スタートへ)."""
        actions = []
        if self.active:
            actions = [('cancel', ''), ('faults', dict(sf.DEFAULTS)), ('obstacles', [])]
        if self.active:
            actions += self._go_home()
        self.active = False
        self.runner.stop()
        self.state = self.IDLE
        self.message = '止めました'
        return actions

    def _go_home(self):
        """終わったら、スタート位置に置き直す(AMCL の位置も合わせ直される)."""
        home = getattr(self, 'home', None)
        return [('cancel', ''), ('teleport', home)] if home is not None else []

    def progress(self):
        """(今のケースが何番目か, 全部でいくつか)."""
        return (self.index + 1 if self.active else 0), len(self.cases)

    PHASE_TEXT = {PLACE: '置き直しています', SETTLE: '位置が合うのを待っています', RUN: '走っています',
                  RESEND_WAIT: '止めて、もう一度送ります', CLEANUP: '次の準備'}

    def status(self, now):
        """今どこまで進んだか(CheckStatus)."""
        st = CheckStatus(count=len(self.cases))
        st.passed = sum(1 for r in self.results if r.result == PASS)
        st.failed = sum(1 for r in self.results if r.result == FAIL)
        st.skipped = sum(1 for r in self.results if r.result == SKIP)
        if not self.active:
            st.fraction = 1.0 if self.results and len(self.results) == len(self.cases) else 0.0
            return st
        i = max(0, min(self.index, len(self.cases) - 1))
        case = self.cases[i]
        st.index = i + 1
        st.case = f'{case.number}. {case.name}'
        st.phase = self.PHASE_TEXT.get(self.state, '')
        if self.state in (self.RUN, self.RESEND_WAIT):
            st.case_s = now - self.started
            st.timeout_s = case.timeout_s
        if self.state == self.CLEANUP and self.index < 0:
            st.phase = '始めます'
        judge = getattr(self, 'judge', None)
        if judge is not None and self.state != self.CLEANUP:
            st.points = (judge.next_target, max(0, len(judge.targets) - 1))
        estimates = [max(1.0, c.estimate_s) for c in self.cases]
        total = sum(estimates)
        done = sum(estimates[:len(self.results)])
        current = 0.0
        if len(self.results) <= i and self.index >= 0:       # 今のケースの途中
            spent = (now - self.case_started) if hasattr(self, 'case_started') else 0.0
            current = min(spent, estimates[i] * 0.95)
        st.fraction = min(1.0, (done + current) / total) if total else 0.0
        st.remaining_s = max(0.0, total - done - current)
        return st

    @property
    def case(self):
        """今走らせているケース(なければ None)."""
        return self.cases[self.index] if 0 <= self.index < len(self.cases) else None

    # ---- 1 回分 ----

    def update(self, now, snap, team_start=None, mirror_axis='', team='red'):
        """
        1 回分進める(シミュレーターのタイマーから何度も呼ぶ).

        snap は console_state.Snapshot(truth, map_pose, nav_phase, grid など)。
        team_start はチームのスタート位置(終わったら戻る場所)。
        返すのは、シミュレーターにしてほしいことの一覧 [(種類, 中身)]。
        """
        if team_start is not None:
            self.home = tuple(team_start)
        if not self.active:
            return []
        if snap.truth is None:
            return self._abort('本当の位置(/sim/truth)が届いていません。シミュレーターで使ってください')
        if self.state == self.CLEANUP:
            if now < self.until:
                return []
            return self._next_case(now, snap, team_start, mirror_axis, team)
        if self.state == self.PLACE:
            return self._wait_placed(now, snap)
        if self.state == self.SETTLE:
            if now < self.until:
                return []
            return self._begin_run(now)
        if self.state == self.RESEND_WAIT:
            if snap.navigating or now < self.until:
                return []
            self.judge.reset_route()
            self.judge.clear_history()
            self.state = self.RUN
            self.runner.start(self.steps)
            return self._run(now, snap)
        return self._run(now, snap)

    # ---- 中身 ----

    def _abort(self, reason):
        """理由を付けて全部やめる."""
        actions = self.stop()
        self.message = reason
        return actions + [('done', reason)]

    def _finish(self, now, result, reason='', seconds=None):
        """今のケースの結果を記録して、少し待ってから次のケースへ."""
        res = CaseResult(self.case.number, self.case.name, result, reason, seconds,
                         getattr(self, 'judge', None) and self.judge.reversals)
        if result == SKIP:
            res.reversals = None
        elif self.state in (self.RUN, self.RESEND_WAIT):
            res.drift = getattr(self, 'max_drift', None)
        self.results.append(res)
        self.state = self.CLEANUP
        self.until = now + BETWEEN_S
        actions = [('result', res)]
        if self.runner.active:
            self.runner.stop()
            actions.append(('cancel', ''))
        actions += [('faults', dict(sf.DEFAULTS)), ('obstacles', [])]
        return actions

    def _next_case(self, now, snap, team_start, mirror_axis, team):
        """次のケースの準備: 置く場所を決めて、故障・障害物の設定と置き直しを頼む."""
        self.index += 1
        self.judge = None
        if self.index >= len(self.cases):
            self.active = False
            self.state = self.IDLE
            self.message = summary(self.results)
            return self._go_home() + [('done', self.message)]
        case = self.case
        self.case_started = now
        self.message = f'{case.number}. {case.name}: 準備中'
        if not snap.nav_ready:
            return self._abort('自動操縦(Nav2)が起動していません。./sim.sh nav で開いてください')
        if snap.grid is None:
            return self._abort('地図(/map)が届いていません')
        if self.clearance is None or self.grid_version != snap.grid.version:
            self.clearance = Clearance(snap.grid)
            self.grid_version = snap.grid.version
        if case.omni_only:
            return self._omni(now, snap)
        self.mirrored = False
        if case.route_file:
            route = self.load_route(case.route_file) if self.load_route else None
            if route is None or team_start is None:
                return self._finish(now, SKIP, f'手順 {case.route_file} がありません。{case.note}')
            self.steps = rt.steps_for_team(route, team, mirror_axis)
            self.turn, self.stop_each = route.turn, route.waypoints == 'stop'
            self.frame = tuple(team_start)
        else:
            if case.blue:
                if not mirror_axis:
                    return self._finish(now, SKIP, 'このフィールドには赤・青の反転がありません')
                if self.red_frame is None:
                    return self._finish(now, SKIP, 'ケース 1 を先に走らせてください')
                self.frame = mirror_frame(self.red_frame, mirror_axis)
                self.mirrored = True
                if not placement_ok(_mirrored_case(case), self.clearance, self.frame):
                    return self._finish(now, SKIP, '反転した場所がふさがっています(フィールドが対称でない)')
            else:
                self.frame = place(case, self.clearance, team_start)
                if self.frame is None:
                    return self._finish(now, SKIP, '地図に、このケースを置ける広さの場所がありません')
                if case.number == 1:
                    self.red_frame = self.frame
            self.steps = case_steps(case, self.frame, self.mirrored)
            self.turn, self.stop_each = case.turn, case.waypoints == 'stop'
        targets = [p for s in self.steps if s['type'] == rt.GO for p in s['points']]
        first = targets[0][:2] if case.no_stop and targets else None
        self.judge = MotionJudge(targets, first)
        self.goal = targets[-1]
        self.resent = False
        self.placed_at = now
        self.state = self.PLACE
        frame = self.frame
        faults = dict(sf.DEFAULTS)
        faults['slip'] = case.slip
        obstacles = []
        for ox, oy, r in case.obstacles:
            mx, my, _ = to_map(frame, (ox, -oy if self.mirrored else oy, 0))
            obstacles.append((round(mx, 3), round(my, 3), r))
        return [('cancel', ''), ('faults', faults), ('obstacles', obstacles),
                ('teleport', frame)]

    def _wait_placed(self, now, snap):
        """置き直しが終わり、AMCL の位置も合ったら、落ち着くのを待つ状態へ."""
        fx, fy, fyaw = self.frame
        tx, ty, tyaw = snap.truth
        mx, my, _ = snap.map_pose
        here = math.hypot(tx - fx, ty - fy) < 0.1 and abs(angle_diff(tyaw, fyaw)) < 0.1
        located = (math.hypot(mx - fx, my - fy) < 0.2 and
                   abs(angle_diff(snap.map_pose[2], fyaw)) < 0.15)
        if here and located and not snap.navigating:
            self.state = self.SETTLE
            self.until = now + SETTLE_S
            return []
        if now - self.placed_at > PLACE_TIMEOUT_S:
            why = '置き直せませんでした' if not here else '地図上の位置(AMCL)が合いませんでした'
            return self._finish(now, FAIL, why)
        return []

    def _begin_run(self, now):
        """手順を走らせ始める."""
        self.message = f'{self.case.number}. {self.case.name}: 走っています'
        self.state = self.RUN
        self.started = now
        self.max_drift = 0.0
        self.lost_since = None
        self.runner.start(self.steps)
        return []

    def _run(self, now, snap):
        """走っている間: 判定を進め、迷子・時間切れ・ゴールを見て、合格・不合格を決める."""
        case = self.case
        actions = []
        waiting = self.runner.wait_until is not None
        if waiting:
            self.judge.clear_history()
        else:
            self.judge.update(now, snap.truth, snap.map_pose)
        elapsed = now - self.started
        # 地図上の位置(AMCL)が、本当の位置からずれすぎていないか
        (tx, ty, tyaw), (mx, my, myaw) = snap.truth, snap.map_pose
        drift = math.hypot(mx - tx, my - ty)
        self.max_drift = max(self.max_drift, drift)
        if drift > LOST_M or abs(angle_diff(myaw, tyaw)) > LOST_RAD:
            self.lost_since = now if self.lost_since is None else self.lost_since
            if now - self.lost_since > LOST_S:
                dyaw = abs(math.degrees(angle_diff(myaw, tyaw)))
                return self._finish(now, FAIL, f'位置を見失った(地図上の位置が本当の位置から '
                                    f'{drift:.2f} m、向き {dyaw:.0f}° ずれた。AMCL)', elapsed)
        else:
            self.lost_since = None
        if elapsed > case.timeout_s:
            return self._finish(now, FAIL, f'{case.timeout_s:.0f} 秒で着かなかった', elapsed)
        if self.judge.stuck():
            return self._finish(now, FAIL, f'{STUCK_S:.0f} 秒以上、立ち往生した', elapsed)
        # 途中で止めて、もう一度(折り返して B から離れたら)
        if case.resend and not self.resent and self.judge.next_target >= 1:
            bx, by, _ = self.judge.targets[0]
            if math.hypot(snap.truth[0] - bx, snap.truth[1] - by) > 0.3:
                self.resent = True
                self.runner.stop()
                self.state = self.RESEND_WAIT
                self.until = now + 1.0
                return [('cancel', '')]
        for item in self.runner.update(now, snap.nav_phase):
            action, value = item
            if action == 'go':
                actions.append(('go', value, self.turn, self.stop_each))
            elif action == 'signal':
                actions.append(('signal', value))
            elif action == 'failed':
                text = snap.nav_text or '自動操縦が止まった'
                return actions + self._finish(now, FAIL, text, elapsed)
            elif action == 'done':
                problems = final_problems(case, self.judge, snap.truth, self.goal, snap.map_pose)
                if case.blue and not problems:
                    red = next((r for r in self.results if r.number == 1 and r.result == PASS),
                               None)
                    if red and elapsed > red.seconds * BLUE_RATIO + 3.0:
                        problems.append(f'赤({red.seconds:.1f} 秒)より遅すぎる')
                result = FAIL if problems else PASS
                return actions + self._finish(now, result, '、'.join(problems), elapsed)
        return actions

    def _omni(self, now, snap):
        """オムニのケース: オムニで、ケース 1・3・7 が全部合格なら合格."""
        if snap.drive != 'omni':
            return self._finish(now, SKIP, f'今はスワーブです。{self.case.note}')
        need = [r for r in self.results if r.number in (1, 3, 7)]
        bad = [str(r.number) for r in need if r.result != PASS]
        if len(need) < 3:
            return self._finish(now, SKIP, 'ケース 1・3・7 も一緒に選んでください')
        if bad:
            return self._finish(now, FAIL, f'オムニでケース {"・".join(bad)} が不合格')
        return self._finish(now, PASS, 'オムニでケース 1・3・7 に合格')


def _mirrored_case(case):
    """反転したときの点の並び(場所が空いているかを見る用)."""
    c = Case(case.number, case.name, [(x, -y, -yaw) for x, y, yaw in case.points])
    return c


MAX_TIMES = 99     # くり返す回数の上限(まちがえて大きな数を入れても、何時間も走らないように)


def parse_case_numbers(text):
    """
    「15」「3,15」「3 15」のような文字から、走らせるケースの並びを作る.

    ./sim.sh check 15 で、決まったケースだけを走らせるのに使う。
    同じ番号のケースが 2 つある(9 番)ときは、両方を入れる。
    知らない番号があれば ValueError(まちがいに気づけるように、黙って飛ばさない)。
    """
    numbers = [int(s) for s in text.replace(',', ' ').split()]
    if not numbers:
        raise ValueError('ケースの番号がありません')
    known = {c.number for c in CASES}
    unknown = [n for n in numbers if n not in known]
    if unknown:
        raise ValueError(f'{", ".join(map(str, unknown))} 番のケースはありません'
                         f'(1〜{max(known)})')
    return [c for n in numbers for c in CASES if c.number == n]


def repeat_cases(cases, times):
    """
    ケースの並びを times 回くり返す(1, 2, 3, 1, 2, 3 の順).

    たまにしか失敗しないケースは、1 回では直ったかわからないので、何回も走らせて確かめる。
    同じケースを続けて走らせず、一回りずつにするのは、途中で止めても、どのケースも同じくらい走っているように。
    """
    times = max(1, min(MAX_TIMES, int(times)))
    return list(cases) * times


def preset_from_env(env):
    """
    ./sim.sh check 15 x5 が渡す環境変数から (ケースの並び か None, 回数, まちがいの文).

    SIM_CHECK_CASES … 「15」「3,15」。なければ None(画面の選択のまま = 全部)
    SIM_CHECK_TIMES … くり返す回数。なければ 1
    まちがっていてもシミュレーターは開きたいので、例外にせず、まちがいの文を返す。
    """
    error = ''
    cases = None
    text = env.get('SIM_CHECK_CASES', '').strip()
    if text:
        try:
            cases = parse_case_numbers(text)
        except ValueError as e:
            error = str(e)
    raw = env.get('SIM_CHECK_TIMES', '').strip()
    try:
        times = int(raw) if raw else 1
    except ValueError:
        times = 1
        error = error or f'回数 {raw} が数ではありません'
    return cases, max(1, min(MAX_TIMES, times)), error


def attempt_numbers(results):
    """結果のそれぞれが、そのケースの何回目か(1 から)の並び."""
    seen = {}
    attempts = []
    for r in results:
        key = (r.number, r.name)
        seen[key] = seen.get(key, 0) + 1
        attempts.append(seen[key])
    return attempts


# ./sim.sh check headless(CI)で、シミュレーターが閉じるときの終了コード
EXIT_PASSED = 0             # 全部合格(飛ばしたものはあってよい)
EXIT_FAILED = 1             # 不合格がある / 途中で止まった
EXIT_NOT_STARTED = 2        # 自動操縦の準備ができず、チェックを始められなかった


def exit_code(results):
    """チェックの結果から、シミュレーターの終了コード(CI がこれで合否を決める)."""
    if not results or not any(r.result == PASS for r in results):
        return EXIT_FAILED      # 1 つも合格していない(全部飛ばした・途中で止めた)
    return EXIT_FAILED if any(r.result == FAIL for r in results) else EXIT_PASSED


def summary(results):
    """全部の結果を 1 行にまとめる(合格・不合格・飛ばしたの数)."""
    counts = {k: sum(1 for r in results if r.result == k) for k in (PASS, FAIL, SKIP)}
    return (f'終わりました: 合格 {counts[PASS]}、不合格 {counts[FAIL]}、'
            f'飛ばした {counts[SKIP]}')


def repeat_summary(results):
    """
    くり返したケースごとの、合格した回数と位置のずれの幅(1 ケース 1 行).

    何回も走らせたときに、「5 回中 何回 合格したか」をひと目で見られるように。
    1 回しか走っていないケースは出さない。
    """
    groups = {}
    for r in results:
        groups.setdefault((r.number, r.name), []).append(r)
    lines = []
    for (number, name), rs in groups.items():
        if len(rs) < 2:
            continue
        passed = sum(1 for r in rs if r.result == PASS)
        line = f'{number:>2}. {name}  合格 {passed} / {len(rs)}'
        drifts = [r.drift for r in rs if r.drift is not None]
        if drifts:
            line += f'  位置のずれ 最大 {min(drifts):.2f}〜{max(drifts):.2f} m'
        lines.append(line)
    return lines


def report_text(results, drive='', stamp=None):
    """結果を保存する文(人が読む形)."""
    stamp = stamp or time.strftime('%Y-%m-%d %H:%M:%S')
    lines = [f'# 自動操縦の動作チェック {stamp}  足回り: {drive or "?"}', summary(results), '']
    repeated = repeat_summary(results)
    if repeated:
        lines += ['くり返したケースのまとめ:'] + repeated + ['']
    for r, attempt in zip(results, attempt_numbers(results)):
        number, name, result, seconds, reason = r.row()
        if repeated:
            name += f'({attempt} 回目)'
        rev = '' if r.reversals is None else f'  折り返し {r.reversals} 回'
        lines.append(f'{number:>2}. [{result}] {name}  {seconds}{rev}  {reason}'.rstrip())
    return '\n'.join(lines) + '\n'
