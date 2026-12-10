"""
走りの記録(rosbag)のための計算と、ros2 bag record の起動・停止(ROS なし。bag_recorder.py が使う).

rosbag は、ROS のトピックを時刻つきでまるごと保存したもの。あとで ros2 bag play で流すと、
そのときと同じトピックがもう一度出るので、ロボットコンソールで走りを見直せる(bag_replay.py)。

記録のフォルダ: <フォルダ>/<名前>_<日付>_<時刻>/(例: bags/robot_20261210_153000/)
    中に metadata.yaml と、データのファイル(.mcap)ができる
    - 古い記録は、新しいほうから keep 個だけ残して消す(Pi の SD カードがいっぱいにならないように)
    - 空きが少ないときは、記録を始めない・止める
"""

import ctypes
import json
import os
import re
import shutil
import signal
import subprocess
import time

# 記録するトピック(この並びの名前と、下の STM_TOPICS に合うものだけ。全部記録すると大きすぎるため)
TOPICS = (
    # 位置と速さ
    '/odom', '/odometry/filtered', '/tf', '/tf_static', '/imu',
    # 指令(手の操縦・自動操縦・まとめたもの)と、どれを通しているか、停止ボタン
    '/cmd_vel', '/cmd_vel_teleop', '/cmd_vel_nav', '/cmd_vel_mux/active', '/drive_stop', '/joy',
    # 足回りの矢印(目標と実際)
    '/swerve/markers', '/omni/markers',
    # 地図・LiDAR・自分の位置・自動操縦の道とゴール
    '/map', '/scan', '/amcl_pose', '/initialpose', '/plan', '/goal_pose',
    # 状態・ログ・電池・試合の情報・ログの印
    '/diagnostics', '/rosout', '/battery', '/field/info', '/log_mark',
    # シミュレーションの本当の位置(シミュレーションのときだけ出る)
    '/sim/truth',
)
# 基板のトピック(stm1/state など。番号は何枚でもよい)
STM_TOPICS = r'/stm[0-9]+/(command|state|param|param_reply)'
# LiDAR の点(いちばん大きい。scan:=false で記録しない)
SCAN_TOPIC = '/scan'

# このモジュールが作るフォルダの名前(これに合うものだけを消す。ほかのものは消さない)
BAG_RE = re.compile(r'^[A-Za-z0-9-]+_\d{8}_\d{6}(_\d+)?$')

# ros2 bag record に Ctrl+C を送ってから、終わるのを待つ時間 [s]。これを過ぎたら強く止める
STOP_WAIT_S = 8.0
KILL_WAIT_S = 4.0

# ロボットコンソールとのやり取り
COMMAND_TOPIC = '/bag_record/command'   # 'start' / 'stop'(std_msgs/String)
STATUS_TOPIC = '/bag_record/status'     # 今の様子(JSON の std_msgs/String。1 秒ごと)
STATUS_FRESH_S = 3.0                    # 様子がこれより古ければ、記録のノードが動いていないとみなす [s]


def default_dir():
    """記録を置くフォルダ(環境変数 ROBOT_BAG_DIR、なければ dev コンテナの ~/ros2_ws/bags)."""
    env = os.environ.get('ROBOT_BAG_DIR')
    if env:
        return env
    if os.path.isdir('/root/ros2_ws'):
        return '/root/ros2_ws/bags'
    return os.path.expanduser('~/bags')


def topic_regex(scan=True):
    """記録するトピックの名前に合う正規表現(ros2 bag record -e に渡す。名前がぴったり合うものだけ)."""
    names = [t for t in TOPICS if scan or t != SCAN_TOPIC]
    return '^(' + '|'.join(re.escape(t) for t in names) + '|' + STM_TOPICS + ')$'


def bag_name(prefix, t=None):
    """記録の名前(例: robot_20261210_153000)。t は UNIX 時刻(省くと今)."""
    return f'{prefix}_' + time.strftime('%Y%m%d_%H%M%S', time.localtime(t))


def unique_path(directory, name):
    """同じ名前がもうあれば _2、_3 … を付けた、まだないフォルダの場所."""
    path = os.path.join(directory, name)
    number = 2
    while os.path.exists(path):
        path = os.path.join(directory, f'{name}_{number}')
        number += 1
    return path


def record_command(path, scan=True):
    """記録を始めるコマンド(ros2 bag record)の引数の並び."""
    return ['ros2', 'bag', 'record', '--output', path, '--regex', topic_regex(scan)]


def play_command(path, extra=()):
    """記録を流すコマンド(ros2 bag play)の引数の並び。extra は --rate 0.5 などの追加の引数."""
    return ['ros2', 'bag', 'play', path, *extra]


def dir_size(path):
    """フォルダの中のファイルの大きさの合計 [バイト](読めないものは数えない)."""
    total = 0
    for root, _dirs, files in os.walk(path):
        for name in files:
            try:
                total += os.path.getsize(os.path.join(root, name))
            except OSError:
                pass
    return total


def is_bag(path):
    """記録のフォルダか(ros2 bag record が作る metadata.yaml か、データのファイルがある)."""
    if not os.path.isdir(path):
        return False
    try:
        names = os.listdir(path)
    except OSError:
        return False
    return 'metadata.yaml' in names or any(n.endswith(('.mcap', '.db3')) for n in names)


def list_bags(directory):
    """
    記録の一覧 [(名前, 大きさ [バイト], 作った時刻)](新しいものが先).

    このモジュールが付けた名前のフォルダだけ(ほかのフォルダやファイルは出さない)。
    """
    try:
        names = os.listdir(directory)
    except OSError:
        return []
    bags = []
    for name in names:
        path = os.path.join(directory, name)
        if BAG_RE.match(name) and is_bag(path):
            try:
                mtime = os.path.getmtime(path)
            except OSError:
                continue
            bags.append((name, dir_size(path), mtime))
    # 名前に日付と時刻が入っているので、名前の並びと作った順はほぼ同じ。同じ秒なら _2 が後
    bags.sort(key=lambda b: (b[2], b[0]), reverse=True)
    return bags


def prune(directory, keep, protect=()):
    """古い記録を消して、新しい keep 個だけ残す(keep が 0 以下なら消さない)。消した名前を返す."""
    if keep <= 0:
        return []
    removed = []
    for name, _size, _mtime in list_bags(directory)[keep:]:
        if name in protect:
            continue
        try:
            shutil.rmtree(os.path.join(directory, name))
            removed.append(name)
        except OSError:
            pass
    return removed


def resolve(directory, name):
    """
    再生する記録の場所を決める。分からなければ None.

    name: 'latest'(または空)で一番新しいもの。フォルダの場所でもよい。名前の先頭だけでもよい
    (例: robot_20261210 → その日の一番新しいもの)。
    """
    if name and os.path.isdir(name) and is_bag(name):
        return os.path.abspath(name)
    bags = list_bags(directory)
    if not name or name == 'latest':
        return os.path.join(directory, bags[0][0]) if bags else None
    name = os.path.basename(os.path.normpath(name))
    for bag, _size, _mtime in bags:
        if bag == name:
            return os.path.join(directory, bag)
    for bag, _size, _mtime in bags:      # 新しいものから
        if bag.startswith(name):
            return os.path.join(directory, bag)
    return None


def free_mb(directory):
    """フォルダのあるディスクの空き [MB](分からなければ None)."""
    try:
        return shutil.disk_usage(directory).free / (1024 * 1024)
    except OSError:
        return None


def format_size(size):
    """大きさ [バイト] を短い文にする(例: 12.3 MB)."""
    mb = size / (1024 * 1024)
    if mb >= 1024:
        return f'{mb / 1024:.1f} GB'
    return f'{mb:.1f} MB'


def format_elapsed(seconds):
    """経った時間 [s] を「1:05」(分:秒)や「1:02:03」にする."""
    seconds = int(max(0, seconds))
    h, rest = divmod(seconds, 3600)
    m, s = divmod(rest, 60)
    return f'{h}:{m:02d}:{s:02d}' if h else f'{m}:{s:02d}'


def _load_libc():
    """C の標準ライブラリ(prctl を呼ぶため。Linux 以外では None)."""
    try:
        return ctypes.CDLL('libc.so.6', use_errno=True)
    except OSError:
        return None


# 子のプロセスを作る前に、親で読み込んでおく(子の中で読み込むと、ほかのスレッドしだいで固まることがある)
_LIBC = _load_libc()


def _die_with_parent():
    """
    子のプロセス(ros2 bag record)で、親が急に落ちたら Ctrl+C を受け取るようにする(Linux だけ).

    親(bag_recorder)が強制終了されても、記録が止まらずに残り続けないように。
    """
    if _LIBC is not None:
        _LIBC.prctl(1, signal.SIGINT)       # 1 = PR_SET_PDEATHSIG


class Recorder:
    """
    ros2 bag record を 1 つ動かして、始める・止める・様子を見る.

    止めるときは Ctrl+C(SIGINT)を送る。ros2 bag record は、それを受け取ると最後まで書いて
    metadata.yaml を作ってから終わる(強制終了すると、記録が読めなくなることがある)。
    """

    def __init__(self, directory, prefix, scan=True, command=None, popen=subprocess.Popen):
        """記録のフォルダ・名前の先頭・LiDAR を記録するかを決める(command と popen はテスト用)."""
        self.directory = directory
        self.prefix = prefix
        self.scan = scan
        self.command = command or record_command
        self.popen = popen
        self.process = None
        self.path = None
        self.started = None         # 始めた時刻(time.monotonic())
        self.stop_sent = None       # 止める合図を送った時刻(time.monotonic())
        self.last_path = None       # 最後に記録したフォルダ
        self.message = ''           # 最後に起きたこと(始めた・止めた・失敗した)

    @property
    def recording(self):
        """記録中か(止める合図を送ったあと、終わるまでも含む)."""
        return self.process is not None

    @property
    def name(self):
        """今(または最後)の記録の名前."""
        path = self.path or self.last_path
        return os.path.basename(path) if path else ''

    def start(self, now=None):
        """記録を始める。始められたら True(もう記録中なら何もしないで True)."""
        if self.process is not None:
            return True
        now = time.monotonic() if now is None else now
        try:
            os.makedirs(self.directory, exist_ok=True)
        except OSError as e:
            self.message = f'記録のフォルダを作れません({e})'
            return False
        path = unique_path(self.directory, bag_name(self.prefix))
        try:
            # 新しいセッションにするのは、ターミナルの Ctrl+C が直接届かないようにするため
            # (このクラスが 1 回だけ Ctrl+C を送って、きれいに止める)
            self.process = self.popen(self.command(path, self.scan), stdin=subprocess.DEVNULL,
                                      start_new_session=True, preexec_fn=_die_with_parent)
        except OSError as e:
            self.message = f'ros2 bag record を起動できません({e})'
            return False
        self.path, self.started, self.stop_sent = path, now, None
        self.message = f'記録を始めました: {os.path.basename(path)}'
        return True

    def stop(self, now=None):
        """記録を止める合図を送る(すぐには終わらない。poll で終わったかを見る)."""
        if self.process is None or self.stop_sent is not None:
            return
        self.stop_sent = time.monotonic() if now is None else now
        self._signal(signal.SIGINT)

    def _signal(self, sig):
        """ros2 bag record(と、その子)に合図を送る."""
        try:
            os.killpg(self.process.pid, sig)
        except (OSError, AttributeError):
            try:
                self.process.send_signal(sig)
            except OSError:
                pass

    def poll(self, now=None):
        """
        終わったかを見る(タイマーで呼ぶ)。今回終わったら、その記録のフォルダを返す.

        止める合図のあと、なかなか終わらなければ強く止める。合図なしに終わったときも(失敗)知らせる。
        """
        if self.process is None:
            return None
        now = time.monotonic() if now is None else now
        code = self.process.poll()
        if code is None:
            if self.stop_sent is not None:
                waited = now - self.stop_sent
                if waited > STOP_WAIT_S + KILL_WAIT_S:
                    self._signal(signal.SIGKILL)
                elif waited > STOP_WAIT_S:
                    self._signal(signal.SIGTERM)
            return None
        path = self.path
        if self.stop_sent is None:
            self.message = f'記録が途中で止まりました(終了コード {code})。ros2 bag が入っているか確かめる'
        else:
            self.message = f'記録を止めました: {os.path.basename(path)}'
        self.process, self.path, self.started, self.stop_sent = None, None, None, None
        self.last_path = path
        return path

    def finish(self, timeout=STOP_WAIT_S):
        """止めて、終わるまで待つ(ノードを終わるとき)。終わった記録のフォルダを返す."""
        if self.process is None:
            return None
        self.stop()
        deadline = time.monotonic() + timeout
        while self.process.poll() is None and time.monotonic() < deadline:
            time.sleep(0.05)
        if self.process.poll() is None:
            self._signal(signal.SIGKILL)
            try:
                self.process.wait(timeout=KILL_WAIT_S)
            except subprocess.TimeoutExpired:
                pass
        return self.poll(now=time.monotonic())

    def elapsed(self, now=None):
        """記録を始めてからの時間 [s](記録していなければ 0)."""
        if self.started is None:
            return 0.0
        return (time.monotonic() if now is None else now) - self.started

    def size(self):
        """今の記録の大きさ [バイト](記録していなければ 0)."""
        return dir_size(self.path) if self.path else 0


def status_json(recorder, now=None, free=None):
    """ロボットコンソールに知らせる今の様子(JSON の文)."""
    return json.dumps({
        'recording': recorder.recording,
        'stopping': recorder.stop_sent is not None,
        'name': recorder.name,
        'elapsed_s': round(recorder.elapsed(now), 1),
        'size_bytes': recorder.size(),
        'dir': recorder.directory,
        'scan': recorder.scan,
        'free_mb': None if free is None else round(free),
        'message': recorder.message,
    }, ensure_ascii=False)


def parse_status(text):
    """status_json の文を読む(読めなければ None)."""
    try:
        status = json.loads(text)
    except (TypeError, ValueError):
        return None
    return status if isinstance(status, dict) else None


def status_text(status):
    """ロボットコンソールの道具バーに出す短い文(status は parse_status の結果。None は動いていない)."""
    if status is None:
        return '記録なし'
    if status.get('stopping'):
        return '止めています…'
    if status.get('recording'):
        return (f'● {format_elapsed(status.get("elapsed_s", 0))}'
                f'  {format_size(status.get("size_bytes", 0))}')
    return ''
