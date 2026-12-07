"""
デバッグ用のログを、テキストファイルに残すための計算(ROS なし。log_recorder.py が使う).

1 行の形:
    2026-12-07 15:04:05.123 [WARN ] stm_bridge: stm1 から状態が届いていません

ファイル: <フォルダ>/<名前>_<日付>_<時刻>.log(例: logs/robot_20261207_150405.log)
    - 起動するたびに新しいファイル。大きくなりすぎたら _2、_3 … に分ける
    - 古いファイルは、新しいほうから keep 個だけ残して消す(Pi の SD カードがいっぱいにならないように)
    - 1 行ずつすぐ書く(電源が急に切れても、そこまでは残る)
"""

import os
import re
import time

# ROS のログの重さ(rcl_interfaces/msg/Log の level)→ 表示の名前
LEVEL_NAMES = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
# 診断(/diagnostics の level)→ 表示の名前
DIAG_NAMES = {0: 'OK', 1: '注意', 2: 'エラー', 3: '届いていない'}

# このモジュールが作るファイルの名前(これに合うものだけを消す。ほかのファイルは消さない)
FILE_RE = re.compile(r'^[A-Za-z0-9-]+_\d{8}_\d{6}(_\d+)?\.log$')


def default_dir():
    """ログを置くフォルダ(環境変数 ROBOT_LOG_DIR、なければ dev コンテナの ~/ros2_ws/logs)."""
    env = os.environ.get('ROBOT_LOG_DIR')
    if env:
        return env
    if os.path.isdir('/root/ros2_ws'):
        return '/root/ros2_ws/logs'
    return os.path.expanduser('~/logs')


def level_name(level):
    """ログの重さの数を名前にする(知らない数はそのまま)."""
    return LEVEL_NAMES.get(int(level), str(level))


def format_time(t):
    """時刻 t [s](UNIX 時刻)を「2026-12-07 15:04:05.123」にする(この機械の時間帯で)."""
    millis = int(round((t - int(t)) * 1000))
    if millis >= 1000:
        t, millis = int(t) + 1, 0
    return time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(int(t))) + f'.{millis:03d}'


def format_line(t, level, source, text):
    """1 件を 1 行(複数行の文は、2 行目から字下げ)にする。最後に改行を付ける."""
    lines = str(text).rstrip('\n').split('\n') or ['']
    head = f'{format_time(t)} [{level:<5}] {source}: {lines[0]}'
    return '\n'.join([head] + ['    ' + line for line in lines[1:]]) + '\n'


class ChangeTracker:
    """値が変わったときだけ知らせる(診断の状態・停止ボタンなど。同じ値が続くと書かない)."""

    def __init__(self):
        """まだ何も見ていない状態で作る."""
        self.last = {}

    def changed(self, key, value, first_default=None):
        """
        同じ key の値が前と変わったら True.

        初めて見た key は、value が first_default と同じなら False(ふつうの状態を毎回書かない)。
        """
        if key not in self.last:
            self.last[key] = value
            return value != first_default
        if self.last[key] == value:
            return False
        self.last[key] = value
        return True


def diag_text(name, level, message, old_level=None):
    """診断の変化を 1 行の文にする(例: 「stm1: OK → エラー(状態が届いていません)」)."""
    new = DIAG_NAMES.get(level, str(level))
    old = '' if old_level is None else DIAG_NAMES.get(old_level, str(old_level)) + ' → '
    head = f'{name}: {old}{new}'
    return f'{head}({message})' if message else head


def diag_level_name(level):
    """診断の重さを、ログの重さの名前にする(OK は INFO、注意は WARN、それ以外は ERROR)."""
    return 'INFO' if level == 0 else ('WARN' if level == 1 else 'ERROR')


class LogFiles:
    """ログのファイルを開いて書き、大きくなったら分け、古いものを消す."""

    def __init__(self, directory, name, keep=50, max_bytes=20 * 1024 * 1024, now=None):
        """フォルダを作り、新しいファイルを開く(開けなければ OSError)."""
        self.directory = directory
        self.name = re.sub(r'[^A-Za-z0-9-]', '-', name) or 'log'
        self.keep = max(1, int(keep))
        self.max_bytes = max(1024, int(max_bytes))
        self.stamp = time.strftime('%Y%m%d_%H%M%S', time.localtime(now or time.time()))
        self.part = 1
        self.file = None
        self.size = 0
        os.makedirs(directory, exist_ok=True)
        self._open()
        self.cleanup()

    @property
    def path(self):
        """今書いているファイルのパス."""
        suffix = '' if self.part == 1 else f'_{self.part}'
        return os.path.join(self.directory, f'{self.name}_{self.stamp}{suffix}.log')

    def _open(self):
        """今のパスのファイルを、追記・1 行ずつ書き出す形で開く(同じ名前があれば続きに書く)."""
        self.file = open(self.path, 'a', encoding='utf-8', buffering=1)
        self.size = self.file.tell()

    def write(self, text):
        """文を書く。ファイルが max_bytes を超えたら、次のファイル(_2 など)に移る."""
        if self.file is None:
            return
        if self.size > 0 and self.size + len(text.encode('utf-8')) > self.max_bytes:
            self.file.write(f'(大きくなったので、続きは {self.name}_{self.stamp}_{self.part + 1}.log)\n')
            self.file.close()
            self.part += 1
            self._open()
            self.cleanup()
        self.file.write(text)
        self.size += len(text.encode('utf-8'))

    def cleanup(self):
        """このフォルダの古いログ(このモジュールが作った名前のもの)を、新しい keep 個だけ残して消す."""
        try:
            names = [n for n in os.listdir(self.directory) if FILE_RE.match(n)]
        except OSError:
            return
        current = os.path.basename(self.path)
        paths = [os.path.join(self.directory, n) for n in names if n != current]
        paths.sort(key=lambda p: os.path.getmtime(p), reverse=True)
        for old in paths[self.keep - 1:]:
            try:
                os.remove(old)
            except OSError:
                pass

    def close(self):
        """閉じる(2 回呼んでもよい)."""
        if self.file is not None:
            self.file.close()
            self.file = None
