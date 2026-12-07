"""
デバッグ用のログを、テキストファイルに残すノード.

    ros2 run swerve_drive log_recorder --ros-args -p name:=pc
    (ふつうは起動ファイルが起動する。Pi では robot、./console.sh では pc、./sim.sh では sim)

書くもの(どれも 1 行ずつ、時刻付き):
    /rosout               … 全部のノードのログ(INFO・WARN・ERROR。ほかの機械のノードのものも届く)
    /diagnostics          … 状態(OK・注意・エラー)が変わったとき
    drive_stop            … 停止ボタンを押した・はなした
    cmd_vel_mux/active    … 手の操縦と自動操縦が切り替わったとき
    /log_mark             … ロボットコンソールの「📝 ログに印」(「ここで変になった」の目印)

ファイル: <log_dir>/<name>_<日付>_<時刻>.log(log_record.py の説明を見る)。
Wi-Fi が切れても残るように、Pi と PC の両方で記録する(同じことが両方に書かれることがある)。

パラメータ:
    name       … ファイル名の先頭(robot / pc / sim)
    log_dir    … 置くフォルダ(空なら ROBOT_LOG_DIR、なければ ~/ros2_ws/logs)
    keep_files … 残すファイルの数(50。古いものから消す)
    max_mb     … 1 つのファイルの大きさの上限 [MB](20。超えたら _2 に分ける)
"""

import os
import time

from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.msg import Log
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from . import log_record as lr
from . import robot_status

# /rosout は、ノードが「あとから来た人にも、最近 10 秒分を渡す」形で出している。同じ形で受け取ると、
# このノードより先に起動したノードの、起動したときのログも残せる
ROSOUT_QOS = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
# ほかの機械の時計がこれ以上ずれていたら、ログの時刻の代わりに、受け取った時刻を使う [s]
CLOCK_SKEW_S = 60.0


class LogRecorder(Node):
    """全部のノードのログと、状態の変化を、テキストファイルに書くノード."""

    def __init__(self):
        """パラメータを読み、ファイルを開いて、トピックを受け取るようにする."""
        super().__init__('log_recorder')
        p = self.declare_parameter
        name = p('name', 'robot').value
        directory = p('log_dir', '').value or lr.default_dir()
        keep = p('keep_files', 50).value
        max_mb = p('max_mb', 20.0).value
        self.changes = lr.ChangeTracker()
        self.files = None
        try:
            self.files = lr.LogFiles(directory, name, keep, max_mb * 1024 * 1024)
        except OSError as e:
            self.get_logger().error(f'ログのファイルを作れません({directory}: {e})。記録しません')
            return
        self.write('INFO', 'log_recorder',
                   f'記録を始めました(ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")})')
        self.get_logger().info(f'ログを {self.files.path} に残します')

        self.create_subscription(Log, '/rosout', self.on_rosout, ROSOUT_QOS)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostics, 50)
        self.create_subscription(Bool, robot_status.STOP_TOPIC, self.on_stop,
                                 robot_status.STOP_QOS)
        self.create_subscription(String, 'cmd_vel_mux/active', self.on_mux, 10)
        self.create_subscription(String, '/log_mark', self.on_mark, 10)

    def write(self, level, source, text, t=None):
        """1 件書く(書けなくなったら、1 回だけ知らせて、あとは書かない)."""
        if self.files is None:
            return
        try:
            self.files.write(lr.format_line(time.time() if t is None else t, level, source, text))
        except OSError as e:
            self.get_logger().error(f'ログを書けなくなりました({e})。ここから先は残りません')
            self.files.close()
            self.files = None

    def on_rosout(self, msg):
        """ノードのログを 1 件書く(時刻は、ログを出した機械の時計。大きくずれていれば受け取った時刻)."""
        t = msg.stamp.sec + msg.stamp.nanosec * 1e-9
        if abs(t - time.time()) > CLOCK_SKEW_S:
            t = time.time()
        self.write(lr.level_name(msg.level), msg.name, msg.msg, t)

    def on_diagnostics(self, msg):
        """診断の状態(OK・注意・エラー)が変わったものだけ書く."""
        for status in msg.status:
            level = status.level
            level = int.from_bytes(level, 'little') if isinstance(level, bytes) else int(level)
            old = self.changes.last.get(('diag', status.name))
            if self.changes.changed(('diag', status.name), level, first_default=0):
                self.write(lr.diag_level_name(level), '状態',
                           lr.diag_text(status.name, level, status.message, old))

    def on_stop(self, msg):
        """停止ボタンが変わったら書く."""
        if self.changes.changed('stop', bool(msg.data), first_default=False):
            self.write('WARN' if msg.data else 'INFO', '停止ボタン',
                       '押されました(止まります)' if msg.data else 'はなされました')

    def on_mux(self, msg):
        """指令を通しているもの(手の操縦 teleop / 自動操縦 nav / なし)が変わったら書く."""
        if self.changes.changed('mux', msg.data, first_default=''):
            self.write('INFO', '指令', f'今通している指令: {msg.data or "なし"}')

    def on_mark(self, msg):
        """ロボットコンソールの「ログに印」を、目立つ形で書く."""
        self.write('INFO', '印', f'==================== {msg.data} ====================')

    def close(self):
        """最後の行を書いて閉じる."""
        if self.files is not None:
            self.write('INFO', 'log_recorder', '記録を終わります')
            self.files.close()
            self.files = None


def main():
    """ノードを起動する(ros2 run swerve_drive log_recorder)."""
    rclpy.init()
    node = LogRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
