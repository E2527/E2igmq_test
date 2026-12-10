"""
走りの記録(rosbag)を、ロボットコンソールのボタンで始める・止めるノード(#21).

    ros2 run swerve_drive bag_recorder --ros-args -p name:=robot
    (ふつうは起動ファイルが起動する。Pi では robot、./sim.sh では sim)

足回りと同じ機械で動かす(PC で記録すると、Wi-Fi が切れた間のことが抜けるため)。
記録するトピックは bag_record.py の TOPICS(位置・指令・LiDAR・地図・状態・ログ・基板など)。

受け取るもの: /bag_record/command('start' / 'stop'。ロボットコンソールの「⏺ 記録」)
出すもの:     /bag_record/status(今の様子。1 秒ごと。コンソールの道具バーに出す)

パラメータ:
    name        … 記録の名前の先頭(robot / sim)
    bag_dir     … 置くフォルダ(空なら ROBOT_BAG_DIR、なければ ~/ros2_ws/bags)
    keep_bags   … 残す記録の数(20。始めるときに古いものから消す。0 なら消さない)
    max_minutes … これだけ記録したら自動で止める [分](30。止め忘れて SD カードがいっぱいにならないように)
    min_free_mb … ディスクの空きがこれより少なければ、始めない・止める [MB](500)
    scan        … LiDAR の点(/scan)も記録するか(true。いちばん大きいので、重いときは false)
"""

import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from . import bag_record as br

# 様子は、あとから起動したコンソールにもすぐ見えるように、最後の 1 つを残す形で出す
STATUS_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)


class BagRecorder(Node):
    """ros2 bag record を、ボタンで始めて・止めるノード."""

    def __init__(self):
        """パラメータを読み、ボタンの合図を受け取り、様子を出すようにする."""
        super().__init__('bag_recorder')
        p = self.declare_parameter
        name = p('name', 'robot').value
        directory = p('bag_dir', '').value or br.default_dir()
        self.keep = p('keep_bags', 20).value
        self.max_s = p('max_minutes', 30.0).value * 60.0
        self.min_free_mb = p('min_free_mb', 500.0).value
        self.recorder = br.Recorder(directory, name, scan=p('scan', True).value)
        self.status_pub = self.create_publisher(String, br.STATUS_TOPIC, STATUS_QOS)
        self.create_subscription(String, br.COMMAND_TOPIC, self.on_command, 10)
        self.create_timer(1.0, self.tick)
        self.get_logger().info(f'走りの記録は {directory} に残します(コンソールの「⏺ 記録」で始める)')
        self.publish_status()

    def on_command(self, msg):
        """ロボットコンソールのボタンの合図('start' / 'stop')."""
        command = msg.data.strip()
        if command == 'start':
            self.start()
        elif command == 'stop':
            self.stop('ボタン')
        self.publish_status()

    def start(self):
        """空きを確かめて、古い記録を消してから、記録を始める."""
        if self.recorder.recording:
            return
        free = br.free_mb(self.recorder.directory) if self.dir_ready() else None
        if free is not None and free < self.min_free_mb:
            self.recorder.message = f'ディスクの空きが少ないので記録しません(残り {free:.0f} MB)'
            self.get_logger().error(self.recorder.message)
            return
        for removed in br.prune(self.recorder.directory, self.keep - 1):   # 今回の分をあけておく
            self.get_logger().info(f'古い記録を消しました: {removed}')
        if self.recorder.start():
            self.get_logger().info(f'{self.recorder.message}({self.recorder.path})')
        else:
            self.get_logger().error(self.recorder.message)

    def dir_ready(self):
        """記録のフォルダがあるか(なければ作る)。作れなければ False."""
        try:
            os.makedirs(self.recorder.directory, exist_ok=True)
            return True
        except OSError:
            return False

    def stop(self, why):
        """記録を止める合図を送る(終わったら tick で知らせる)."""
        if self.recorder.recording and self.recorder.stop_sent is None:
            self.get_logger().info(f'記録を止めます({why})')
            self.recorder.stop()

    def tick(self):
        """1 秒ごと: 終わったか・長すぎないか・空きが足りるかを見て、様子を出す."""
        rec = self.recorder
        if rec.recording and rec.stop_sent is None:
            if rec.elapsed() > self.max_s:
                self.stop(f'{self.max_s / 60:.0f} 分たったので自動で')
            else:
                free = br.free_mb(rec.directory)
                if free is not None and free < self.min_free_mb:
                    self.stop(f'ディスクの空きが少ない。残り {free:.0f} MB')
        finished = rec.poll()
        if finished is not None:
            size = br.format_size(br.dir_size(finished))
            if rec.message.startswith('記録を止めました'):
                self.get_logger().info(f'{rec.message}({size})')
            else:
                self.get_logger().error(rec.message)
        self.publish_status()

    def publish_status(self):
        """今の様子をコンソールに知らせる."""
        free = br.free_mb(self.recorder.directory)
        self.status_pub.publish(String(data=br.status_json(self.recorder, free=free)))

    def close(self):
        """記録中なら、最後まで書いてから止める(ノードを終わるとき)."""
        finished = self.recorder.finish()
        if finished is not None:
            print(f'[bag_recorder] {self.recorder.message}', flush=True)


def main():
    """ノードを起動する(ros2 run swerve_drive bag_recorder)."""
    rclpy.init()
    node = BagRecorder()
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
