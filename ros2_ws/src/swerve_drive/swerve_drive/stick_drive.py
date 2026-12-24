"""
ゲームパッドの左スティックを倒した方向に、ロボットを動かすだけの小さいノード.

    joy(sensor_msgs/Joy)→ stm<ID>/command [向き rad, タイヤの速さ rad/s](全部のモジュールに同じ値)

全部のモジュールを、倒した方向に向けてタイヤを回す。倒すほど速い。離すと、すぐ力を抜いて止まる。
その場で回ること、自分の位置を求めること、自動操縦はしない(それは swerve_node。同時に動かさない)。

STM32 から届く状態は使わない。エンコーダを使わないファームウェア(make ENCODER=0)でも動くが、
向きは見込みなので、走るほど本当の向きとずれる(手で前に向けて、STM32 をリセットすると直る)。

    ros2 launch swerve_drive stick.launch.py sim:=true      … 実機なしで試す(ホストからは ./stick.sh sim)
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Float32MultiArray

from . import robot_status
from .stick import StickDrive


class StickDriveNode(Node):
    """左スティックの向きを、そのまま全部のモジュールの向きにするノード."""

    def __init__(self):
        """パラメータを読み、トピックとタイマーを用意する."""
        super().__init__('stick_drive')
        p = self.declare_parameter
        ids = list(p('device_ids', [1, 2, 3]).value)
        self.axis_forward = p('axis_forward', 1).value      # 左スティック 上下(上が +)
        self.axis_left = p('axis_left', 0).value            # 左スティック 左右(左が +)
        # いっぱいに倒したときのタイヤの速さ。ENCODER=0 は出力 30 % までで、タイヤは約 12 rad/s が限界。
        # 向きを変える分を残して、少し小さくしてある(10 rad/s = 約 0.28 m/s)
        self.drive = StickDrive(max_wheel_speed=p('max_wheel_speed', 10.0).value,
                                deadzone=p('deadzone', 0.15).value,
                                timeout_s=p('joy_timeout_s', 0.5).value)
        self.moving = False
        self.pubs = [self.create_publisher(Float32MultiArray, f'stm{i}/command', 10) for i in ids]
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        self.create_subscription(Bool, robot_status.STOP_TOPIC, self.on_stop,
                                 robot_status.STOP_QOS)
        self.create_timer(0.02, self.update)
        self.get_logger().info(f'左スティックで stm{ids} を動かします。離すと止まります')

    def on_joy(self, msg):
        """スティックの値を覚えておく(軸の番号が合わないゲームパッドなら知らせる)."""
        if max(self.axis_forward, self.axis_left) >= len(msg.axes):
            self.get_logger().error(f'スティックの軸が足りません({len(msg.axes)} 個)。'
                                    'axis_forward / axis_left を合わせてください',
                                    throttle_duration_sec=5.0)
            return
        self.drive.on_stick(msg.axes[self.axis_forward], msg.axes[self.axis_left],
                            time.monotonic())

    def on_stop(self, msg):
        """ロボットコンソールの停止ボタン."""
        self.drive.stopped = msg.data

    def update(self):
        """20 ms ごとに、全部のモジュールへ指令を送る(止まるときは空 = STM32 が力を抜く)."""
        command = self.drive.command(time.monotonic())
        if (command is not None) != self.moving:
            self.moving = command is not None
            self.get_logger().info('動きます' if self.moving else '止まります')
        if command is not None:
            self.get_logger().info(f'車輪の向き {math.degrees(command[0]):+.0f}°、'
                                   f'タイヤ {command[1]:+.1f} rad/s', throttle_duration_sec=0.5)
        data = [float(v) for v in command or ()]
        for pub in self.pubs:
            pub.publish(Float32MultiArray(data=data))


def main():
    """ノードを起動する(ros2 run swerve_drive stick_drive)."""
    rclpy.init()
    node = StickDriveNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
