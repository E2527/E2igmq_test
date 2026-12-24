"""
ゲームパッドの左スティックと十字キーで、ロボットを動かすだけの小さいノード.

    joy(sensor_msgs/Joy)→ stm<ID>/command [向き rad, タイヤの速さ rad/s]

    倒した方向に進む。真横(左右から 20° 以内)に倒すと、その場で回る(左 = 左回り、右 = 右回り)
    十字キーの左右で、前を向いたまま真横に進む(カニ歩き。スティックの半分の速さ)
    倒すほど速い。離すと、すぐ力を抜いて止まる

自分の位置を求めることと、自動操縦はしない(それは swerve_node。同時に動かさない)。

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
from .kinematics import Module, SwerveKinematics
from .stick import crab_direction, StickDrive


class StickDriveNode(Node):
    """左スティックと十字キーを、モジュールごとの向きとタイヤの速さにして送るノード."""

    def __init__(self):
        """パラメータを読み、トピックとタイマーを用意する."""
        super().__init__('stick_drive')
        p = self.declare_parameter
        # モジュールの ID と位置(起動ファイルが swerve.yaml の値を渡す)
        ids = list(p('device_ids', [1, 2, 3]).value)
        xs = p('module_x', [0.152, -0.076, -0.076]).value
        ys = p('module_y', [0.0, 0.109, -0.109]).value
        if not len(ids) == len(xs) == len(ys):
            raise ValueError('device_ids / module_x / module_y の数をそろえてください')
        self.axis_forward = p('axis_forward', 1).value      # 左スティック 上下(上が +)
        self.axis_left = p('axis_left', 0).value            # 左スティック 左右(左が +)
        # いっぱいに倒したときのタイヤの速さ。ENCODER=0 は出力 30 % までで、タイヤは約 12 rad/s が限界。
        # 向きを変える分を残して、少し小さくしてある(10 rad/s = 約 0.28 m/s)
        kinematics = SwerveKinematics([Module(f'stm{i}', x, y) for i, x, y in zip(ids, xs, ys)],
                                      wheel_radius=p('wheel_radius', 0.0275).value,
                                      max_wheel_speed=p('max_wheel_speed', 10.0).value)
        self.drive = StickDrive(kinematics, deadzone=p('deadzone', 0.15).value,
                                timeout_s=p('joy_timeout_s', 0.5).value)
        self.motion = '止まっています'
        self.ids = ids
        self.pubs = [self.create_publisher(Float32MultiArray, f'stm{i}/command', 10) for i in ids]
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        self.create_subscription(Bool, robot_status.STOP_TOPIC, self.on_stop,
                                 robot_status.STOP_QOS)
        self.create_timer(0.02, self.update)
        self.get_logger().info(f'左スティックと十字キーで stm{ids} を動かします。離すと止まります')

    def on_joy(self, msg):
        """スティックと十字キーの値を覚えておく(軸の番号が合わないゲームパッドなら知らせる)."""
        if max(self.axis_forward, self.axis_left) >= len(msg.axes):
            self.get_logger().error(f'スティックの軸が足りません({len(msg.axes)} 個)。'
                                    'axis_forward / axis_left を合わせてください',
                                    throttle_duration_sec=5.0)
            return
        self.drive.on_stick(msg.axes[self.axis_forward], msg.axes[self.axis_left],
                            time.monotonic(), crab_direction(msg.axes, msg.buttons))

    def on_stop(self, msg):
        """ロボットコンソールの停止ボタン."""
        self.drive.stopped = msg.data

    def update(self):
        """20 ms ごとに、全部のモジュールへ指令を送る(止まるときは空 = STM32 が力を抜く)."""
        commands = self.drive.command(time.monotonic())
        motion = '止まっています'
        if commands is not None:
            motion = ('回っています' if self.drive.turning else
                      'カニ歩きしています' if self.drive.crab else '進んでいます')
        if motion != self.motion:
            self.motion = motion
            self.get_logger().info(motion)
        if commands is not None:
            self.get_logger().info('、'.join(
                f'stm{i} 向き {math.degrees(c.angle):+.0f}° タイヤ {c.wheel_speed:+.1f} rad/s'
                for i, c in zip(self.ids, commands)), throttle_duration_sec=0.5)
        for i, pub in enumerate(self.pubs):
            data = [] if commands is None else [commands[i].angle, commands[i].wheel_speed]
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
