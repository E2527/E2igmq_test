"""
シミュレーション用の IMU のノード(実機の IMU の代わり).

シミュレーションの本当の位置(/sim/truth。sim_world_node が出す)の向きの変わり方から、
ジャイロの回る速さを計算して /imu(sensor_msgs/Imu)に出す。タイヤが滑っても、IMU は本当の回り方を測る。

    ros2 run field_map fake_imu

起動ファイルでは ./sim.sh imu のときだけ起動する(robot_nav の imu.launch.py が、オドメトリと合わせる)。
出すのは回る速さ(angular_velocity.z)だけ。向き(orientation)と加速度は「なし」(共分散の先頭を -1)にする。

パラメータ:
    frame_id   … IMU の座標(base_link。ロボットの中心に、前を向けて付けたことにする)
    noise_std  … 回る速さのばらつき [rad/s](0.01)
    bias_deg_s … ジャイロのずれ(止まっていても回っていると言う量)[度/s](0。本物は少しある)
"""

import math
import random

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu

from . import imu_sim
from .fast_spin import spin


def yaw_of(q):
    """クォータニオン q から向き(yaw)[rad] を求める."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class FakeImu(Node):
    """IMU の代わり(シミュレーション): 本当の位置(/sim/truth)の向きの変化から、ジャイロの値を作る."""

    def __init__(self):
        """パラメータ(ばらつき・ずれ)を読み、トピックを用意する."""
        super().__init__('fake_imu')
        p = self.declare_parameter
        self.frame = p('frame_id', 'base_link').value
        self.noise = max(0.0, p('noise_std', 0.01).value)
        self.bias = math.radians(p('bias_deg_s', 0.0).value)
        self.gyro = imu_sim.GyroSim()
        self.pub = self.create_publisher(Imu, 'imu', 20)
        self.create_subscription(PoseStamped, '/sim/truth', self.on_truth, 20)

    def on_truth(self, msg):
        """本当の位置が届くたびに、回る速さを求めて /imu に出す(ばらつき・ずれも足す)."""
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose = msg.pose
        rate = self.gyro.update(t, pose.position.x, pose.position.y, yaw_of(pose.orientation))
        if rate is None:
            return
        imu = Imu()
        imu.header.stamp = msg.header.stamp
        imu.header.frame_id = self.frame
        imu.angular_velocity.z = rate + self.bias + (random.gauss(0.0, self.noise)
                                                     if self.noise > 0 else 0.0)
        var = max(self.noise, 0.005) ** 2
        imu.angular_velocity_covariance[0] = imu.angular_velocity_covariance[4] = var
        imu.angular_velocity_covariance[8] = var
        imu.orientation_covariance[0] = -1.0          # 向きは出さない
        imu.linear_acceleration_covariance[0] = -1.0  # 加速度も出さない
        self.pub.publish(imu)


def main():
    """ノードを起動する."""
    rclpy.init()
    node = FakeImu()
    try:
        spin(node)      # 軽い待ち受け(シミュレーション用のノードだけ。fast_spin.py)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
