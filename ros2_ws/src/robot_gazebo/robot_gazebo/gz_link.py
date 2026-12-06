"""
Gazebo と、今までのシミュレーション(sim_world_node・シミュレーター)をつなぐノード.

    ros2 run robot_gazebo gz_link     (ふつうは gazebo.launch.py が起動する)

Gazebo とのやり取りは ros_gz_bridge(トピック)と、gz service のコマンド(置き直し・障害物)。

受け取るもの → すること:
    odom              … 足回りが「こう動いた」という速さ(twist)に、滑り・向きのずれ(/sim/faults)を
                        足して、Gazebo のロボットに送る(/model/robot/cmd_vel)。
                        今までの sim_world_node がオドメトリから本当の位置を進めていたのと同じ考え方
    /model/robot/odometry … Gazebo の本当の位置 → /sim/gz_truth(sim_world_node が本当の位置にする)
    /gz/scan          … Gazebo の LiDAR → 時刻を今にして /scan(frame laser)。lidar_noise も足す
    /sim/teleport     … Gazebo のロボットを置き直す(gz service .../set_pose)
    /sim/obstacles    … シミュレーターで置いた障害物を、Gazebo に円柱で出す・消す

Gazebo は自分の時計(シミュレーションの時刻)を使うが、ほかのノードはふつうの時計なので、
届いたものは時刻を今に付け直して出す(use_sim_time は使わない)。
base_link → laser の TF(LiDAR の取り付け位置)も、このノードが出す(fake_lidar の代わり)。

パラメータ:
    world / robot … Gazebo の世界とロボットの名前(field / robot)
    laser_x / laser_y / laser_yaw_deg … LiDAR の取り付け位置(fake_lidar と同じ)
    timeout_s … odom がこれだけ来なければ、Gazebo のロボットを止める(0.5)
"""

import json
import math
import random
import subprocess

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

from . import gz_commands as gc
from . import sdf

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_of(q):
    """クォータニオン q から向き(yaw)[rad] を求める."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GzLink(Node):
    """Gazebo と今までのシミュレーションをつなぐノード(くわしくはファイルの先頭の説明)."""

    def __init__(self):
        """パラメータを読み、トピック・タイマー・LiDAR の取り付け位置の TF を用意する."""
        super().__init__('gz_link')
        p = self.declare_parameter
        self.world = p('world', sdf.WORLD).value
        self.robot = p('robot', sdf.ROBOT).value
        self.laser = (p('laser_x', 0.0).value, p('laser_y', 0.0).value,
                      math.radians(p('laser_yaw_deg', 0.0).value))
        self.frame = p('frame_id', 'laser').value
        self.timeout_s = p('timeout_s', 0.5).value
        self.faults = {'slip': 0.0, 'drift_deg_s': 0.0, 'lidar_noise': None}
        self.obstacles = []         # Gazebo に出している障害物の名前
        self.obstacle_serial = 0
        self.last_odom = None
        self.procs = []             # 呼んだ gz service(終わったら片付ける)

        self.cmd_pub = self.create_publisher(Twist, f'/model/{self.robot}/cmd_vel', 10)
        self.truth_pub = self.create_publisher(PoseStamped, '/sim/gz_truth', 10)
        self.scan_pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 20)
        self.create_subscription(Odometry, f'/model/{self.robot}/odometry', self.on_gz_pose, 20)
        self.create_subscription(LaserScan, '/gz/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/sim/teleport', self.on_teleport, 10)
        self.create_subscription(String, '/sim/faults', self.on_faults, LATCHED)
        self.create_subscription(String, '/sim/obstacles', self.on_obstacles, LATCHED)
        self.create_timer(0.1, self.watchdog)

        self.tf_static = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'base_link', self.frame
        t.transform.translation.x, t.transform.translation.y = self.laser[0], self.laser[1]
        t.transform.rotation.z = math.sin(self.laser[2] / 2)
        t.transform.rotation.w = math.cos(self.laser[2] / 2)
        self.tf_static.sendTransform(t)
        self.get_logger().info(f'Gazebo の世界 {self.world} のロボット {self.robot} とつなぎます')

    def seconds(self):
        """今の時刻 [s]."""
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- 足回り → Gazebo ----

    def on_odom(self, msg):
        """足回りの速さに滑り・ずれを足して、Gazebo のロボットに送る."""
        tw = msg.twist.twist
        vx, vy, wz = gc.body_command(tw.linear.x, tw.linear.y, tw.angular.z,
                                     self.faults['slip'],
                                     math.radians(self.faults['drift_deg_s']))
        self.send_cmd(vx, vy, wz)
        self.last_odom = self.seconds()

    def send_cmd(self, vx, vy, wz):
        """Gazebo のロボットに速さ (vx, vy, wz) を送る."""
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = float(vx), float(vy), float(wz)
        self.cmd_pub.publish(cmd)

    def watchdog(self):
        """足回りの odom が途切れたら、Gazebo のロボットを止める。終わった gz service も片付ける."""
        self.procs = [proc for proc in self.procs if proc.poll() is None]
        if self.last_odom is not None and self.seconds() - self.last_odom > self.timeout_s:
            self.send_cmd(0.0, 0.0, 0.0)
            self.last_odom = None

    # ---- Gazebo → ROS ----

    def on_gz_pose(self, msg):
        """Gazebo の本当の位置を /sim/gz_truth に出す(時刻は今に付け直す)."""
        out = PoseStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = yaw_of(q)
        out.pose.position.x, out.pose.position.y = p.x, p.y
        out.pose.orientation.z, out.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.truth_pub.publish(out)

    def on_scan(self, msg):
        """Gazebo の LiDAR を /scan に出す(時刻と frame を付け直し、ばらつきを足す)."""
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        noise = self.faults.get('lidar_noise')
        if noise:       # シミュレーターの「LiDAR のばらつき」(Gazebo のばらつき 1 cm に足す)
            msg.ranges = [r + random.gauss(0.0, noise) if math.isfinite(r) else r
                          for r in msg.ranges]
        self.scan_pub.publish(msg)

    # ---- シミュレーターから ----

    def on_faults(self, msg):
        """わざと故障させる設定(滑り・ずれ・LiDAR のばらつき)を覚えておく."""
        try:
            data = json.loads(msg.data)
            noise = data.get('lidar_noise')
            self.faults = {'slip': float(data.get('slip', 0.0)),
                           'drift_deg_s': float(data.get('drift_deg_s', 0.0)),
                           'lidar_noise': None if noise is None else max(0.0, float(noise) - 0.01)}
        except (ValueError, TypeError, AttributeError):
            self.faults = {'slip': 0.0, 'drift_deg_s': 0.0, 'lidar_noise': None}

    def on_teleport(self, msg):
        """ロボットを止めて、Gazebo の中で置き直す."""
        p = msg.pose
        self.send_cmd(0.0, 0.0, 0.0)
        self.gz_service('set_pose', 'gz.msgs.Pose',
                        gc.pose_request(self.robot, p.position.x, p.position.y,
                                        yaw_of(p.orientation)))

    def on_obstacles(self, msg):
        """Gazebo の障害物を全部消して、シミュレーターの一覧どおりに円柱を出し直す."""
        try:
            circles = [(float(c[0]), float(c[1]), float(c[2])) for c in json.loads(msg.data)]
        except (ValueError, TypeError, IndexError):
            return
        for name in self.obstacles:
            self.gz_service('remove', 'gz.msgs.Entity', gc.remove_request(name))
        self.obstacles = []
        for x, y, r in circles:
            self.obstacle_serial += 1           # 消すのが間に合わなくても、名前がぶつからないように
            name = f'obstacle_{self.obstacle_serial}'
            self.gz_service('create', 'gz.msgs.EntityFactory', gc.create_request(name, x, y, r))
            self.obstacles.append(name)

    def gz_service(self, service, reqtype, request):
        """Gazebo のサービスを、待たずに呼ぶ(gz service。答えは捨てる)."""
        try:
            self.procs.append(subprocess.Popen(
                gc.gz_service_command(self.world, service, reqtype, request),
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        except OSError as e:
            self.get_logger().error(f'gz service を呼べませんでした({e})。Gazebo が入っていますか')


def main():
    """ノードを起動する."""
    rclpy.init()
    node = GzLink()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
