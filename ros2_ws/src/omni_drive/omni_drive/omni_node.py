"""
オムニホイールの足回りを動かすノード.

    /cmd_vel (geometry_msgs/Twist)      … ロボット全体の目標速度。キーボード・ゲームパッド・Nav2 で同じ
          │                               linear.x 前 [m/s]、linear.y 左 [m/s]、angular.z 回転 [rad/s]
          ▼
    【このノード】逆運動学(kinematics.py)
          │
          ▼
    stm<ID>/command (Float32MultiArray) … [モーター1 の目標速度, モーター2 の目標速度] [rad/s]
          │  STM32 1 枚でホイール 2 個(モーター 2 個の速度制御。ファームウェアは APP なしの通常版)
          │  stm_bridge が CAN / USB シリアルで送る(sim のときは fake_wheels)
          ▼
    stm<ID>/state   (Float32MultiArray) … [モーター1 の実際の速度, モーター2 の実際の速度]
          │
          ▼
    【このノード】順運動学 → /odom と TF(odom → base_link)、/omni/markers(rviz2 の矢印)

どのホイールがどの基板のどのモーターかは、config/omni.yaml の device_ids と channels で決める。
"""

import math
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray
from swerve_drive import drive_guard, live_params, robot_status
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .kinematics import integrate_pose, OmniKinematics, Wheel

# /odom の速さのばらつき(標準偏差)。前後・左右 [m/s] と、回る速さ [rad/s]
ODOM_SPEED_STD = 0.05
ODOM_TURN_STD = 0.2


class OmniNode(Node):
    """オムニの足回り: cmd_vel → 各車輪の速さ、STM32 の状態 → オドメトリ."""

    def __init__(self):
        """パラメータ(車輪の位置・向き・基板とチャンネル)を読み、トピックとタイマーを用意する."""
        super().__init__('omni_drive')
        p = self.declare_parameter
        names = list(p('wheel_names', ['front_left', 'front_right', 'rear_left',
                                       'rear_right']).value)
        xs = list(p('wheel_x', [0.25, 0.25, -0.25, -0.25]).value)
        ys = list(p('wheel_y', [0.25, -0.25, 0.25, -0.25]).value)
        dirs = list(p('wheel_direction_deg', [135.0, 45.0, -135.0, -45.0]).value)
        ids = list(p('device_ids', [1, 1, 2, 2]).value)
        channels = list(p('channels', [1, 2, 1, 2]).value)
        signs = list(p('wheel_sign', [1, 1, 1, 1]).value)
        if not len(names) == len(xs) == len(ys) == len(dirs) == len(ids) == len(channels) \
                == len(signs):
            raise ValueError('wheel_names / wheel_x / wheel_y / wheel_direction_deg / '
                             'device_ids / channels / wheel_sign の数をそろえてください')
        if any(c not in (1, 2) for c in channels):
            raise ValueError('channels は 1(モーター1)か 2(モーター2)にしてください')
        if len(set(zip(ids, channels))) != len(ids):
            raise ValueError('同じ基板の同じモーターに、2 個のホイールが割り当てられています')
        self.kinematics = OmniKinematics(
            [Wheel(n, x, y, math.radians(d)) for n, x, y, d in zip(names, xs, ys, dirs)],
            wheel_radius=p('wheel_radius', 0.05).value,
            max_wheel_speed=p('max_wheel_speed', 25.0).value)
        self.wheel_ids = ids
        self.wheel_slots = [c - 1 for c in channels]    # 0 = モーター1、1 = モーター2
        self.wheel_signs = [1.0 if s >= 0 else -1.0 for s in signs]
        self.cmd_timeout_s = p('cmd_timeout_s', 0.5).value
        self.state_timeout_s = p('state_timeout_s', 0.5).value
        # どれかの STM32 から状態が届かなくなったら、全部を止める(swerve_drive の drive_guard.py)
        self.stop_when_lost = p('stop_when_lost', True).value
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_link').value
        self.publish_tf = p('publish_tf', True).value
        # ロボットコンソールの「設定」タブから、動いている途中で変えられる設定
        kin = self.kinematics
        count = len(self.wheel_signs)
        live_params.attach(self, {
            'max_wheel_speed': (live_params.positive,
                                lambda v: setattr(kin, 'max_wheel_speed', v)),
            'wheel_radius': (live_params.positive, lambda v: setattr(kin, 'wheel_radius', v)),
            'wheel_sign': (lambda v: live_params.signs(v) or (
                None if len(v) == count else f'{count} 個にしてください'),
                lambda v: setattr(self, 'wheel_signs', [float(s) for s in v])),
            'cmd_timeout_s': (live_params.positive, lambda v: setattr(self, 'cmd_timeout_s', v)),
            'state_timeout_s': (live_params.positive,
                                lambda v: setattr(self, 'state_timeout_s', v)),
            'stop_when_lost': (live_params.any_value,
                               lambda v: setattr(self, 'stop_when_lost', bool(v))),
        })
        rate_hz = p('rate_hz', 50.0).value
        # rviz2 とコンソールの矢印(markers)を出す回数。見るためだけなので、指令の 50 Hz より少なくてよい。
        # 50 Hz で出すと、矢印のメッセージを作る・Wi-Fi で送る・コンソールで読むのが重かった
        self.marker_period_s = 1.0 / max(1.0, p('marker_rate_hz', 10.0).value)
        self.marker_time = 0.0

        self.boards = sorted(set(ids))
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_time = None
        self.states = dict.fromkeys(self.boards)    # 基板ごとの (受け取った時刻, [速度 2 個])
        self.pose = [0.0, 0.0, 0.0]
        self.last_update = time.monotonic()

        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.stopped = False        # 停止ボタン(/drive_stop)が押されている間は true
        self.create_subscription(Bool, robot_status.STOP_TOPIC, self.on_stop,
                                 robot_status.STOP_QOS)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_timer(1.0, self.publish_diagnostics)
        self.cmd_pubs = {}
        for board in self.boards:
            self.cmd_pubs[board] = self.create_publisher(
                Float32MultiArray, f'stm{board}/command', 10)
            self.create_subscription(
                Float32MultiArray, f'stm{board}/state',
                lambda msg, b=board: self.on_state(b, msg), 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'omni/markers', 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.create_timer(1.0 / rate_hz, self.update)
        self.create_timer(5.0, self.check_states)
        layout = ', '.join(f'{n}=stm{i}/{c}' for n, i, c in zip(names, ids, channels))
        self.get_logger().info(f'ホイール {layout}、タイヤ半径 {self.kinematics.wheel_radius} m')

    # ---- 受け取る ----

    def on_cmd_vel(self, msg):
        """速度の指令を覚えておく(NaN・inf は捨てる)."""
        values = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(math.isfinite(v) for v in values):
            self.get_logger().error(f'cmd_vel に NaN か inf が入っているので無視します: {values}',
                                    throttle_duration_sec=1.0)
            return
        self.cmd = values
        self.cmd_time = time.monotonic()

    def on_state(self, board, msg):
        """基板から届いた状態 [モーター 1 の速さ, モーター 2 の速さ] を覚えておく."""
        if len(msg.data) < 2 or not all(math.isfinite(v) for v in msg.data[:2]):
            self.get_logger().warn(f'stm{board}/state を無視します: {list(msg.data)}',
                                   throttle_duration_sec=1.0)
            return
        self.states[board] = (time.monotonic(), [float(msg.data[0]), float(msg.data[1])])

    def wheel_speeds(self, now):
        """全部の基板から最新の状態が届いていれば、ホイールごとの速さを返す。なければ None."""
        if any(s is None or now - s[0] > self.state_timeout_s for s in self.states.values()):
            return None
        return [self.states[b][1][slot] * sign
                for b, slot, sign in zip(self.wheel_ids, self.wheel_slots, self.wheel_signs)]

    def on_stop(self, msg):
        """停止ボタン(/stop)の状態を覚えておく."""
        if msg.data != self.stopped:
            self.get_logger().warn('停止ボタンが押されました。止まります' if msg.data
                                   else '停止ボタンが解除されました')
        self.stopped = msg.data

    def publish_diagnostics(self):
        """指令とSTM32の状態を /diagnostics に出す(1 秒ごと)."""
        now = time.monotonic()
        st = robot_status
        # stopped は、コンソールが「停止中か」を知るための値(true / false)
        stopped = 'true' if self.stopped else 'false'
        if self.stopped:
            cmd = st.make_status('omni_drive: 指令', st.WARN, '停止ボタンで止めています',
                                 stopped=stopped)
        elif self.cmd_time is not None and now - self.cmd_time <= self.cmd_timeout_s:
            vx, vy, omega = self.cmd
            cmd = st.make_status('omni_drive: 指令', st.OK, '/cmd_vel が届いています',
                                 前後=f'{vx:+.2f} m/s', 左右=f'{vy:+.2f} m/s',
                                 回転=f'{omega:+.2f} rad/s', stopped=stopped)
        else:
            cmd = st.make_status('omni_drive: 指令', st.OK, '指令なし(止まっています)',
                                 stopped=stopped)
        late = self.late_devices(now)
        if late:
            parts = st.make_status('omni_drive: STM32', st.ERROR,
                                   f'{", ".join(late)} の状態が届いていません'
                                   + ('(全部止めています)' if self.stop_when_lost else ''))
        else:
            parts = st.make_status('omni_drive: STM32', st.OK, '全部の状態が届いています')
        msg = DiagnosticArray(status=[cmd, parts])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.diag_pub.publish(msg)

    # ---- 周期処理 ----

    def update(self):
        """タイマーで毎回: 指令 → 各基板への指令を送り、届いた車輪の速さからオドメトリを進める."""
        now = time.monotonic()
        dt = now - self.last_update
        self.last_update = now

        # 1. 指令: 停止ボタン・cmd_vel が途切れた・どれかの基板の状態が届かないときは止まる
        (vx, vy, omega), reason = drive_guard.command_to_send(
            self.cmd, self.cmd_time, now, self.cmd_timeout_s, self.stopped,
            self.late_devices(now), self.stop_when_lost)
        if drive_guard.lost_stop(reason) and self.cmd != drive_guard.STOP:
            self.get_logger().error(f'{reason}ので、全部のホイールを止めています',
                                    throttle_duration_sec=2.0)
        targets = self.kinematics.inverse(vx, vy, omega)
        per_board = {b: [0.0, 0.0] for b in self.boards}    # 使っていないモーターは 0
        for board, slot, sign, speed in zip(self.wheel_ids, self.wheel_slots, self.wheel_signs,
                                            targets):
            per_board[board][slot] = speed * sign
        for board, values in per_board.items():
            self.cmd_pubs[board].publish(Float32MultiArray(data=values))

        # 2. オドメトリ: 全部の基板の状態がそろっているときだけ進める
        measured = self.wheel_speeds(now)
        if measured is not None:
            body = self.kinematics.forward(measured)
            self.pose = list(integrate_pose(*self.pose, *body, dt))
            self.publish_odometry(body)
        if now - self.marker_time >= self.marker_period_s:
            self.marker_time = now
            self.publish_markers(targets, measured)

    def late_devices(self, now):
        """状態がしばらく届いていない基板の名前の一覧."""
        return [f'stm{b}' for b, s in self.states.items()
                if s is None or now - s[0] > self.state_timeout_s]

    def check_states(self):
        """状態が届いていない基板があれば、ログで知らせる."""
        late = self.late_devices(time.monotonic())
        if late:
            self.get_logger().warn(
                f'{", ".join(late)} から状態が届いていません(オドメトリと足回りは止まっています)。'
                'stm_bridge か fake_wheels が起動しているか確認してください')

    # ---- 送る ----

    def publish_odometry(self, body):
        """今の位置と速さを /odom と TF(odom → base_link)で出す."""
        x, y, yaw = self.pose
        stamp = self.get_clock().now().to_msg()
        qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = body
        # 速さのばらつき(robot_localization で IMU と合わせるとき、どちらをどれだけ信じるかに使う。
        # 回る速さはタイヤが滑るとずれやすいので大きめ = IMU の方を信じる)
        odom.twist.covariance[0] = odom.twist.covariance[7] = ODOM_SPEED_STD ** 2
        odom.twist.covariance[35] = ODOM_TURN_STD ** 2
        self.odom_pub.publish(odom)

        if self.tf is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf.sendTransform(t)

    def publish_markers(self, targets, measured):
        """各ホイールの位置に、目標(赤)と実際(緑)の、床を押す向きと速さの矢印を出す."""
        markers = MarkerArray()
        for i, (wheel, target) in enumerate(zip(self.kinematics.wheels, targets)):
            markers.markers.append(self.arrow(i * 2, wheel, target, (1.0, 0.2, 0.2, 0.6)))
            if measured is not None:
                markers.markers.append(self.arrow(i * 2 + 1, wheel, measured[i],
                                                  (0.2, 1.0, 0.2, 1.0)))
        self.marker_pub.publish(markers)

    def arrow(self, marker_id, wheel, speed, rgba):
        """rviz2 に出す車輪の矢印(向き = 進む向き、長さ = 速さ)を 1 本作る."""
        m = Marker()
        m.header.frame_id = self.base_frame
        m.ns = 'wheels'
        m.id = marker_id
        m.type = Marker.ARROW
        m.pose.position.x = wheel.x
        m.pose.position.y = wheel.y
        heading = wheel.direction if speed >= 0.0 else wheel.direction + math.pi
        m.pose.orientation.z = math.sin(heading / 2.0)
        m.pose.orientation.w = math.cos(heading / 2.0)
        m.scale.x = 0.02 + 0.2 * min(1.0, abs(speed) / self.kinematics.max_wheel_speed)
        m.scale.y = m.scale.z = 0.03
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        m.lifetime.nanosec = 500_000_000    # 届かなくなったら 0.5 秒で消す
        return m


def main():
    """ノードを起動する(ros2 run omni_drive omni_node)."""
    rclpy.init()
    node = OmniNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
