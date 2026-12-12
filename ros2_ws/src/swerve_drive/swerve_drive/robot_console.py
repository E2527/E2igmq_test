"""
ロボットコンソール: 操縦・速さ・状態・停止を 1 つにまとめたウィンドウ(PC で動く).

    ┌ [■ 停止] 状態 ● すべて OK │ 足回り スワーブ │ 軌跡を消す ──────────┐
    │                                     │ [操縦] [ロボット] [状態]  │
    │          軌跡(地図)               │  速さ(指令と実際)        │
    │   ロボットの位置・向き・走った跡    │  WASD のキー              │
    │                                     │                          │
    ├ x +0.00 m  y +0.00 m  向き +0°  速さ 0.00 m/s ─────────────────┤
    (フィールドエディタ・設定画面と同じ、道具バー + 中央の図 + 右の欄 の並び)

    操縦 … W / S 前後、A / D 左右、Q / E 回転、Shift で速く。押している間だけ cmd_vel_teleop を出す
           (足回りの cmd_vel_mux が、自動操縦より優先して /cmd_vel にまとめる)。
           ほかのウィンドウに移ると、押していないことにして止まる
    停止 … 停止ボタン、Esc、スペースキー。/drive_stop に true を出し、足回りは /cmd_vel を無視して止まる。
           「再開」を押すまで止まったまま。自動操縦の途中なら、自動操縦もやめる
    自動操縦 … 「自動操縦」タブで地図をクリックすると、Nav2 にゴールを送る(navigate_to_pose)。
           探した道(/plan)を地図に表示する。手で操縦するキーを押すと、自動操縦をやめる

停止ボタンはソフトウェアの停止。**本物の非常停止スイッチ(モーターの電源を切るもの)は、必ず別に付けること。**

見るだけのトピック: /cmd_vel、/odom、swerve/markers、omni/markers、/diagnostics、
                   /map(地図)、/scan(LiDAR)、TF(map → odom、base_link → LiDAR)、
                   /plan(自動操縦の道)、cmd_vel_mux/active(どの指令を通しているか)
出すもの: cmd_vel_teleop、/drive_stop、/initialpose(「位置を合わせる」)、navigate_to_pose のゴール
(スワーブでもオムニでも、シミュレーションでも実機でも使える。地図や LiDAR がなければ、その表示が出ないだけ)

    ros2 run swerve_drive robot_console

ファイルの分担:
    console_state.py   … 表示するデータ(ROS にも画面にも依存しない。テストあり)
    console_theme.py   … 色とフォント
    console_widgets.py … 各部品の絵(軌跡、ロボット、速さ、キー、状態)
    robot_console.py   … ROS とのやり取りと、ウィンドウ(このファイル)
"""

import json
import math
import re
import signal
import sys
import threading
import time
import traceback

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from PyQt5.QtCore import QEvent, Qt, QTimer
from PyQt5.QtWidgets import (QAction, QApplication, QButtonGroup, QComboBox, QGroupBox,
                             QHBoxLayout, QLabel, QMainWindow, QPushButton, QRadioButton,
                             QScrollArea, QTabWidget, QToolBar, QToolButton, QVBoxLayout,
                             QWidget)
from rcl_interfaces.msg import Log
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import Bool, Float32MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

from . import bag_record
from . import battery
from . import console_match
from . import console_settings
from . import console_state as cs
from . import console_theme as th
from . import console_tuning
from . import console_widgets as widgets
from . import robot_config
from . import robot_status
from . import routes
from .reach import CUT, ReachMap, STUCK
from .teleop_keys import KEY_DIRECTIONS, twist_from_keys

QT_KEYS = {Qt.Key_W: 'w', Qt.Key_A: 'a', Qt.Key_S: 's', Qt.Key_D: 'd', Qt.Key_Q: 'q',
           Qt.Key_E: 'e', Qt.Key_Shift: 'shift'}


STM_TOPIC = re.compile(r'^/stm(\d+)/(command|state)$')
MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
# odometry/filtered(IMU と合わせたオドメトリ)がこれより新しければ、/odom の代わりに使う [s]
FILTERED_FRESH_S = 0.5


def nav_robot_radius(default=0.35):
    """自動操縦の設定(robot_nav の config/nav2_params.yaml)の、ロボットの半径 [m]."""
    try:
        import os

        from ament_index_python.packages import get_package_share_directory
        import yaml
        path = os.path.join(get_package_share_directory('robot_nav'), 'config',
                            'nav2_params.yaml')
        with open(path, encoding='utf-8') as f:
            doc = yaml.safe_load(f)
        return float(doc['global_costmap']['global_costmap']['ros__parameters']['robot_radius'])
    except Exception:       # robot_nav がない(Pi など)、書き方がちがう
        return default


def quaternion_z_w(yaw):
    """水平面の向き [rad] → クォータニオンの (z, w)."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def yaw_of(orientation):
    """水平面で回っているだけの向き(クォータニオン)から、角度 [rad] を求める."""
    return 2.0 * math.atan2(orientation.z, orientation.w)


def pose_text(pose):
    """位置 (x, y, 向き rad) をログ用の短い文にする(例: (1.20, -0.50, 90°))."""
    if pose is None:
        return '(不明)'
    x, y, yaw = pose[0], pose[1], pose[2] if len(pose) > 2 else 0.0
    return f'({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)'


class ConsoleNode(Node):
    """ROS とのやり取り。受け取ったものは ConsoleState に入れる."""

    def __init__(self):
        """パラメータを読み、トピック・サービス・自動操縦(Nav2)の口・タイマーを用意する."""
        super().__init__('robot_console')
        p = self.declare_parameter
        self.linear_speed = p('linear_speed', 0.5).value        # WASD の速さ [m/s]
        self.angular_speed = p('angular_speed', 1.5).value      # Q / E の速さ [rad/s]
        self.turbo_scale = p('turbo_scale', 2.0).value          # Shift で何倍にするか
        self.rate_hz = p('rate_hz', 20.0).value                 # /cmd_vel を出す回数 [回/秒]
        # 画面を描き直す回数 [回/秒]。PC が重いときは減らす(シミュレーターの「計算の重さ」で変えられる)
        self.view_fps = max(1, p('view_fps', 30).value)
        self.max_linear = p('max_linear', 1.0).value            # バーの端の速さ [m/s]
        self.max_angular = p('max_angular', 3.0).value          # [rad/s]
        # 見るだけ(記録を流して見直すとき。bag_replay):操縦・停止の指令を出さない
        self.view_only = p('view_only', False).value
        self.state = cs.ConsoleState()
        self.was_moving = False

        # 手で操縦する指令。足回りの cmd_vel_mux が、自動操縦(cmd_vel_nav)より優先して /cmd_vel に出す
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_teleop', 10)
        self.stop_pub = self.create_publisher(Bool, robot_status.STOP_TOPIC,
                                              robot_status.STOP_QOS)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        # IMU を使う(imu:=true)ときは、IMU と合わせたオドメトリ(TF の odom → base_link と同じもの)を使う
        self.filtered_at = None
        self.create_subscription(Odometry, 'odometry/filtered',
                                 lambda msg: self.on_odom(msg, filtered=True), 10)
        for drive in ('swerve', 'omni'):
            self.create_subscription(MarkerArray, f'{drive}/markers',
                                     lambda msg, d=drive: self.on_markers(d, msg), 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostics, 10)
        self.create_subscription(Bool, robot_status.STOP_TOPIC, self.on_stop,
                                 robot_status.STOP_QOS)
        # 地図と LiDAR(なければ、その表示が出ないだけ)
        self.map_frame = p('map_frame', 'map').value
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_link').value
        self.create_subscription(OccupancyGrid, p('map_topic', 'map').value, self.on_map, MAP_QOS)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.2, self.update_odom_in_map)
        # 通信の様子: stm<ID>/command と stm<ID>/state を見つけしだい、見るだけの購読をする
        # ゲインの読み書き(「調整」タブ): stm<ID>/param に頼み、stm<ID>/param_reply で返事を受け取る
        self.stm_subscribed = set()
        self.param_pubs = {}
        self.create_timer(1.0, self.discover_stm)
        # 自動操縦(Nav2)。起動していなければ、ゴールを送れないだけ
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.robot_radius = nav_robot_radius()  # ゴールが障害物に近すぎないかを見るのに使う
        self.reach_cache = (None, None)         # (地図の版, ReachMap): ロボットの大きさで行ける場所
        self.goal_handle = None
        self.goal_serial = 0            # 送ったゴールの番号(古いゴールの知らせを見分ける)
        self.dropped_serial = None      # 受け付けの返事を待っている間にやめたゴールの番号
        self.next_stages = []           # 今のゴールのあとに送るゴール(経由地点の続き、着いてから回る)
        self.current_stage = None       # 今送っているゴール (部品, (x, y, 向き), 通り方)
        self.stage_retries = 0          # 今のゴールを送り直した回数(cs.false_success)
        self.points_left = None         # まだ通っていない点の数
        self.nav_lock = threading.RLock()   # ゴールの切り替え(画面と ROS の両方のスレッドから)
        self.create_timer(0.1, self.check_pass)     # 経由地点を通ったか(10 回/秒)
        # Nav2 の、道に沿って走る部品を選ぶ(標準のビヘイビアツリーの ControllerSelector が読む)
        self.controller_pub = self.create_publisher(String, 'controller_selector', MAP_QOS)
        self.create_subscription(Path, 'plan', self.on_plan, 10)
        # Nav2 の部品の警告・エラー(なぜ進まないのかを「自動操縦」タブに出す)
        self.create_subscription(Log, '/rosout', self.on_rosout, 50)
        self.create_subscription(String, 'cmd_vel_mux/active',
                                 lambda msg: self.state.on_mux(msg.data, time.monotonic()), 10)
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        # 「📝 ログに印」: log_recorder がログのファイルに目印の行を書く
        self.mark_pub = self.create_publisher(String, '/log_mark', 10)
        self.mark_count = 0
        # 「⏺ 記録」: 足回りと同じ機械の bag_recorder に、走りの記録(rosbag)を始める・止めるよう頼む
        self.bag_pub = self.create_publisher(String, bag_record.COMMAND_TOPIC, 10)
        self.bag_status = None      # (bag_record.parse_status の結果, 受け取った時刻)
        self.create_subscription(String, bag_record.STATUS_TOPIC, self.on_bag_status,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl, MAP_QOS)
        # ノードの設定(「設定」タブ): ROS のパラメーターを読み書きし、config_store に保存を頼む
        self.setting_clients = {}
        self.store_pub = self.create_publisher(String, robot_config.SAVE_TOPIC, 10)
        self.create_subscription(String, robot_config.RESULT_TOPIC, self.on_store_result, 10)
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        # 試合の情報(field_map の /field/info)と、自動の手順の合図
        self.create_subscription(String, '/field/info', self.on_field_info, MAP_QOS)
        self.signal_pub = self.create_publisher(String, routes.SIGNAL_TOPIC, 10)
        self.create_timer(1.0, lambda: self.state.set_nav_ready(self.nav_client.server_is_ready()))

    # ---- 受け取る(ROS のスレッド) ----

    def on_cmd_vel(self, msg):
        """速度の指令を覚えておく(表示用)."""
        self.state.on_cmd(msg.linear.x, msg.linear.y, msg.angular.z, time.monotonic())

    def on_odom(self, msg, filtered=False):
        """オドメトリを覚えておく(IMU と合わせたものが届いている間は、そちらを使う)."""
        now = time.monotonic()
        if filtered:
            self.filtered_at = now
        elif self.filtered_at is not None and now - self.filtered_at < FILTERED_FRESH_S:
            return      # IMU と合わせたオドメトリが届いている間は、タイヤだけのオドメトリは使わない
        pose, twist = msg.pose.pose, msg.twist.twist
        self.state.on_odom(pose.position.x, pose.position.y, yaw_of(pose.orientation),
                           twist.linear.x, twist.linear.y, twist.angular.z, time.monotonic())

    def on_markers(self, drive, msg):
        """足回りの矢印(目標と実際)を覚えておく."""
        # 足回りのノードは、番号が偶数の矢印を「目標」、奇数を「実際」として出している
        targets, actuals = [], []
        for m in msg.markers:
            arrow = cs.Arrow(m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation),
                             m.scale.x)
            (actuals if m.id % 2 else targets).append(arrow)
        self.state.on_arrows(drive, targets, actuals, time.monotonic())

    def on_diagnostics(self, msg):
        """診断(/diagnostics)の各行を覚えておく."""
        now = time.monotonic()
        for status in msg.status:
            level = status.level
            level = int.from_bytes(level, 'little') if isinstance(level, bytes) else int(level)
            self.state.on_diagnostic(status.name, level, status.message,
                                     {v.key: v.value for v in status.values}, now)

    def on_stop(self, msg):
        """停止ボタンの状態(ほかの画面やゲームパッドから)を覚えておく."""
        self.state.set_stop(msg.data, time.monotonic())

    def on_map(self, msg):
        """地図を受け取って、表示と計算用に覚えておく."""
        info = msg.info
        self.state.on_map(info.width, info.height, info.resolution, info.origin.position.x,
                          info.origin.position.y, msg.data)

    def lookup(self, target, source):
        """TF で source の座標が target のどこにあるか (x, y, 向き)。分からなければ None."""
        try:
            t = self.tf_buffer.lookup_transform(target, source, Time(),
                                                timeout=Duration(seconds=0.0))
        except TransformException:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def on_scan(self, msg):
        """距離センサー(LiDAR)の点を、ロボットから見た位置にして覚えておく."""
        # LiDAR の取り付け位置(TF の base_link → LiDAR)。分からなければ、ロボットの中心で前向き
        laser = self.lookup(self.base_frame, msg.header.frame_id) or (0.0, 0.0, 0.0)
        points = cs.scan_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                msg.range_min, msg.range_max, laser)
        self.state.on_scan(points, time.monotonic())

    def discover_stm(self):
        """基板のトピック(stm<ID>/state など)を探して、見つけたら受け取りを始める."""
        for name, _types in self.get_topic_names_and_types():
            match = STM_TOPIC.match(name)
            if match is None or name in self.stm_subscribed:
                continue
            self.stm_subscribed.add(name)
            dev_id, kind = int(match.group(1)), match.group(2)
            self.create_subscription(
                Float32MultiArray, name,
                lambda msg, d=dev_id, k=kind: self.state.on_stm(d, k, msg.data, time.monotonic()),
                10)
            if dev_id not in self.param_pubs:
                self.param_pubs[dev_id] = self.create_publisher(
                    Float32MultiArray, f'/stm{dev_id}/param', 10)
                self.create_subscription(
                    Float32MultiArray, f'/stm{dev_id}/param_reply',
                    lambda msg, d=dev_id: self.on_param_reply(d, msg), 10)

    def on_amcl(self, msg):
        """AMCL の位置の、ばらつきの大きさを覚えておく."""
        cov = msg.pose.covariance
        spread_m = math.sqrt(max(0.0, (cov[0] + cov[7]) / 2.0))
        self.state.on_amcl(spread_m, math.sqrt(max(0.0, cov[35])), time.monotonic())

    NAV_NODES = ('controller_server', 'planner_server', 'bt_navigator', 'behavior_server', 'amcl',
                 'lifecycle_manager_localization', 'lifecycle_manager_navigation')

    def on_rosout(self, msg):
        """Nav2 のノードの注意・エラーのログを覚えておく(自動操縦の画面に出す)."""
        if msg.level >= Log.WARN and msg.name.split('.')[-1] in self.NAV_NODES:
            self.state.on_nav_log(msg.name.split('.')[-1], msg.msg, time.monotonic())

    def on_plan(self, msg):
        """Nav2 が計画した道を覚えておく."""
        # 道は地図の座標(Nav2 の global_frame)で届く
        self.state.on_plan([(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses])

    def on_param_reply(self, dev_id, msg):
        """STM32 の設定値の返事を覚えておく(「調整」タブ用)."""
        if len(msg.data) >= 3:
            self.state.on_param_reply(dev_id, int(msg.data[0]), int(msg.data[1]), msg.data[2],
                                      time.monotonic())

    def request_param(self, dev_id, param_id, value=None):
        """STM32 のゲインを読む(value が None)/ 書く。返事は on_param_reply に届く."""
        pub = self.param_pubs.get(dev_id)
        if pub is not None:
            data = [float(param_id)] if value is None else [float(param_id), float(value)]
            pub.publish(Float32MultiArray(data=data))

    # ---- ノードの設定(「設定」タブ。頼むのは画面のスレッド、返事は ROS のスレッド) ----

    def running_setting_nodes(self):
        """「設定」タブに出せるノードのうち、今動いているもの."""
        names = {name for name, _ns in self.get_node_names_and_namespaces()}
        return [node for node in robot_config.SETTINGS if node in names]

    def setting_client(self, node):
        """ノードの設定を読み書きする口(動いていなければ知らせて None)."""
        client = self.setting_clients.get(node)
        if client is None:
            client = self.setting_clients[node] = AsyncParameterClient(self, node)
        if not client.services_are_ready():
            self.state.set_setting_message(node, f'{node} の設定を読めません(動いていない?)')
            return None
        return client

    def fetch_settings(self, node):
        """ノードの設定を読みにいく(届いたら覚える)."""
        client = self.setting_client(node)
        if client is None:
            return
        names = robot_config.setting_names(node)

        def done(future):
            """読めた設定を覚えておく."""
            response = future.result()
            if response is None:
                return
            values = {name: parameter_value_to_python(v)
                      for name, v in zip(names, response.values)}
            self.state.on_settings(node, {k: v for k, v in values.items() if v is not None})
        client.get_parameters(names).add_done_callback(done)

    def set_setting(self, node, name, value):
        """ノードの設定を 1 つ変える(結果は設定タブに出す)."""
        client = self.setting_client(node)
        if client is None:
            return

        def done(future):
            """変えた結果を、設定タブに出す."""
            response = future.result()
            result = response.results[0] if response is not None and response.results else None
            if result is None:
                text = f'{name} を変えられませんでした'
            elif not result.successful:
                text = f'{name} を変えられませんでした: {result.reason}'
            else:
                text = f'{name} = {robot_config.format_value(value)} にしました' + (
                    f'({result.reason})' if result.reason else '(その場で反映)')
            self.state.set_setting_message(node, text)
            self.fetch_settings(node)
        client.set_parameters([Parameter(name, value=value)]).add_done_callback(done)

    def request_store(self, action, node):
        """そのノードが動いている機械の config_store に、保存(save)/ 消す(reset)を頼む."""
        self.store_pub.publish(String(data=json.dumps({'action': action, 'node': node})))
        self.state.set_setting_message(node, '保存を頼みました…' if action == 'save' else '消すのを頼みました…')

    def on_store_result(self, msg):
        """設定の保存の結果(config_store から)を、設定タブに出す."""
        try:
            data = json.loads(msg.data)
            self.state.set_setting_message(data['node'], ('' if data['ok'] else '失敗: ')
                                           + data['message'])
        except (ValueError, KeyError, TypeError):
            pass

    def on_field_info(self, msg):
        """フィールドの情報(スタート位置・試合の時間など)を覚えておく."""
        try:
            self.state.on_field_info(json.loads(msg.data))
        except (ValueError, TypeError):
            pass

    def publish_signal(self, text):
        """自動の手順の合図を出す(/route/signal。機構のノードが受け取る)."""
        self.signal_pub.publish(String(data=str(text)))

    def on_bag_status(self, msg):
        """走りの記録(bag_recorder)の様子を覚えておく."""
        status = bag_record.parse_status(msg.data)
        if status is not None:
            self.bag_status = (status, time.monotonic())

    def recording_status(self, now=None):
        """走りの記録の今の様子(bag_recorder が動いていない・様子が古ければ None)."""
        if self.bag_status is None:
            return None
        status, at = self.bag_status
        now = time.monotonic() if now is None else now
        return status if now - at < bag_record.STATUS_FRESH_S else None

    def publish_record(self, start):
        """走りの記録を始める(start が True)・止めるよう、bag_recorder に頼む."""
        if not self.view_only:
            self.bag_pub.publish(String(data='start' if start else 'stop'))

    def on_joy(self, msg):
        """ゲームパッドの入力を覚えておく."""
        self.state.on_joy(msg.axes, msg.buttons, time.monotonic())

    def update_odom_in_map(self):
        """TF の map → odom を読み、オドメトリを地図の上に描けるようにする."""
        # 自分の位置を合わせる部品(AMCL など)がなければ、地図とオドメトリは同じとみなす
        pose = self.lookup(self.map_frame, self.odom_frame)
        if pose is None:
            self.state.set_odom_in_map(0.0, 0.0, 0.0)
        else:
            self.state.set_odom_in_map(*pose, time.monotonic())

    # ---- 出す(画面のスレッド) ----

    def publish_keys(self, keys, turbo):
        """押しているキーから cmd_vel_teleop を出す。離したときは 1 回だけ 0 を出して止める."""
        if self.view_only:      # 記録を見直しているときは、指令を出さない
            return
        twist = twist_from_keys(keys, self.linear_speed, self.angular_speed, turbo,
                                self.turbo_scale)
        moving = any(v != 0.0 for v in twist)
        if moving and not self.was_moving and \
                self.state.snapshot(time.monotonic(), with_history=False).navigating:
            self.cancel_goal()          # 手で動かし始めたら、自動操縦はやめる
        if moving or self.was_moving:
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = twist
            self.cmd_pub.publish(msg)
        self.was_moving = moving

    def publish_stop(self, stop):
        """停止ボタンを押す・はなす(押したら自動操縦も取り消す)."""
        if self.view_only:      # 停止ボタンの様子は、記録の /drive_stop のとおりに出す
            return
        self.state.set_stop(stop, time.monotonic())
        self.stop_pub.publish(Bool(data=stop))
        if stop:
            self.cancel_goal()

    def pose_stamped(self, x, y, yaw):
        """地図の座標 (x, y, 向き) を、Nav2 に送る形(PoseStamped)にする."""
        msg = NavigateToPose.Goal().pose
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z, msg.pose.orientation.w = quaternion_z_w(yaw)
        return msg

    def publish_mark(self):
        """ログのファイルに目印(印 1、印 2 …)を付ける。付けた印の名前を返す."""
        self.mark_count += 1
        text = f'印 {self.mark_count}'
        self.mark_pub.publish(String(data=text))
        return text

    def publish_initial_pose(self, x, y, yaw):
        """AMCL に「ロボットは今ここにいる」と知らせる(コンソールの「位置を合わせる」)."""
        self.get_logger().info(f'AMCL に位置を教えました: {pose_text((x, y, yaw))}')
        msg = PoseWithCovarianceStamped()
        stamped = self.pose_stamped(x, y, yaw)
        msg.header, msg.pose.pose = stamped.header, stamped.pose
        # ばらつき: 位置 25 cm、向き 15°くらい(クリックで決めるので大きめ)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25 ** 2
        msg.pose.covariance[35] = math.radians(15.0) ** 2
        self.initial_pub.publish(msg)

    # ---- 自動操縦(ゴールを送るのは画面のスレッド、知らせは ROS のスレッド) ----

    def send_goal(self, x, y, yaw, turn=cs.TURN_WHILE_MOVING):
        """Nav2 にゴールを 1 つ送る(send_route の、点が 1 つのとき)."""
        return self.send_route([(x, y, yaw)], turn)

    @staticmethod
    def point_name(index, count):
        """経由地点の呼び方(最後はゴール)."""
        return 'ゴール' if index == count - 1 else f'{index + 1} 番目の経由地点'

    def route_problems(self, points, snap):
        """
        ロボットの大きさで行けない点の [(番号, 理由の文)].

        壁や障害物に近すぎる点と、今の場所から、ロボットが通れるすき間がつながっていない点(reach.py)。
        """
        if snap.grid is None or not points:
            return []
        version, reach = self.reach_cache
        if version != (snap.grid.version, self.robot_radius):
            reach = ReachMap(snap.grid, self.robot_radius)
            self.reach_cache = ((snap.grid.version, self.robot_radius), reach)
        out = []
        size = f'ロボットの半径 {self.robot_radius * 100:.0f} cm'
        for index, kind in reach.problems(snap.map_pose[:2], points):
            if kind == STUCK:
                out.append((index, 'ロボットの今の位置が、障害物の中か、すぐそば(または地図の外)で、'
                                   'どこにも行けません。「スタートへ」で置き直すか、手で動かしてください'
                                   '(シミュレーターは「スタート位置」のボタンでも置けます)'))
                continue
            name = self.point_name(index, len(points))
            if kind == CUT:
                out.append((index, f'{name}には、ロボットの大きさ({size})で通れるすき間がなく、'
                                   '行けません'))
            else:
                x, y = points[index][:2]
                gap = snap.grid.clearance(x, y, self.robot_radius)
                out.append((index, f'{name}が壁や障害物に近すぎて、ロボットが入れません'
                                   f'({gap * 100:.0f} cm。{size} より離して置いてください)'))
        return out

    def check_route(self, points, snap):
        """経由地点の並びを送れるか。送れなければ理由を返す."""
        if not self.nav_client.server_is_ready():
            return '自動操縦(Nav2)が起動していません'
        if snap.stopped:
            return '停止中です。「再開」を押してから送ってください'
        if not routes.points_are_finite(points):
            # nan・inf のゴールは、Nav2 の planner_server を落とす(自動操縦が全部止まる)ので送らない
            return '経由地点に、数でない値(nan / inf)があります。手順のファイルを確かめてください'
        problems = self.route_problems(points, snap)
        if problems:
            return '\n'.join(text for _index, text in problems)
        return None

    def send_route(self, points, turn=cs.TURN_WHILE_MOVING, stop_each=False):
        """
        経由地点の並び [(x, y, 向き)](最後がゴール)を Nav2 に送る。走っている途中なら、新しい道に変わる.

        turn … 向きをいつ変えるか(cs.TURN_WHILE_MOVING / cs.TURN_ON_ARRIVAL)。
        stop_each … True なら経由地点ごとに止まる(False なら、近くを通ったら止まらずに次へ)。送れたら True
        """
        if not points:
            return False
        snap = self.state.snapshot(time.monotonic(), with_history=False)
        problem = self.check_route(points, snap)
        if problem:
            if snap.navigating:     # 走っている途中なら、今の道のまま知らせるだけ
                self.state.set_nav(snap.nav_phase, problem, snap.nav_remaining)
            else:
                self.state.set_nav(cs.NAV_FAILED, problem)
            return False
        self.state.set_nav(cs.NAV_SENDING, cs.TURN_TEXT.get(turn, ''), goal=list(points))
        self.get_logger().info(
            f'自動操縦: {len(points)} 点を送ります({"止まって通る" if stop_each else "通り過ぎる"})'
            f'、今 {pose_text(snap.map_pose)} → ' + ' → '.join(pose_text(p) for p in points))
        stages = cs.goal_stages(turn, points, snap.map_pose[2], stop_each)
        # どの点に向かっているかの名前を付ける(行けなかったときに「2 番目の経由地点」と知らせる)
        names = [self.point_name(i, len(points)) for i in range(len(points) - 1)]
        names += ['ゴール'] * (len(stages) - len(names))
        stages = [stage + (name,) for stage, name in zip(stages, names)]
        with self.nav_lock:
            self.send_stage(stages[0], stages[1:])
        return True

    @staticmethod
    def count_points(stages):
        """ゴールの並びの、場所の数(その場で回るだけのものは数えない)."""
        count, last = 0, None
        for stage in stages:
            x, y = stage[1][0], stage[1][1]
            if last is None or math.hypot(x - last[0], y - last[1]) > 1e-6:
                count += 1
            last = (x, y)
        return count

    def send_stage(self, stage, rest):
        """
        ゴールを 1 つ navigate_to_pose で送る(nav_lock を持って呼ぶ).

        rest は、このあとに続けて送るもの(経由地点の続き、着いてから回る)。
        経由地点(通り方が PASS)は、check_pass が近くを通ったのを見て次へ進める。
        """
        controller, pose = stage[0], stage[1]
        if stage is not self.current_stage:
            self.stage_retries = 0
        self.controller_pub.publish(String(data=controller))
        goal = NavigateToPose.Goal()
        goal.pose = self.pose_stamped(*pose)
        self.goal_serial += 1
        serial = self.goal_serial
        self.current_stage = stage
        self.next_stages = list(rest)
        self.points_left = self.count_points([stage] + list(rest))
        self.goal_handle = None         # 前のゴールは、新しいゴールで Nav2 が自動でやめる
        future = self.nav_client.send_goal_async(
            goal, feedback_callback=lambda fb, n=serial: self.on_feedback(n, fb))
        future.add_done_callback(lambda f, n=serial: self.on_goal_response(n, f))

    def check_pass(self):
        """経由地点の PASS_RADIUS 以内まで来たら、止まらずに次の点を送る(10 回/秒)."""
        with self.nav_lock:
            stage = self.current_stage
            if stage is None or stage[2] != cs.PASS or not self.next_stages \
                    or self.goal_handle is None:
                return
            x, y, _yaw = self.state.snapshot(time.monotonic(), with_history=False).map_pose
            if math.hypot(x - stage[1][0], y - stage[1][1]) <= cs.PASS_RADIUS:
                self.send_stage(self.next_stages[0], self.next_stages[1:])

    def on_goal_response(self, serial, future):
        """Nav2 がゴールを受け付けたか(古いゴールの返事なら、取り消すか無視する)."""
        handle = future.result()
        if serial != self.goal_serial:          # もっと新しいゴールを送ったか、やめたあと
            if serial == self.dropped_serial and handle is not None and handle.accepted:
                handle.cancel_goal_async()      # やめたゴールが受け付けられていたら、やめさせる
            return
        if handle is None or not handle.accepted:
            self.state.set_nav(cs.NAV_FAILED, 'Nav2 がゴールを受け付けませんでした')
            return
        self.goal_handle = handle
        snap = self.state.snapshot(time.monotonic(), with_history=False)
        self.state.set_nav(cs.NAV_RUNNING, snap.nav_text)
        handle.get_result_async().add_done_callback(lambda f: self.on_result(serial, f))

    def on_feedback(self, serial, feedback):
        """Nav2 の途中経過(残りの距離など)を覚えておく."""
        if serial == self.goal_serial:
            fb = feedback.feedback
            self.state.on_nav_feedback(fb.distance_remaining, self.points_left,
                                       getattr(fb, 'number_of_recoveries', None))

    def on_result(self, serial, future):
        """Nav2 の結果を受け取る。うそ成功なら同じ区間を送り直し、成功なら次の区間へ."""
        with self.nav_lock:
            if serial != self.goal_serial:
                return
            self.goal_handle = None
            response = future.result()
            status = response.status if response is not None else GoalStatus.STATUS_UNKNOWN
            stage = self.current_stage
            name = stage[3] if stage is not None and len(stage) > 3 else 'ゴール'
            note = ''
            if status == GoalStatus.STATUS_SUCCEEDED and stage is not None:
                here = self.state.snapshot(time.monotonic(), with_history=False).map_pose
                if cs.false_success(here, stage[1], self.stage_retries):
                    # 前の点に着いたのを、新しい点の結果として返された。同じ点をもう一度送る
                    self.stage_retries += 1
                    self.get_logger().warn(
                        f'自動操縦: {name}({pose_text(stage[1])})に着く前に「着いた」と返ってきた'
                        f'(今 {pose_text(here)})。送り直します({self.stage_retries} 回目)')
                    self.state.set_nav(cs.NAV_SENDING,
                                       f'{name}に着く前に「着いた」と返ってきたので、送り直します')
                    self.send_stage(stage, self.next_stages)
                    return
            if status == GoalStatus.STATUS_SUCCEEDED:
                note = self.reached_note(stage, name)
            if status == GoalStatus.STATUS_SUCCEEDED and self.next_stages:
                # 経由地点に着いた / 位置に着いたので、その場でゴールの向きに回る
                here, then = stage[1], self.next_stages[0][1]
                turning = math.hypot(here[0] - then[0], here[1] - then[1]) < 1e-6
                text = '着きました。その場で向きを変えています' if turning else \
                    f'{name}に着きました。次へ向かいます'
                self.state.set_nav(cs.NAV_SENDING, note or text)
                self.send_stage(self.next_stages[0], self.next_stages[1:])
                return
            self.current_stage = None
            self.next_stages = []
        self.finish(status, response, name, note)

    # 「着いた」と言われたのに、点からこれ以上離れていたら知らせる [m]
    # (Nav2 は、点に道が作れないと、近く(planner の tolerance)の行ける場所をゴールにする)
    REACHED_WARN_M = 0.3

    def reached_note(self, stage, name):
        """着いたときに点から離れていれば、その知らせの文(離れていなければ '')."""
        if stage is None:
            return ''
        x, y, _yaw = self.state.snapshot(time.monotonic(), with_history=False).map_pose
        gap = math.hypot(x - stage[1][0], y - stage[1][1])
        if gap <= self.REACHED_WARN_M:
            return ''
        return (f'⚠ {name}に届きませんでした({gap * 100:.0f} cm 手前まで)。ロボットの大きさで'
                '近づけない場所かもしれません')

    def finish(self, status, response, name='ゴール', note=''):
        """自動操縦が終わった(着いた / やめた / 行けなかった)."""
        here = pose_text(self.state.snapshot(time.monotonic(), with_history=False).map_pose)
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.state.set_nav(cs.NAV_SUCCEEDED, note)
            self.get_logger().info(f'自動操縦: 着きました(今 {here}){" " + note if note else ""}')
        elif status == GoalStatus.STATUS_CANCELED:
            self.state.set_nav(cs.NAV_CANCELED)
            self.get_logger().info(f'自動操縦: やめました(今 {here})')
        else:
            result = response.result if response is not None else None
            code = getattr(result, 'error_code', 0)
            reason = cs.nav_error_text(code, getattr(result, 'error_msg', ''))
            self.state.set_nav(cs.NAV_FAILED, f'{name}に行けませんでした: {reason}')
            self.get_logger().warn(f'自動操縦: {name}に行けませんでした(今 {here}): {reason}')

    def cancel_goal(self):
        """自動操縦をやめる(走っていなければ何もしない)."""
        with self.nav_lock:
            handle = self.goal_handle
            self.next_stages = []
            self.current_stage = None
        if handle is None:
            if self.state.snapshot(time.monotonic(), with_history=False).navigating:
                self.get_logger().info('自動操縦: やめました(返事を待っている途中のゴールを捨てた)')
                self.dropped_serial = self.goal_serial  # 返事を待っている途中のゴールは捨てる
                self.goal_serial += 1
                self.state.set_nav(cs.NAV_CANCELED)
            return
        self.state.set_nav(cs.NAV_CANCELING)
        self.get_logger().info('自動操縦: やめるように頼みました')
        handle.cancel_goal_async()


class ConsoleWindow(QMainWindow):
    """
    ウィンドウ(フィールドエディタと同じ並び)。キー入力を受け取り、30 回/秒で表示を更新する.

        上   … 道具バー: 停止 / 再開、状態、足回りの種類、軌跡を消す
        中央 … 地図(/map)の上に、ロボットの位置と向き、走った跡、LiDAR の点
        右   … タブ: 操縦(速さ + WASD)/ 自動操縦(ゴールを置く)/ ロボット(各モジュールの向き)/
               LiDAR / 状態 / 通信(STM32 ごとの指令・状態の中身と回数)/
               グラフ(指令と実際の値の時間変化)/ 調整(STM32 のゲインを書き込み直さずに変える)
        下   … 位置・向き・速さ
    """

    TITLE = 'ロボットコンソール'
    SIDE_WIDTH = 550            # 右の欄の幅(タブが全部見える幅)

    def __init__(self, node):
        """画面を作り、ROS の受け取りとは別に、決まった間隔で描き直すタイマーを用意する."""
        super().__init__()
        self.node = node
        self.keys = set()           # 押しているキー('w' など。Shift は 'shift')
        self.stopped = False
        self.header_key = None      # 道具バーを作り直すかどうかの判定用
        self.record_key = False     # 「⏺ 記録」の表示を作り直すかどうかの判定用(False はまだ作っていない)
        self.graph_keys = []        # グラフで選べるもの [(題名, 単位, 値の取り出し方)]

        self.setWindowTitle(self.TITLE + ('  ―  記録の再生(見るだけ)'
                                          if getattr(node, 'view_only', False) else ''))
        self.setFocusPolicy(Qt.StrongFocus)
        self.resize(1300, 820)
        self.setMinimumSize(900, 700)

        self.robot = widgets.RobotView(node.max_linear, node.max_angular)
        self.speed = widgets.SpeedGauges(node.max_linear, node.max_angular)
        self.keypad = widgets.KeyPad(f'{node.linear_speed:g} m/s ・ Shift ×{node.turbo_scale:g}')
        self.keypad.keyChanged.connect(self.on_pad_key)
        self.trail = widgets.TrailView()
        self.lidar = widgets.LidarView()
        self.status = widgets.StatusList()
        self.status.setMinimumHeight(140)
        self.status.setMaximumHeight(16777215)          # タブの中では、高さいっぱいに使う
        self.stm_table = widgets.StmTable()
        self.plot = widgets.TimePlot()
        self.graph_choice = QComboBox()
        self.graph_choice.setFocusPolicy(Qt.NoFocus)
        self.nav_key = None         # 自動操縦のタブを書き直すかどうかの判定用
        self.waypoints = []         # 地図で並べた経由地点 [(x, y, 向き)](最後がゴール。Enter で走る)

        self.make_toolbar()
        self.make_body()
        self.trail.posePicked.connect(self.on_pose_picked)
        self.trail.robot_radius = getattr(node, 'robot_radius', None)
        self.update_points()

        self.view_timer = QTimer(self)
        self.view_timer.timeout.connect(self.refresh)
        self.view_timer.start(int(1000 / node.view_fps))
        self.key_timer = QTimer(self)
        self.key_timer.timeout.connect(self.send_keys)
        self.key_timer.start(int(1000 / node.rate_hz))
        self.refresh()

    def make_toolbar(self):
        """上の道具バー(停止ボタン・状態・試合のタイマーなど)を作る."""
        bar = QToolBar('操作')
        bar.setMovable(False)
        bar.setFocusPolicy(Qt.NoFocus)
        self.addToolBar(bar)
        self.stop_button = QPushButton('')
        self.stop_button.setFocusPolicy(Qt.NoFocus)     # スペースキーなどで勝手に押されないように
        self.stop_button.setCursor(Qt.PointingHandCursor)
        self.stop_button.setMinimumSize(170, 34)
        self.stop_button.clicked.connect(lambda: self.node.publish_stop(not self.stopped))
        bar.addWidget(self.stop_button)
        bar.addSeparator()
        self.pill = QLabel('')
        bar.addWidget(QLabel(' 状態 '))
        bar.addWidget(self.pill)
        bar.addSeparator()
        self.drive_label = QLabel('')
        bar.addWidget(QLabel(' 足回り '))
        bar.addWidget(self.drive_label)
        bar.addSeparator()
        self.battery_label = QLabel('--')
        self.battery_label.setToolTip('バッテリーの電圧(battery_monitor)。測る部品がなければ --')
        bar.addWidget(QLabel(' 電池 '))
        bar.addWidget(self.battery_label)
        bar.addSeparator()
        # 試合: 赤 / 青、スタート位置に合わせる、残り時間、開始 / 止める、リセット(console_match.py)
        self.match_bar = console_match.MatchBar()
        self.match_bar.startPoseRequested.connect(self.go_to_start)
        bar.addWidget(self.match_bar)
        bar.addSeparator()
        mark = QAction('📝 ログに印', self)
        mark.setToolTip('おかしな動きを見たら押す。ログのファイル(ros2_ws/logs/)に「印 1」などの'
                        '目立つ行が入るので、あとでその前後を探せる')
        mark.triggered.connect(self.add_log_mark)
        bar.addAction(mark)
        bar.addSeparator()
        # 走りの記録(rosbag。bag_recorder が足回りと同じ機械で記録する。見直すのは ./replay.sh)
        # 記録中は、ボタンの文字が「■ 1:23  12.0 MB」(押すと止める)になる。道具バーが長くならないように 1 つにする
        self.record_button = QToolButton()
        self.record_button.setText('⏺ 記録')
        self.record_button.setFocusPolicy(Qt.NoFocus)
        self.record_button.clicked.connect(self.toggle_record)
        self.record_actions = [bar.addWidget(self.record_button), bar.addSeparator()]
        clear = QAction('軌跡を消す', self)
        clear.triggered.connect(self.node.state.clear_trail)
        bar.addAction(clear)
        bar.addSeparator()
        for text, attr in (('地図', 'show_map'), ('LiDAR の点', 'show_scan')):
            toggle = QAction(text, self)
            toggle.setCheckable(True)
            toggle.setChecked(True)
            toggle.toggled.connect(lambda on, a=attr: (setattr(self.trail, a, on),
                                                       self.trail.update()))
            bar.addAction(toggle)
        self.extra_toolbar(bar)
        for button in bar.findChildren(QToolButton):
            button.setFocusPolicy(Qt.NoFocus)

    def add_log_mark(self):
        """ログに目印を付けて、下に知らせる."""
        text = self.node.publish_mark()
        self.statusBar().showMessage(f'ログに「{text}」を付けました(ros2_ws/logs/ のファイルで探せます)',
                                     5000)

    def toggle_record(self):
        """「⏺ 記録」: 記録していなければ始める、記録中なら止める."""
        status = self.node.recording_status()
        if status is None:
            return
        start = not status.get('recording')
        self.node.publish_record(start)
        self.statusBar().showMessage(
            '走りの記録を始めます(もう一度押すと止める)' if start else
            '走りの記録を止めます(./replay.sh latest で見直せます)', 5000)

    def update_record(self, now):
        """「⏺ 記録」のボタンと、記録中の時間・大きさの表示を更新する(変わったときだけ)."""
        if getattr(self.node, 'view_only', False):
            key = 'view_only'
        else:
            status = self.node.recording_status(now)
            key = None if status is None else (bool(status.get('recording')),
                                               bool(status.get('stopping')),
                                               bag_record.status_text(status),
                                               status.get('message', ''), status.get('dir', ''))
        if key == self.record_key:
            return
        self.record_key = key
        if key == 'view_only':      # 記録を見直しているときは、記録のボタンを出さない
            for action in self.record_actions:
                action.setVisible(False)
            return
        recording, stopping, text, message, directory = key or (False, False, '', '', '')
        self.record_button.setEnabled(key is not None and not stopping)
        if stopping:
            label = text
        elif recording:
            label = '■ ' + text.lstrip('● ')    # 「■ 1:23  12.0 MB」(■ は押すと止める印)
        else:
            label = '⏺ 記録'
        self.record_button.setText(label)
        self.record_button.setStyleSheet(f'color: {th.BAD}; font-weight: bold;' if recording
                                         else '')
        if key is None:
            tip = ('記録するノード(bag_recorder)が動いていません。足回り(Pi の drive、'
                   'または ./sim.sh)を起動すると使えます')
        else:
            tip = ('記録中。押すと止める' if recording else '押すと走りの記録(rosbag)を始める') + \
                (f'\n記録は足回りの機械の {directory} に残る。見直すのは ./replay.sh latest')
            if message:
                tip += f'\n最後のこと: {message}'
        self.record_button.setToolTip(tip)

    def extra_toolbar(self, bar):
        """シミュレーターなどが、道具バーに足すところ."""

    def extra_tabs(self, tabs):
        """シミュレーターなどが、右のタブを足すところ."""

    def on_refresh(self, snap):
        """シミュレーターなどが、表示を更新するところ(30 回/秒)."""

    def make_nav_tab(self):
        """「自動操縦」タブを作る."""
        tab = QWidget()
        column = QVBoxLayout(tab)
        self.nav_label = QLabel('')
        self.nav_label.setWordWrap(True)
        self.nav_label.setStyleSheet('font-weight: bold;')
        column.addWidget(self.nav_label)
        self.nav_detail = QLabel('')
        self.nav_detail.setWordWrap(True)
        column.addWidget(self.nav_detail)

        goal = QGroupBox('経由地点とゴール(地図をクリックして並べ、Enter で走る)')
        goal_layout = QVBoxLayout(goal)
        self.points_label = QLabel('')
        self.points_label.setTextFormat(Qt.RichText)
        self.points_label.setWordWrap(True)
        goal_layout.addWidget(self.points_label)
        buttons = QHBoxLayout()
        self.go_button = QPushButton('走る(Enter)')
        self.undo_button = QPushButton('1 つ消す(BackSpace)')
        self.clear_button = QPushButton('全部消す')
        for button, slot in ((self.go_button, self.start_route),
                             (self.undo_button, self.undo_point),
                             (self.clear_button, self.clear_points)):
            button.setFocusPolicy(Qt.NoFocus)
            button.clicked.connect(slot)
            buttons.addWidget(button)
        goal_layout.addLayout(buttons)
        # 向きをいつ変えるか
        turn_row = QHBoxLayout()
        turn_row.addWidget(QLabel('向きを変える:'))
        self.turn_group = QButtonGroup(self)
        self.turn_buttons = {}
        for mode in (cs.TURN_WHILE_MOVING, cs.TURN_ON_ARRIVAL):
            button = QRadioButton(cs.TURN_TEXT[mode])
            button.setFocusPolicy(Qt.NoFocus)
            self.turn_group.addButton(button)
            self.turn_buttons[mode] = button
            turn_row.addWidget(button)
        turn_row.addStretch(1)
        self.turn_buttons[cs.TURN_WHILE_MOVING].setChecked(True)
        goal_layout.addLayout(turn_row)
        # 経由地点の通り方(必ず近くを通る。止まらずに通り過ぎるか、止まってから次へか)
        pass_row = QHBoxLayout()
        pass_row.addWidget(QLabel('経由地点:'))
        self.pass_group = QButtonGroup(self)
        self.pass_buttons = {}
        for mode in (cs.WAYPOINTS_PASS, cs.WAYPOINTS_STOP):
            button = QRadioButton(cs.WAYPOINTS_TEXT[mode])
            button.setFocusPolicy(Qt.NoFocus)
            self.pass_group.addButton(button)
            self.pass_buttons[mode] = button
            pass_row.addWidget(button)
        pass_row.addStretch(1)
        self.pass_buttons[cs.WAYPOINTS_PASS].setChecked(True)
        goal_layout.addLayout(pass_row)
        cancel = QPushButton('自動操縦をやめる')
        cancel.setFocusPolicy(Qt.NoFocus)
        cancel.clicked.connect(self.node.cancel_goal)
        goal_layout.addWidget(cancel)
        column.addWidget(goal)

        # 自動の手順(console_match.py)
        self.route_group = console_match.RouteGroup(self)
        self.match_bar.teamChanged.connect(lambda _team: self.route_group.preview())
        self.match_bar.started.connect(
            lambda: self.route_group.with_match.isChecked() and self.route_group.run())
        column.addWidget(self.route_group)

        place = QGroupBox('位置を合わせる(AMCL)')
        place_layout = QVBoxLayout(place)
        self.amcl_label = QLabel('')
        self.amcl_label.setWordWrap(True)
        place_layout.addWidget(self.amcl_label)
        initial = QPushButton('地図をクリックして、今いる位置を教える')
        initial.setFocusPolicy(Qt.NoFocus)
        initial.clicked.connect(lambda: self.start_pick(
            'initial', 'ロボットが今いる位置をクリックします(ドラッグすると、ロボットの向き)'))
        place_layout.addWidget(initial)
        hint = QLabel('AMCL は、LiDAR の点(赤)と地図の壁を重ねて、ずれを直します(動くたびと、'
                      '止まっている間は 3 秒ごと)。大きくずれて直らないときは、だいたいの位置を教えます。')
        hint.setWordWrap(True)
        place_layout.addWidget(hint)
        column.addWidget(place)

        note = QLabel('<b>このタブを開いている間は、地図をクリックするたびに経由地点を置けます</b>'
                      '(ドラッグで向き。向きを使うのはゴールだけ)。Enter で、置いた順に通って最後の点まで'
                      '走ります。走っている途中に並べて Enter を押すと、新しい道に変わります。'
                      '紫の線が自動操縦の探した道です。WASD などで手で操縦すると、自動操縦はやめます'
                      '(ゲームパッドで操縦している間は、そちらが優先されます)。'
                      '自動操縦は ./sim.sh nav か ./console.sh nav:=true で起動します。')
        note.setWordWrap(True)
        column.addWidget(note)
        column.addStretch(1)
        scroll = QScrollArea()          # 縦に長いので、はみ出したら巻き取る
        scroll.setWidgetResizable(True)
        scroll.setFocusPolicy(Qt.NoFocus)
        scroll.setWidget(tab)
        return scroll

    def current_turn(self):
        """選んでいる、向きの変え方."""
        return next(m for m, b in self.turn_buttons.items() if b.isChecked())

    def set_turn(self, mode):
        """向きの変え方のボタンを選ぶ."""
        if mode in self.turn_buttons:
            self.turn_buttons[mode].setChecked(True)

    def current_waypoints(self):
        """経由地点の通り方(cs.WAYPOINTS_PASS / cs.WAYPOINTS_STOP)."""
        return next(m for m, b in self.pass_buttons.items() if b.isChecked())

    def set_waypoints(self, mode):
        """経由地点の通り方のボタンを選ぶ."""
        if mode in self.pass_buttons:
            self.pass_buttons[mode].setChecked(True)

    def go_to_start(self):
        """選んでいるチームのスタート位置に合わせる(実機: AMCL に教える。シミュレーターは置き直す)."""
        pose = self.team_start_pose()
        if pose is not None:
            self.node.publish_initial_pose(*pose)

    def team_start_pose(self):
        """フィールドのファイルの、選んでいるチームのスタート位置 (x, y, 向き rad)。なければ None."""
        info = self.node.state.snapshot(time.monotonic(), with_history=False).field_info or {}
        pose = (info.get('start_poses') or {}).get(self.match_bar.team)
        if pose is None:
            self.statusBar().showMessage(
                f'フィールドのファイルに {self.match_bar.team} のスタート位置がありません'
                '(field: start_poses)', 5000)
            return None
        return float(pose[0]), float(pose[1]), math.radians(float(pose[2]))

    def start_pick(self, mode, hint):
        """地図をクリックして、点を選ぶ状態にする."""
        self.trail.set_pick_mode(mode)
        self.statusBar().showMessage(hint, 5000)

    def on_pose_picked(self, mode, x, y, yaw):
        """地図で点を選んだ: 経由地点を足す・自分の位置を AMCL に教える."""
        if mode == 'goal':          # 経由地点を 1 つ足す(最後の点がゴール。Enter で走る)
            self.waypoints.append((x, y, yaw))
            self.update_points()
        elif mode == 'initial':
            self.node.publish_initial_pose(x, y, yaw)
        self.setFocus()

    # ---- 経由地点 ----

    def update_points(self):
        """経由地点の表示を更新する(行けない点は赤にして、理由を出す)."""
        self.trail.waypoints = list(self.waypoints)
        # ロボットの大きさで行けない点は赤で印を付けて、理由を出す
        snap = self.node.state.snapshot(time.monotonic(), with_history=False)
        problems = self.node.route_problems(self.waypoints, snap)
        self.trail.waypoint_problems = {index for index, _text in problems}
        self.trail.update()
        n = len(self.waypoints)
        if n == 0:
            text = '地図をクリックすると、経由地点を置きます(ドラッグで向き)。最後に置いた点がゴールです'
        else:
            text = f'{n} か所(最後の {n} 番がゴール)。Enter で走ります'
        if problems:
            text += '<br><span style="color:#dc2626">⚠ ' + '<br>⚠ '.join(
                t for _i, t in problems) + '</span>'
        self.points_label.setText(text)
        self.go_button.setEnabled(n > 0)
        self.undo_button.setEnabled(n > 0)
        self.clear_button.setEnabled(n > 0)

    def start_route(self):
        """並べた経由地点を順番に通って、最後の点(ゴール)まで走る."""
        if not self.waypoints:
            return
        turn = self.current_turn()
        stop_each = self.current_waypoints() == cs.WAYPOINTS_STOP
        if self.node.send_route(list(self.waypoints), turn, stop_each):
            self.waypoints = []         # 送ったら、次の道を並べられるように空にする
            self.update_points()
        self.setFocus()

    def undo_point(self):
        """最後の経由地点を消す."""
        if self.waypoints:
            self.waypoints.pop()
            self.update_points()

    def clear_points(self):
        """経由地点を全部消す."""
        self.waypoints = []
        self.update_points()

    def update_amcl(self, snap):
        """AMCL の状態の表示を更新する."""
        if snap.amcl_age is None or snap.amcl_age > 30.0:
            text = 'AMCL は動いていません(./sim.sh か ./console.sh amcl:=true で起動)'
        else:
            spread_m, spread_rad = snap.amcl_spread
            text = (f'最後に合わせたのは {snap.amcl_age:.0f} 秒前(ばらつき {spread_m * 100:.0f} cm、'
                    f'{math.degrees(spread_rad):.0f}°)')
            if snap.last_fix is not None:
                dist, dyaw, age = snap.last_fix
                text += (f'<br>最後に直した量: {dist * 100:.1f} cm、{math.degrees(dyaw):+.1f}°'
                         f'({age:.0f} 秒前)')
        if text != self.amcl_label.text():
            self.amcl_label.setText(text)

    def update_nav(self, snap):
        """自動操縦の状態の表示を更新する(変わったときだけ)."""
        self.update_amcl(snap)
        key = (snap.nav_ready, snap.nav_phase, snap.nav_text,
               None if snap.nav_remaining is None else round(snap.nav_remaining, 1),
               snap.nav_points_left, snap.mux_source, snap.nav_recoveries,
               tuple((name, text, int(age) // 5) for age, name, text in snap.nav_logs))
        if key == self.nav_key:         # 変わったときだけ書き直す
            return
        self.nav_key = key
        colors = {cs.NAV_SUCCEEDED: th.GOOD, cs.NAV_FAILED: th.BAD, cs.NAV_RUNNING: th.ACCENT_2}
        if not snap.nav_ready and not snap.navigating:
            text, color = '自動操縦(Nav2)が起動していません', th.DIM
        else:
            text, color = cs.NAV_TEXT[snap.nav_phase], colors.get(snap.nav_phase, th.TEXT)
            if snap.nav_phase == cs.NAV_RUNNING and snap.nav_remaining is not None:
                left = snap.nav_points_left
                text += f'(残り {snap.nav_remaining:.1f} m' + \
                    (f'、あと {left} か所)' if left and len(snap.route) > 1 else ')')
        self.nav_label.setText(text)
        self.nav_label.setStyleSheet(f'font-weight: bold; color: {color};')
        sources = {'teleop': '手で操縦', 'nav': '自動操縦', '': 'どれも来ていない'}
        lines = [snap.nav_text] if snap.nav_text else []
        if snap.mux_source is None:
            source = '分からない(cmd_vel_mux が動いていない)'
        else:
            source = sources.get(snap.mux_source, snap.mux_source)
        lines.append(f'足回りに通している指令: {source}')
        if snap.navigating and snap.nav_recoveries:
            lines.append(f'行き詰まって、回る・待つ・下がるをした回数: {snap.nav_recoveries}')
        if snap.nav_logs:
            lines.append('Nav2 の警告(新しい順):')
            lines += [f'  {age:.0f} 秒前 {name}: {text[:90]}' for age, name, text in snap.nav_logs]
        self.nav_detail.setText('\n'.join(lines))

    def make_graph_tab(self):
        """「グラフ」タブを作る."""
        tab = QWidget()
        column = QVBoxLayout(tab)
        row = QHBoxLayout()
        row.addWidget(QLabel('表示するもの'))
        row.addWidget(self.graph_choice, 1)
        column.addLayout(row)
        column.addWidget(self.plot, 1)
        note = QLabel('点線が指令、実線が実際の値。最近 20 秒分。'
                      'stm<ID> は STM32 との通信の値(スワーブなら 1 が向き [rad]、2 がタイヤの速さ [rad/s])')
        note.setWordWrap(True)
        column.addWidget(note)
        return tab

    def update_graph_choices(self, snap):
        """グラフで選べるもの(体の速さ・基板の値)の一覧を更新する."""
        keys = [('速さ: 前後', 'm/s', ('body', 0)), ('速さ: 左右', 'm/s', ('body', 1)),
                ('速さ: 回転', 'rad/s', ('body', 2))]
        for row in snap.stm_rows:
            for i in (0, 1):
                keys.append((f'stm{row.dev_id}: 値 {i + 1}', '', ('stm', row.dev_id, i)))
        if [k[0] for k in keys] != [k[0] for k in self.graph_keys]:
            current = self.graph_choice.currentText()
            self.graph_keys = keys
            self.graph_choice.blockSignals(True)
            self.graph_choice.clear()
            self.graph_choice.addItems([k[0] for k in keys])
            index = self.graph_choice.findText(current)
            self.graph_choice.setCurrentIndex(max(0, index))
            self.graph_choice.blockSignals(False)

    def update_graph(self, snap):
        """選んでいるもののグラフを描き直す."""
        self.update_graph_choices(snap)
        index = self.graph_choice.currentIndex()
        if not (0 <= index < len(self.graph_keys)):
            return
        title, unit, key = self.graph_keys[index]
        points = []
        for sample in snap.history:
            if key[0] == 'body':
                actual = sample.actual[key[1]] if sample.actual is not None else None
                points.append((sample.t, sample.command[key[1]], actual))
            else:
                command, state = sample.stm.get(key[1], ((), ()))
                points.append((sample.t, command[key[2]] if len(command) > key[2] else None,
                               state[key[2]] if len(state) > key[2] else None))
        self.plot.set_series(title, unit, points)

    def make_body(self):
        """右側のタブ(操縦・自動操縦・設定・調整など)を作る."""
        tabs = QTabWidget()
        tabs.setFocusPolicy(Qt.NoFocus)
        tabs.tabBar().setFocusPolicy(Qt.NoFocus)
        tabs.setMinimumWidth(self.SIDE_WIDTH)
        drive = QWidget()
        column = QVBoxLayout(drive)
        self.speed.setMinimumHeight(210)                # 3 本のバーが切れない高さ
        for title, body, stretch in (('速さ(白い印 = 指令、バー = 実際)', self.speed, 0),
                                     ('操縦(クリックでも押せる)', self.keypad, 1)):
            group = QGroupBox(title)
            inner = QVBoxLayout(group)
            inner.addWidget(body)
            column.addWidget(group, stretch)
        tabs.addTab(drive, '操縦')
        self.nav_tab = self.make_nav_tab()
        tabs.addTab(self.nav_tab, '自動操縦')
        tabs.addTab(self.robot, 'ロボット')
        tabs.addTab(self.lidar, 'LiDAR')
        tabs.addTab(self.status, '状態')
        tabs.addTab(self.stm_table, '通信')
        tabs.addTab(self.make_graph_tab(), 'グラフ')
        self.tune_tab = console_tuning.TuneTab(self.node)
        tabs.addTab(self.tune_tab, '調整')
        self.settings_tab = console_settings.SettingsTab(self.node)
        tabs.addTab(self.settings_tab, '設定')
        self.extra_tabs(tabs)
        self.tabs = tabs
        # 自動操縦のタブを開いている間は、地図をクリックするだけでゴールを置ける
        tabs.currentChanged.connect(lambda _: self.trail.set_click_mode(
            'goal' if tabs.currentWidget() is self.nav_tab else None))

        help_text = QLabel(
            '<b>操縦</b>  W / S 前後、A / D 左右、Q / E 回転、Shift で速く(このウィンドウを選んでいる間)<br>'
            '<b>停止</b>  Esc かスペース。「再開」を押すまで止まったまま<br>'
            '<span style="color:#c0392b">停止ボタンはソフトウェアの停止です。本物の非常停止スイッチ'
            '(電源を切るもの)は、必ず別に付けてください</span>')
        help_text.setWordWrap(True)
        side = QWidget()
        side_layout = QVBoxLayout(side)
        side_layout.setContentsMargins(0, 0, 0, 0)
        side_layout.addWidget(tabs, 1)
        side_layout.addWidget(help_text)

        body = QWidget()
        row = QHBoxLayout(body)
        row.setContentsMargins(4, 4, 4, 4)
        row.addWidget(self.trail, 1)
        row.addWidget(side)
        self.setCentralWidget(body)

    # ---- 表示 ----

    def refresh(self):
        """タイマーで毎回: 状態を写し取って、画面の全部を更新する."""
        if not rclpy.ok():
            self.close()
            return
        now = time.monotonic()
        self.node.state.sample(now)                     # グラフ用に記録する
        snap = self.node.state.snapshot(now)
        self.stopped = snap.stopped
        for view in (self.robot, self.speed, self.trail, self.lidar, self.status,
                     self.stm_table):
            view.set_snapshot(snap)
        if self.tabs.currentWidget() is self.plot.parentWidget():
            self.update_graph(snap)
        if self.tabs.currentWidget() is self.tune_tab:
            self.tune_tab.refresh(snap)
        if self.tabs.currentWidget() is self.settings_tab:
            self.settings_tab.refresh(snap)
        self.update_nav(snap)
        self.match_bar.refresh()
        self.frame = getattr(self, 'frame', 0) + 1
        if self.waypoints and self.frame % 15 == 0:     # ロボットが動くと行ける場所も変わるので、ときどき
            self.update_points()
        if snap.field_info:
            self.match_bar.set_duration(float(snap.field_info.get('match_duration_s', 180.0)))
        self.route_group.tick(now, snap)
        self.on_refresh(snap)
        self.keypad.set_keys(self.keys, self.isActiveWindow(), snap.stopped)
        self.update_header(snap)
        self.update_record(now)
        x, y, yaw = snap.map_pose
        speed = f'{math.hypot(snap.actual[0], snap.actual[1]):.2f} m/s' \
            if snap.actual is not None else '--'
        self.statusBar().showMessage(
            f'x {x:+.2f} m    y {y:+.2f} m    向き {math.degrees(yaw):+.0f}°    速さ {speed}')

    def update_header(self, snap):
        """上の状態の表示(全体の状態・停止・電池)を更新する(変わったときだけ)."""
        power = next(((r.level, r.message) for r in snap.rows if r.name == battery.DIAG_NAME),
                     None)
        key = (snap.level, snap.summary, snap.stopped, snap.drive, power)
        if key == self.header_key:      # 変わったときだけ作り直す
            return
        self.header_key = key
        if power is None:
            self.battery_label.setText('--')
            self.battery_label.setStyleSheet(f'color: {th.DIM};')
        else:
            self.battery_label.setText(battery.short_text(*power))
            color = th.LEVEL_COLOR[power[0]]
            self.battery_label.setStyleSheet(f'color: {color}; font-weight: bold;')
        hex_color = th.LEVEL_COLOR[snap.level]
        self.pill.setText(f'●  {snap.summary}')
        self.pill.setStyleSheet(f'color: {hex_color}; font-weight: bold;')
        names = {'swerve': 'スワーブ', 'omni': 'オムニ'}
        self.drive_label.setText(names.get(snap.drive, '(データ待ち)'))
        if snap.stopped:
            base, hover, text, label = th.GOOD, '#22c55e', '#ffffff', '▶  再開'
        else:
            base, hover, text, label = th.BAD, '#ef4444', '#ffffff', '■  停止(Esc)'
        if getattr(self.node, 'view_only', False):
            # 記録を見直しているときは押せない(記録のときに停止していたかだけを出す)
            self.stop_button.setEnabled(False)
            label = '停止中(記録)' if snap.stopped else '再生中(見るだけ)'
        self.stop_button.setText(label)
        self.stop_button.setStyleSheet(
            f'QPushButton {{ background: {base}; color: {text}; border: none; border-radius: 6px;'
            f' font-weight: bold; padding: 4px 18px; }}'
            f' QPushButton:hover {{ background: {hover}; }}')

    # ---- キー ----

    def keyPressEvent(self, event):
        if event.isAutoRepeat():        # 押しっぱなしのときに OS が繰り返す分は無視する
            return
        if event.key() in (Qt.Key_Escape, Qt.Key_Space):
            self.node.publish_stop(True)
        elif event.key() in (Qt.Key_Return, Qt.Key_Enter) and self.waypoints:
            self.start_route()          # 並べた経由地点を走る
        elif event.key() == Qt.Key_Backspace and self.waypoints:
            self.undo_point()
        elif event.key() in QT_KEYS:
            self.keys.add(QT_KEYS[event.key()])

    def keyReleaseEvent(self, event):
        if not event.isAutoRepeat() and event.key() in QT_KEYS:
            self.keys.discard(QT_KEYS[event.key()])

    def on_pad_key(self, name, pressed):
        """画面のキーをマウスで押した / 離した."""
        (self.keys.add if pressed else self.keys.discard)(name)

    def changeEvent(self, event):
        # ほかのウィンドウに移ったら、押していないことにする(離したことが届かないため)
        if event.type() == QEvent.ActivationChange and not self.isActiveWindow():
            self.keys.clear()
        super().changeEvent(event)

    def send_keys(self):
        """押しているキーから速度の指令を作って送る."""
        moving = {k for k in self.keys if k in KEY_DIRECTIONS}
        self.node.publish_keys(moving, 'shift' in self.keys)

    def closeEvent(self, event):
        self.keys.clear()
        self.node.publish_keys(set(), False)    # 閉じるときは止める
        super().closeEvent(event)


def spin(node):
    """ROS の受け取りを回し続ける(画面とは別のスレッドで)."""
    try:
        rclpy.spin(node)
    except ExternalShutdownException:   # 終了するとき
        pass
    except Exception:
        # 画面を閉じて rclpy を止めたのと、待ち受けの準備が重なると RCLError になる(害はない)。
        # 止めたあとのものだけ無視して、動いている間のまちがいは今までどおり出す
        if rclpy.ok():
            raise


def main(node_class=None, window_class=None):
    """ロボットコンソールを起動する(シミュレーターは node_class・window_class を差し替えて使う)."""
    rclpy.init()
    app = QApplication(sys.argv[:1])
    # 画面の処理の中でエラーが起きても、アプリごと落ちないようにする(内容は表示する)
    sys.excepthook = lambda *error: traceback.print_exception(*error)
    node = (node_class or ConsoleNode)()
    window = (window_class or ConsoleWindow)(node)
    signal.signal(signal.SIGINT, lambda *_: app.quit())     # ターミナルの Ctrl+C で閉じる
    thread = threading.Thread(target=spin, args=(node,), daemon=True)
    thread.start()
    window.show()
    code = app.exec_()      # シミュレーターの ./sim.sh check headless は、合否をここで返す
    node.publish_keys(set(), False)     # 走っている途中で閉じたときは、止める
    rclpy.try_shutdown()
    thread.join(timeout=1.0)
    node.destroy_node()
    return code


if __name__ == '__main__':
    main()
