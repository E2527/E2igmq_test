"""
シミュレーター: ロボットコンソールの全部の機能 + シミュレーションを操る機能(PC で、実機なしで使う).

    ./sim.sh                                  # ふつうはこれで開く
    ros2 run swerve_drive simulator           # 直接開く(シミュレーションのノードは別に起動しておく)

ロボットコンソール(robot_console.py)と同じ画面に、「シミュレーション」のタブを足したもの:
    ロボットを置く … 地図をクリック(ドラッグで向き)、またはフィールドのスタート位置のボタン
    障害物を置く   … 地図をクリック。シミュレーション用の LiDAR に映る(地図には入らない)
    わざと故障させる … STM32 を止める / 状態に NaN / 通信を落とす / タイヤの滑り / 向きのずれ /
                     LiDAR のばらつき / バッテリーの電圧
    ずれ           … 本当の位置(灰色の三角)と、オドメトリから見た位置のずれ
    動作チェック   … 自動操縦の 16 ケース(robot_nav の README)を自動で走らせて、合格・不合格を出す
                     (nav_check.py。./sim.sh nav check なら、開いたらすぐ始める。
                     ./sim.sh check 15 x5 なら、15 番だけを 5 回くり返す)
    計算の重さ     … PC が重いときに、自動操縦(MPPI・AMCL)などの計算を軽くする(load_settings.py)。
                     保存して ./sim.sh を起動し直すと反映(画面の描き直しの回数だけは、すぐ反映)

出すもの: /sim/teleport(置き直し)、/sim/obstacles(障害物)、/sim/faults(故障)、
          battery(バッテリーの電圧のふり。battery_monitor が見る)
見るもの: /sim/truth(本当の位置)、/sim/start_poses(スタート位置)
シミュレーションの世界は field_map の sim_world_node / fake_lidar、STM32 のふりは fake_modules など。

実機を動かすときは、シミュレーターではなくロボットコンソール(./console.sh)を使う。
"""

import json
import math
import os
import time

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from geometry_msgs.msg import PoseStamped
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (QAbstractItemView, QApplication, QCheckBox, QComboBox, QDoubleSpinBox,
                             QFormLayout, QGridLayout, QGroupBox, QHBoxLayout, QHeaderView,
                             QLabel, QMessageBox, QProgressBar, QPushButton, QScrollArea,
                             QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from . import console_theme as th
from . import load_settings as ls
from . import nav_check as nc
from . import robot_console as rc
from . import routes as rt
from . import sim_faults as sf
from .load_box import LoadBox

# 動作チェックの結果を保存するところ(環境変数 CHECK_DIR で変えられる)
CHECK_DIR = os.path.expanduser('~/ros2_ws/check_results')
CHECK_AUTO_DELAY_S = 5.0    # ./sim.sh nav check: 自動操縦が起動してから、これだけ待って始める
# ./sim.sh check headless: これだけ待っても自動操縦の準備ができなければ、あきらめて閉じる [s]
# (CI で、いつまでも終わらないのを防ぐ。ふつうは 20 秒くらいで準備ができる)
CHECK_START_TIMEOUT_S = 180.0
# バッテリーの電圧のふりの初めの値 [V](LiPo 6S を 1 セル 4.0 V まで使ったくらい)
BATTERY_START_V = 24.0
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class SimulatorNode(rc.ConsoleNode):
    """ロボットコンソールのノード + シミュレーションとのやり取り."""

    def __init__(self):
        """ロボットコンソールのノードに、置き直し・故障・障害物のトピックを足す."""
        super().__init__()
        self.start_poses = {}
        self.teleport_pub = self.create_publisher(PoseStamped, '/sim/teleport', 10)
        self.faults_pub = self.create_publisher(String, sf.FAULT_TOPIC, LATCHED)
        self.obstacles_pub = self.create_publisher(String, '/sim/obstacles', LATCHED)
        self.battery_pub = self.create_publisher(BatteryState, 'battery', 10)
        self.create_subscription(PoseStamped, '/sim/truth', self.on_truth, 10)
        self.create_subscription(String, '/sim/start_poses', self.on_start_poses, LATCHED)

    def on_truth(self, msg):
        """本当の位置(/sim/truth)を覚えておく."""
        p = msg.pose
        self.state.set_truth(p.position.x, p.position.y, rc.yaw_of(p.orientation),
                             time.monotonic())

    def on_start_poses(self, msg):
        """フィールドのスタート位置の一覧を覚えておく."""
        try:
            data = json.loads(msg.data)
            self.start_poses = {str(k): (float(v[0]), float(v[1]), math.radians(float(v[2])))
                                for k, v in data.items()}
        except (ValueError, TypeError, AttributeError, IndexError):
            self.start_poses = {}

    def teleport(self, x, y, yaw):
        """ロボットを (x, y, 向き) に置き直すように頼む."""
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.teleport_pub.publish(msg)

    def publish_battery(self, voltage):
        """バッテリーの電圧のふり(実機では、電圧を測る部品のノードが出す)."""
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = float(voltage)
        msg.present = True
        self.battery_pub.publish(msg)

    def publish_faults(self, faults):
        """わざと故障させる設定を出す(変わったらログにも残す)."""
        text = sf.dump_faults(faults)
        if text != getattr(self, 'last_faults_text', None):
            self.last_faults_text = text
            self.get_logger().info(f'シミュレーション: 故障の設定 {text}')
        self.faults_pub.publish(String(data=text))

    def publish_obstacles(self, circles):
        """障害物の一覧(円 [x, y, 半径])を出す(ログにも残す)."""
        text = json.dumps([list(c) for c in circles])
        self.get_logger().info(f'シミュレーション: 障害物 {len(circles)} 個 {text}')
        self.obstacles_pub.publish(String(data=text))


class SimulatorWindow(rc.ConsoleWindow):
    """ロボットコンソールの画面 + 「シミュレーション」のタブ."""

    TITLE = 'シミュレーター'
    SIDE_WIDTH = 690            # 「シミュレーション」のタブの分だけ広くする

    def __init__(self, node):
        """ロボットコンソールの画面に、シミュレーションの部品を足す."""
        self.obstacles = []
        self.fault_boxes = {}       # (ID, 'dead' / 'nan') → チェックボックス
        self.pose_buttons = {}      # スタート位置の名前 → ボタン
        self.checker = nc.CheckRunner(load_route=load_saved_route)
        self.check_auto = os.environ.get('SIM_CHECK') == '1'    # ./sim.sh nav check
        # ./sim.sh check headless / exit: チェックが終わったら閉じて、合否を終了コードで返す(CI 用)
        self.check_exit = os.environ.get('SIM_CHECK_EXIT') == '1'
        self.opened_at = time.monotonic()
        # ./sim.sh check 15 x5 のケース(SIM_CHECK_CASES)と回数(SIM_CHECK_TIMES)
        self.check_preset, self.check_preset_error = check_preset_from_env(os.environ)
        self.nav_ready_since = None
        super().__init__(node)
        self.trail.pointPicked.connect(self.on_point_picked)
        self.send_faults()          # 起動したときは故障なし(前に残っていた設定を消す)
        self.node.publish_obstacles([])

    # ---- 部品 ----

    def extra_toolbar(self, bar):
        """道具バーに「シミュレーション」の印と、動作チェックの進み具合・注意の表示を足す."""
        bar.addSeparator()
        self.sim_badge = QLabel('  シミュレーション  ')
        self.sim_badge.setStyleSheet(f'background: {th.ACCENT_2}; color: white; font-weight: bold;'
                                     ' border-radius: 4px; padding: 3px 6px;')
        bar.addWidget(self.sim_badge)
        # 動作チェックの進み具合(どのタブを見ていても分かるように)
        self.check_badge = QLabel('')
        self.check_badge.setStyleSheet(f'color: {th.ACCENT}; font-weight: bold; padding: 0 6px;')
        bar.addWidget(self.check_badge)
        self.warn_label = QLabel('')
        self.warn_label.setStyleSheet(f'color: {th.BAD}; font-weight: bold;')
        bar.addWidget(self.warn_label)

    def extra_tabs(self, tabs):
        """「シミュレーション」タブ(置く・故障・障害物・動作チェック)を足す."""
        page = QWidget()
        column = QVBoxLayout(page)

        place = QGroupBox('ロボットを置く')
        place_layout = QVBoxLayout(place)
        pick = QPushButton('地図をクリックして置く(ドラッグで向き)')
        pick.clicked.connect(lambda: self.start_pick(
            'pose', '地図をクリックして置きます(ドラッグすると向き)'))
        place_layout.addWidget(pick)
        self.pose_row = QHBoxLayout()
        origin = QPushButton('原点 (0, 0)')
        origin.clicked.connect(lambda: self.node.teleport(0.0, 0.0, 0.0) or self.after_teleport())
        self.pose_row.addWidget(origin)
        place_layout.addLayout(self.pose_row)
        self.error_label = QLabel('ずれ: --')
        place_layout.addWidget(self.error_label)
        column.addWidget(place)

        obstacles = QGroupBox('障害物を置く(LiDAR に映る。地図には入らない)')
        obs_layout = QFormLayout(obstacles)
        self.obstacle_radius = self.spin(0.02, 2.0, 0.15, 0.05, ' m')
        obs_layout.addRow('半径', self.obstacle_radius)
        buttons = QHBoxLayout()
        add = QPushButton('地図をクリックして置く')
        add.clicked.connect(lambda: self.start_pick('point', '地図をクリックして障害物を置きます'))
        clear = QPushButton('全部消す')
        clear.clicked.connect(self.clear_obstacles)
        buttons.addWidget(add)
        buttons.addWidget(clear)
        obs_layout.addRow(buttons)
        column.addWidget(obstacles)

        faults = QGroupBox('わざと故障させる')
        fault_layout = QVBoxLayout(faults)
        self.fault_grid = QGridLayout()
        self.fault_grid.addWidget(QLabel('STM32'), 0, 0)
        self.fault_grid.addWidget(QLabel('止める'), 0, 1)
        self.fault_grid.addWidget(QLabel('状態に NaN'), 0, 2)
        fault_layout.addLayout(self.fault_grid)
        form = QFormLayout()
        self.drop = self.spin(0, 100, 0, 10, ' %', decimals=0)
        form.addRow('状態を落とす割合', self.drop)
        self.slip = self.spin(0, 90, 0, 5, ' %', decimals=0)
        form.addRow('タイヤの滑り', self.slip)
        self.drift = self.spin(-30, 30, 0, 0.5, ' °/秒', decimals=1)
        form.addRow('向きのずれ', self.drift)
        self.lidar_noise = self.spin(0, 0.5, 0.01, 0.01, ' m')
        form.addRow('LiDAR のばらつき', self.lidar_noise)
        fault_layout.addLayout(form)
        for box in (self.drop, self.slip, self.drift, self.lidar_noise):
            box.valueChanged.connect(self.send_faults)
        reset = QPushButton('故障を全部なくす')
        reset.clicked.connect(self.reset_faults)
        fault_layout.addWidget(reset)
        column.addWidget(faults)

        power = QGroupBox('バッテリー(電圧を変えて、注意・エラーが出るか試す)')
        power_form = QFormLayout(power)
        self.battery_on = QCheckBox('電圧を送る(外すと「届いていない」を試せる)')
        self.battery_on.setChecked(True)
        power_form.addRow(self.battery_on)
        self.battery_v = self.spin(0, 60, BATTERY_START_V, 0.2, ' V', decimals=1)
        power_form.addRow('電圧', self.battery_v)
        column.addWidget(power)
        self.battery_sent = 0.0
        column.addWidget(self.make_check_group())
        column.addWidget(self.make_load_group())
        column.addStretch(1)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(page)
        scroll.setFocusPolicy(Qt.NoFocus)
        tabs.addTab(scroll, 'シミュレーション')
        tabs.setCurrentWidget(scroll)

    def make_load_group(self):
        """計算の重さの部分(PC が重いときに軽くする。保存して ./sim.sh を起動し直すと反映)."""
        group = QGroupBox('計算の重さ(PC が重いときに軽くする。保存して ./sim.sh を起動し直すと反映)')
        layout = QVBoxLayout(group)
        self.load_box = LoadBox(self.load_values(), sim=True)
        layout.addWidget(self.load_box)
        buttons = QHBoxLayout()
        reset = QPushButton('ふだんの値にもどす(保存したものを消す)')
        reset.clicked.connect(self.reset_load)
        save = QPushButton('保存')
        save.clicked.connect(self.save_load)
        buttons.addWidget(reset)
        buttons.addStretch(1)
        buttons.addWidget(save)
        layout.addLayout(buttons)
        note = QLabel(f'保存先: {ls.sim_path()}(シミュレーションだけに使う。実機の設定は drive_setup で)')
        note.setWordWrap(True)
        layout.addWidget(note)
        return group

    @staticmethod
    def default_load_values():
        """保存していないときの値(パッケージの nav2_params.yaml と、ノードのふだんの値)."""
        values = dict(ls.SIM_DEFAULTS)
        try:
            path = os.path.join(get_package_share_directory('robot_nav'), 'config',
                                'nav2_params.yaml')
            with open(path, encoding='utf-8') as f:
                values.update(ls.read_nav2(f.read()))
        except (PackageNotFoundError, OSError, KeyError, TypeError):
            # robot_nav がない・読めないときは、「標準」の値
            values.update({key: value for key, value in
                           ls.PRESETS['標準(なめらか・重い)'].items() if key in ls.NAV_KEYS})
        return values

    def load_values(self):
        """今の設定(保存したものがあればそれ、なければふだんの値)."""
        values = self.default_load_values()
        values.update(ls.load_sim())
        return values

    def save_load(self):
        """sim_load.yaml に保存する。画面の描き直しの回数は、すぐ変える."""
        values = self.load_box.values()
        problems = ls.check(values)
        if problems:
            QMessageBox.warning(self, '保存できません', '\n'.join(problems))
            return
        path = ls.sim_path()
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w', encoding='utf-8') as f:
                f.write(ls.dump_sim(values))
        except OSError as e:
            QMessageBox.critical(self, '保存できませんでした', str(e))
            return
        self.view_timer.setInterval(int(1000 / values['view_fps']))
        QMessageBox.information(self, '保存しました',
                                f'{path} に保存しました。\n'
                                '自動操縦などの計算は、./sim.sh を起動し直すと反映されます'
                                '(画面の描き直しの回数は、もう変わっています)。')

    def reset_load(self):
        """保存したものを消して、ふだんの値にもどす."""
        path = ls.sim_path()
        try:
            if os.path.isfile(path):
                os.remove(path)
        except OSError as e:    # 保存と同じく、消せなくても画面は落とさずに知らせる
            QMessageBox.critical(self, 'もどせませんでした', str(e))
            return
        values = self.default_load_values()
        self.load_box.set_values(values)
        self.view_timer.setInterval(int(1000 / values['view_fps']))
        QMessageBox.information(self, 'もどしました',
                                'ふだんの値にもどしました(./sim.sh を起動し直すと反映)。')

    def make_check_group(self):
        """動作チェックの部分(ケースの選択・進み具合・結果の表)を作る."""
        group = QGroupBox('動作チェック(自動操縦の 16 ケースを自動で走らせる。./sim.sh nav で)')
        layout = QVBoxLayout(group)
        top = QHBoxLayout()
        self.check_choice = QComboBox()
        self.check_choice.setFocusPolicy(Qt.NoFocus)
        # 選んだものごとに、走らせるケース(nc.CASES の場所)の並びを持たせる
        self.check_choice.addItem('全部(1〜16)', list(range(len(nc.CASES))))
        for i, case in enumerate(nc.CASES):
            self.check_choice.addItem(f'{case.number}. {case.name}', [i])
        top.addWidget(self.check_choice, 1)
        top.addWidget(QLabel('くり返し'))
        self.check_times = self.spin(1, nc.MAX_TIMES, 1, 1, ' 回', decimals=0)
        self.check_times.setToolTip('たまにしか失敗しないケースを、何回も走らせて確かめる')
        top.addWidget(self.check_times)
        start = QPushButton('▶ チェック開始')
        start.setFocusPolicy(Qt.NoFocus)
        start.clicked.connect(self.start_check)
        top.addWidget(start)
        stop = QPushButton('■ 止める')
        stop.setFocusPolicy(Qt.NoFocus)
        stop.clicked.connect(self.stop_check)
        top.addWidget(stop)
        layout.addLayout(top)
        self.check_label = QLabel('地図の空いている場所に置き直しながら走ります。'
                                  '走っている間は、ロボットや地図をさわらないでください')
        self.apply_check_preset()
        self.check_label.setWordWrap(True)
        self.check_bar = QProgressBar()
        self.check_bar.setRange(0, 1000)
        self.check_bar.setValue(0)
        self.check_bar.setFormat('')
        layout.addWidget(self.check_bar)
        layout.addWidget(self.check_label)
        self.check_table = QTableWidget(0, 5)
        self.check_table.setHorizontalHeaderLabels(['#', 'ケース', '結果', '時間', '理由'])
        self.check_table.verticalHeader().setVisible(False)
        self.check_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.check_table.setFocusPolicy(Qt.NoFocus)
        self.check_table.setMinimumHeight(220)
        header = self.check_table.horizontalHeader()
        for col in range(4):
            header.setSectionResizeMode(col, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(4, QHeaderView.Stretch)
        layout.addWidget(self.check_table)
        return group

    @staticmethod
    def spin(low, high, value, step, suffix, decimals=2):
        """数を入れる箱を作る."""
        box = QDoubleSpinBox()
        box.setRange(low, high)
        box.setDecimals(decimals)
        box.setSingleStep(step)
        box.setValue(value)
        box.setSuffix(suffix)
        box.setKeyboardTracking(False)
        box.setFocusPolicy(Qt.ClickFocus)
        return box

    # ---- ロボットを置く・障害物 ----

    def go_to_start(self):
        """選んでいるチームのスタート位置に置き直す(AMCL には sim_world_node が知らせる)."""
        pose = self.team_start_pose()
        if pose is not None:
            self.node.teleport(*pose)
            self.after_teleport()

    def on_pose_picked(self, mode, x, y, yaw):
        """地図で点を選んだ: ロボットを置くモードなら置き直す."""
        if mode == 'pose':
            self.node.teleport(x, y, yaw)
            self.after_teleport()
        else:
            super().on_pose_picked(mode, x, y, yaw)

    def after_teleport(self):
        """置き直したあと: 軌跡を消して、キー操作をこの画面に戻す."""
        self.node.state.clear_trail()       # 前の場所からの軌跡は残さない
        self.setFocus()

    def on_point_picked(self, x, y):
        """地図をクリックした場所に障害物を置く."""
        self.obstacles.append((round(x, 3), round(y, 3), round(self.obstacle_radius.value(), 3)))
        self.trail.obstacles = list(self.obstacles)
        self.node.publish_obstacles(self.obstacles)
        self.setFocus()

    def clear_obstacles(self):
        """障害物を全部消す."""
        self.obstacles = []
        self.trail.obstacles = []
        self.node.publish_obstacles([])

    # ---- 故障 ----

    def current_faults(self):
        """画面のチェックボックスと数から、わざと故障させる設定を作る."""
        faults = dict(sf.DEFAULTS)
        faults['dead'] = frozenset(i for (i, kind), box in self.fault_boxes.items()
                                   if kind == 'dead' and box.isChecked())
        faults['nan'] = frozenset(i for (i, kind), box in self.fault_boxes.items()
                                  if kind == 'nan' and box.isChecked())
        faults['drop'] = self.drop.value() / 100.0
        faults['slip'] = self.slip.value() / 100.0
        faults['drift_deg_s'] = self.drift.value()
        faults['lidar_noise'] = self.lidar_noise.value()
        return faults

    def send_faults(self, *_):
        """画面の故障の設定を送る."""
        self.node.publish_faults(self.current_faults())

    def reset_faults(self):
        """故障の設定を全部元に戻す."""
        for box in self.fault_boxes.values():
            box.blockSignals(True)
            box.setChecked(False)
            box.blockSignals(False)
        for spin, value in ((self.drop, 0), (self.slip, 0), (self.drift, 0),
                            (self.lidar_noise, 0.01)):
            spin.blockSignals(True)
            spin.setValue(value)
            spin.blockSignals(False)
        self.send_faults()

    def update_fault_rows(self, snap):
        """見つかった STM32 ごとに、「止める」「NaN」のチェックボックスを並べる."""
        for row in snap.stm_rows:
            if (row.dev_id, 'dead') in self.fault_boxes:
                continue
            r = self.fault_grid.rowCount()
            self.fault_grid.addWidget(QLabel(f'stm{row.dev_id}'), r, 0)
            for c, kind in ((1, 'dead'), (2, 'nan')):
                box = QCheckBox()
                box.setFocusPolicy(Qt.NoFocus)
                box.toggled.connect(self.send_faults)
                self.fault_grid.addWidget(box, r, c)
                self.fault_boxes[(row.dev_id, kind)] = box

    def update_pose_buttons(self):
        """フィールドのスタート位置ごとに、置き直しのボタンを作る."""
        for name, pose in sorted(self.node.start_poses.items()):
            if name in self.pose_buttons:
                continue
            button = QPushButton(f'スタート: {name}')
            button.setFocusPolicy(Qt.NoFocus)
            button.clicked.connect(lambda _=False, n=name: (
                self.node.teleport(*self.node.start_poses[n]), self.after_teleport()))
            self.pose_row.addWidget(button)
            self.pose_buttons[name] = button

    # ---- 動作チェック ----

    def start_check(self):
        """選んだケース(または全部)の動作チェックを始める."""
        picked = [nc.CASES[i] for i in self.check_choice.currentData()]
        times = int(self.check_times.value())
        cases = nc.repeat_cases(picked, times)
        self.check_table.setRowCount(0)
        self.route_group.stop()             # 自動の手順と一緒には走らせない
        self.checker.start(cases)
        self.check_label.setText(f'{len(cases)} ケースを始めます'
                                 + (f'({len(picked)} ケースを {times} 回くり返す)'
                                    if times > 1 else ''))
        self.node.get_logger().info('動作チェック: ' + ', '.join(str(c.number) for c in cases)
                                    + ' を始めます')

    def apply_check_preset(self):
        """./sim.sh check 15 x5 で渡されたケースと回数を、画面の選択に入れておく."""
        if self.check_preset_error:
            self.check_label.setText(f'⚠ ./sim.sh で渡されたケース: {self.check_preset_error}'
                                     '(全部を走らせます)')
        indexes, times = self.check_preset
        self.check_times.setValue(times)
        if indexes is None:
            return
        # findData は Qt の型に変えて比べるので、リストは自分で比べる
        choices = [self.check_choice.itemData(i) for i in range(self.check_choice.count())]
        found = choices.index(indexes) if indexes in choices else -1
        if found < 0:       # 3,15 のように 2 つ以上なら、選択肢を 1 つ足す
            # 9 番は 2 つあるので、同じ番号は 1 回だけ出す
            numbers = ', '.join(dict.fromkeys(str(nc.CASES[i].number) for i in indexes))
            self.check_choice.addItem(f'選んだケース({numbers})', indexes)
            found = self.check_choice.count() - 1
        self.check_choice.setCurrentIndex(found)

    def stop_check(self):
        """動作チェックを途中で止める."""
        if self.checker.active:
            self.do_check_actions(self.checker.stop())
            self.finish_check('止めました')

    def check_team(self, snap):
        """(チーム, スタート位置 (x, y, 向き rad) か None, 赤・青の反転の向き)."""
        info = snap.field_info or {}
        team = self.match_bar.team
        pose = (info.get('start_poses') or {}).get(team)
        start = (float(pose[0]), float(pose[1]), math.radians(float(pose[2]))) if pose else None
        return team, start, info.get('mirror', '')

    def tick_check(self, now, snap):
        """タイマーで毎回: 動作チェックを 1 回分進める(./sim.sh check なら、準備ができたら自動で始める)."""
        if self.check_auto and not self.checker.active:
            ready = snap.nav_ready and snap.grid is not None and snap.truth is not None
            self.nav_ready_since = (self.nav_ready_since or now) if ready else None
            waited = now - self.nav_ready_since if self.nav_ready_since is not None else 0.0
            if waited > CHECK_AUTO_DELAY_S:
                self.check_auto = False
                self.start_check()
            elif self.check_exit and now - self.opened_at > CHECK_START_TIMEOUT_S:
                self.check_auto = False
                self.node.get_logger().error(
                    f'動作チェック: {CHECK_START_TIMEOUT_S:.0f} 秒待っても自動操縦の準備が'
                    'できないので、始めずに閉じます')
                self.quit_after_check(nc.EXIT_NOT_STARTED)
        if not self.checker.active:
            return
        team, start, axis = self.check_team(snap)
        self.do_check_actions(self.checker.update(now, snap, start, axis, team))
        self.show_check_progress(now)

    def show_check_progress(self, now):
        """動作チェックの進み具合(バーと文字)を更新する."""
        st = self.checker.status(now)
        self.check_bar.setValue(int(st.fraction * 1000))
        if not self.checker.active:
            self.check_bar.setFormat(f'{st.passed + st.failed + st.skipped} / {st.count} 終わり'
                                     if st.count else '')
            self.check_badge.setText('')
            return
        self.check_bar.setFormat(f'{st.index} / {st.count} ケース目  {st.fraction * 100:.0f} %'
                                 f'  残り約 {nc.format_duration(st.remaining_s)}')
        self.check_label.setText(st.text())
        self.check_badge.setText(f'動作チェック {st.index} / {st.count}'
                                 f'(残り約 {nc.format_duration(st.remaining_s)})'
                                 f'  合格 {st.passed}・不合格 {st.failed}')

    def do_check_actions(self, actions):
        """動作チェックが頼んだこと(置き直し・故障・障害物・ゴールなど)をする."""
        for action in actions:
            kind, value = action[0], action[1]
            if kind == 'teleport':
                self.node.teleport(*value)
                self.after_teleport()
                self.trail.route_preview = [s['points'] for s in self.checker.steps
                                            if s['type'] == rt.GO]
            elif kind == 'faults':
                self.node.publish_faults(value)
            elif kind == 'obstacles':
                self.trail.obstacles = list(value)
                self.node.publish_obstacles(value)
            elif kind == 'go':
                self.node.send_route(value, action[2], action[3])
            elif kind == 'signal':
                self.node.publish_signal(value)
            elif kind == 'cancel':
                self.node.cancel_goal()
            elif kind == 'result':
                self.add_check_row(value)
            elif kind == 'done':
                self.finish_check(value)

    def add_check_row(self, result):
        """結果の表に 1 行足す(合格は緑、不合格は赤)."""
        colors = {nc.PASS: th.GOOD, nc.FAIL: th.BAD, nc.SKIP: th.DIM}
        row = self.check_table.rowCount()
        self.check_table.insertRow(row)
        cells = list(result.row())
        if self.check_times.value() > 1:
            cells[1] += f'({nc.attempt_numbers(self.checker.results)[-1]} 回目)'
        for col, text in enumerate(cells):
            item = QTableWidgetItem(text)
            if col == 2:
                item.setForeground(QColor(colors[result.result]))
            item.setToolTip(text)
            self.check_table.setItem(row, col, item)
        self.check_table.scrollToBottom()
        # rclpy は、同じ行から重さ(INFO・WARN)の違うログを出すと ValueError になるので、行を分ける
        # (前は、合格のあとに不合格が出ると落ちて、その不合格がログに残らなかった)
        log = self.node.get_logger()
        text = '動作チェックの結果: ' + ' | '.join(result.row())
        if result.result == nc.FAIL:
            log.warning(text)
        else:
            log.info(text)

    def finish_check(self, text):
        """動作チェックが終わったら、画面の故障・障害物の設定に戻す."""
        # チェックの前の、画面の故障・障害物の設定に戻す
        self.send_faults()
        self.trail.obstacles = list(self.obstacles)
        self.node.publish_obstacles(self.obstacles)
        self.route_group.preview()
        saved = ''
        if self.checker.results:
            snap = self.node.state.snapshot(time.monotonic(), with_history=False)
            saved = save_check_report(nc.report_text(self.checker.results, snap.drive))
        self.check_label.setText(text + (f'\n結果を保存しました: {saved}' if saved else ''))
        self.node.get_logger().info(f'動作チェック: {text}')
        self.show_check_progress(time.monotonic())
        if self.check_exit:
            self.quit_after_check(nc.exit_code(self.checker.results))

    def quit_after_check(self, code):
        """./sim.sh check headless / exit: 少し待って(ログを書き終えてから)、終了コードを付けて閉じる."""
        self.check_exit = False     # 2 回閉じない
        self.node.get_logger().info(f'動作チェック: 閉じます(終了コード {code})')
        QTimer.singleShot(1000, lambda: QApplication.instance().exit(code))

    # ---- 表示 ----

    def on_refresh(self, snap):
        """画面の更新のたびに: 動作チェックを進め、電池の電圧(シミュレーション)を送る."""
        now = time.monotonic()
        self.tick_check(now, snap)
        if self.battery_on.isChecked() and now - self.battery_sent >= 1.0:
            self.battery_sent = now
            self.node.publish_battery(self.battery_v.value())
        self.update_fault_rows(snap)
        self.update_pose_buttons()
        if snap.truth is not None:
            x, y, yaw = snap.map_pose
            tx, ty, tyaw = snap.truth
            dist = math.hypot(x - tx, y - ty)
            dyaw = math.degrees(math.atan2(math.sin(yaw - tyaw), math.cos(yaw - tyaw)))
            self.error_label.setText(f'ずれ(本当の位置 = 灰色の三角): {dist * 100:.1f} cm、'
                                     f'向き {dyaw:+.1f}°')
        else:
            self.error_label.setText('ずれ: 本当の位置(/sim/truth)が届いていません')
        # 実機の stm_bridge の知らせが来ていたら、シミュレーターを使っていいか注意する
        real = any(r.name.startswith('stm_bridge') for r in snap.rows)
        self.warn_label.setText('  ⚠ 実機の stm_bridge が動いています。実機はロボットコンソールで'
                                if real else '')


def load_saved_route(name):
    """「自動の手順」で保存した手順(なければ None)。動作チェックのケース 2 で使う."""
    try:
        with open(rt.route_path(name), encoding='utf-8') as f:
            return rt.load_route(f.read())
    except (OSError, rt.RouteError):
        return None


def check_preset_from_env(env):
    """./sim.sh check 15 x5 が渡す環境変数から ((nc.CASES の場所の並び か None, 回数), まちがい)."""
    cases, times, error = nc.preset_from_env(env)
    indexes = None if cases is None else [i for i, c in enumerate(nc.CASES) if c in cases]
    return (indexes, times), error


def save_check_report(text):
    """動作チェックの結果をファイルに書く。書いた場所(書けなければ空)を返す."""
    directory = os.environ.get('CHECK_DIR') or CHECK_DIR
    path = os.path.join(directory, time.strftime('check_%Y%m%d_%H%M%S.txt'))
    try:
        os.makedirs(directory, exist_ok=True)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text)
    except OSError:
        return ''
    return path


def main():
    """シミュレーターを起動する(ロボットコンソールに、シミュレーション用の部品を足したもの)."""
    return rc.main(SimulatorNode, SimulatorWindow)


if __name__ == '__main__':
    main()
