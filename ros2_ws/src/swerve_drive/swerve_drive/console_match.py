"""
ロボットコンソールの、試合のための部品(#19 自動の手順、#20 試合のタイマーと赤・青).

    MatchBar   … 道具バー: 赤 / 青、試合の残り時間、開始 / 止める、リセット、スタート位置に合わせる
    RouteGroup … 「自動操縦」タブの「自動の手順」: 作る・保存・読み込む・実行
                 (地図で並べた経由地点を「走る」として足す。待つ・合図も足せる)

計算(手順のファイル、反転、実行、タイマー)は routes.py。画面への組み込みは robot_console.py。
"""

import os
import time

from PyQt5.QtCore import pyqtSignal, Qt
from PyQt5.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QGroupBox, QHBoxLayout, QLabel,
                             QLineEdit, QListWidget, QPushButton, QVBoxLayout, QWidget)

from . import console_theme as th
from . import routes as rt

TIME_COLORS = {'ready': th.TEXT, 'run': th.GOOD, 'last30': th.WARN, 'last10': th.BAD,
               'over': th.BAD}
TEAM_COLORS = {'red': '#dc2626', 'blue': '#2563eb'}


def _button(text, slot):
    """押すと slot を呼ぶボタン(キー操作をじゃましないよう、フォーカスを取らない)."""
    button = QPushButton(text)
    button.setFocusPolicy(Qt.NoFocus)
    button.clicked.connect(slot)
    return button


class MatchBar(QWidget):
    """道具バーに入れる、試合の部品."""

    teamChanged = pyqtSignal(str)
    started = pyqtSignal()          # 試合を始めた(止めたところから続けたときも)
    startPoseRequested = pyqtSignal()

    def __init__(self):
        """チームの切り替えと、試合のタイマーの並びを作る."""
        super().__init__()
        self.team = 'red'
        self.timer = rt.MatchTimer()
        row = QHBoxLayout(self)
        row.setContentsMargins(4, 0, 4, 0)
        self.team_button = _button('', self.toggle_team)
        self.team_button.setMinimumWidth(56)
        row.addWidget(self.team_button)
        row.addWidget(_button('スタートへ', self.startPoseRequested.emit))
        self.time_label = QLabel('3:00')
        self.time_label.setMinimumWidth(64)
        self.time_label.setAlignment(Qt.AlignCenter)
        row.addWidget(self.time_label)
        self.start_button = _button('▶', self.toggle_timer)
        self.start_button.setToolTip('試合のタイマーを始める / 止める')
        row.addWidget(self.start_button)
        reset = _button('↺', lambda: self.timer.reset())
        reset.setToolTip('タイマーを最初にもどす')
        row.addWidget(reset)
        for button in (self.start_button, reset):
            button.setFixedWidth(34)
        self.view_key = None
        self.paint_team()

    def toggle_team(self):
        """赤・青を切り替える."""
        self.team = 'blue' if self.team == 'red' else 'red'
        self.paint_team()
        self.teamChanged.emit(self.team)

    def paint_team(self):
        """チームのボタンを、チームの色にする."""
        self.team_button.setText(rt.TEAM_TEXT[self.team])
        self.team_button.setStyleSheet(
            f'QPushButton {{ background: {TEAM_COLORS[self.team]}; color: white; border: none;'
            ' border-radius: 6px; font-weight: bold; padding: 4px 10px; }')

    def toggle_timer(self):
        """タイマーを動かす・止める(動かし始めたら started を知らせる)."""
        now = time.monotonic()
        if self.timer.running:
            self.timer.pause(now)
        elif self.timer.remaining(now) > 0:
            self.timer.start(now)
            self.started.emit()

    def set_duration(self, seconds):
        """フィールドのファイルの試合の時間(まだ始めていないときだけ変える)."""
        if not self.timer.running and self.timer.used == 0.0 and \
                abs(self.timer.duration_s - seconds) > 1e-6:
            self.timer.reset(seconds)

    def refresh(self):
        """残り時間の表示を更新する(変わったときだけ描き直す)."""
        now = time.monotonic()
        left = self.timer.remaining(now)
        level = rt.time_level(left, self.timer.running)
        key = (rt.format_time(left), level, self.timer.running)
        if key == self.view_key:
            return
        self.view_key = key
        self.time_label.setText('終了' if level == 'over' else key[0])
        self.time_label.setStyleSheet(f'color: {TIME_COLORS[level]}; font-weight: bold;'
                                      ' font-size: 18px;')
        self.start_button.setText('❚❚' if self.timer.running else '▶')


class RouteGroup(QGroupBox):
    """「自動操縦」タブの「自動の手順」."""

    def __init__(self, window):
        """手順を作る・保存する・読み込む・実行する画面を作る."""
        super().__init__('自動の手順(作って保存し、「実行」か試合の開始で走る)')
        self.console = window           # ConsoleWindow(経由地点、チーム、向きの変え方を使う)
        self.route = rt.Route(team='red')
        column = QVBoxLayout(self)

        top = QHBoxLayout()
        self.choice = QComboBox()
        self.choice.setFocusPolicy(Qt.NoFocus)
        top.addWidget(self.choice, 1)
        top.addWidget(_button('読み込む', self.load))
        top.addWidget(_button('新しく', self.new))
        column.addLayout(top)

        self.info = QLabel('')
        self.info.setWordWrap(True)
        column.addWidget(self.info)
        self.steps = QListWidget()
        self.steps.setFocusPolicy(Qt.NoFocus)
        self.steps.setMinimumHeight(110)
        column.addWidget(self.steps)

        add = QHBoxLayout()
        add.addWidget(_button('並べた点を「走る」で足す', self.add_go))
        self.wait_box = QDoubleSpinBox()
        self.wait_box.setRange(0.1, 60.0)
        self.wait_box.setValue(1.0)
        self.wait_box.setSuffix(' 秒')
        self.wait_box.setFocusPolicy(Qt.ClickFocus)
        add.addWidget(self.wait_box)
        add.addWidget(_button('待つ', self.add_wait))
        column.addLayout(add)
        signal = QHBoxLayout()
        self.signal_box = QLineEdit()
        self.signal_box.setPlaceholderText('合図の文字(例: arm_open)')
        self.signal_box.setFocusPolicy(Qt.ClickFocus)
        signal.addWidget(self.signal_box, 1)
        signal.addWidget(_button('合図', self.add_signal))
        signal.addWidget(_button('1 つ消す', self.remove))
        column.addLayout(signal)

        save = QHBoxLayout()
        self.name_box = QLineEdit()
        self.name_box.setPlaceholderText('手順の名前')
        self.name_box.setFocusPolicy(Qt.ClickFocus)
        save.addWidget(self.name_box, 1)
        save.addWidget(_button('保存', self.save))
        column.addLayout(save)

        run = QHBoxLayout()
        self.run_button = _button('▶ 実行', self.run)
        run.addWidget(self.run_button)
        run.addWidget(_button('■ 止める', self.stop))
        self.with_match = QCheckBox('試合の開始で実行')
        self.with_match.setFocusPolicy(Qt.NoFocus)
        run.addWidget(self.with_match)
        column.addLayout(run)
        self.status = QLabel('')
        self.status.setWordWrap(True)
        column.addWidget(self.status)

        self.runner = rt.RouteRunner()
        self.refresh_choices()
        self.show_route()

    # ---- 手順を作る ----

    def team(self):
        """今選んでいるチーム."""
        return self.console.match_bar.team

    def mirror_axis(self):
        """赤・青で反転するときの軸(フィールドの情報から。なければ空)."""
        info = self.console.node.state.snapshot(time.monotonic(), with_history=False).field_info
        return (info or {}).get('mirror', '')

    def add_go(self):
        """自動操縦の地図で並べた経由地点を、移動の手順として足す."""
        points = list(self.console.waypoints)
        if not points:
            self.status.setText('先に「自動操縦」の地図をクリックして、経由地点を並べてください')
            return
        if self.team() != self.route.team:       # 手順は作ったチームの向きで覚える
            points = [rt.mirror_pose(p, self.mirror_axis()) for p in points]
        self.route.steps.append({'type': rt.GO, 'points': points})
        self.console.clear_points()
        self.show_route()

    def add_wait(self):
        """待つ手順を足す."""
        self.route.steps.append({'type': rt.WAIT, 'seconds': round(self.wait_box.value(), 2)})
        self.show_route()

    def add_signal(self):
        """合図の手順を足す."""
        text = self.signal_box.text().strip()
        if text:
            self.route.steps.append({'type': rt.SIGNAL, 'text': text})
            self.show_route()

    def remove(self):
        """選んだ手順(なければ最後)を消す."""
        row = self.steps.currentRow()
        if self.route.steps:
            self.route.steps.pop(row if 0 <= row < len(self.route.steps) else -1)
            self.show_route()

    def new(self):
        """新しい空の手順にする."""
        self.runner.stop()
        self.route = rt.Route(team=self.team())
        self.name_box.clear()
        self.show_route()

    # ---- 保存・読み込み ----

    def refresh_choices(self):
        """保存してある手順の一覧を読み直す."""
        current = self.choice.currentText()
        self.choice.clear()
        self.choice.addItems(rt.list_routes())
        index = self.choice.findText(current)
        if index >= 0:
            self.choice.setCurrentIndex(index)

    def save(self):
        """手順をファイルに保存する."""
        name = self.name_box.text().strip() or self.route.name
        self.route.name = name
        self.route.turn = self.console.current_turn()
        self.route.waypoints = self.console.current_waypoints()
        path = rt.route_path(name)
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w', encoding='utf-8') as f:
                f.write(rt.dump_route(self.route))
        except OSError as e:
            self.status.setText(f'保存できませんでした: {e}')
            return
        self.refresh_choices()
        self.choice.setCurrentText(os.path.basename(path)[:-5])
        self.status.setText(f'保存しました({path})')

    def load(self):
        """選んだ手順をファイルから読み込む."""
        name = self.choice.currentText()
        if not name:
            return
        try:
            with open(rt.route_path(name), encoding='utf-8') as f:
                self.route = rt.load_route(f.read())
        except (OSError, rt.RouteError) as e:
            self.status.setText(f'読み込めませんでした: {e}')
            return
        self.name_box.setText(name)
        self.console.set_turn(self.route.turn)
        self.console.set_waypoints(self.route.waypoints)
        self.status.setText(f'「{name}」を読み込みました')
        self.show_route()

    # ---- 実行 ----

    def run(self):
        """今のチームに合わせて(反転して)手順を走らせ始める."""
        steps = rt.steps_for_team(self.route, self.team(), self.mirror_axis())
        if not steps:
            self.status.setText('手順が空です')
            return
        self.runner.start(steps)
        self.status.setText('実行を始めました')

    def stop(self):
        """手順を止める(自動操縦のゴールも取り消す)."""
        if self.runner.active:
            self.runner.stop()
            self.console.node.cancel_goal()
            self.status.setText('止めました')

    def tick(self, now, snap):
        """30 回/秒。実行中なら、次の手順に進める(update は Qt の名前なので使わない)."""
        if not self.runner.active:
            return
        for action, value in self.runner.update(now, snap.nav_phase):
            if action == 'go':
                self.console.node.send_route(value, self.route.turn,
                                             self.route.waypoints == 'stop')
            elif action == 'signal':
                self.console.node.publish_signal(value)
            elif action == 'done':
                self.status.setText('手順が全部終わりました')
            elif action == 'failed':
                self.status.setText(f'{value}(理由は上の自動操縦の状態を見る)')
        if self.runner.active:
            index, count = self.runner.progress()
            step = self.runner.steps[index - 1] if index else None
            self.status.setText(f'実行中: {index} / {count} 番目'
                                + (f'({rt.step_text(step)})' if step else ''))
            self.steps.setCurrentRow(index - 1)

    def show_route(self):
        """手順の一覧と説明を表示し直す."""
        self.steps.clear()
        self.steps.addItems([f'{i + 1}. {rt.step_text(step)}'
                             for i, step in enumerate(self.route.steps)])
        self.info.setText(f'「{self.route.name}」 {rt.TEAM_TEXT[self.route.team]}で作った手順'
                          f'(反対のチームで走るときは反転する)。{len(self.route.steps)} 個')
        self.preview()

    def preview(self):
        """地図に、今のチームで走る点を出す(紫の薄い点線)."""
        steps = rt.steps_for_team(self.route, self.team(), self.mirror_axis())
        self.console.trail.route_preview = [s['points'] for s in steps if s['type'] == rt.GO]
        self.console.trail.update()
