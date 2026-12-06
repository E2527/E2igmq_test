"""
ロボットコンソールの、試合のための部品(#19 自動の手順、#20 試合のタイマーと赤・青).

    MatchBar   … 道具バー: 赤 / 青、試合の残り時間、開始 / 止める、リセット、スタート位置に合わせる
    RouteGroup … 「自動操縦」タブの「自動の手順」: 作る・保存・読み込む・実行
                 (地図で並べた経由地点を「走る」として足す。待つ・合図も足せる。
                  日本語で頼んで、LM Studio の LLM に作らせることもできる)

計算(手順のファイル、反転、実行、タイマー)は routes.py、LLM に頼むところは route_llm.py。
画面への組み込みは robot_console.py。
"""

import os
import threading
import time

from PyQt5.QtCore import pyqtSignal, Qt
from PyQt5.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QGroupBox, QHBoxLayout, QLabel,
                             QLineEdit, QListWidget, QPushButton, QVBoxLayout, QWidget)

from . import console_theme as th
from . import route_llm as rl
from . import routes as rt

TIME_COLORS = {'ready': th.TEXT, 'run': th.GOOD, 'last30': th.WARN, 'last10': th.BAD,
               'over': th.BAD}
TEAM_COLORS = {'red': '#dc2626', 'blue': '#2563eb'}


def _button(text, slot):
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
        self.team = 'blue' if self.team == 'red' else 'red'
        self.paint_team()
        self.teamChanged.emit(self.team)

    def paint_team(self):
        self.team_button.setText(rt.TEAM_TEXT[self.team])
        self.team_button.setStyleSheet(
            f'QPushButton {{ background: {TEAM_COLORS[self.team]}; color: white; border: none;'
            ' border-radius: 6px; font-weight: bold; padding: 4px 10px; }')

    def toggle_timer(self):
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

        ask = QHBoxLayout()
        self.ask_box = QLineEdit()
        self.ask_box.setPlaceholderText('日本語で頼む(例: 台の下を通って柱の左へ。'
                                        '着いたら 1 秒待って arm_open)')
        self.ask_box.setToolTip('PC の LM Studio のモデルが、手順を作ります(今の手順を直すのも頼める)。\n'
                                'できたら地図の紫の点線で確かめてから、保存・実行してください')
        self.ask_box.setFocusPolicy(Qt.ClickFocus)
        self.ask_box.returnPressed.connect(self.ask_llm)
        ask.addWidget(self.ask_box, 1)
        self.ask_button = _button('LLM に頼む', self.ask_llm)
        ask.addWidget(self.ask_button)
        self.undo_button = _button('戻す', self.undo_llm)
        self.undo_button.setToolTip('LLM に頼む前の手順に戻す')
        self.undo_button.setEnabled(False)
        ask.addWidget(self.undo_button)
        column.addLayout(ask)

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
        self.llm_client = None          # 初めて頼んだときに作る(LM Studio を探す)
        self.llm_job = 0                # 頼んだ回の番号(「新しく」「読み込む」で、前の答えを捨てる)
        self.llm_answer = None          # (番号, Result か LlmError)。別のスレッドが入れる
        self.llm_started = None         # 考えている間は、頼んだ時刻
        self.route_before_llm = None    # 「戻す」用: (手順, 名前)
        self.refresh_choices()
        self.show_route()

    # ---- 手順を作る ----

    def team(self):
        return self.console.match_bar.team

    def mirror_axis(self):
        info = self.console.node.state.snapshot(time.monotonic(), with_history=False).field_info
        return (info or {}).get('mirror', '')

    def add_go(self):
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
        self.route.steps.append({'type': rt.WAIT, 'seconds': round(self.wait_box.value(), 2)})
        self.show_route()

    def add_signal(self):
        text = self.signal_box.text().strip()
        if text:
            self.route.steps.append({'type': rt.SIGNAL, 'text': text})
            self.show_route()

    def remove(self):
        row = self.steps.currentRow()
        if self.route.steps:
            self.route.steps.pop(row if 0 <= row < len(self.route.steps) else -1)
            self.show_route()

    def new(self):
        self.runner.stop()
        self.forget_llm()
        self.route = rt.Route(team=self.team())
        self.name_box.clear()
        self.show_route()

    # ---- LLM に頼む(route_llm.py) ----

    def ask_llm(self):
        request = self.ask_box.text().strip()
        if not request or self.llm_started is not None:
            return
        snap = self.console.node.state.snapshot(time.monotonic(), with_history=False)
        if not snap.field_info:
            self.status.setText('フィールドの情報(/field/info)が来ていません。'
                                'シミュレーター(./sim.sh)か field_map を起動してください')
            return
        team = self.team()
        current = rt.steps_for_team(self.route, team, self.mirror_axis())
        radius = getattr(self.console.node, 'robot_radius', None) or 0.35
        clearance = snap.grid.clearance if snap.grid is not None else None
        pose, info = snap.map_pose, dict(snap.field_info)
        if self.llm_client is None:
            self.llm_client = rl.Client()
        client = self.llm_client
        self.llm_job += 1
        job = self.llm_job

        def work():
            try:
                result = rl.make_route(request, info, team, client, radius, pose, current,
                                       clearance)
            except rl.LlmError as e:    # つながらない、答えがおかしい
                result = e
            except Exception as e:      # 思わぬエラーでも、画面に出して、また押せるようにする
                result = rl.LlmError(f'{type(e).__name__}: {e}')
            self.llm_answer = (job, result)

        self.llm_started = time.monotonic()
        self.ask_button.setEnabled(False)
        threading.Thread(target=work, daemon=True).start()

    def poll_llm(self, now):
        """LLM の答えが来ていれば、手順にする(画面のスレッドで呼ぶ)."""
        if self.llm_started is None:
            return
        answer = self.llm_answer
        if answer is None or answer[0] != self.llm_job:
            self.status.setText(f'LLM が考えています({now - self.llm_started:.0f} 秒)…'
                                'はじめはモデルの読み込みで 1 分ほどかかることがあります')
            return
        self.forget_llm()
        result = answer[1]
        if isinstance(result, Exception):
            self.status.setText(f'LLM で作れませんでした: {result}')
            return
        self.route_before_llm = (self.route, self.name_box.text())
        self.undo_button.setEnabled(True)
        result.route.turn, result.route.waypoints = self.route.turn, self.route.waypoints
        self.route = result.route
        if not self.name_box.text().strip():
            self.name_box.setText(result.route.name)
        lines = [f'LLM が作りました: {result.plan}' if result.plan else 'LLM が作りました']
        if result.problems:
            lines.append(f'⚠ {result.tries} 回頼んでも直らなかった所があります'
                         '(頼み直すか、手で直してください):')
            lines += result.problems[:3]
        lines.append('地図の紫の点線で確かめて、よければ「保存」。やめるなら「戻す」')
        self.show_route()
        self.status.setText('\n'.join(lines))

    def forget_llm(self):
        """考えている途中の答えを待たない(来ても捨てる)."""
        self.llm_job += 1
        self.llm_answer, self.llm_started = None, None
        self.ask_button.setEnabled(True)

    def undo_llm(self):
        if self.route_before_llm is None:
            return
        (self.route, name), self.route_before_llm = self.route_before_llm, None
        self.name_box.setText(name)
        self.undo_button.setEnabled(False)
        self.status.setText('LLM に頼む前の手順に戻しました')
        self.show_route()

    # ---- 保存・読み込み ----

    def refresh_choices(self):
        current = self.choice.currentText()
        self.choice.clear()
        self.choice.addItems(rt.list_routes())
        index = self.choice.findText(current)
        if index >= 0:
            self.choice.setCurrentIndex(index)

    def save(self):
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
        name = self.choice.currentText()
        if not name:
            return
        try:
            with open(rt.route_path(name), encoding='utf-8') as f:
                self.route = rt.load_route(f.read())
        except (OSError, rt.RouteError) as e:
            self.status.setText(f'読み込めませんでした: {e}')
            return
        self.forget_llm()
        self.name_box.setText(name)
        self.console.set_turn(self.route.turn)
        self.console.set_waypoints(self.route.waypoints)
        self.status.setText(f'「{name}」を読み込みました')
        self.show_route()

    # ---- 実行 ----

    def run(self):
        steps = rt.steps_for_team(self.route, self.team(), self.mirror_axis())
        if not steps:
            self.status.setText('手順が空です')
            return
        self.runner.start(steps)
        self.status.setText('実行を始めました')

    def stop(self):
        if self.runner.active:
            self.runner.stop()
            self.console.node.cancel_goal()
            self.status.setText('止めました')

    def tick(self, now, snap):
        """30 回/秒。実行中なら、次の手順に進める(update は Qt の名前なので使わない)."""
        self.poll_llm(now)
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
