"""
ロボットコンソールの「設定」タブ: ノードの設定(ROS のパラメーター)を、Wi-Fi 越しに読み書きして保存する.

    1. 上でノードを選ぶ(足回り、STM32 との通信、ゲームパッドなど。動いているものだけ出る)
    2. 新しい値を入れて「送る」… その場で反映(「起動し直すと反映」と書いた項目は、保存して起動し直す)
    3. 「保存」… そのノードが動いている機械(Pi など)に保存する。次に起動したときもその値を使う
       (robot_config.py の config_store。イメージを作り直さなくてよい)

ゲームパッドの番号(どのスティック・ボタンが何番か)は、下の「ゲームパッドの入力」で、
動かしたときに変わる番号を見て確かめる。項目の一覧は robot_config.py の SETTINGS。
"""

import time

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QComboBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
                             QPushButton, QScrollArea, QVBoxLayout, QWidget)

from . import console_theme as th
from . import robot_config as rcfg


class SettingsTab(QScrollArea):
    """「設定」タブ: 動いているノードの設定を読む・変える・保存する."""

    def __init__(self, node):
        """画面を作る."""
        super().__init__()
        self.node = node
        self.setWidgetResizable(True)
        self.setFocusPolicy(Qt.NoFocus)
        page = QWidget()
        column = QVBoxLayout(page)

        top = QHBoxLayout()
        top.addWidget(QLabel('ノード'))
        self.choice = QComboBox()
        self.choice.setFocusPolicy(Qt.NoFocus)
        self.choice.currentIndexChanged.connect(lambda _: self.select())
        top.addWidget(self.choice, 1)
        self.read_button = QPushButton('読み込む')
        self.read_button.clicked.connect(self.read)
        top.addWidget(self.read_button)
        column.addLayout(top)
        buttons = QHBoxLayout()
        self.save_button = QPushButton('保存(次に起動したときも使う)')
        self.save_button.clicked.connect(lambda: self.store('save'))
        self.reset_button = QPushButton('保存した設定を消す')
        self.reset_button.clicked.connect(lambda: self.store('reset'))
        for button in (self.read_button, self.save_button, self.reset_button):
            button.setFocusPolicy(Qt.NoFocus)
        buttons.addWidget(self.save_button, 1)
        buttons.addWidget(self.reset_button)
        column.addLayout(buttons)
        self.info = QLabel('')
        self.info.setWordWrap(True)
        column.addWidget(self.info)

        self.group = QGroupBox('設定(今の値 → 新しい値)')
        self.grid = QGridLayout(self.group)
        self.grid.setColumnStretch(0, 1)
        column.addWidget(self.group)

        self.joy_group = QGroupBox('ゲームパッドの入力(動かすと、その番号の値が変わる)')
        joy_layout = QVBoxLayout(self.joy_group)
        self.joy_label = QLabel('')
        self.joy_label.setWordWrap(True)
        self.joy_label.setTextFormat(Qt.RichText)
        joy_layout.addWidget(self.joy_label)
        column.addWidget(self.joy_group)

        note = QLabel('「送る」はその場で反映します(「起動し直すと反映」の項目は、保存して起動し直す)。'
                      '「保存」は、そのノードが動いている機械(足回りなら Pi)の robot_config フォルダに'
                      '書きます。イメージを作り直さなくても、次に起動したときから、保存した値を使います。')
        note.setWordWrap(True)
        column.addWidget(note)
        column.addStretch(1)
        self.setWidget(page)

        self.nodes = []
        self.rows = {}              # 名前 → (今の値のラベル, 入力欄)
        self.current = None
        self.view_key = None
        self.last_scan = 0.0
        self.shown_values = {}      # (ノード, 名前) → 最後に入力欄に入れた値

    # ---- 操作 ----

    def current_node(self):
        """選んでいるノードの名前(なければ None)."""
        index = self.choice.currentIndex()
        return self.nodes[index] if 0 <= index < len(self.nodes) else None

    def read(self):
        """選んでいるノードの設定を読み込む."""
        node = self.current_node()
        if node:
            self.node.fetch_settings(node)

    def store(self, action):
        """選んでいるノードの設定を保存する・元に戻す(action は save / reset)."""
        node = self.current_node()
        if node:
            self.node.request_store(action, node)

    def send(self, name):
        """入力した値を、そのノードに送る(読み込む前は送らない)."""
        node = self.current_node()
        values = self.node.state.snapshot(time.monotonic(), with_history=False).settings
        current = values.get(node, {}).get(name)
        label, box = self.rows[name]
        if current is None:
            self.node.state.set_setting_message(node, 'まだ読み込んでいません(「読み込む」)')
            return
        try:
            value = rcfg.parse_value(box.text(), current)
        except ValueError as e:
            self.node.state.set_setting_message(node, f'{name}: {e}')
            return
        self.node.set_setting(node, name, value)

    def select(self):
        """ノードを選んだ: 項目の並びを作り直して、読み込む."""
        node = self.current_node()
        if node == self.current:
            return
        self.current = node
        while self.grid.count():
            item = self.grid.takeAt(0)
            if item.widget():
                item.widget().deleteLater()
        self.rows = {}
        if node is None:
            return
        title, machine, settings = rcfg.SETTINGS[node]
        for r, s in enumerate(settings):
            label = QLabel(s.label + (f' [{s.unit}]' if s.unit else '') + f'\n{s.name}')
            label.setWordWrap(True)
            tag = QLabel('その場で' if s.live else '起動し直すと反映')
            tag.setStyleSheet(f'color: {th.GOOD if s.live else th.WARN};')
            now = QLabel('--')
            now.setMinimumWidth(80)
            box = QLineEdit()
            box.setFocusPolicy(Qt.ClickFocus)
            box.returnPressed.connect(lambda n=s.name: self.send(n))
            send = QPushButton('送る')
            send.setFocusPolicy(Qt.NoFocus)
            send.clicked.connect(lambda _=False, n=s.name: self.send(n))
            for c, w in enumerate((label, tag, now, box, send)):
                self.grid.addWidget(w, r, c)
            self.rows[s.name] = (now, box)
        self.group.setTitle(f'{title}(動いている機械: {machine})')
        self.view_key = None
        self.read()

    # ---- 表示(30 回/秒) ----

    def refresh(self, snap):
        """画面を更新する(ノードの一覧は 1 秒ごとに探し直す)."""
        now = time.monotonic()
        if now - self.last_scan > 1.0:          # 動いているノードを探し直す(1 秒ごと)
            self.last_scan = now
            nodes = self.node.running_setting_nodes()
            if nodes != self.nodes:
                current = self.current_node()
                self.nodes = nodes
                self.choice.blockSignals(True)
                self.choice.clear()
                self.choice.addItems([rcfg.SETTINGS[n][0] for n in nodes])
                self.choice.setCurrentIndex(nodes.index(current) if current in nodes else 0)
                self.choice.blockSignals(False)
                self.select()
        node = self.current_node()
        values = snap.settings.get(node, {}) if node else {}
        key = (node, tuple(sorted((k, repr(v)) for k, v in values.items())),
               snap.setting_messages.get(node, ''), snap.joy)
        if key == self.view_key:
            return
        self.view_key = key
        for widget in (self.read_button, self.save_button, self.reset_button):
            widget.setEnabled(node is not None)
        if node is None:
            self.info.setText('設定を変えられるノードが見つかりません(足回り・ゲームパッドが動いていない?)')
        else:
            self.info.setText(snap.setting_messages.get(node, '') or
                              '値を変えて「送る」(Enter)で、その場で反映します')
        for name, (label, box) in self.rows.items():
            if name not in values:
                label.setText('--')
                continue
            text = rcfg.format_value(values[name])
            label.setText(text)
            # ノードの値が変わったときだけ、入力欄にも入れる(入力中の値を消さないように)
            if self.shown_values.get((node, name)) != text and not box.hasFocus():
                box.setText(text)
            self.shown_values[(node, name)] = text
        self.update_joy(snap.joy)

    def update_joy(self, joy):
        """ゲームパッドの入力の表示を更新する."""
        if joy is None:
            self.joy_label.setText('ゲームパッドの入力(/joy)が届いていません'
                                   '(./console.sh でゲームパッドをつなぐと出ます)')
            return
        axes, buttons = joy
        parts = []
        for i, a in enumerate(axes):
            color = th.ACCENT if abs(a) > 0.2 else th.DIM
            parts.append(f'<span style="color:{color}">軸 {i}: {a:+.2f}</span>')
        pressed = [str(i) for i, b in enumerate(buttons) if b]
        self.joy_label.setText('&nbsp;&nbsp; '.join(parts) + '<br>押しているボタン: '
                               + (', '.join(pressed) if pressed else 'なし'))
