"""
計算の重さの設定を変える画面の部品(シミュレーターと drive_setup で同じものを使う).

値の意味と、読み書きは load_settings.py。
"""

from PyQt5.QtWidgets import QComboBox, QDoubleSpinBox, QFormLayout, QLabel, QSpinBox, QWidget

from . import load_settings as ls

CUSTOM = '自分で決める'


class LoadBox(QWidget):
    """よく使う組み合わせを選ぶか、1 つずつ値を変える(sim=True ならシミュレーターだけの項目も出す)."""

    def __init__(self, values, sim=False, parent=None):
        """初めの値 values は {key: 値}(NAV_KEYS と、sim なら SIM_KEYS)."""
        super().__init__(parent)
        self.items = ls.NAV_ITEMS + (ls.SIM_ITEMS if sim else [])
        form = QFormLayout(self)
        self.preset = QComboBox()
        self.preset.addItems(list(ls.PRESETS) + [CUSTOM])
        self.preset.activated.connect(self.use_preset)
        form.addRow('よく使う組み合わせ', self.preset)
        self.boxes = {}
        for item in self.items:
            if item.kind is int:
                box = QSpinBox()
                box.setRange(int(item.low), int(item.high))
            else:
                box = QDoubleSpinBox()
                box.setDecimals(1)
                box.setRange(item.low, item.high)
            box.setSingleStep(item.step)
            box.setSuffix(' ' + item.unit)
            box.setToolTip(item.tip)
            box.valueChanged.connect(self.on_changed)
            label = QLabel(item.label)
            label.setToolTip(item.tip)
            form.addRow(label, box)
            self.boxes[item.key] = box
        self.result = QLabel()
        self.result.setWordWrap(True)
        form.addRow(self.result)
        self.set_values(values)

    def values(self):
        """今の値 {key: 値}."""
        return {item.key: item.kind(self.boxes[item.key].value()) for item in self.items}

    def set_values(self, values):
        """値を画面に入れる(ないものはそのまま)."""
        for key, box in self.boxes.items():
            if key in values:
                box.blockSignals(True)
                box.setValue(values[key])
                box.blockSignals(False)
        self.on_changed()

    def use_preset(self, *_):
        """よく使う組み合わせを選んだら、その値を入れる."""
        preset = ls.PRESETS.get(self.preset.currentText())
        if preset is not None:
            self.set_values(preset)

    def on_changed(self, *_):
        """選んでいる組み合わせの名前と、MPPI が何秒先まで読むかを出す."""
        values = self.values()
        name = ls.preset_name(values)
        self.preset.setCurrentText(name or CUSTOM)
        text = (f'MPPI は {ls.lookahead_s(values):.1f} 秒先まで読む'
                f'(model_dt = {ls.model_dt(values["controller_frequency"])} s)')
        problems = ls.check(values)
        if problems:
            text += '\n⚠ ' + ' / '.join(problems)
        self.result.setText(text)
        self.result.setStyleSheet('color: #d33;' if problems else '')
