"""
バッテリーの電圧から、残りの目安と「注意 / エラー」を決める(ROS を使わない部分。テストあり).

battery_monitor ノードが使う。LiPo(1 セル 4.2 V で満タン)を想定している。
"""

import math

from .console_state import ERROR, OK, WARN

# LiPo の 1 セルの電圧 [V] と、残りの目安 [%](休ませたときの電圧。走っている間は少し低く出る)
LIPO_CURVE = ((3.30, 0.0), (3.50, 5.0), (3.60, 12.0), (3.70, 35.0), (3.75, 50.0), (3.80, 60.0),
              (3.90, 75.0), (4.00, 85.0), (4.10, 93.0), (4.20, 100.0))
CELL_MAX_V = 4.35
# /diagnostics の名前(コンソールの道具バーが探す)
DIAG_NAME = 'battery_monitor: バッテリー'       # 1 セルがこれより高いなら、セルの数の設定がまちがっている


def percent(cell_v):
    """1 セルの電圧から、残りの目安 [%] を返す(0〜100)."""
    if cell_v <= LIPO_CURVE[0][0]:
        return 0.0
    for (v0, p0), (v1, p1) in zip(LIPO_CURVE, LIPO_CURVE[1:]):
        if cell_v <= v1:
            return p0 + (p1 - p0) * (cell_v - v0) / (v1 - v0)
    return 100.0


def check(voltage, cells, warn_per_cell, error_per_cell):
    """電圧 [V] から (状態の重さ, 説明) を返す."""
    cells = max(1, int(cells))
    cell_v = voltage / cells
    text = f'{voltage:.1f} V(1 セル {cell_v:.2f} V、残り約 {percent(cell_v):.0f} %)'
    if cell_v > CELL_MAX_V:
        return WARN, (f'{voltage:.1f} V: {cells} セルにしては高すぎます'
                      '(「設定」タブの cells を確かめる)')
    if cell_v <= error_per_cell:
        return ERROR, f'{text}: すぐに止めて充電してください(LiPo が傷みます)'
    if cell_v <= warn_per_cell:
        return WARN, f'{text}: そろそろ充電してください'
    return OK, text


class Smoother:
    """
    電圧をなめらかにする(1 次遅れ).

    モーターを急に回すと電圧が一瞬下がるので、そのたびに警告が出ないようにする。
    """

    def __init__(self, time_constant_s=2.0):
        """時定数 time_constant_s 秒でならす(まだ値はない)."""
        self.tc = time_constant_s
        self.value = None
        self.last = None

    def update(self, t, voltage):
        """時刻 t [s] の電圧を足して、なめらかにした電圧を返す(おかしな値は捨てる)."""
        if not isinstance(voltage, (int, float)) or not math.isfinite(voltage) or voltage <= 0:
            return self.value
        if self.value is None or self.last is None or t - self.last > 10 * self.tc:
            self.value = float(voltage)
        else:
            dt = max(0.0, t - self.last)
            k = dt / (self.tc + dt) if self.tc > 0 else 1.0
            self.value += k * (voltage - self.value)
        self.last = t
        return self.value


def short_text(level, message):
    """道具バーに出す短い文(「23.9 V」など。説明の最初の電圧だけ)."""
    head = message.split('(')[0].split(':')[0].strip()
    return head if head.endswith(' V') else ('届いていない' if level != OK else head)
