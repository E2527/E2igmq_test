"""
ロボットコンソールの色・フォントと、絵を描くための小さな部品(PyQt5).

見た目を変えたいときは、まずここの色を変える。
"""

import math

from PyQt5.QtCore import QPointF, Qt
from PyQt5.QtGui import QColor, QFont, QPen, QPolygonF

from . import console_state as cs

# ---- 色(明るい背景に、濃い文字と差し色。フィールドエディタの図と同じ色) ----
BG = '#f6f8fb'          # 図の背景(軌跡の地図)
CARD = '#ffffff'        # 部品の背景
EDGE = '#d9dfe8'        # 目盛りの線、ふち
TRACK = '#e9edf3'       # バーの溝、押していないキー
TEXT = '#1f2937'        # ふつうの文字
DIM = '#5b6476'         # 補足の文字
FAINT = '#9aa3b2'       # さらに薄い文字、細い線
ACCENT = '#0b84d8'      # 差し色(青): 実際の速さ、軌跡
ACCENT_2 = '#6d5bd8'    # 差し色(紫): 回転、グラデーションの端
GOOD = '#16a34a'        # OK、実際の矢印
WARN = '#d97706'        # 注意、頭打ち
BAD = '#dc2626'         # エラー、停止ボタン
STALE = '#9aa3b2'       # 届いていない

LEVEL_COLOR = {cs.OK: GOOD, cs.WARN: WARN, cs.ERROR: BAD, cs.STALE: STALE}

FONT_FAMILY = 'Noto Sans CJK JP'    # なければ、OS が近いフォントを選ぶ
PX_PER_POINT = 96.0 / 72.0          # font() の size(ポイント)を、画面の点の数に直す倍率


def font(size, bold=False, spacing=0.0, scale=1.0):
    """
    フォントを作る.

    scale … ウィンドウの大きさに合わせた倍率。QLabel やボタンに付けるときだけ渡す
    (自分で絵を描く部品は、絵ごと拡大するので渡さない)
    """
    f = QFont(FONT_FAMILY)
    # 大きさは「ポイント」ではなく「画面の点の数」で決める。ポイントだと、PC の文字の大きさの設定
    # (DPI)によって文字だけが大きくなり、枠に入りきらずに下が切れる
    f.setPixelSize(max(1, round(size * PX_PER_POINT * scale)))
    f.setBold(bold)
    if spacing:
        f.setLetterSpacing(QFont.AbsoluteSpacing, spacing * scale)
    return f


def color(hex_color, alpha=255):
    """色(#rrggbb)と透明度から QColor を作る."""
    c = QColor(hex_color)
    c.setAlpha(alpha)
    return c


def pen(hex_color, width=1.0, alpha=255, dashed=False):
    """線の色・太さ・透明度・点線から QPen を作る(端と角は丸)."""
    p = QPen(color(hex_color, alpha), width)
    p.setCapStyle(Qt.RoundCap)
    p.setJoinStyle(Qt.RoundJoin)
    if dashed:
        p.setDashPattern([2.0, 3.0])
    return p


def rgba(hex_color, alpha):
    """色と透明度を、スタイルシートに書ける形の文字列にする."""
    c = QColor(hex_color)
    return f'rgba({c.red()}, {c.green()}, {c.blue()}, {alpha})'


def arrow_head(tip: QPointF, dx: float, dy: float, size: float) -> QPolygonF:
    """先が tip にあり、(dx, dy) の向きを指す三角形."""
    norm = math.hypot(dx, dy) or 1.0
    ux, uy = dx / norm, dy / norm
    back = QPointF(tip.x() - ux * size, tip.y() - uy * size)
    half = size * 0.55
    return QPolygonF([tip,
                      QPointF(back.x() - uy * half, back.y() + ux * half),
                      QPointF(back.x() + uy * half, back.y() - ux * half)])


def draw_arrow(painter, start: QPointF, end: QPointF, hex_color, width, head=10.0, alpha=255,
               dashed=False):
    """Start から end への矢印を描く(dashed なら点線で、先は白抜き)."""
    dx, dy = end.x() - start.x(), end.y() - start.y()
    length = math.hypot(dx, dy)
    if length < 1.0:
        return
    head = min(head, length)
    # 線は矢印の先の手前で止める(先の三角と重なって太く見えないように)
    stop = QPointF(end.x() - dx / length * head * 0.8, end.y() - dy / length * head * 0.8)
    painter.setPen(pen(hex_color, width, alpha, dashed))
    painter.drawLine(start, stop)
    painter.setPen(pen(hex_color, 1.2, alpha) if dashed else Qt.NoPen)
    painter.setBrush(Qt.NoBrush if dashed else color(hex_color, alpha))
    painter.drawPolygon(arrow_head(end, dx, dy, head))
