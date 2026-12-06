"""
ロボットの大きさで、地図のどこまで行けるか(ROS にも画面にも依存しない。test/test_reach.py).

    ReachMap(grid, radius) … 地図(console_state.MapData)の上で、ロボットの中心が置けるマス
                             (壁や障害物から半径以上離れたマス)と、そのつながり(島)を求める
    problems(start, points) … 経由地点の並びのうち、行けない点を (番号, 理由) で返す
        NEAR … 壁や障害物に近すぎて、ロボットが入れない
        CUT  … ロボットの今いる場所から、ロボットの大きさで通れるすき間がつながっていない
        STUCK … ロボットの今いる場所が、障害物の中か、すぐそば(番号は -1)。どこにも行けない
                (Nav2 は「道が見つからない」(エラーの番号 208)になる)

Nav2 の経路計画も、壁をロボットの半径だけ太らせた地図(コストマップ)で道を探すので、ここで行けない点は
Nav2 でも行けない(行けないまま送ると、近くで「着いた」になったり、行き詰まって止まったりする)。
LiDAR で見つけた、地図にない物(相手のロボットなど)は入っていない。
"""

from collections import deque
import math

NEAR, CUT, STUCK = 'near', 'cut', 'stuck'


class ReachMap:
    """ロボットの中心がどこまで行けるか(壁から半径 radius 以上離れたマスで、つながっているところ)."""

    def __init__(self, grid, radius):
        """置けないマスを決め、つながっているマスを調べておく."""
        self.grid = grid
        self.radius = radius
        w, h, res = grid.width, grid.height, grid.resolution
        blocked = bytearray(w * h)
        # 壁や障害物のマスから半径以内のマスには、ロボットの中心を置けない
        reach = int(math.ceil(radius / res))
        offsets = [(dc, dr) for dr in range(-reach, reach + 1) for dc in range(-reach, reach + 1)
                   if math.hypot(dc, dr) * res <= radius + 0.5 * res]
        for r in range(h):
            for c in range(w):
                value = grid.cells[r * w + c]
                if 50 <= value <= 100 or value == 255:
                    for dc, dr in offsets:
                        cc, rr = c + dc, r + dr
                        if 0 <= cc < w and 0 <= rr < h:
                            blocked[rr * w + cc] = 1
        # 地図の外も壁とみなす
        for r in range(h):
            for c in range(w):
                edge = min(c, r, w - 1 - c, h - 1 - r)
                if (edge + 0.5) * res < radius:
                    blocked[r * w + c] = 1
        self.blocked = blocked
        # つながっているマスに、同じ番号(島の番号)を付ける
        self.labels = [0] * (w * h)
        label = 0
        for start in range(w * h):
            if blocked[start] or self.labels[start]:
                continue
            label += 1
            self.labels[start] = label
            queue = deque([start])
            while queue:
                i = queue.popleft()
                c, r = i % w, i // w
                for dc in (-1, 0, 1):
                    for dr in (-1, 0, 1):
                        cc, rr = c + dc, r + dr
                        if (dc or dr) and 0 <= cc < w and 0 <= rr < h:
                            j = rr * w + cc
                            if not blocked[j] and not self.labels[j]:
                                self.labels[j] = label
                                queue.append(j)

    def cell(self, x, y):
        """点 (x, y) のマス (列, 行)。地図の外なら None."""
        g = self.grid
        c = math.floor((x - g.origin_x) / g.resolution)
        r = math.floor((y - g.origin_y) / g.resolution)
        return (c, r) if 0 <= c < g.width and 0 <= r < g.height else None

    def region(self, x, y, snap_m=0.0):
        """(x, y) の島の番号。置けないマスなら、snap_m 以内のいちばん近い置けるマスの島。なければ 0."""
        here = self.cell(x, y)
        if here is None:
            return 0
        w = self.grid.width
        reach = int(math.ceil(snap_m / self.grid.resolution))
        best, best_d = 0, None
        for dr in range(-reach, reach + 1):
            for dc in range(-reach, reach + 1):
                c, r = here[0] + dc, here[1] + dr
                if 0 <= c < w and 0 <= r < self.grid.height:
                    label = self.labels[r * w + c]
                    d = dc * dc + dr * dr
                    if label and (best_d is None or d < best_d):
                        best, best_d = label, d
        return best

    def problems(self, start, points):
        """
        行けない点の (番号(0 から), NEAR / CUT) の並び。start はロボットの今の位置 (x, y).

        ロボットの今の位置から動き出せなければ、先頭に (-1, STUCK) が入る。
        """
        out = []
        # ロボットは壁のそばにいることもあるので、今の位置は少し広めに探す
        home = self.region(start[0], start[1], snap_m=self.radius)
        if not home:
            out.append((-1, STUCK))
        for i, (x, y, *_rest) in enumerate(points):
            if self.grid.clearance(x, y, self.radius) < self.radius:
                out.append((i, NEAR))
                continue
            there = self.region(x, y, snap_m=2 * self.grid.resolution)
            if home and there != home:
                out.append((i, CUT))
        return out
