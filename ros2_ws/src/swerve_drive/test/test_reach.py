from swerve_drive import console_state as cs
from swerve_drive.reach import CUT, NEAR, ReachMap, STUCK


def make_grid(rows):
    """文字の絵から地図を作る('#' がふさがっている。1 マス 0.1 m。上の行が +y)."""
    height, width = len(rows), len(rows[0])
    cells = bytearray(width * height)
    for r, line in enumerate(reversed(rows)):
        for c, ch in enumerate(line):
            if ch == '#':
                cells[r * width + c] = 100
    return cs.MapData(width, height, 0.1, 0.0, 0.0, bytes(cells))


ROOMS = [                       # 左右の部屋を、すき間 0.3 m の壁で分けた 2.0 m × 1.0 m
    '####################',
    '#........#.........#',
    '#........#.........#',
    '#........#.........#',
    '#..................#',     # すき間 3 マス = 0.3 m
    '#..................#',
    '#..................#',
    '#........#.........#',
    '#........#.........#',
    '####################',
]


def test_small_robot_passes_the_gap():
    reach = ReachMap(make_grid(ROOMS), radius=0.1)
    assert reach.problems((0.4, 0.5), [(1.5, 0.5, 0.0)]) == []


def test_big_robot_cannot_pass_the_gap():
    reach = ReachMap(make_grid(ROOMS), radius=0.25)     # 直径 0.5 m は 0.3 m のすき間を通れない
    assert reach.problems((0.4, 0.5), [(0.5, 0.5, 0.0), (1.5, 0.5, 0.0)]) == [(1, CUT)]


def test_points_too_close_to_walls():
    reach = ReachMap(make_grid(ROOMS), radius=0.1)
    assert reach.problems((0.4, 0.5), [(0.15, 0.5, 0.0), (0.4, 0.95, 0.0)]) == \
        [(0, NEAR), (1, NEAR)]


def test_start_near_a_wall_still_finds_its_room():
    reach = ReachMap(make_grid(ROOMS), radius=0.2)
    # ロボットが壁ぎわ(半径より近い)にいても、近くの置けるマスの島を使う
    assert reach.problems((0.15, 0.5), [(0.5, 0.5, 0.0)]) == []


def test_robot_inside_an_obstacle_is_stuck():
    rows = list(ROOMS)
    rows[4] = '#....#####.........#'            # 左の部屋のまん中に、太い柱
    rows[5] = '#....#####.........#'
    rows[6] = '#....#####.........#'
    reach = ReachMap(make_grid(rows), radius=0.1)
    assert reach.problems((0.7, 0.5), [(1.5, 0.5, 0.0)]) == [(-1, STUCK)]
    assert reach.problems((5.0, 5.0), [(1.5, 0.5, 0.0)]) == [(-1, STUCK)]     # 地図の外
