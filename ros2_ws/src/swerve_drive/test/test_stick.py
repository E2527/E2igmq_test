import math

import pytest
from swerve_drive.stick import stick_to_module, StickDrive


@pytest.mark.parametrize('forward, left, last, angle, sign', [
    (1.0, 0.0, 0.0, 0.0, 1),                        # 前
    (0.0, 1.0, 0.0, math.pi / 2, 1),                # 左
    (0.0, -1.0, 0.0, -math.pi / 2, 1),              # 右
    (-1.0, 0.0, 0.0, 0.0, -1),                      # 後ろ: 向きは変えずにバック
    (1.0, 0.0, math.pi / 2, 0.0, 1),                # 左のあとに前
    (0.0, -1.0, math.pi / 2, math.pi / 2, -1),      # 左のあとに右: すぐ逆に回す
])
def test_direction(forward, left, last, angle, sign):
    result = stick_to_module(forward, left, last, 10.0)
    assert result == pytest.approx((angle, sign * 10.0), abs=1e-6)


def test_moves_where_the_stick_points():
    # どこに倒しても、どの向きからでも「向き × 速さ」は倒した方向になり、向きは 90° より多く変えない
    for a in range(0, 360, 15):
        for b in range(-180, 180, 30):
            want, last = math.radians(a), math.radians(b)
            angle, speed = stick_to_module(math.cos(want), math.sin(want), last, 10.0)
            assert speed * math.cos(angle) == pytest.approx(10.0 * math.cos(want), abs=1e-6)
            assert speed * math.sin(angle) == pytest.approx(10.0 * math.sin(want), abs=1e-6)
            turn = math.atan2(math.sin(angle - last), math.cos(angle - last))
            assert abs(turn) <= math.pi / 2 + 1e-5


def test_speed_grows_from_zero_and_is_limited():
    assert stick_to_module(0.1, 0.1, 0.0, 10.0) is None                     # 遊び
    assert 0.0 < stick_to_module(0.16, 0.0, 0.0, 10.0)[1] < 0.2
    assert stick_to_module(1.0, 1.0, 0.0, 10.0)[1] == pytest.approx(10.0)   # ななめでも上限まで


def test_stops_when_released_or_lost():
    drive = StickDrive(timeout_s=0.5)
    assert drive.command(0.0) is None                   # まだ何も届いていない
    drive.on_stick(1.0, 0.0, 1.0)
    assert drive.command(1.0) is None                   # 倒したまま始まったら動かない
    drive.on_stick(0.0, 0.0, 1.1)
    assert drive.command(1.1) is None
    drive.on_stick(1.0, 0.0, 1.2)
    assert drive.command(1.2) is not None
    drive.on_stick(float('nan'), 0.0, 1.3)              # おかしい値は捨てる
    assert drive.command(1.3) is not None
    assert drive.command(1.8) is None                   # ゲームパッドが途切れた
    drive.on_stick(1.0, 0.0, 1.9)
    assert drive.command(1.9) is None                   # つながり直しても、まん中にもどすまで動かない


def test_stop_button_needs_centering():
    drive = StickDrive()
    drive.on_stick(0.0, 0.0, 0.0)
    drive.command(0.0)
    drive.on_stick(0.0, 1.0, 0.1)
    assert drive.command(0.1) is not None
    drive.stopped = True
    assert drive.command(0.1) is None
    drive.stopped = False
    assert drive.command(0.1) is None
