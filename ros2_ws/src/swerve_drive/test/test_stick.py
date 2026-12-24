import math

import pytest
from swerve_drive.kinematics import Module, SwerveKinematics
from swerve_drive.stick import crab_direction, stick_to_velocity, StickDrive

R = 0.0275
SPEED = 10.0 * R        # いっぱいに倒したときの速さ [m/s]


def make(**kwargs):
    modules = [Module('front', 0.152, 0.0), Module('rl', -0.076, 0.109),
               Module('rr', -0.076, -0.109)]
    return StickDrive(SwerveKinematics(modules, wheel_radius=R, max_wheel_speed=10.0), **kwargs)


def push(drive, forward, left, now=1.0):
    """一度まん中にもどしてから倒して、(ロボットの速度, 指令) を返す."""
    drive.on_stick(0.0, 0.0, now)
    drive.command(now)
    drive.on_stick(forward, left, now)
    commands = drive.command(now)
    body = drive.kinematics.forward([c.angle for c in commands],
                                    [c.wheel_speed for c in commands])
    return body, commands


@pytest.mark.parametrize('deg', [0, 30, 45, 69, -30, -69, 111, 150, 180, -150])
def test_moves_where_the_stick_points(deg):
    a = math.radians(deg)                               # 0 = 前、+ が左
    body, commands = push(make(), math.cos(a), math.sin(a))
    assert body == pytest.approx((SPEED * math.cos(a), SPEED * math.sin(a), 0.0), abs=1e-6)
    assert all(abs(c.angle) <= math.pi / 2 + 1e-6 for c in commands)    # 90° より多く変えない


@pytest.mark.parametrize('deg, sign', [(90, 1), (75, 1), (105, 1),
                                       (-90, -1), (-75, -1), (-105, -1)])
def test_sideways_turns_in_place(deg, sign):
    a = math.radians(deg)
    (vx, vy, omega), commands = push(make(), math.cos(a), math.sin(a))
    assert (vx, vy) == pytest.approx((0.0, 0.0), abs=1e-6)              # その場から動かない
    assert omega == pytest.approx(sign * SPEED / 0.152, abs=1e-6)       # 左 = 左回り(+)
    assert max(abs(c.wheel_speed) for c in commands) == pytest.approx(10.0)


def test_edge_between_moving_and_turning_does_not_chatter():
    drive = make()

    def turning_at(from_side):
        a = math.radians(from_side)
        drive.on_stick(math.sin(a), math.cos(a), 1.0)
        drive.command(1.0)
        return drive.turning

    drive.on_stick(0.0, 0.0, 1.0)
    drive.command(1.0)
    assert not turning_at(22)       # まだ進む
    assert turning_at(18)           # 真横に入った
    assert turning_at(22)           # 少しもどっても回り続ける
    assert not turning_at(27)
    assert not turning_at(22)


@pytest.mark.parametrize('crab', [1, -1])
def test_dpad_moves_sideways_without_turning(crab):
    drive = make()
    drive.on_stick(0.0, 0.0, 1.0)
    drive.command(1.0)
    drive.on_stick(1.0, 0.0, 1.0, crab)                 # スティックを倒していても、十字キーを優先する
    commands = drive.command(1.0)
    body = drive.kinematics.forward([c.angle for c in commands],
                                    [c.wheel_speed for c in commands])
    assert body == pytest.approx((0.0, crab * SPEED / 2, 0.0), abs=1e-6)
    drive.on_stick(0.0, 0.0, 1.0)
    assert drive.command(1.0) is None                   # 離すと止まる


def test_dpad_held_at_start_does_not_move():
    drive = make()
    drive.on_stick(0.0, 0.0, 1.0, 1)
    assert drive.command(1.0) is None
    drive.on_stick(0.0, 0.0, 1.0, 0)
    drive.command(1.0)
    drive.on_stick(0.0, 0.0, 1.0, 1)
    assert drive.command(1.0) is not None


def test_crab_direction_reads_both_joy_nodes():
    def buttons(*pressed, count=21):
        return [int(i in pressed) for i in range(count)]
    # game_controller_node: 軸 6 個、十字キーはボタン(11 上、12 下、13 左、14 右)
    assert crab_direction([0.0] * 6, buttons(13)) == 1
    assert crab_direction([0.0] * 6, buttons(14)) == -1
    assert crab_direction([0.0] * 6, buttons(11, 12)) == 0
    assert crab_direction([0.0] * 6, buttons(13, 14)) == 0
    # joy_node: 十字キーは最後の 2 つの軸
    axes = [0.0] * 8
    axes[6] = 1.0
    assert crab_direction(axes, buttons(count=11)) == 1
    axes[6] = -1.0
    assert crab_direction(axes, buttons(count=11)) == -1
    # 十字キーがない・分からないゲームパッド
    assert crab_direction([1.0] * 4, buttons(13, count=14)) == 0
    assert crab_direction([], []) == 0


def test_speed_grows_from_zero_and_is_limited():
    assert stick_to_velocity(0.1, 0.1, 1.0, 0.15) is None               # 遊び
    assert 0.0 < stick_to_velocity(0.16, 0.0, 1.0, 0.15)[0] < 0.02
    assert math.hypot(*stick_to_velocity(1.0, 1.0, 1.0, 0.15)[:2]) == pytest.approx(1.0)


def test_stops_when_released_or_lost():
    drive = make(timeout_s=0.5)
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
    drive = make()
    push(drive, 0.0, 1.0)
    assert drive.command(1.0) is not None
    drive.stopped = True
    assert drive.command(1.0) is None
    drive.stopped = False
    assert drive.command(1.0) is None
