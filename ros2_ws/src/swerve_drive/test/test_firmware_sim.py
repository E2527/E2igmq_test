import math
import os

import pytest
from stm_bridge import protocol
from swerve_drive import firmware_sim
from swerve_drive import setup_files
from swerve_drive.kinematics import Module, StopHold, SwerveKinematics


def _firmware_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    for d in (os.environ.get('FIRMWARE_DIR', ''), firmware_sim.DEFAULT_FIRMWARE_DIR,
              os.path.join(here, '..', '..', '..', '..', 'firmware')):
        if d and os.path.exists(os.path.join(d, 'sim', 'firmware_sim.c')):
            return d
    return None


FIRMWARE_DIR = _firmware_dir()
pytestmark = pytest.mark.skipif(FIRMWARE_DIR is None, reason='firmware/ が見つからない')


@pytest.fixture(scope='module')
def lib():
    return firmware_sim.build(FIRMWARE_DIR)


def test_swerve_module_turns_and_drives(lib):
    sim = firmware_sim.SwerveSim(lib)
    try:
        out = sim.run(math.pi / 2, 3.0, True, 2.0)    # 90° を向いて 3 rad/s
        angle, wheel, true_angle, true_wheel = out
        assert abs(angle - math.pi / 2) < 0.05
        assert abs(wheel - 3.0) < 0.3
        assert abs(true_angle - angle) < 0.02           # ギア比が正しければ、測った値と本当の値が合う
        assert abs(true_wheel - wheel) < 0.3
        out = sim.run(math.pi / 2, 3.0, False, 1.0)    # 指令が途切れたら止まる
        assert abs(out[3]) < 0.1
    finally:
        sim.close()


def test_stopping_while_steering_stays_put(lib):
    # 向きを変えている途中で止めたら、その場で止まる。swerve_node と同じく、測った向きから
    # 20 ms ごとに指令を作る(前は、止めたあとも 70° 以上回り続けた)
    kinematics = SwerveKinematics([Module('front', 0.15, 0.0), Module('rear', -0.15, 0.0)],
                                  wheel_radius=0.03, max_wheel_speed=30.0)
    hold = StopHold(2)
    sim = firmware_sim.SwerveSim(lib)
    try:
        angle, angle_at_stop, now = 0.0, None, 0.0
        while now < 3.0:
            vy = 0.5 if now < 0.15 else 0.0
            if vy == 0.0 and angle_at_stop is None:
                angle_at_stop = angle
            commands = kinematics.inverse(0.0, vy, 0.0, [angle, angle])
            command = hold.apply(commands, [angle, angle], now)[0]
            angle = sim.run(command.angle, command.wheel_speed, True, 0.02)[0]
            now += 0.02
            if angle_at_stop is not None:
                # 勢いで少し(約 10°)行き過ぎてから戻るのは、ふつうの動き
                assert abs(angle - angle_at_stop) < math.radians(15.0)
        assert math.radians(15.0) < angle_at_stop < math.radians(75.0)   # 本当に途中で止めたか
    finally:
        sim.close()


@pytest.mark.parametrize('index', [0, 1])
def test_unplugged_encoder_stops_module(lib, index):
    # 走っている途中でエンコーダの線が抜けたら、2 個とも止まって、もどすまで止まったまま
    sim = firmware_sim.SwerveSim(lib)
    try:
        sim.run(0.0, 10.0, True, 1.0)
        sim.unplug_encoder(index)
        out = sim.run(0.0, 10.0, True, 3.0)
        assert protocol.fault_of(out[:2]) == index + 1
        assert abs(out[3]) < 0.1                         # 本当のタイヤの速さ
        sim.unplug_encoder(index, False)
        assert protocol.fault_of(sim.run(0.0, 10.0, True, 1.0)[:2]) == index + 1
        # スワーブは、向きを合わせ直してからもどす
        sim.param(protocol.pack_param_request(protocol.PARAM_IDS['angle'], 0.0))
        sim.param(protocol.pack_param_request(protocol.PARAM_IDS['fault'], 0.0))
        out = sim.run(0.0, 10.0, True, 2.0)
        assert abs(out[1] - 10.0) < 0.5 and abs(out[3] - 10.0) < 0.5
    finally:
        sim.close()


def test_without_encoder(lib):
    # エンコーダを使わない設定なら、線がつながっていなくても、弱い出力のまま動いて止まる
    use = protocol.PARAM_IDS['use_encoder']
    sim = firmware_sim.SwerveSim(lib)
    try:
        sim.unplug_encoder(0)
        sim.unplug_encoder(1)
        reply = protocol.unpack_param_reply(sim.param(protocol.pack_param_request(use, 0.0)))
        assert reply == (use, protocol.PARAM_OK, 0.0)
        out = sim.run(math.pi / 2, 5.0, True, 3.0)
        assert protocol.fault_of(out[:2]) == 0
        assert abs(out[0] - math.pi / 2) < 0.05         # 見込みの向き
        assert abs(out[2] - math.pi / 2) < 0.2          # 本当の向き(模型は見込みと同じモーター)
        out = sim.run(math.pi / 2, 34.0, True, 2.0)
        assert 5.0 < out[3] < 13.0                      # 出力 30 % まで(ふだんは 34 近くまで出る)
        assert abs(sim.run(0.0, 0.0, False, 1.0)[3]) < 0.1
    finally:
        sim.close()


@pytest.mark.parametrize('time_constant', [0.05, 1.0])      # 軽いロボット、とても重いロボット
def test_encoder_guard_ignores_hard_driving(lib, time_constant):
    # 向きと速さを急に変え続けても、まちがって止まらない
    sim = firmware_sim.SwerveSim(lib, 0.0, time_constant)
    try:
        for k in range(40):
            out = sim.run(math.pi * (k % 5) / 2.5 - math.pi, 34.0 if k % 2 else -34.0, True, 1.5)
            assert protocol.fault_of(out[:2]) == 0
    finally:
        sim.close()


def test_wrong_gear_ratio_shows_up(lib):
    # ファームウェアの設定より、本当の機構の向きのギア比が 2 倍だと、本当の向きは行き過ぎる
    # (設定の値は app_config.h から読む。機構に合わせて書き換えても、このテストはそのまま通る)
    with open(os.path.join(FIRMWARE_DIR, 'motor_node_f303k8', 'Core', 'Inc', 'app_config.h'),
              encoding='utf-8') as f:
        steer = setup_files.read_defines(f.read())['APP_SWERVE_STEER_RATIO']
    sim = firmware_sim.SwerveSim(lib, mech_steer_ratio=2.0 * steer)
    try:
        angle, _, true_angle, _ = sim.run(0.5, 0.0, True, 2.0)
        assert abs(angle - 0.5) < 0.05 and abs(true_angle - 1.0) < 0.05
    finally:
        sim.close()


def test_board_follows_speed_targets(lib):
    sim = firmware_sim.BoardSim(lib)
    try:
        s1, s2 = sim.run(10.0, -5.0, True, 1.0)
        assert abs(s1 - 10.0) < 0.5 and abs(s2 + 5.0) < 0.5
        s1, s2 = sim.run(10.0, -5.0, False, 1.0)
        assert abs(s1) < 0.5 and abs(s2) < 0.5
    finally:
        sim.close()


def test_gains_can_be_changed_over_the_link(lib):
    """ゲインの読み書き(通信の 0x300 + ID と同じ頼みごと)で、ファームウェアの動きが変わる."""
    import struct
    sim = firmware_sim.SwerveSim(lib)
    try:
        def ask(param_id, value=None):
            req = bytes([param_id]) if value is None else struct.pack('<B3xf', param_id, value)
            return struct.unpack('<BB2xf', sim.param(req))

        assert ask(0) == (0, 0, 2.0)                    # ファームウェアの種類: スワーブ
        param_id, status, kp = ask(10)                  # 向きの P ゲイン(app_config.h の値)
        assert status == 0 and kp > 0
        assert ask(10, 2.0) == (10, 0, 2.0)
        assert ask(10, 1000.0)[1] == 2                  # 範囲の外は書かない
        assert ask(99)[1] == 1                          # ない番号

        # P ゲインを小さくすると、向きが合うのが遅くなる
        slow = sim.run(1.0, 0.0, True, 0.1)[0]
        ask(20, 0.0)                                    # 今の向きを 0 にする
        assert abs(ask(20)[2]) < 1e-6
        ask(10, kp)
        fast = sim.run(1.0, 0.0, True, 0.1)[0]
        assert fast > slow
    finally:
        sim.close()


def test_gains_are_saved_and_survive_a_restart(lib, tmp_path):
    """「STM32 に保存」(番号 30)で、起動し直しても変えたゲインが残る(フラッシュの代わりのファイル)."""
    import struct
    path = firmware_sim.store_path(str(tmp_path / 'store'), 3)

    def ask(sim, param_id, value=None):
        req = bytes([param_id]) if value is None else struct.pack('<B3xf', param_id, value)
        return struct.unpack('<BB2xf', sim.param(req))

    sim = firmware_sim.SwerveSim(lib)
    try:
        assert sim.open_store(path) == -1               # まだ何も保存していない
        default_kp = ask(sim, 10)[2]
        assert ask(sim, 30)[2] == 0.0                   # app_config.h の値
        ask(sim, 10, 3.0)
        assert ask(sim, 30)[2] == 2.0                   # 変えたが、まだ保存していない
        sim.run(1.5, 3.0, True, 0.3)                    # 回っている間は保存しない
        assert ask(sim, 30, 1.0)[2] == -1.0
        sim.run(1.5, 0.0, False, 0.5)                   # 止める
        assert ask(sim, 30, 1.0) == (30, 0, 1.0)        # 保存した
        assert os.path.exists(path)
    finally:
        sim.close()

    sim = firmware_sim.SwerveSim(lib)                   # 電源を入れ直す
    try:
        assert sim.open_store(path) == 9
        assert ask(sim, 10)[2] == 3.0 and ask(sim, 30)[2] == 1.0
        assert ask(sim, 30, 0.0)[1] == 0                # 保存を消す
        assert not os.path.exists(path)
    finally:
        sim.close()

    sim = firmware_sim.SwerveSim(lib)
    try:
        assert sim.open_store(path) == -1 and ask(sim, 10)[2] == default_kp
    finally:
        sim.close()
