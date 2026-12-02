import math

from field_map import imu_sim
import pytest


def test_rate_from_turning():
    g = imu_sim.GyroSim()
    assert g.update(0.0, 0.0, 0.0, 0.0) is None          # 最初は比べるものがない
    assert g.update(0.1, 0.0, 0.0, 0.05) == pytest.approx(0.5)
    assert g.update(0.2, 0.01, 0.0, 0.05) == pytest.approx(0.0)


def test_rate_across_pi():
    g = imu_sim.GyroSim()
    g.update(0.0, 0.0, 0.0, math.pi - 0.01)
    assert g.update(0.1, 0.0, 0.0, -math.pi + 0.01) == pytest.approx(0.2)


def test_teleport_is_not_a_turn():
    g = imu_sim.GyroSim()
    g.update(0.0, 0.0, 0.0, 0.0)
    assert g.update(0.05, 0.0, 0.0, 2.0) is None         # 向きが飛んだ
    assert g.update(0.10, 3.0, 0.0, 2.0) is None         # 位置が飛んだ
    assert g.update(0.15, 3.0, 0.0, 2.1) == pytest.approx(2.0)


def test_bad_time_is_ignored():
    g = imu_sim.GyroSim()
    g.update(1.0, 0.0, 0.0, 0.0)
    assert g.update(1.0, 0.0, 0.0, 0.1) is None          # 同じ時刻
    assert g.update(5.0, 0.0, 0.0, 0.1) is None          # 間があきすぎ
