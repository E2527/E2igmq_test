import pytest
from swerve_drive import battery
from swerve_drive.console_state import ERROR, OK, WARN


def test_percent_from_cell_voltage():
    assert battery.percent(4.2) == 100.0 and battery.percent(4.4) == 100.0
    assert battery.percent(3.2) == 0.0
    assert battery.percent(3.75) == pytest.approx(50.0)
    assert 60.0 < battery.percent(3.85) < 75.0


def test_levels_for_6s():
    # 6S: 注意 3.6 V × 6 = 21.6 V、エラー 3.4 V × 6 = 20.4 V
    assert battery.check(24.0, 6, 3.6, 3.4)[0] == OK
    assert battery.check(21.5, 6, 3.6, 3.4)[0] == WARN
    level, text = battery.check(20.0, 6, 3.6, 3.4)
    assert level == ERROR and '充電' in text
    assert '24.0 V' in battery.check(24.0, 6, 3.6, 3.4)[1]


def test_wrong_cell_count_is_reported():
    level, text = battery.check(24.0, 3, 3.6, 3.4)     # 6S を 3S と設定した
    assert level == WARN and 'cells' in text


def test_smoother_ignores_spikes_and_bad_values():
    s = battery.Smoother(time_constant_s=2.0)
    assert s.update(0.0, 24.0) == 24.0
    v = s.update(0.1, 20.0)                            # 一瞬下がっても、少ししか下がらない
    assert 23.5 < v < 24.0
    assert s.update(0.2, float('nan')) == v            # おかしな値は捨てる
    assert s.update(0.3, -1.0) == v
    for i in range(100):
        v = s.update(0.3 + 0.1 * i, 22.0)
    assert v == pytest.approx(22.0, abs=0.05)          # ずっと続けばそこまで下がる


def test_short_text_for_toolbar():
    level, text = battery.check(24.0, 6, 3.6, 3.4)
    assert battery.short_text(level, text) == '24.0 V'
    level, text = battery.check(20.0, 6, 3.6, 3.4)
    assert battery.short_text(level, text) == '20.0 V'
    assert battery.short_text(WARN, '電圧が 9 秒届いていません(最後は 24.0 V)') == '届いていない'
    assert battery.short_text(3, '12 秒前から届いていません') == '届いていない'
