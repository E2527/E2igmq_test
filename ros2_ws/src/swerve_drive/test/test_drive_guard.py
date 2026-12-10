from swerve_drive import drive_guard as dg

CMD = (0.5, 0.1, 0.3)


def send(**kw):
    args = {'cmd': CMD, 'cmd_time': 10.0, 'now': 10.2, 'cmd_timeout_s': 0.5, 'stopped': False,
            'late': []}
    args.update(kw)
    return dg.command_to_send(**args)


def test_moves_when_everything_is_fine():
    assert send() == (CMD, '')


def test_stops_for_button_and_old_command():
    assert send(stopped=True) == (dg.STOP, '停止ボタン')
    assert send(cmd_time=None) == (dg.STOP, '指令なし')
    assert send(now=10.6) == (dg.STOP, '指令なし')


def test_stops_all_when_one_module_is_lost():
    # 3 輪のうち 1 輪の STM32 が止まったら、残りの 2 輪も止める(引きずって曲がらないように)
    command, reason = send(late=['stm2'])
    assert command == dg.STOP
    assert dg.lost_stop(reason) and 'stm2' in reason
    # 状態がまた届けば、走れるようにもどる
    assert send(late=[]) == (CMD, '')


def test_lost_stop_can_be_turned_off():
    assert send(late=['stm2'], stop_when_lost=False) == (CMD, '')


def test_button_is_reported_before_lost_module():
    command, reason = send(stopped=True, late=['stm1'])
    assert command == dg.STOP and not dg.lost_stop(reason)
