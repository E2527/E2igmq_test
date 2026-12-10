"""
足回りに送る速さを決める前の安全の判断(スワーブとオムニで共通。ROS に依存しない。テストあり).

止める(速さ 0 を送る)のは、次のどれかのとき:
    停止ボタン(/drive_stop)が押されている
    /cmd_vel が cmd_timeout_s より長く届いていない(PC が落ちた・Wi-Fi が切れた)
    どれかの STM32 から、状態が state_timeout_s より長く届いていない(stop_when_lost が True のとき)

最後の 1 つがないと、3 輪のうち 1 輪の STM32 が止まった(電源が落ちた・線が抜けた)とき、
その 1 輪は力が抜けたまま、残りの 2 輪だけで走り続けて、引きずって曲がっていってしまう。
止まった STM32 は自分で止まる(指令が 100 ms 届かないとき)が、ほかの STM32 はそれを知らないので、
全部が見えている足回りのノードで止める。状態がまた届けば、自動で走れるようにもどる。
"""

STOP = (0.0, 0.0, 0.0)


def command_to_send(cmd, cmd_time, now, cmd_timeout_s, stopped, late, stop_when_lost=True):
    """
    送る (前後, 左右, 回転) と、止める理由(止めないなら '')を返す.

    cmd は最後に届いた /cmd_vel、cmd_time はその時刻(まだなければ None)、
    late は状態が届いていない基板の名前の一覧。
    """
    if stopped:
        return STOP, '停止ボタン'
    if cmd_time is None or now - cmd_time > cmd_timeout_s:
        return STOP, '指令なし'
    if late and stop_when_lost:
        return STOP, f'{", ".join(late)} の状態が届かない'
    return tuple(cmd), ''


def lost_stop(reason):
    """止める理由が「状態が届かない」かどうか(ログや表示を変えるため)."""
    return reason.endswith('の状態が届かない')
