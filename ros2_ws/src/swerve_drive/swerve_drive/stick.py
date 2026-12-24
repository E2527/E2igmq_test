"""
左スティックの倒し方から、モジュールの向きとタイヤの速さを決める計算.

ROS に依存しないので、PC だけでテストできる(test/test_stick.py)。ノードは stick_drive.py。
"""

import math

from .kinematics import wrap_angle


def stick_to_module(forward, left, last_angle, max_wheel_speed, deadzone=0.15):
    """
    スティックの倒し方(前 +、左 +。-1〜1)から (向き rad, タイヤの速さ rad/s) を求める.

    ほとんど倒していなければ None(止まる)。向きを 90° より多く変えるくらいなら、
    反対に向けてタイヤを逆に回す(後ろに倒したとき、180° 回さずにすぐバックできる)。
    """
    tilt = math.hypot(forward, left)
    if tilt <= deadzone:
        return None
    # deadzone のすぐ外で急に速くならないように、0 から始める。ななめは 1 を超えることがあるので抑える
    speed = max_wheel_speed * min(1.0, (tilt - deadzone) / (1.0 - deadzone))
    angle = math.atan2(left, forward)
    if abs(wrap_angle(angle - last_angle)) > math.pi / 2 + 1e-6:
        return wrap_angle(angle + math.pi), -speed
    return angle, speed


class StickDrive:
    """スティックの値を覚えておき、今送る指令を決める(止めるための条件もここで見る)."""

    def __init__(self, max_wheel_speed=10.0, deadzone=0.15, timeout_s=0.5):
        """いっぱいに倒したときのタイヤの速さ [rad/s]、遊び、途切れたとみなす時間 [s]."""
        self.max_wheel_speed = max_wheel_speed
        self.deadzone = deadzone
        self.timeout_s = timeout_s
        self.stopped = False        # 停止ボタンが押されている
        self.stick = None           # (受け取った時刻, 前, 左)
        self.ready = False          # 一度まん中にもどしたか
        self.angle = 0.0            # 最後に送った向き(STM32 を起動したときの向きが 0 = 前)

    def on_stick(self, forward, left, now):
        """スティックの値を受け取る(NaN などのおかしい値は捨てる)."""
        if math.isfinite(forward) and math.isfinite(left):
            self.stick = (now, forward, left)

    def command(self, now):
        """今送る (向き, タイヤの速さ)。止まるときは None."""
        if self.stopped or self.stick is None or now - self.stick[0] > self.timeout_s:
            # 停止を解除したときや、ゲームパッドがつながり直したときに急に動かないように、
            # 一度スティックをまん中にもどすまで動かさない
            self.ready = False
            return None
        result = stick_to_module(self.stick[1], self.stick[2], self.angle, self.max_wheel_speed,
                                 self.deadzone)
        if result is None:
            self.ready = True
            return None
        if not self.ready:
            return None
        self.angle = result[0]
        return result
