"""
シミュレーション用の IMU(ジャイロ)の計算(ROS を使わない部分。fake_imu が使う).

本当の位置(/sim/truth)の向きの変わり方から、ジャイロが測るはずの回る速さ [rad/s] を出す。
タイヤが滑っても、本当の向きから計算するので、IMU は滑りの影響を受けない(本物の IMU と同じ)。
"""

import math


def wrap(angle):
    """角度を -π〜π にする."""
    return math.atan2(math.sin(angle), math.cos(angle))


class GyroSim:
    """
    向きの並びから、回る速さを出す.

    置き直し(シミュレーターでロボットを動かした)で向きが飛んだときは、回ったのではないので出さない。
    """

    def __init__(self, max_rate=20.0, max_jump_m=0.5):
        """置き直しとみなす速さ・距離を決めて、前回の値を空にする."""
        self.max_rate = max_rate        # これより速く回ったら置き直しとみなす [rad/s]
        self.max_jump_m = max_jump_m    # 1 回でこれより動いたら置き直しとみなす [m]
        self.last = None                # (時刻 [s], x, y, 向き)

    def update(self, t, x, y, yaw):
        """時刻 t [s] の位置と向きを足して、回る速さ [rad/s] を返す(出せないときは None)."""
        last, self.last = self.last, (t, x, y, yaw)
        if last is None:
            return None
        dt = t - last[0]
        if dt <= 0.0 or dt > 1.0:
            return None
        if math.hypot(x - last[1], y - last[2]) > self.max_jump_m:
            return None
        rate = wrap(yaw - last[3]) / dt
        if abs(rate) > self.max_rate:
            return None
        return rate
