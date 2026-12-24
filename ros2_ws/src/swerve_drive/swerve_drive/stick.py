"""
左スティックの倒し方から、ロボットの動き(進む・その場で回る)を決める計算.

    真横に倒す(左右から TURN_DEG 度以内)… その場で回る(左 = 左回り、右 = 右回り)
    それ以外                               … 倒した方向に進む(向きは変えない)

ROS に依存しないので、PC だけでテストできる(test/test_stick.py)。ノードは stick_drive.py。
モジュールごとの向きと速さは kinematics.py で求める。
"""

import math

TURN_DEG = 20.0         # 真横からこの角度 [度] までは「真横」とみなして回る
TURN_KEEP_DEG = 5.0     # 回り始めたら、これだけ余分にずれるまで回り続ける(境目で行ったり来たりしない)


def stick_to_velocity(forward, left, speed, radius, deadzone=0.15, turning=False):
    """
    スティックの倒し方(前 +、左 +。-1〜1)から、ロボットの速度 (vx, vy, ω) を求める.

    speed   … いっぱいに倒したときのタイヤの進む速さ [m/s]
    radius  … 中心からいちばん遠いモジュールまでの距離 [m]。回るときも、タイヤが speed を超えないように
    turning … 今、その場で回っているか
    ほとんど倒していなければ None(止まる)。
    """
    tilt = math.hypot(forward, left)
    if tilt <= deadzone:
        return None
    # deadzone のすぐ外で急に速くならないように、0 から始める。ななめは 1 を超えることがあるので抑える
    v = speed * min(1.0, (tilt - deadzone) / (1.0 - deadzone))
    from_side = math.degrees(math.atan2(abs(forward), abs(left)))     # 真横からの角度(0 = 真横)
    if from_side <= TURN_DEG + (TURN_KEEP_DEG if turning else 0.0):
        return 0.0, 0.0, math.copysign(v / radius, left)
    return v * forward / tilt, v * left / tilt, 0.0


class StickDrive:
    """スティックの値を覚えておき、今送る指令を決める(止めるための条件もここで見る)."""

    def __init__(self, kinematics, deadzone=0.15, timeout_s=0.5):
        """足回りの計算(SwerveKinematics)、スティックの遊び、途切れたとみなす時間 [s]."""
        self.kinematics = kinematics
        self.speed = kinematics.max_wheel_speed * kinematics.wheel_radius
        self.radius = max(math.hypot(m.x, m.y) for m in kinematics.modules)
        self.deadzone = deadzone
        self.timeout_s = timeout_s
        self.stopped = False        # 停止ボタンが押されている
        self.stick = None           # (受け取った時刻, 前, 左)
        self.ready = False          # 一度まん中にもどしたか
        self.turning = False        # その場で回っている
        # 最後に送った向き(STM32 を起動したときの向きが 0 = 前)
        self.angles = [0.0] * len(kinematics.modules)

    def on_stick(self, forward, left, now):
        """スティックの値を受け取る(NaN などのおかしい値は捨てる)."""
        if math.isfinite(forward) and math.isfinite(left):
            self.stick = (now, forward, left)

    def command(self, now):
        """モジュールごとの指令(ModuleCommand)の並び。止まるときは None."""
        velocity = None
        if self.stopped or self.stick is None or now - self.stick[0] > self.timeout_s:
            # 停止を解除したときや、ゲームパッドがつながり直したときに急に動かないように、
            # 一度スティックをまん中にもどすまで動かさない
            self.ready = False
        else:
            velocity = stick_to_velocity(self.stick[1], self.stick[2], self.speed, self.radius,
                                         self.deadzone, self.turning)
            if velocity is None:
                self.ready = True
        if velocity is None or not self.ready:
            self.turning = False
            return None
        self.turning = velocity[2] != 0.0
        commands = self.kinematics.inverse(*velocity, self.angles)
        self.angles = [c.angle for c in commands]
        return commands
