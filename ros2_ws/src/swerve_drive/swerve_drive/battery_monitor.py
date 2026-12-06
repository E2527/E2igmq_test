"""
バッテリーの電圧を見て、低くなったら /diagnostics で知らせるノード(#23).

    battery(sensor_msgs/BatteryState)… 電圧(voltage)を使う。出すのは、電圧を測る部品のノード
        ↓
    /diagnostics の「battery_monitor: バッテリー」… ロボットコンソールの「状態」と道具バーに出る
        1 セルの電圧が warn_per_cell 以下で「注意」、error_per_cell 以下で「エラー」

電圧を測る部品はまだ決めていない(STM32 の ADC か、Pi に付ける電圧計)。どちらでも、battery に
BatteryState を出せばよい。シミュレーターでは「シミュレーション」タブの「バッテリー」の値が届く。
電圧が一度も届かなければ、何も出さない(測る部品がないロボットで、状態を赤くしないため)。

足回りの起動ファイル(drive_common.launch.py)が、足回りと一緒に起動する。
設定はロボットコンソールの「設定」タブで変えられる(電池を変えたら cells を合わせる)。

パラメータ:
    cells          … 電池のセルの数(6 = LiPo 6S、22.2 V)
    warn_per_cell  … 1 セルがこれ以下で「注意」[V](3.6)
    error_per_cell … 1 セルがこれ以下で「エラー」[V](3.4。LiPo はこれより下げると傷む)
    timeout_s      … 電圧がこれ以上届かなければ「注意」[s](5)
"""

import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

from . import battery, live_params
from .console_state import WARN


def positive_int(value):
    """1 以上の整数なら None、だめなら理由(パラメータを変えるときの確認用)."""
    return None if isinstance(value, int) and value > 0 else '1 以上の整数にしてください'


class BatteryMonitor(Node):
    """バッテリーの電圧を見張り、低くなったら診断(/diagnostics)で知らせるノード."""

    def __init__(self):
        """パラメータ(セルの数・注意と危険の電圧など)を読み、トピックとタイマーを用意する."""
        super().__init__('battery_monitor')
        p = self.declare_parameter
        self.cells = p('cells', 6).value
        self.warn_per_cell = p('warn_per_cell', 3.6).value
        self.error_per_cell = p('error_per_cell', 3.4).value
        self.timeout_s = p('timeout_s', 5.0).value
        self.smoother = battery.Smoother(p('smooth_s', 2.0).value)
        self.received = None        # 最後に電圧が届いた時刻
        self.raw = None
        self.pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_subscription(BatteryState, 'battery', self.on_battery, 10)
        self.create_timer(1.0, self.publish)
        live_params.attach(self, {
            'cells': (positive_int, lambda v: setattr(self, 'cells', v)),
            'warn_per_cell': (live_params.positive, lambda v: setattr(self, 'warn_per_cell', v)),
            'error_per_cell': (live_params.positive,
                               lambda v: setattr(self, 'error_per_cell', v)),
            'timeout_s': (live_params.positive, lambda v: setattr(self, 'timeout_s', v)),
        })

    def on_battery(self, msg):
        """電圧が届いたら、ならした値を更新する."""
        now = time.monotonic()
        if self.smoother.update(now, msg.voltage) is not None and msg.voltage > 0:
            self.received = now
            self.raw = msg.voltage

    def publish(self):
        """タイマーで毎回: 電圧の状態(ふつう・注意・危険・届いていない)を診断に出す."""
        if self.received is None:
            return                  # 測る部品がない(まだ届いていない)
        voltage = self.smoother.value
        level, message = battery.check(voltage, self.cells, self.warn_per_cell,
                                       self.error_per_cell)
        age = time.monotonic() - self.received
        if age > self.timeout_s:
            level, message = WARN, f'電圧が {age:.0f} 秒届いていません(最後は {voltage:.1f} V)'
        status = DiagnosticStatus(level=bytes([level]), name=battery.DIAG_NAME, message=message,
                                  hardware_id='battery')
        setting = (f'{self.cells} セル、注意 {self.warn_per_cell * self.cells:.1f} V、'
                   f'エラー {self.error_per_cell * self.cells:.1f} V')
        status.values = [KeyValue(key='電圧', value=f'{self.raw:.2f} V'),
                         KeyValue(key='設定', value=setting)]
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)


def main():
    """ノードを起動する."""
    rclpy.init()
    node = BatteryMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
