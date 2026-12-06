"""
CAN バスにつないだ複数の STM32 と ROS 2 トピックを中継するノード.

  stm<ID>/command     (std_msgs/Float32MultiArray) … モーター 2 個の目標速度 [rad/s]
  stm<ID>/state       (std_msgs/Float32MultiArray) … モーター 2 個の実際の速度 [rad/s]
  stm<ID>/param       (std_msgs/Float32MultiArray) … ゲインの読み書き。[番号] で読む、[番号, 値] で書く
  stm<ID>/param_reply (std_msgs/Float32MultiArray) … その返事 [番号, 結果, 今の値](protocol.py の PARAMS)

デューティ比は STM32 がエンコーダで測った速度から PID で決める(firmware/stm32_can/motor.c)。

指令は受け取った最新の値を rate_hz の周期で送り続ける(STM32 側はこれが途切れたら止まる)。
command が command_timeout_s 以上届かないときは空の指令(= 止まる)を送る。
状態は STM32 が自分の周期で送ってくるので、届いたらそのまま publish する。
"""

import math
import threading
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from stm_bridge import can_bus, protocol


class StmBridge(Node):
    """Pi と STM32 の間で、指令と状態をやり取りするノード(CAN・シリアル・sim のどれでも同じ)."""

    def __init__(self):
        """パラメータを読み、トピック・タイマー・受信用のスレッドを用意する."""
        super().__init__('stm_bridge')
        self.interface = self.declare_parameter('can_interface', 'can0').value
        self.device_ids = list(self.declare_parameter('device_ids', [1]).value)
        rate_hz = self.declare_parameter('rate_hz', 100.0).value
        self.command_timeout_s = self.declare_parameter('command_timeout_s', 0.5).value
        self.state_timeout_s = self.declare_parameter('state_timeout_s', 0.5).value
        # STM32 が状態を送る回数 [回/秒](10 ms ごと)。これの半分より少ないと「注意」にする
        self.expected_state_hz = self.declare_parameter('expected_state_hz', 100.0).value
        for dev_id in self.device_ids:
            protocol.command_id(dev_id)  # ID の範囲を確認
        self.add_on_set_parameters_callback(self.on_set_parameters)

        self.bus = None
        self.bus_lock = threading.Lock()
        self.next_open_time = 0.0
        self.commands = {}        # ID -> (受け取った時刻, data)
        self.last_state = {}      # ID -> 最後に状態が届いた時刻
        self.rx_count = dict.fromkeys(self.device_ids, 0)
        self.tx_errors = 0
        self.diag_count = dict.fromkeys(self.device_ids, 0)   # /diagnostics 用(1 秒ごとに数え直す)
        self.diag_tx_errors = 0
        self.diag_time = time.monotonic()
        self.open_error = None                              # 開けなかった理由(開けたら None)

        self.state_pubs = {}
        self.reply_pubs = {}
        for dev_id in self.device_ids:
            self.state_pubs[dev_id] = self.create_publisher(
                Float32MultiArray, f'stm{dev_id}/state', 10)
            self.reply_pubs[dev_id] = self.create_publisher(
                Float32MultiArray, f'stm{dev_id}/param_reply', 10)
            self.create_subscription(
                Float32MultiArray, f'stm{dev_id}/command',
                lambda msg, i=dev_id: self.on_command(i, msg), 10)
            self.create_subscription(
                Float32MultiArray, f'stm{dev_id}/param',
                lambda msg, i=dev_id: self.on_param(i, msg), 10)

        self.create_timer(1.0 / rate_hz, self.send_commands)
        self.create_timer(5.0, self.report)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_timer(1.0, self.publish_diagnostics)
        self.running = True
        self.rx_thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.rx_thread.start()
        self.get_logger().info(
            f'can_interface={self.interface} device_ids={self.device_ids} rate={rate_hz}Hz')

    LIVE = {'command_timeout_s': 'command_timeout_s', 'state_timeout_s': 'state_timeout_s',
            'expected_state_hz': 'expected_state_hz'}

    def on_set_parameters(self, params):
        """ロボットコンソールの「設定」タブから変えられる設定(LIVE はすぐ使う、ほかは起動し直してから)."""
        for param in params:
            if param.name in self.LIVE and not (isinstance(param.value, (int, float))
                                                and param.value > 0):
                return SetParametersResult(successful=False, reason=f'{param.name}: 正の数にしてください')
        later = []
        for param in params:
            if param.name in self.LIVE:
                setattr(self, self.LIVE[param.name], float(param.value))
            else:
                later.append(param.name)
        reason = ('保存して起動し直すと反映: ' + ', '.join(later)) if later else ''
        return SetParametersResult(successful=True, reason=reason)

    def on_command(self, dev_id, msg):
        """stm<ID>/command を受け取り、送る中身として覚えておく(NaN・inf・多すぎる数は捨てる)."""
        if not all(math.isfinite(v) for v in msg.data):
            # NaN や inf を送ると、STM32 の PID が全力で回したり止まらなくなったりする
            self.get_logger().error(
                f'stm{dev_id}/command に NaN か inf が入っているので無視します: {list(msg.data)}',
                throttle_duration_sec=1.0)
            return
        try:
            data = protocol.pack_floats(msg.data)
        except ValueError as e:
            self.get_logger().error(f'stm{dev_id}/command: {e}')
            return
        self.commands[dev_id] = (time.monotonic(), data)

    def on_param(self, dev_id, msg):
        """ゲインの読み書きの頼みごとを、すぐに STM32 に送る(返事は receive_loop で)."""
        try:
            data = protocol.request_from_list(list(msg.data))
        except ValueError as e:
            self.get_logger().error(f'stm{dev_id}/param: {e}')
            return
        bus = self.bus
        if bus is None:
            self.get_logger().warn(f'stm{dev_id}/param: {self.interface} が開いていません')
            return
        try:
            with self.bus_lock:
                bus.send(protocol.param_request_id(dev_id), data)
        except OSError as e:
            self.get_logger().warn(f'stm{dev_id}/param を送れませんでした: {e}')

    def open_bus(self):
        """CAN(またはシリアル)を開く。失敗したら 1 秒待ってからもう一度試す."""
        now = time.monotonic()
        if now < self.next_open_time:
            return None
        try:
            bus = can_bus.open_bus(self.interface, protocol.STATE_FILTER)
        except (OSError, ValueError) as e:
            self.next_open_time = now + 1.0
            self.open_error = str(e)
            self.get_logger().warn(
                f'{self.interface} を開けません: {e}'
                f'(CAN なら can0 が up か、シリアルなら USB がつながっているか確認してください)',
                throttle_duration_sec=5.0)
            return None
        self.get_logger().info(f'{self.interface} を開きました')
        self.open_error = None
        with self.bus_lock:
            self.bus = bus
        return bus

    def close_bus(self, reason):
        """通信エラーのときにバスを閉じる(1 秒後に open_bus が開き直す)."""
        with self.bus_lock:
            if self.bus is None:
                return
            self.bus.close()
            self.bus = None
        self.next_open_time = time.monotonic() + 1.0
        self.get_logger().error(f'{self.interface} の通信エラー: {reason}。1 秒後に開き直します')

    def send_commands(self):
        """タイマーで毎回、全部の基板に指令を送る。指令が古ければ空(= 止まれ)を送る."""
        bus = self.bus or self.open_bus()
        if bus is None:
            return
        now = time.monotonic()
        for dev_id in self.device_ids:
            data = b''
            received = self.commands.get(dev_id)
            if received and now - received[0] < self.command_timeout_s:
                data = received[1]
            try:
                bus.send(protocol.command_id(dev_id), data)
            except OSError as e:
                if e.errno in can_bus.TRANSIENT_ERRORS:
                    self.tx_errors += 1
                    self.diag_tx_errors += 1
                    continue
                self.close_bus(e)
                return

    def receive_loop(self):
        """別のスレッドで、STM32 から届くフレームを読み続ける(状態・設定値の返事)."""
        while self.running:
            bus = self.bus
            if bus is None:
                time.sleep(0.1)
                continue
            try:
                frame = bus.recv(0.2)
            except OSError as e:
                if self.running:
                    self.close_bus(e)
                continue
            if frame is None:
                continue
            reply_id = protocol.device_of(frame[0], protocol.PARAM_REPLY_BASE)
            if reply_id in self.reply_pubs:
                try:
                    values = protocol.reply_to_list(frame[1])
                except ValueError as e:
                    self.get_logger().warn(f'stm{reply_id}: {e}', throttle_duration_sec=5.0)
                    continue
                self.reply_pubs[reply_id].publish(Float32MultiArray(data=values))
                continue
            dev_id = protocol.device_of(frame[0], protocol.STATE_BASE)
            if dev_id not in self.state_pubs:
                continue
            try:
                values = protocol.unpack_floats(frame[1])
            except ValueError as e:
                self.get_logger().warn(f'stm{dev_id}: {e}', throttle_duration_sec=5.0)
                continue
            self.last_state[dev_id] = time.monotonic()
            self.rx_count[dev_id] += 1
            self.diag_count[dev_id] += 1
            self.state_pubs[dev_id].publish(Float32MultiArray(data=values))

    def report(self):
        """5 秒ごとに、受信の数と、状態が届いていない基板をログに出す."""
        if self.bus is None:
            return
        now = time.monotonic()
        parts = [f'stm{i}: {n}' for i, n in self.rx_count.items()]
        msg = '状態の受信数(5 秒間) ' + ', '.join(parts)
        if self.tx_errors:
            msg += f'、送信失敗 {self.tx_errors}(バスに他の基板がいない / 配線・終端抵抗を確認)'
        self.get_logger().info(msg)
        for dev_id in self.device_ids:
            last = self.last_state.get(dev_id)
            if last is None or now - last > self.state_timeout_s:
                self.get_logger().warn(f'stm{dev_id} から状態が届いていません')
            self.rx_count[dev_id] = 0
        self.tx_errors = 0

    def publish_diagnostics(self):
        """通信の線と STM32 ごとの状態を /diagnostics に出す(1 秒ごと)."""
        now = time.monotonic()
        elapsed = max(now - self.diag_time, 1e-3)
        self.diag_time = now
        statuses = []

        if self.bus is not None:
            level, message = DiagnosticStatus.OK, '開いています'
            if self.diag_tx_errors:
                level = DiagnosticStatus.WARN
                message = f'送信できなかった指令 {self.diag_tx_errors} 回(配線・終端抵抗を確認)'
        else:
            level = DiagnosticStatus.ERROR
            message = f'開けません: {self.open_error}' if self.open_error else '開いていません'
        statuses.append(self.status(f'stm_bridge: {self.interface}', level, message))
        self.diag_tx_errors = 0

        for dev_id in self.device_ids:
            rate = self.diag_count[dev_id] / elapsed
            self.diag_count[dev_id] = 0
            last = self.last_state.get(dev_id)
            if last is None or now - last > self.state_timeout_s:
                level, message = DiagnosticStatus.ERROR, '状態が届いていません(配線・電源・ID を確認)'
            elif rate < self.expected_state_hz * 0.5:
                level, message = DiagnosticStatus.WARN, '状態の届く回数が少ない'
            else:
                level, message = DiagnosticStatus.OK, '通信しています'
            statuses.append(self.status(f'stm_bridge: stm{dev_id}', level, message,
                                        受信=f'{rate:.0f} 回/秒'))

        msg = DiagnosticArray(status=statuses)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.diag_pub.publish(msg)

    def status(self, name, level, message, **values):
        """診断(/diagnostics)の 1 行を作る."""
        return DiagnosticStatus(name=name, level=level, message=message,
                                hardware_id=self.interface,
                                values=[KeyValue(key=k, value=str(v)) for k, v in values.items()])

    def shutdown(self):
        """受信のスレッドを止めて、バスを閉じる."""
        self.running = False
        self.rx_thread.join(timeout=1.0)
        with self.bus_lock:
            if self.bus is not None:
                self.bus.close()
                self.bus = None


def main():
    """ノードを起動する(ros2 run stm_bridge bridge)."""
    rclpy.init()
    node = StmBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
