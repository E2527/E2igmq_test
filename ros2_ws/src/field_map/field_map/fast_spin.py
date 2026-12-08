"""
シミュレーション用のノードを、軽い待ち受け(EventsExecutor)で回す.

rclpy.spin(node) の待ち受け(SingleThreadedExecutor)は、メッセージやタイマーが来るたびに
待ち受けの準備をし直すので重い。50 Hz のタイマーと 3 つの購読だけの何もしないノードでも、
CPU を 30 % ほど使っていた。EventsExecutor にすると 9 % ほどになる(タイマーは 50 Hz のまま)。

EventsExecutor は ROS 2 Jazzy ではまだ experimental(ためし)なので、実機で動くノード
(swerve_node・stm_bridge など)には使わず、シミュレーションでしか動かないノードだけに使う。
使えない ROS 2 なら、今までの rclpy.spin にもどる。
"""

import rclpy


def make_executor():
    """軽い待ち受け(使えなければ None)."""
    try:
        from rclpy.experimental import EventsExecutor
    except ImportError:
        return None
    return EventsExecutor()


def spin(node):
    """ノードを回す(rclpy.spin の代わり。止め方や例外は同じ)."""
    executor = make_executor()
    if executor is None:
        rclpy.spin(node)
        return
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
