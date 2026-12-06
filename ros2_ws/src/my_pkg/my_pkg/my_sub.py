import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class MySub(Node):
    """見本: chatter を受け取ってログに出すノード."""

    def __init__(self):
        """トピック chatter を受け取るようにする."""
        super().__init__('my_sub')
        # 'chatter' を受け取ったら on_msg を呼ぶ
        self.sub = self.create_subscription(String, 'chatter', self.on_msg, 10)

    def on_msg(self, msg):
        """受け取った文字をログに出す."""
        self.get_logger().info(f'受信: {msg.data}')


def main():
    """ノードを起動する."""
    rclpy.init()
    node = MySub()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
