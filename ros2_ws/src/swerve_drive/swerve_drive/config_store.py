"""
ロボットコンソールの「設定」タブで変えた設定を、この機械のファイルに保存するノード.

    受け取るもの: /robot_config/request(std_msgs/String の JSON)
                    {"action": "save", "node": "swerve_drive"} … そのノードの今の設定を保存する
                    {"action": "reset", "node": "swerve_drive"} … 保存した設定を消す(元の値にもどる)
    出すもの:     /robot_config/result(std_msgs/String の JSON){"node", "ok", "message"}

nodes パラメーターに並べたノードだけを扱う(そのノードと同じ機械で動かす。Pi なら足回り、
ゲームパッドをつないだ機械ならゲームパッド)。保存するところは robot_config.config_dir()。
次に起動したとき、起動ファイルが robot_config.override_params() で読む。
"""

import json
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from std_msgs.msg import String

from . import robot_config as rcfg


class ConfigStore(Node):
    """コンソールで変えた設定を、ロボット側のファイルに保存する・元に戻すノード."""

    def __init__(self):
        """保存するノードの一覧と保存先を読み、トピックを用意する."""
        super().__init__('config_store')
        self.nodes = list(self.declare_parameter('nodes', rcfg.ROBOT_NODES).value)
        self.directory = self.declare_parameter('config_dir', rcfg.config_dir()).value
        self.param_clients = {}     # clients は rclpy の Node がもともと使っている名前なので使わない
        self.result_pub = self.create_publisher(String, rcfg.RESULT_TOPIC, 10)
        self.create_subscription(String, rcfg.SAVE_TOPIC, self.on_request, 10)
        self.get_logger().info(f'{self.nodes} の設定を {self.directory} に保存します')

    def reply(self, node, ok, message):
        """結果をコンソールに返す."""
        self.result_pub.publish(String(data=json.dumps(
            {'node': node, 'ok': ok, 'message': message}, ensure_ascii=False)))

    def on_request(self, msg):
        """保存・元に戻すの頼みごとを受け取る(ほかの機械が受け持つノードは無視する)."""
        try:
            request = json.loads(msg.data)
            action, node = request['action'], request['node']
        except (ValueError, KeyError, TypeError):
            return
        if node not in self.nodes:
            return          # ほかの機械の config_store が扱う
        path = rcfg.override_path(node, self.directory)
        if action == 'reset':
            if os.path.exists(path):
                os.remove(path)
            self.reply(node, True, f'保存した設定を消しました。起動し直すと元の値にもどります({path})')
        elif action == 'save':
            self.save(node, path)

    def save(self, node, path):
        """そのノードの今の設定を読みにいく(届いたら write が呼ばれる)."""
        client = self.param_clients.get(node)
        if client is None:
            client = self.param_clients[node] = AsyncParameterClient(self, node)
        if not client.services_are_ready():
            self.reply(node, False, f'{node} が動いていないので、保存できません')
            return
        names = rcfg.setting_names(node)
        future = client.get_parameters(names)
        future.add_done_callback(lambda f: self.write(node, path, names, f))

    def write(self, node, path, names, future):
        """読めた設定をファイルに書いて、結果を返す."""
        response = future.result()
        if response is None:
            self.reply(node, False, f'{node} から設定を読めませんでした')
            return
        values = {}
        for name, value in zip(names, response.values):
            python = parameter_value_to_python(value)
            if python is not None:          # そのノードにない設定は保存しない
                values[name] = python
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w', encoding='utf-8') as f:
                f.write(rcfg.dump_overrides(node, values))
        except OSError as e:
            self.reply(node, False, f'書けませんでした: {e}')
            return
        self.reply(node, True, f'保存しました({path})。次に起動したときも、この値を使います')


def main():
    """ノードを起動する."""
    rclpy.init()
    node = ConfigStore()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
