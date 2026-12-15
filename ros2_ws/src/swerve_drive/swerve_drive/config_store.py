"""
ロボットコンソールの「設定」タブで変えた設定を、この機械のファイルに保存するノード.

    受け取るもの: /robot_config/request(std_msgs/String の JSON)
                    {"action": "save", "node": "swerve_drive"} … そのノードの今の設定を保存する
                    {"action": "reset", "node": "swerve_drive"} … 保存した設定を消す(元の値にもどる)
    出すもの:     /robot_config/result(std_msgs/String の JSON){"node", "ok", "message"}

nodes パラメーターに並べたノードだけを扱う(そのノードと同じ機械で動かす。Pi なら足回り、
ゲームパッドをつないだ機械ならゲームパッド)。保存するところは robot_config.config_dir()。
次に起動したとき、起動ファイルが robot_config.override_params() で読む。

保存するときは、そのノードが見つかるまで WAIT_S 秒待ち、設定の返事を REPLY_S 秒待つ。
どちらもだめなら「失敗」を返す(返事をしないままにすると、コンソールが「保存を頼みました…」の
まま止まって、何が悪いのかわからないため)。頼みを受け取ったことと結果は、ログにも書く。
"""

import json
import os
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from std_msgs.msg import String

from . import robot_config as rcfg

WAIT_S = 5.0        # 保存するノードが見つかるまで待つ時間 [s]
REPLY_S = 5.0       # そのノードから設定の返事が来るまで待つ時間 [s]
TICK_S = 0.2        # 待っている頼みを見る間隔 [s]


class ConfigStore(Node):
    """コンソールで変えた設定を、ロボット側のファイルに保存する・元に戻すノード."""

    def __init__(self):
        """保存するノードの一覧と保存先を読み、トピックを用意する."""
        super().__init__('config_store')
        self.nodes = list(self.declare_parameter('nodes', rcfg.ROBOT_NODES).value)
        self.directory = self.declare_parameter('config_dir', rcfg.config_dir()).value
        self.param_clients = {}     # clients は rclpy の Node がもともと使っている名前なので使わない
        # 待っている保存の頼み: ノード → [保存先, いつまで待つか, 設定の返事の future, 設定の名前]
        self.pending = {}
        self.create_timer(TICK_S, self.tick)
        self.result_pub = self.create_publisher(String, rcfg.RESULT_TOPIC, 10)
        self.create_subscription(String, rcfg.SAVE_TOPIC, self.on_request, 10)
        self.get_logger().info(f'{self.nodes} の設定を {self.directory} に保存します')

    def reply(self, node, ok, message):
        """結果をコンソールに返す(ログにも書く)."""
        # rclpy は、同じ行から重さ(INFO・WARN)の違うログを出すと ValueError になるので、行を分ける
        if ok:
            self.get_logger().info(f'{node}: {message}')
        else:
            self.get_logger().warning(f'{node}: {message}')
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
        what = '保存' if action == 'save' else '削除'
        self.get_logger().info(f'{node} の設定の{what}を頼まれました')
        if action == 'reset':
            if os.path.exists(path):
                os.remove(path)
            self.reply(node, True, f'保存した設定を消しました。起動し直すと元の値にもどります({path})')
        elif action == 'save':
            self.save(node, path)

    def save(self, node, path, now=None):
        """そのノードの今の設定を読みにいく(見つかるまで待つ。続きは tick がやる)."""
        if node not in self.param_clients:
            # 作ったばかりの口は、相手がまだ見つかっていない。すぐあきらめず、tick で待つ
            self.param_clients[node] = AsyncParameterClient(self, node)
        now = time.monotonic() if now is None else now
        self.pending[node] = [path, now + WAIT_S, None, rcfg.setting_names(node)]
        self.tick(now)

    def tick(self, now=None):
        """待っている頼みを進める: 見つかったら設定をたずね、返事が来たら書く。待ちすぎたら失敗."""
        now = time.monotonic() if now is None else now
        for node, item in list(self.pending.items()):
            path, deadline, future, names = item
            if future is None:
                if self.param_clients[node].services_are_ready():
                    item[2] = self.param_clients[node].get_parameters(names)
                    item[1] = now + REPLY_S
                elif now > deadline:
                    del self.pending[node]
                    self.reply(node, False, f'{node} が見つからないので、保存できません'
                               f'({WAIT_S:g} 秒待ちました。動いているか、通信できているかを確かめる)')
            elif future.done():
                del self.pending[node]
                self.write(node, path, names, future)
            elif now > deadline:
                del self.pending[node]
                self.reply(node, False, f'{node} から設定の返事が来ないので、保存できません'
                           f'({REPLY_S:g} 秒待ちました)')

    def write(self, node, path, names, future):
        """読めた設定をファイルに書いて、結果を返す."""
        try:
            response = future.result()
        except Exception as e:      # たずねる途中で失敗した(相手が止まったなど)
            self.reply(node, False, f'{node} から設定を読めませんでした: {e}')
            return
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
