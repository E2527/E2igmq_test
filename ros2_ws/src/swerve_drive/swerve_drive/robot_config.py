"""
ロボットの設定を、PC から Wi-Fi で変えて、その機械に保存するしくみ(ROS に依存しない部分。テストあり).

    ロボットコンソールの「設定」タブ … ノードの設定(ROS のパラメーター)を読み書きする(その場で反映)
    「保存」                          … config_store ノードが、そのノードが動いている機械の
                                         設定のフォルダ(config_dir())に <ノードの名前>.yaml として書く
    次に起動したとき                  … 起動ファイルが、パッケージの config/*.yaml のあとに、この
                                         ファイルを読む(override_params)。保存した値が使われる

設定のフォルダ: 環境変数 ROBOT_CONFIG_DIR、なければ dev コンテナの /root/ros2_ws/robot_config、
               なければ ~/robot_config。Pi では compose.yaml が ros2_ws/robot_config をここにつなぐ
               (イメージを作り直さなくても、設定だけ変えられる)。

SETTINGS が「設定」タブに出す項目(ノードごと)。live が False の項目は、保存して起動し直すと反映される。
"""

from dataclasses import dataclass
import os

import yaml


@dataclass(frozen=True)
class Setting:
    name: str           # パラメーターの名前
    label: str          # 説明(画面に出す)
    unit: str = ''
    live: bool = True   # True: その場で反映 / False: 保存して起動し直すと反映


# ノードの名前 → (タブに出す名前, どの機械で動くか, 項目)
SETTINGS = {
    'swerve_drive': ('足回り(スワーブ)', 'ロボット', [
        Setting('max_wheel_speed', 'タイヤの速さの上限(ロボットの最高速度が決まる)', 'rad/s'),
        Setting('wheel_radius', 'タイヤの半径(まちがうと走った距離がずれる)', 'm'),
        Setting('cmd_timeout_s', '指令がこの時間届かなければ止まる', 's'),
        Setting('state_timeout_s', 'STM32 の状態がこの時間届かなければオドメトリを止める', 's'),
        Setting('cosine_scale', '向きが合うまでタイヤを遅くする(STM32 がやるならオフ)'),
        Setting('module_x', 'モジュールの位置: 中心から前に', 'm', live=False),
        Setting('module_y', 'モジュールの位置: 中心から左に', 'm', live=False),
        Setting('device_ids', 'モジュールの STM32 の ID', live=False),
        Setting('rate_hz', '指令を出す回数', '回/秒', live=False),
    ]),
    'omni_drive': ('足回り(オムニ)', 'ロボット', [
        Setting('max_wheel_speed', 'タイヤの速さの上限(ロボットの最高速度が決まる)', 'rad/s'),
        Setting('wheel_radius', 'タイヤの半径(まちがうと走った距離がずれる)', 'm'),
        Setting('wheel_sign', 'タイヤごとの回る向き(1 か -1。前に進まないタイヤを -1 に)'),
        Setting('cmd_timeout_s', '指令がこの時間届かなければ止まる', 's'),
        Setting('state_timeout_s', 'STM32 の状態がこの時間届かなければオドメトリを止める', 's'),
        Setting('wheel_x', 'タイヤの位置: 中心から前に', 'm', live=False),
        Setting('wheel_y', 'タイヤの位置: 中心から左に', 'm', live=False),
        Setting('wheel_direction_deg', 'タイヤが前に転がったときに進む向き', '°', live=False),
        Setting('device_ids', 'タイヤの STM32 の ID', live=False),
        Setting('channels', 'STM32 のモーターの番号(1 か 2)', live=False),
        Setting('rate_hz', '指令を出す回数', '回/秒', live=False),
    ]),
    'stm_bridge': ('STM32 との通信', 'ロボット', [
        Setting('command_timeout_s', '指令が来なくなってから「止まれ」を送るまで', 's'),
        Setting('state_timeout_s', 'STM32 の状態がこの時間届かなければ警告する', 's'),
        Setting('expected_state_hz', 'STM32 が状態を送る回数(これの半分より少ないと注意)', '回/秒'),
        Setting('can_interface', '通信の線(can0 / serial:/dev/ttyACM0)', live=False),
        Setting('rate_hz', '指令を送る回数', '回/秒', live=False),
    ]),
    'cmd_vel_mux': ('指令のまとめ役', 'ロボット', [
        Setting('teleop_timeout_s', '手の操縦をやめてから、自動操縦にもどるまで', 's'),
        Setting('nav_timeout_s', '自動操縦の指令がこの時間来なければ、通さない', 's'),
    ]),
    'teleop_twist_joy_node': ('ゲームパッド(速さ・割り当て)', 'ゲームパッドをつないだ機械', [
        Setting('scale_linear.x', '前後の速さ', 'm/s'),
        Setting('scale_linear.y', '左右の速さ', 'm/s'),
        Setting('scale_angular.yaw', '回る速さ', 'rad/s'),
        Setting('scale_linear_turbo.x', 'ターボのときの前後の速さ', 'm/s'),
        Setting('scale_linear_turbo.y', 'ターボのときの左右の速さ', 'm/s'),
        Setting('scale_angular_turbo.yaw', 'ターボのときの回る速さ', 'rad/s'),
        Setting('enable_button', '押している間だけ動くボタンの番号'),
        Setting('enable_turbo_button', 'ターボのボタンの番号(-1 で使わない)'),
        Setting('require_enable_button', '押している間だけ動くボタンを使う(安全のためオン)'),
        Setting('axis_linear.x', '前後に使うスティックの番号'),
        Setting('axis_linear.y', '左右に使うスティックの番号'),
        Setting('axis_angular.yaw', '回るのに使うスティックの番号'),
    ]),
    'joy_node': ('ゲームパッド(読み取り)', 'ゲームパッドをつないだ機械', [
        Setting('deadzone', 'スティックの中心付近の、これより小さなずれは 0 にする(0〜1)', '',
                live=False),
        Setting('autorepeat_rate', 'スティックを動かさなくても送る回数', '回/秒', live=False),
    ]),
}

# config_store ごとに、どのノードの設定を保存するか(そのノードと同じ機械で動かす)
ROBOT_NODES = ['swerve_drive', 'omni_drive', 'stm_bridge', 'cmd_vel_mux']
GAMEPAD_NODES = ['teleop_twist_joy_node', 'joy_node']

# std_msgs/String の JSON {"action": "save" / "reset", "node": ノードの名前}
SAVE_TOPIC = '/robot_config/request'
RESULT_TOPIC = '/robot_config/result'   # std_msgs/String の JSON {"node", "ok", "message"}


def setting_names(node):
    return [s.name for s in SETTINGS.get(node, ('', '', []))[2]]


def find_setting(node, name):
    for s in SETTINGS.get(node, ('', '', []))[2]:
        if s.name == name:
            return s
    return None


def config_dir():
    """設定のフォルダ(保存するところ・起動するときに読むところ)."""
    env = os.environ.get('ROBOT_CONFIG_DIR')
    if env:
        return env
    if os.path.isdir('/root/ros2_ws'):
        return '/root/ros2_ws/robot_config'
    return os.path.join(os.path.expanduser('~'), 'robot_config')


def override_path(node, directory=None):
    return os.path.join(directory or config_dir(), f'{node}.yaml')


def override_params(node, directory=None):
    """
    起動ファイルの parameters= に足すもの(保存した設定があれば、そのファイル 1 つ).

    パッケージの config/*.yaml のあとに置くと、保存した値が勝つ。
    """
    path = override_path(node, directory)
    return [path] if os.path.isfile(path) else []


def dump_overrides(node, values):
    """
    保存するファイルの中身(ROS のパラメーターのファイルの形).

    values は {名前: 値}。'scale_linear.x' のような名前は、入れ子の形にする。
    """
    params = {}
    for name, value in values.items():
        here = params
        parts = name.split('.')
        for part in parts[:-1]:
            here = here.setdefault(part, {})
        here[parts[-1]] = value
    header = (f'# {node} の設定(ロボットコンソールの「設定」タブで保存)。\n'
              '# パッケージの config/*.yaml より、こちらが優先される。消すと元の値にもどる\n')
    return header + yaml.safe_dump({node: {'ros__parameters': params}}, allow_unicode=True,
                                   sort_keys=True)


def load_overrides(node, text):
    """保存したファイルを {名前: 値} にもどす('scale_linear.x' のような名前に)."""
    data = yaml.safe_load(text) or {}
    params = (data.get(node) or {}).get('ros__parameters') or {}
    out = {}

    def walk(prefix, d):
        for key, value in d.items():
            name = f'{prefix}.{key}' if prefix else str(key)
            if isinstance(value, dict):
                walk(name, value)
            else:
                out[name] = value
    walk('', params)
    return out


def parse_value(text, current):
    """画面で入力した文字を、今の値と同じ種類の値にする。できなければ ValueError."""
    value = yaml.safe_load(text)
    if isinstance(current, bool):
        if not isinstance(value, bool):
            raise ValueError('true か false を入れてください')
        return value
    if isinstance(current, int):
        if isinstance(value, bool) or not isinstance(value, int):
            raise ValueError('整数を入れてください')
        return value
    if isinstance(current, float):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError('数を入れてください')
        return float(value)
    if isinstance(current, (list, tuple)):
        if not isinstance(value, list):
            raise ValueError('[1, 2, 3] のように、[ ] で囲んで入れてください')
        if current and isinstance(current[0], float):
            return [float(v) for v in value]
        return value
    return str(value) if value is not None else ''


def format_value(value):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, float):
        return f'{value:g}'
    if isinstance(value, (list, tuple)):
        return '[' + ', '.join(format_value(v) for v in value) + ']'
    return str(value)


# ---- 足回りの並び(3 輪など)----

def layout_params(share, drive, layout):
    """
    足回りの並びを変える設定ファイル(パッケージの config/<drive>_<layout>.yaml)の [パス].

    layout が空なら [](config/<drive>.yaml の並びのまま)。ファイルがなければ ValueError。
    起動ファイルは、保存した設定(override_params)のあとに置く(並びの数がそろうように、こちらが勝つ)。
    """
    if not layout:
        return []
    path = os.path.join(share, 'config', f'{drive}_{layout}.yaml')
    if not os.path.isfile(path):
        names = sorted(n[len(drive) + 1:-5] for n in os.listdir(os.path.join(share, 'config'))
                       if n.startswith(drive + '_') and n.endswith('.yaml'))
        raise ValueError(f'layout:={layout} の設定ファイル {path} がありません'
                         f'(使えるもの: {", ".join(names) or "なし"})')
    return [path]


def param_from_files(paths, node, name):
    """ROS のパラメーターのファイルの並びから、node の name の値(あとのファイルが勝つ。なければ None)."""
    value = None
    for path in paths:
        with open(path, encoding='utf-8') as f:
            doc = yaml.safe_load(f) or {}
        params = (doc.get(node) or {}).get('ros__parameters') or {}
        if name in params:
            value = params[name]
    return value
