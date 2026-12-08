"""
計算の重さの設定(自動操縦の MPPI・AMCL など)を読み書きする(ROS に依存しない部分。テストあり).

PC が重いときは、ここの値を小さくすると軽くなる(そのかわり、少しなめらかさや正確さが落ちる)。

    シミュレーター(./sim.sh)の「シミュレーション」タブ … config_dir() の sim_load.yaml に保存する。
        次に ./sim.sh を起動したとき、drive_common.launch.py が nav2_params.yaml にこの値を入れた
        コピー(sim_nav2_params.yaml)を作って、Nav2 に渡す。パッケージの nav2_params.yaml は変えない
        (実機の設定と、シミュレーションの設定を分けておくため)
    drive_setup(ロボット側の設定) … robot_nav/config/nav2_params.yaml の値を直接書き換える
        (コメントやほかの行はそのまま)

model_dt(MPPI が先を読むときの 1 段の時間)は、controller_frequency から決める(1 / 回数)。
MPPI は、この 2 つがそろっていないと警告を出し、動きがぎくしゃくするため。
"""

from dataclasses import dataclass
import os
import re

import yaml

from .robot_config import config_dir

SIM_FILE = 'sim_load.yaml'
SIM_NAV2_FILE = 'sim_nav2_params.yaml'


@dataclass(frozen=True)
class Item:
    """設定 1 つ(画面に出す説明・単位・範囲)."""

    key: str
    label: str
    unit: str
    kind: type          # int か float
    low: float
    high: float
    step: float
    tip: str = ''


# 自動操縦(nav2_params.yaml)の項目。シミュレーターと drive_setup の両方に出す
NAV_ITEMS = [
    Item('controller_frequency', '速さを計算する回数(controller_frequency)', 'Hz', float, 5, 50, 1,
         '多いほど細かく直せるが重い。MPPI の model_dt も 1 / 回数 に合わせて変わる'),
    Item('batch_size', 'MPPI が試す動きの数(batch_size)', '通り', int, 100, 3000, 100,
         'いちばん重さに効く。少ないと動きが少しがたつく'),
    Item('time_steps', 'MPPI が先を読む段数(time_steps)', '段', int, 10, 100, 2,
         '段数 × model_dt が「何秒先まで読むか」。1.5〜2 秒くらいあれば十分'),
    Item('min_particles', 'AMCL の位置の候補の数(最小)', '個', int, 50, 5000, 50,
         '多いほど位置を見失いにくいが重い'),
    Item('max_particles', 'AMCL の位置の候補の数(最大)', '個', int, 100, 10000, 100,
         '位置がはっきりしないときに、ここまで増やす'),
    Item('max_beams', 'AMCL が使う LiDAR の点の数(max_beams)', '本', int, 10, 360, 10,
         '少ないほど軽い。30 本でもふつうは十分'),
    Item('local_publish_frequency', 'ローカルのコストマップを出す回数(画面の表示用)', 'Hz', float,
         0.5, 10, 0.5, '画面に出すためだけなので、少なくてよい(自動操縦の計算には影響しない)'),
]

# シミュレーターだけの項目(実機にはないもの)
SIM_ITEMS = [
    Item('fake_rate_hz', '実機のふり(fake_modules / fake_wheels)の計算の回数', 'Hz', float, 20,
         200, 10, '少ないほど軽い。50 Hz でもふつうに走る(./sim.sh fw のときは使わない)'),
    Item('view_fps', 'シミュレーターの画面を描き直す回数', 'fps', int, 5, 60, 5,
         '少ないほど軽い。保存するとすぐ変わる'),
]

# 項目 → nav2_params.yaml の場所(ros__parameters は省く)。同じ値を 2 か所に入れるものもある
NAV2_PATHS = {
    'controller_frequency': [('controller_server', 'controller_frequency')],
    'batch_size': [('controller_server', 'FollowPath', 'batch_size'),
                   ('controller_server', 'FollowPathTurning', 'batch_size')],
    'time_steps': [('controller_server', 'FollowPath', 'time_steps'),
                   ('controller_server', 'FollowPathTurning', 'time_steps')],
    'model_dt': [('controller_server', 'FollowPath', 'model_dt'),
                 ('controller_server', 'FollowPathTurning', 'model_dt')],
    'min_particles': [('amcl', 'min_particles')],
    'max_particles': [('amcl', 'max_particles')],
    'max_beams': [('amcl', 'max_beams')],
    'local_publish_frequency': [('local_costmap', 'local_costmap', 'publish_frequency')],
}

# シミュレーターだけの項目の、ふだんの値(ノードの標準の値と同じ)
SIM_DEFAULTS = {'fake_rate_hz': 100.0, 'view_fps': 30}

# よく使う組み合わせ。「標準」は nav2_params.yaml にもともと入っている値(test_load_settings.py で
# そろっているか確かめる)。AMCL は、タイヤが滑ったときのために位置をこまめに直す代わりに、
# 候補の数と LiDAR の点を減らしてある(robot_nav の README)ので、軽い組み合わせでも同じにする
PRESETS = {
    '標準(なめらか・重い)': {
        'controller_frequency': 20.0, 'batch_size': 1000, 'time_steps': 56,
        'min_particles': 300, 'max_particles': 500, 'max_beams': 30,
        'local_publish_frequency': 2.0, 'fake_rate_hz': 100.0, 'view_fps': 30},
    'おすすめ(軽い)': {
        'controller_frequency': 20.0, 'batch_size': 500, 'time_steps': 40,
        'min_particles': 200, 'max_particles': 500, 'max_beams': 30,
        'local_publish_frequency': 1.0, 'fake_rate_hz': 50.0, 'view_fps': 20},
    'もっと軽く(古い PC)': {
        'controller_frequency': 15.0, 'batch_size': 400, 'time_steps': 30,
        'min_particles': 200, 'max_particles': 500, 'max_beams': 30,
        'local_publish_frequency': 1.0, 'fake_rate_hz': 50.0, 'view_fps': 15},
}

NAV_KEYS = [item.key for item in NAV_ITEMS]
SIM_KEYS = [item.key for item in SIM_ITEMS]


# MPPI が「計算の間隔と model_dt が同じ」とみなす差 [s](nav2_mppi_controller の optimizer.cpp)
MPPI_DT_EPS = 1e-6


def model_dt(controller_frequency):
    """
    MPPI の 1 段の時間 [s](速さを計算する間隔と同じにする).

    MPPI は、間隔との差が MPPI_DT_EPS より小さいときだけ、前の計算の結果をずらして使い回す
    (なめらかになる)。15 Hz の 1 / 15 = 0.0666… を小数 3 けたに丸めると 0.067 になって
    少し長くなり、使い回しが切れて警告が出ていたので、6 けたまで残す(差は 0.0000005 以下)。
    丸めて短くするのはだめ(間隔のほうが長いと、MPPI は例外を出して起動しない)。
    """
    return round(1.0 / controller_frequency, 6)


def lookahead_s(values):
    """MPPI が何秒先まで読むか(段数 × 1 段の時間)."""
    return values['time_steps'] * model_dt(values['controller_frequency'])


def check(values):
    """おかしな組み合わせの説明の一覧(なければ空)."""
    problems = []
    if values['min_particles'] > values['max_particles']:
        problems.append('AMCL の候補の数: 最小が最大より大きい')
    if lookahead_s(values) < 1.0:
        problems.append(f'MPPI が {lookahead_s(values):.1f} 秒先までしか読まない'
                        '(1 秒より短いと、障害物をよけるのが遅れる)')
    return problems


def _typed(key, value):
    """項目の種類(整数か小数か)にそろえる(ファイルに 20 と書いてあっても 20.0 にする)."""
    for item in NAV_ITEMS + SIM_ITEMS:
        if item.key == key:
            return item.kind(value)
    return value


def _lookup(data, path):
    """読み込んだ nav2_params.yaml から、path(ros__parameters を省いた場所)の値を取り出す."""
    here = data
    for part in path:
        if part not in here and 'ros__parameters' in here:
            here = here['ros__parameters']
        here = here[part]
    return here


def read_nav2(text):
    """nav2_params.yaml の中身から、項目の今の値を読む {key: 値}."""
    data = yaml.safe_load(text)
    return {key: _typed(key, _lookup(data, NAV2_PATHS[key][0])) for key in NAV_KEYS}


def _format(value):
    """ファイルに書く文字(小数は 20.0 のように、必ず小数点を付ける。Nav2 は型にきびしいため)."""
    if isinstance(value, float):
        text = f'{value:g}'
        return text if ('.' in text or 'e' in text) else text + '.0'
    return str(value)


# 「名前: 値  # コメント」の行
_LINE = re.compile(r'^(?P<indent>\s*)(?P<key>[A-Za-z_][\w.]*):(?P<space>\s*)(?P<value>.*?)'
                   r'(?P<comment>\s+#.*)?$')


def write_nav2(text, values):
    """
    nav2_params.yaml の中身の、項目の値だけを書き換えたものを返す(コメントやほかの行はそのまま).

    values は NAV_KEYS の値。model_dt は controller_frequency から決めて、一緒に書く。
    書き換える場所が見つからなければ KeyError。
    """
    targets = {}
    for key in NAV_KEYS:
        for path in NAV2_PATHS[key]:
            targets[path] = _typed(key, values[key])
    for path in NAV2_PATHS['model_dt']:
        targets[path] = model_dt(float(values['controller_frequency']))

    lines = text.split('\n')
    stack = []          # (字下げ, 名前) の並び(今いる場所)
    done = set()
    for n, line in enumerate(lines):
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        match = _LINE.match(line)
        if match is None:
            continue        # 「- 項目」や、[ ] の中の行
        indent = len(match['indent'])
        while stack and stack[-1][0] >= indent:
            stack.pop()
        if not match['value']:
            stack.append((indent, match['key']))    # この下に入れ子が続く
            continue
        path = tuple(k for _, k in stack if k != 'ros__parameters') + (match['key'],)
        if path in targets:
            head = match['indent'] + match['key'] + ':' + match['space'] + _format(targets[path])
            comment = match['comment'] or ''
            if comment:     # コメントの始まる位置をそろえたままにする
                column = match.start('comment') + len(comment) - len(comment.lstrip())
                comment = ' ' * max(1, column - len(head)) + comment.lstrip()
            lines[n] = head + comment
            done.add(path)
    missing = [path for path in targets if path not in done]
    if missing:
        raise KeyError('nav2_params.yaml に見つかりません: ' +
                       ', '.join('.'.join(path) for path in missing))
    return '\n'.join(lines)


def preset_name(values):
    """その値がどれかのよく使う組み合わせと同じなら、その名前(なければ None)."""
    for name, preset in PRESETS.items():
        if all(preset[key] == values.get(key) for key in values if key in preset):
            return name
    return None


# ---- シミュレーター用(sim_load.yaml) ----

def sim_path(directory=None):
    """シミュレーターの計算の重さの設定のファイル."""
    return os.path.join(directory or config_dir(), SIM_FILE)


def dump_sim(values):
    """sim_load.yaml の中身."""
    header = ('# シミュレーターの計算の重さ(「シミュレーション」タブで保存)。次に ./sim.sh を起動すると反映\n'
              '# 消すと、nav2_params.yaml とノードのふだんの値にもどる\n')
    data = {key: _typed(key, values[key]) for key in NAV_KEYS + SIM_KEYS if key in values}
    return header + yaml.safe_dump(data, allow_unicode=True, sort_keys=False)


def load_sim(directory=None):
    """sim_load.yaml の値 {key: 値}(ファイルがなければ空)."""
    path = sim_path(directory)
    if not os.path.isfile(path):
        return {}
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    return {key: _typed(key, data[key]) for key in NAV_KEYS + SIM_KEYS if key in data}


def sim_nav2_params(nav2_path, directory=None):
    """
    シミュレーションで Nav2 に渡す設定のファイル(起動ファイルが使う).

    sim_load.yaml に自動操縦の項目があれば、nav2_path にその値を入れたコピーを作って、その場所を返す。
    なければ nav2_path のまま。
    """
    values = load_sim(directory)
    if not all(key in values for key in NAV_KEYS):
        return nav2_path
    with open(nav2_path, encoding='utf-8') as f:
        text = write_nav2(f.read(), values)
    out = os.path.join(directory or config_dir(), SIM_NAV2_FILE)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', encoding='utf-8') as f:
        f.write('# sim_load.yaml の値を入れた nav2_params.yaml のコピー(起動するたびに作り直す。'
                '直接書き換えない)\n' + text)
    return out


def sim_node_params(node, directory=None):
    """シミュレーションのノードの parameters= に足すもの(sim_load.yaml に値があれば)."""
    key, param = {'fake_modules': ('fake_rate_hz', 'rate_hz'),
                  'fake_wheels': ('fake_rate_hz', 'rate_hz'),
                  'simulator': ('view_fps', 'view_fps')}[node]
    values = load_sim(directory)
    return [{param: values[key]}] if key in values else []
