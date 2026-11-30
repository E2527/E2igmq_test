"""ノードのクラスで、rclpy の Node がもともと使っている名前を上書きしていないか(上書きすると起動で落ちる)."""

import pathlib
import re

# rclpy.node.Node が持っている名前(代入できない、または代入すると Node が壊れる)
RESERVED = ('clients', 'publishers', 'subscriptions', 'services', 'timers', 'guards',
            'waitables', 'executor', 'context', 'handle', 'default_callback_group')


def test_nodes_do_not_shadow_rclpy_attributes():
    root = pathlib.Path(__file__).resolve().parents[2]      # ros2_ws/src
    pattern = re.compile(r'self\.(' + '|'.join(RESERVED) + r')\s*=[^=]')
    found = []
    for path in root.glob('*/*/*.py'):
        for number, line in enumerate(path.read_text(encoding='utf-8').splitlines(), 1):
            if pattern.search(line):
                found.append(f'{path.relative_to(root)}:{number}: {line.strip()}')
    assert not found, '\n'.join(found)
