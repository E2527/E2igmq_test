"""config_store(設定の保存係)のテスト(ROS がある CI で動く)."""

import json

import pytest

rclpy = pytest.importorskip('rclpy')
from std_msgs.msg import String  # noqa: E402
from swerve_drive import config_store as cs  # noqa: E402


class FakeFuture:
    """get_parameters の返事のふり."""

    def __init__(self, values=None, error=None):
        self.values, self.error, self.finished = values, error, False

    def done(self):
        return self.finished

    def result(self):
        if self.error:
            raise self.error
        response = type('Response', (), {})()
        response.values = self.values
        return response


class FakeClient:
    """AsyncParameterClient のふり(ready になるまでの回数と、返事を決められる)."""

    def __init__(self, ready_after=0, future=None):
        self.calls, self.ready_after, self.future = 0, ready_after, future

    def services_are_ready(self):
        self.calls += 1
        return self.calls > self.ready_after

    def get_parameters(self, names):
        return self.future


def value(v):
    """整数の設定の値(ParameterValue)を作る."""
    from rcl_interfaces.msg import ParameterType, ParameterValue
    return ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=v)


@pytest.fixture
def store(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_CONFIG_DIR', str(tmp_path))
    rclpy.init()
    node = cs.ConfigStore()
    node.replies = []
    node.reply = lambda n, ok, message: node.replies.append((n, ok, message))
    yield node
    node.destroy_node()
    rclpy.shutdown()


def request(node, action='save', name='battery_monitor'):
    node.on_request(String(data=json.dumps({'action': action, 'node': name})))


def test_waits_for_the_node_then_saves(store, tmp_path):
    names = ['cells', 'warn_per_cell', 'error_per_cell', 'timeout_s']
    future = FakeFuture(values=[value(3)] + [type(value(0))()] * (len(names) - 1))
    store.param_clients['battery_monitor'] = FakeClient(ready_after=3, future=future)
    store.save('battery_monitor', str(tmp_path / 'battery_monitor.yaml'), now=0.0)
    assert store.replies == []              # まだ見つからない → すぐあきらめない
    for t in (0.2, 0.4, 0.6):
        store.tick(now=t)
    assert store.replies == []
    future.finished = True
    store.tick(now=1.0)
    assert store.replies and store.replies[-1][1], store.replies
    text = (tmp_path / 'battery_monitor.yaml').read_text(encoding='utf-8')
    assert 'cells: 3' in text


def test_gives_up_when_node_never_found(store):
    store.param_clients['battery_monitor'] = FakeClient(ready_after=10 ** 6)
    store.save('battery_monitor', '/tmp/never.yaml', now=0.0)
    store.tick(now=cs.WAIT_S - 0.1)
    assert store.replies == []
    store.tick(now=cs.WAIT_S + 0.1)
    assert len(store.replies) == 1 and not store.replies[0][1]
    assert '見つからない' in store.replies[0][2]
    assert store.pending == {}


def test_gives_up_when_no_reply(store):
    store.param_clients['battery_monitor'] = FakeClient(future=FakeFuture(values=[]))
    store.save('battery_monitor', '/tmp/never.yaml', now=0.0)    # すぐ見つかって、たずねる
    store.tick(now=cs.REPLY_S + 0.1)
    assert len(store.replies) == 1 and not store.replies[0][1]
    assert '返事が来ない' in store.replies[0][2]


def test_reports_error_from_reply(store):
    future = FakeFuture(error=RuntimeError('止まった'))
    future.finished = True
    store.param_clients['battery_monitor'] = FakeClient(future=future)
    store.save('battery_monitor', '/tmp/never.yaml', now=0.0)
    store.tick(now=0.1)
    assert not store.replies[-1][1] and '止まった' in store.replies[-1][2]


def test_request_starts_waiting(store):
    store.param_clients['battery_monitor'] = FakeClient(ready_after=10 ** 6)
    request(store)
    assert 'battery_monitor' in store.pending and store.replies == []


def test_ignores_nodes_of_other_machines(store):
    request(store, name='joy_node')
    assert store.replies == [] and store.pending == {}
