import builtins

from field_map import fast_spin


def test_uses_events_executor_when_available():
    executor = fast_spin.make_executor()
    assert executor is not None
    assert type(executor).__name__ == 'EventsExecutor'
    executor.shutdown()


def test_falls_back_to_rclpy_spin_without_events_executor(monkeypatch):
    real_import = builtins.__import__

    def no_experimental(name, *args, **kwargs):
        if name == 'rclpy.experimental':
            raise ImportError('ない')
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, '__import__', no_experimental)
    assert fast_spin.make_executor() is None
    spun = []
    monkeypatch.setattr(fast_spin.rclpy, 'spin', lambda node: spun.append(node))
    fast_spin.spin('node')
    assert spun == ['node']
