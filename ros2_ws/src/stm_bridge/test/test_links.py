"""線(バス)を何本でも扱う links.py のテスト(USB シリアルの代わりに pty を使う)."""

import os
import time

from stm_bridge import can_bus, links, protocol


class FakeLogger:
    """rclpy のロガーの代わり(出したメッセージを覚えておく)."""

    def __init__(self):
        """空で始める."""
        self.messages = []

    def info(self, msg, **_):
        """ふつうの知らせ."""
        self.messages.append(('info', msg))

    def warn(self, msg, **_):
        """注意."""
        self.messages.append(('warn', msg))

    def error(self, msg, **_):
        """エラー."""
        self.messages.append(('error', msg))


class FakeStm:
    """pty の向こう側で、STM32 のふりをする(届いたフレームを読む、状態を送る)."""

    def __init__(self):
        """にせの USB(pty)を 1 組作る(master が STM32 側、slave がブリッジが開く側)."""
        self.master, self.slave = os.openpty()
        self.path = os.ttyname(self.slave)
        self.parser = can_bus.SerialFrameParser()
        os.set_blocking(self.master, False)

    def frames(self):
        """ブリッジから届いたフレームを全部読む."""
        try:
            return self.parser.feed(os.read(self.master, 4096))
        except BlockingIOError:
            return []

    def send_state(self, dev_id):
        """状態を 1 つ送る(STM32 が 10 ms ごとに送るもの)."""
        os.write(self.master, can_bus.encode_serial_frame(
            protocol.state_id(dev_id), protocol.pack_floats([0.0, 0.0])))

    def unplug(self):
        """USB を抜いたことにする(ブリッジ側の読み込みが EIO になる)."""
        os.close(self.master)

    def close(self):
        """後片付け."""
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass


def wait_until(cond, timeout=2.0):
    """cond() が True になるまで待つ(受信はスレッドなので)."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def make_set(interface, pattern=links.AUTO_PATTERN):
    """届いた番号を覚える LinkSet を作る(bridge_node と同じつなぎ方)."""
    received = []
    logger = FakeLogger()

    def on_frame(name, frame):
        received.append((name, frame))
        dev_id = protocol.device_of(frame[0], protocol.STATE_BASE)
        if dev_id is not None:
            link_set.learn(dev_id, name)

    link_set = links.LinkSet(interface, protocol.STATE_FILTER, on_frame, logger, pattern=pattern)
    return link_set, received, logger


def test_expand_and_label(tmp_path):
    for serial in ('BBB', 'AAA'):
        (tmp_path / f'usb-STMicroelectronics_STM32_STLink_{serial}-if02').touch()
    pattern = str(tmp_path / 'usb-STMicroelectronics_STM32_STLink_*')
    a = f'serial:{tmp_path}/usb-STMicroelectronics_STM32_STLink_AAA-if02'
    b = f'serial:{tmp_path}/usb-STMicroelectronics_STM32_STLink_BBB-if02'
    assert links.expand('serial:auto', pattern) == [a, b]          # 名前の順
    assert links.expand('serial:auto@460800', pattern) == [a + '@460800', b + '@460800']
    assert links.expand('can0') == ['can0']
    assert links.expand('serial:/dev/ttyACM0, serial:/dev/ttyACM1,serial:/dev/ttyACM0') == [
        'serial:/dev/ttyACM0', 'serial:/dev/ttyACM1']
    assert links.is_auto('serial:auto@460800') and not links.is_auto('serial:/dev/ttyACM0')
    assert links.label(a) == 'ST-LINK AAA'
    assert links.label('serial:/dev/ttyACM0') == 'serial:/dev/ttyACM0'


def test_unknown_id_goes_everywhere_then_only_where_it_answered():
    stm_a, stm_b = FakeStm(), FakeStm()
    link_set, received, logger = make_set(f'serial:{stm_a.path},serial:{stm_b.path}')
    try:
        assert link_set.open_all() == 2
        # まだどこにいるかわからない → 両方に送る
        link_set.send(2, protocol.command_id(2), b'')
        assert [f[0] for f in stm_a.frames()] == [0x102]
        assert [f[0] for f in stm_b.frames()] == [0x102]
        # B から stm2 の状態が届く → 次からは B だけ
        stm_b.send_state(2)
        assert wait_until(lambda: link_set.route(2) == f'serial:{stm_b.path}')
        assert received[0] == (f'serial:{stm_b.path}', (0x202, protocol.pack_floats([0.0, 0.0])))
        link_set.send(2, protocol.command_id(2), b'')
        assert stm_a.frames() == []
        assert [f[0] for f in stm_b.frames()] == [0x102]
        assert not [m for m in logger.messages if m[0] == 'error']
    finally:
        link_set.close_all()
        stm_a.close()
        stm_b.close()


def test_same_id_on_two_links_is_an_error():
    stm_a, stm_b = FakeStm(), FakeStm()
    link_set, _, logger = make_set(f'serial:{stm_a.path},serial:{stm_b.path}')
    try:
        link_set.open_all()
        stm_a.send_state(1)
        assert wait_until(lambda: link_set.route(1) == f'serial:{stm_a.path}')
        stm_b.send_state(1)
        assert wait_until(lambda: any('同じ NODE_ID' in m for _, m in logger.messages))
    finally:
        link_set.close_all()
        stm_a.close()
        stm_b.close()


def test_auto_finds_unplugs_and_replugs(tmp_path):
    pattern = str(tmp_path / 'usb-STMicroelectronics_STM32_STLink_*')
    link_set, _, logger = make_set('serial:auto', pattern)
    stm = FakeStm()
    try:
        assert link_set.links == {} and link_set.open_all() == 0    # まだ何もささっていない
        port = tmp_path / 'usb-STMicroelectronics_STM32_STLink_AAA-if02'
        port.symlink_to(stm.path)
        link_set.refresh()
        assert link_set.open_all() == 1
        stm.send_state(3)
        assert wait_until(lambda: link_set.route(3) is not None)

        # 抜く:読み込みがエラーになって閉じ、覚えた番号も忘れる。次の refresh で線も消える
        port.unlink()
        stm.unplug()
        assert wait_until(lambda: not link_set.any_open())
        assert link_set.route(3) is None
        link_set.refresh()
        assert link_set.links == {}
        assert any(level == 'error' and '通信エラー' in m for level, m in logger.messages)

        # さし直す:また見つけて開く
        stm2 = FakeStm()
        port.symlink_to(stm2.path)
        link_set.refresh()
        assert link_set.open_all() == 1
        stm2.close()
    finally:
        link_set.close_all()
        stm.close()


def test_single_can_style_interface_is_unchanged():
    """can0 などの 1 本の書き方は、今までどおり 1 本だけ(refresh しても増えない)."""
    opened = []

    class FakeBus:
        def __init__(self, name):
            self.sent = []
            opened.append(name)

        def send(self, can_id, data):
            self.sent.append(can_id)

        def recv(self, timeout):
            time.sleep(timeout)

        def close(self):
            pass

    link_set = links.LinkSet('can0', protocol.STATE_FILTER, lambda *a: None, FakeLogger(),
                             opener=lambda name, _filter: FakeBus(name))
    try:
        link_set.refresh()
        assert list(link_set.links) == ['can0']
        assert link_set.open_all() == 1 and opened == ['can0']
        link_set.send(1, 0x101, b'')
        assert link_set.links['can0'].bus.sent == [0x101]
    finally:
        link_set.close_all()
