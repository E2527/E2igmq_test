"""
通信の線(バス)を、1 本でも何本でも同じように扱う.

USB シリアルは 1 本に STM32 が 1 枚なので、足回り 3 枚 + アーム 1 枚なら 4 本になる。
CAN なら 1 本で全部とつながる。どちらでも bridge_node からは同じに見えるようにする。

can_interface の書き方:

    can0 / sim / serial:/dev/ttyACM0          … 1 本
    serial:/dev/ttyACM0,serial:/dev/ttyACM1   … カンマで区切って何本でも
    serial:auto                               … つながっている ST-LINK(Nucleo)を全部使う。
                                                さし直しても、さし足しても見つけ直す
    serial:auto@460800                        … 速度も変えるとき

どの線に何番の STM32 がいるかは、STM32 から届いたフレームの番号で覚える(USB をさす順番を
気にしなくてよいように)。まだわからない番号の指令は、全部の線に送る。STM32 は自分の番号でない
指令を捨てる(firmware/stm32_can/uart_node.c の handle_frame)ので、ほかの基板が動くことはない。
"""

import glob
import os
import threading
import time

from stm_bridge import can_bus

# serial:auto で探す場所。ST-LINK の仮想 COM ポートだけにする(/dev/ttyACM* を全部開くと、
# IMU など、ほかの機械のバイトを横取りしてしまうことがあるため)
AUTO_PATTERN = '/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_*'
AUTO_PREFIX = 'serial:auto'

REOPEN_S = 1.0      # 開けなかったとき、閉じたときに、次に開き直すまでの時間


def is_auto(interface: str) -> bool:
    """serial:auto(ST-LINK を自動で探す)が入っているか."""
    return any(p.strip().split('@')[0] == AUTO_PREFIX for p in interface.split(','))


def expand(interface: str, pattern: str = AUTO_PATTERN) -> list:
    """can_interface を、線 1 本ずつの名前の並びにする(serial:auto は今ある ST-LINK に置き換える)."""
    names = []
    for part in interface.split(','):
        part = part.strip()
        if not part:
            continue
        name, _, baud = part.partition('@')
        if name == AUTO_PREFIX:
            suffix = '@' + baud if baud else ''
            names += ['serial:' + path + suffix for path in sorted(glob.glob(pattern))]
        else:
            names.append(part)
    return list(dict.fromkeys(names))   # 同じものを 2 回書いても 1 本にする


def label(name: str) -> str:
    """ログに出す短い名前(by-id の長い名前は、ST-LINK の番号だけにする)."""
    path = name[len('serial:'):].split('@')[0] if name.startswith('serial:') else name
    base = os.path.basename(path)
    if base.startswith('usb-STMicroelectronics_STM32_STLink_'):
        return 'ST-LINK ' + base[len('usb-STMicroelectronics_STM32_STLink_'):].split('-if')[0]
    return name


class Link:
    """線 1 本。開けなければ REOPEN_S ごとに開き直し、受信は自分のスレッドで読む."""

    def __init__(self, name, rx_filter, on_frame, logger, opener=can_bus.open_bus):
        """線を用意する(開くのは ensure_open で)."""
        self.name = name
        self.rx_filter = rx_filter
        self.on_frame = on_frame          # on_frame(Link, (ID, data)) を受信スレッドから呼ぶ
        self.logger = logger
        self.opener = opener
        self.bus = None
        self.lock = threading.Lock()
        self.next_open_time = 0.0
        self.open_error = None            # 開けなかった理由(開けたら None)
        self.on_close = None              # 閉じたときに呼ぶ(LinkSet が覚えた番号を忘れるため)
        self.running = True
        self.thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.thread.start()

    @property
    def is_open(self):
        """今、開いているか."""
        return self.bus is not None

    def ensure_open(self, now=None):
        """閉じていれば開く。開いていれば True."""
        if self.bus is not None:
            return True
        now = time.monotonic() if now is None else now
        if now < self.next_open_time:
            return False
        try:
            bus = self.opener(self.name, self.rx_filter)
        except (OSError, ValueError) as e:
            self.next_open_time = now + REOPEN_S
            self.open_error = str(e)
            self.logger.warn(
                f'{label(self.name)} を開けません: {e}'
                f'(CAN なら can0 が up か、シリアルなら USB がつながっているか確認してください)',
                throttle_duration_sec=5.0)
            return False
        self.open_error = None
        with self.lock:
            self.bus = bus
        self.logger.info(f'{label(self.name)} を開きました')
        return True

    def send(self, can_id, data):
        """フレームを 1 つ送る(開いていなければ何もしないで False)。エラーは OSError で返す."""
        bus = self.bus
        if bus is None:
            return False
        with self.lock:
            bus.send(can_id, data)
        return True

    def close(self, reason=None):
        """閉じる(reason があれば通信エラーとしてログに出す。REOPEN_S 後に開き直す)."""
        with self.lock:
            if self.bus is None:
                return
            self.bus.close()
            self.bus = None
        self.next_open_time = time.monotonic() + REOPEN_S
        if reason is not None:
            self.logger.error(
                f'{label(self.name)} の通信エラー: {reason}。{REOPEN_S:.0f} 秒後に開き直します')
        if self.on_close is not None:
            self.on_close(self)

    def stop(self):
        """受信のスレッドを止めて閉じる(もう使わないとき)."""
        self.running = False
        self.thread.join(timeout=1.0)
        self.close()

    def receive_loop(self):
        """別のスレッドで、届いたフレームを on_frame に渡し続ける."""
        while self.running:
            bus = self.bus
            if bus is None:
                time.sleep(0.1)
                continue
            try:
                frame = bus.recv(0.2)
            except OSError as e:
                if self.running:
                    self.close(e)
                continue
            if frame is None:
                continue
            try:
                self.on_frame(self, frame)
            except Exception as e:
                # 1 つのフレームの失敗で受信のスレッドが止まると、その STM32 の状態が全部届かなくなる
                if not self.running:
                    return
                self.logger.error(f'{label(self.name)} の受信で失敗しました: {e!r}',
                                  throttle_duration_sec=5.0)


class LinkSet:
    """何本かの線をまとめて、STM32 の番号ごとに、いる線へ送る."""

    def __init__(self, interface, rx_filter, on_frame, logger,
                 opener=can_bus.open_bus, pattern=AUTO_PATTERN):
        """can_interface の書き方(このファイルの最初の説明)に合わせて線を用意する."""
        self.interface = interface
        self.auto = is_auto(interface)
        self.rx_filter = rx_filter
        self.on_frame = on_frame          # on_frame(線の名前, (ID, data))
        self.logger = logger
        self.opener = opener
        self.pattern = pattern
        self.links = {}                   # 名前 -> Link
        self.routes = {}                  # STM32 の番号 -> 線の名前
        self.lock = threading.Lock()
        self.refresh()

    def refresh(self):
        """serial:auto なら、さし足した ST-LINK を足し、抜けて閉じた線を消す。それ以外は最初の 1 回だけ."""
        if self.links and not self.auto:
            return
        names = expand(self.interface, self.pattern)
        for name in names:
            if name not in self.links:
                link = Link(name, self.rx_filter, self._received, self.logger, self.opener)
                link.on_close = self._forget
                self.links[name] = link
                if self.auto:
                    self.logger.info(f'{label(name)} が見つかりました')
        for name in [n for n, link in self.links.items() if n not in names and not link.is_open]:
            self.links.pop(name).stop()

    def open_all(self, now=None):
        """閉じている線を開く(開き直しの時間がきたものだけ)。開いている線の数を返す."""
        return sum(link.ensure_open(now) for link in list(self.links.values()))

    def any_open(self):
        """1 本でも開いているか."""
        return any(link.is_open for link in self.links.values())

    def route(self, dev_id):
        """その番号の STM32 がいる線の名前(まだわからなければ None)."""
        return self.routes.get(dev_id)

    def send(self, dev_id, can_id, data):
        """
        番号 dev_id の STM32 へ送る。送れなかった(送信待ちがあふれた)回数を返す.

        いる線がわかればそこだけ、わからなければ全部の線に送る。ほかの通信エラーは、その線を閉じる。
        """
        name = self.routes.get(dev_id)
        link = self.links.get(name) if name is not None else None
        targets = [link] if link is not None and link.is_open else list(self.links.values())
        failures = 0
        for target in targets:
            try:
                target.send(can_id, data)
            except OSError as e:
                if e.errno in can_bus.TRANSIENT_ERRORS:
                    failures += 1
                else:
                    target.close(e)
        return failures

    def learn(self, dev_id, link_name):
        """番号 dev_id の STM32 から、線 link_name でフレームが届いた(次からはその線だけに送る)."""
        with self.lock:
            old = self.routes.get(dev_id)
            if old == link_name:
                return
            self.routes[dev_id] = link_name
        if old is not None and old in self.links and self.links[old].is_open:
            # 2 本の線から同じ番号が届く = 同じ NODE_ID を 2 枚に書き込んだ
            self.logger.error(
                f'stm{dev_id} が {label(old)} と {label(link_name)} の両方にいます。'
                f'同じ NODE_ID を 2 枚に書き込んでいないか確認してください',
                throttle_duration_sec=5.0)
        elif len(self.links) > 1:
            self.logger.info(f'stm{dev_id} は {label(link_name)} につながっています')

    def close_all(self):
        """全部の線を止めて閉じる."""
        for link in list(self.links.values()):
            link.stop()

    def _received(self, link, frame):
        """線からフレームが届いた(受信スレッドから呼ばれる)."""
        self.on_frame(link.name, frame)

    def _forget(self, link):
        """閉じた線にいた STM32 の番号を忘れる(さし直すと、ほかの名前の線になることがあるため)."""
        with self.lock:
            for dev_id in [d for d, n in self.routes.items() if n == link.name]:
                del self.routes[dev_id]
