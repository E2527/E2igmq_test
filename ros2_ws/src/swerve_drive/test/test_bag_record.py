"""bag_record(走りの記録)と bag_replay(見直す)のテスト."""

import functools
import json
import os
import re
import shutil
import subprocess
import sys
import time

import pytest
from swerve_drive import bag_record as br
from swerve_drive import bag_replay


def make_bag(directory, name, mtime, size=10):
    """記録のフォルダのふりを作る(metadata.yaml とデータのファイル)."""
    path = os.path.join(directory, name)
    os.makedirs(path)
    with open(os.path.join(path, 'metadata.yaml'), 'w') as f:
        f.write('x')
    with open(os.path.join(path, f'{name}_0.mcap'), 'wb') as f:
        f.write(b'0' * size)
    os.utime(path, (mtime, mtime))
    return path


def test_topic_regex_matches_whole_names_only():
    pattern = re.compile(br.topic_regex())
    for topic in ('/odom', '/tf', '/cmd_vel', '/cmd_vel_mux/active', '/scan', '/stm1/state',
                  '/stm12/command', '/stm3/param_reply', '/rosout'):
        assert pattern.match(topic), topic
    for topic in ('/odom2', '/x/odom', '/stm/state', '/stm1/other', '/camera/image'):
        assert not pattern.match(topic), topic


def test_topic_regex_without_scan():
    pattern = re.compile(br.topic_regex(scan=False))
    assert not pattern.match('/scan')
    assert pattern.match('/odom')


def test_record_command_uses_regex_and_output():
    cmd = br.record_command('/tmp/bags/robot_1', scan=False)
    assert cmd[:3] == ['ros2', 'bag', 'record']
    assert cmd[cmd.index('--output') + 1] == '/tmp/bags/robot_1'
    assert cmd[cmd.index('--regex') + 1] == br.topic_regex(scan=False)


def test_bag_name_has_date_and_time():
    t = time.mktime((2026, 12, 10, 15, 30, 0, 0, 0, -1))
    assert br.bag_name('robot', t) == 'robot_20261210_153000'
    assert br.BAG_RE.match(br.bag_name('sim', t))


def test_unique_path_adds_number(tmp_path):
    os.makedirs(tmp_path / 'sim_20261210_153000')
    assert br.unique_path(str(tmp_path), 'sim_20261210_153000').endswith('_2')
    assert br.unique_path(str(tmp_path), 'sim_20261210_153001').endswith('153001')


def test_list_bags_newest_first_and_only_bags(tmp_path):
    d = str(tmp_path)
    make_bag(d, 'sim_20261210_100000', 1000, size=5)
    make_bag(d, 'robot_20261210_110000', 2000, size=7)
    os.makedirs(tmp_path / 'notes')                         # 名前が合わない
    os.makedirs(tmp_path / 'sim_20261210_120000')           # 中が空(記録ではない)
    (tmp_path / 'README.md').write_text('x')
    bags = br.list_bags(d)
    assert [b[0] for b in bags] == ['robot_20261210_110000', 'sim_20261210_100000']
    assert bags[0][1] == 1 + 7          # metadata.yaml + データ
    assert br.list_bags(str(tmp_path / 'none')) == []


def test_prune_keeps_newest(tmp_path):
    d = str(tmp_path)
    for i in range(4):
        make_bag(d, f'sim_20261210_10000{i}', 1000 + i)
    removed = br.prune(d, 2)
    assert sorted(removed) == ['sim_20261210_100000', 'sim_20261210_100001']
    assert [b[0] for b in br.list_bags(d)] == ['sim_20261210_100003', 'sim_20261210_100002']
    assert br.prune(d, 0) == []         # 0 なら消さない
    assert os.path.exists(tmp_path / 'sim_20261210_100002')


def test_prune_leaves_other_files(tmp_path):
    d = str(tmp_path)
    make_bag(d, 'sim_20261210_100000', 1000)
    os.makedirs(tmp_path / 'keep_me')
    br.prune(d, 1)
    br.prune(d, 1)
    assert os.path.exists(tmp_path / 'keep_me')


def test_resolve(tmp_path):
    d = str(tmp_path)
    old = make_bag(d, 'robot_20261209_100000', 1000)
    new = make_bag(d, 'sim_20261210_100000', 2000)
    assert br.resolve(d, 'latest') == new
    assert br.resolve(d, '') == new
    assert br.resolve(d, 'robot_20261209_100000') == old
    assert br.resolve(d, 'robot_2026') == old                  # 名前の先頭
    assert br.resolve(d, old + '/') == os.path.abspath(old)    # フォルダの場所
    assert br.resolve(d, 'nothing') is None
    assert br.resolve(str(tmp_path / 'empty'), 'latest') is None


def test_format_size_and_elapsed():
    assert br.format_size(0) == '0.0 MB'
    assert br.format_size(int(12.34 * 1024 * 1024)) == '12.3 MB'
    assert br.format_size(3 * 1024 ** 3) == '3.0 GB'
    assert br.format_elapsed(65) == '1:05'
    assert br.format_elapsed(3723) == '1:02:03'
    assert br.format_elapsed(-3) == '0:00'


def test_default_dir_from_env(monkeypatch):
    monkeypatch.setenv('ROBOT_BAG_DIR', '/home/ubuntu/bags')
    assert br.default_dir() == '/home/ubuntu/bags'


# ros2 bag record のふり: フォルダを作り、Ctrl+C を受け取ったら metadata.yaml を書いて終わる
FAKE_RECORD = r"""
import os, signal, sys, time
path = sys.argv[1]
os.makedirs(path)
open(os.path.join(path, 'data_0.mcap'), 'wb').write(b'0' * 100)
def done(*_):
    open(os.path.join(path, 'metadata.yaml'), 'w').write('ok')
    sys.exit(0)
signal.signal(signal.SIGINT, done)
while True:
    time.sleep(0.05)
"""


def fake_command(path, scan):
    """ros2 bag record の代わりに、FAKE_RECORD を動かすコマンド."""
    return [sys.executable, '-c', FAKE_RECORD, path]


def wait_finished(rec, timeout=10.0):
    """記録が終わるまで poll する。終わった記録のフォルダを返す."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        path = rec.poll()
        if path is not None:
            return path
        time.sleep(0.05)
    raise AssertionError('記録が終わらない')


def test_recorder_start_stop_writes_metadata(tmp_path):
    rec = br.Recorder(str(tmp_path / 'bags'), 'sim', command=fake_command)
    assert not rec.recording
    assert rec.start()
    assert rec.recording and rec.name.startswith('sim_')
    assert rec.start()                  # 2 回押しても、記録は 1 つ
    deadline = time.monotonic() + 5.0
    while rec.size() == 0 and time.monotonic() < deadline:
        time.sleep(0.05)
    assert rec.size() == 100
    status = br.parse_status(br.status_json(rec, free=1234.4))
    assert status['recording'] and not status['stopping'] and status['free_mb'] == 1234
    assert br.status_text(status).startswith('● 0:0')
    rec.stop()
    assert br.parse_status(br.status_json(rec))['stopping']
    path = wait_finished(rec)
    assert not rec.recording
    assert os.path.exists(os.path.join(path, 'metadata.yaml'))   # Ctrl+C できれいに終わった
    assert rec.message.startswith('記録を止めました')
    assert rec.name == os.path.basename(path)
    assert br.list_bags(str(tmp_path / 'bags'))[0][0] == rec.name


def test_recorder_reports_unexpected_exit(tmp_path):
    rec = br.Recorder(str(tmp_path), 'robot',
                      command=lambda path, scan: [sys.executable, '-c', 'raise SystemExit(3)'])
    assert rec.start()
    wait_finished(rec)
    assert '途中で止まりました' in rec.message and '3' in rec.message


def test_recorder_start_fails_without_command(tmp_path):
    rec = br.Recorder(str(tmp_path), 'robot',
                      command=lambda path, scan: ['/no/such/ros2-command'])
    assert not rec.start()
    assert not rec.recording
    assert 'ros2 bag record を起動できません' in rec.message


def test_recorder_finish_waits(tmp_path):
    rec = br.Recorder(str(tmp_path), 'sim', command=fake_command)
    assert rec.finish() is None         # 記録していなければ何もしない
    rec.start()
    deadline = time.monotonic() + 5.0
    while rec.size() == 0 and time.monotonic() < deadline:
        time.sleep(0.05)
    path = rec.finish()
    assert path is not None and os.path.exists(os.path.join(path, 'metadata.yaml'))


def test_status_text():
    assert br.status_text(None) == '記録なし'
    assert br.status_text({'recording': False}) == ''
    assert br.status_text({'recording': True, 'stopping': True}) == '止めています…'
    text = br.status_text({'recording': True, 'elapsed_s': 83, 'size_bytes': 5 * 1024 * 1024})
    assert text == '● 1:23  5.0 MB'
    assert br.parse_status('not json') is None
    assert br.parse_status(json.dumps([1])) is None


def test_replay_split_args():
    assert bag_replay.split_args([]) == (None, [])
    assert bag_replay.split_args(['latest']) == ('latest', [])
    assert bag_replay.split_args(['sim_2026', '--rate', '0.5']) == ('sim_2026', ['--rate', '0.5'])
    assert bag_replay.split_args(['--rate', '2']) == ('latest', ['--rate', '2'])


def test_replay_env_is_isolated():
    env = bag_replay.isolated_env({'ROS_DOMAIN_ID': '42', 'ROS_STATIC_PEERS': '10.0.0.2'})
    assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'     # 実機に届かない
    assert env['ROS_DOMAIN_ID'] == bag_replay.REPLAY_DOMAIN_ID != '42'
    assert 'ROS_STATIC_PEERS' not in env
    env = bag_replay.isolated_env({'REPLAY_ROS_DOMAIN_ID': '99'})
    assert env['ROS_DOMAIN_ID'] == '99'


def test_replay_list_text(tmp_path):
    assert '記録がありません' in bag_replay.list_text(str(tmp_path))
    make_bag(str(tmp_path), 'sim_20261210_100000', 1000)
    text = bag_replay.list_text(str(tmp_path))
    assert 'sim_20261210_100000' in text and './replay.sh latest' in text


def test_replay_play_command():
    expected = ['ros2', 'bag', 'play', '/b/x', '--rate', '0.5']
    assert br.play_command('/b/x', ['--rate', '0.5']) == expected
    assert 'view_only:=true' in bag_replay.console_command()


@pytest.mark.skipif(shutil.which('ros2') is None, reason='ROS 2 がない(CI と dev コンテナで動く)')
def test_real_ros2_bag_record(tmp_path):
    """本物の ros2 bag record が、この引数で記録を始めて、Ctrl+C できれいに終わるか."""
    env = bag_replay.isolated_env()
    env['ROS_DOMAIN_ID'] = '89'
    rec = br.Recorder(str(tmp_path), 'test',
                      popen=functools.partial(subprocess.Popen, env=env))
    assert rec.start(), rec.message
    time.sleep(3.0)
    assert rec.recording, rec.message   # 引数がまちがっていると、すぐ終わってしまう
    path = rec.finish(timeout=15.0)
    assert path is not None
    assert rec.message.startswith('記録を止めました'), rec.message
    assert os.path.exists(os.path.join(path, 'metadata.yaml'))
