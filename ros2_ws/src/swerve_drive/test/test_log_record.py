"""log_record(デバッグ用のログのファイル)のテスト."""

import os
import time

from swerve_drive import log_record as lr


def test_format_line_has_time_level_and_source():
    t = time.mktime((2026, 12, 7, 15, 4, 5, 0, 0, -1)) + 0.123
    line = lr.format_line(t, 'WARN', 'stm_bridge', 'stm1 から状態が届いていません')
    assert line == '2026-12-07 15:04:05.123 [WARN ] stm_bridge: stm1 から状態が届いていません\n'


def test_format_line_indents_extra_lines():
    line = lr.format_line(0.0, 'ERROR', 'node', '1 行目\n2 行目\n')
    rows = line.rstrip('\n').split('\n')
    assert rows[0].endswith('[ERROR] node: 1 行目')
    assert rows[1] == '    2 行目'


def test_format_time_rounds_up_to_next_second():
    t = time.mktime((2026, 1, 1, 0, 0, 0, 0, 0, -1)) + 0.9996
    assert lr.format_time(t).endswith('00:00:01.000')


def test_level_name():
    assert lr.level_name(20) == 'INFO'
    assert lr.level_name(40) == 'ERROR'
    assert lr.level_name(99) == '99'


def test_change_tracker_reports_only_changes():
    tr = lr.ChangeTracker()
    assert not tr.changed('a', 0, first_default=0)      # ふつうの状態から始まるときは書かない
    assert not tr.changed('a', 0)
    assert tr.changed('a', 2)
    assert not tr.changed('a', 2)
    assert tr.changed('a', 0)
    assert tr.changed('b', 1, first_default=0)          # 最初から注意なら書く


def test_diag_text():
    assert lr.diag_text('stm1', 2, '届いていません', 0) == 'stm1: OK → エラー(届いていません)'
    assert lr.diag_text('stm1', 1, '') == 'stm1: 注意'
    assert lr.diag_level_name(0) == 'INFO'
    assert lr.diag_level_name(1) == 'WARN'
    assert lr.diag_level_name(3) == 'ERROR'


def test_log_files_writes_and_splits(tmp_path):
    files = lr.LogFiles(str(tmp_path), 'robot', keep=10, max_bytes=1024)
    first = files.path
    assert os.path.basename(first).startswith('robot_') and first.endswith('.log')
    for i in range(40):
        files.write(f'{i:03d} ' + 'x' * 60 + '\n')
    assert files.path.endswith('_2.log') or files.path.endswith('_3.log')
    files.close()
    files.close()       # 2 回閉じてもよい
    with open(first, encoding='utf-8') as f:
        text = f.read()
    assert text.startswith('000 ')
    assert '続きは' in text
    assert os.path.getsize(first) < 1024 + 200


def test_log_files_keeps_only_newest(tmp_path):
    for i in range(5):
        path = tmp_path / f'robot_2026010{i + 1}_000000.log'
        path.write_text('old\n')
        os.utime(path, (1000 + i, 1000 + i))
    other = tmp_path / 'memo.txt'           # このモジュールが作った名前でないものは消さない
    other.write_text('keep\n')
    files = lr.LogFiles(str(tmp_path), 'robot', keep=3)
    files.close()
    names = sorted(os.listdir(tmp_path))
    logs = [n for n in names if n.endswith('.log')]
    assert len(logs) == 3                   # 今のファイル + 新しい古いもの 2 個
    assert 'robot_20260105_000000.log' in logs and 'robot_20260104_000000.log' in logs
    assert 'memo.txt' in names


def test_log_files_cleans_up_name(tmp_path):
    files = lr.LogFiles(str(tmp_path), 'my pc/1')
    assert os.path.basename(files.path).startswith('my-pc-1_')
    files.close()


def test_default_dir_uses_env(monkeypatch):
    monkeypatch.setenv('ROBOT_LOG_DIR', '/tmp/somewhere')
    assert lr.default_dir() == '/tmp/somewhere'
