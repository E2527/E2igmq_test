"""フィールドエディタを画面なしで動かして、図形を消す・元に戻すで落ちないかを確かめる."""

import os
import shutil
import sys

import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
QtWidgets = pytest.importorskip('PyQt5.QtWidgets')

EXAMPLE = os.path.join(os.path.dirname(__file__), '..', 'fields', 'example.yaml')


@pytest.fixture(scope='module')
def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def test_delete_and_undo_do_not_crash(app, tmp_path, monkeypatch):
    from field_map import field_editor as fe
    errors = []
    monkeypatch.setattr(sys, 'excepthook', lambda *e: errors.append(e))   # Qt の中のエラーも拾う
    path = tmp_path / 'example.yaml'
    shutil.copy(EXAMPLE, path)
    editor = fe.FieldEditor(str(path))
    editor.show()
    count = len(editor.shapes)
    editor.items[0].setSelected(True)
    editor.delete_selected()                    # 1 個消す
    editor.items[0].setSelected(True)
    editor.items[-1].setSelected(True)
    editor.delete_selected()                    # 最初と最後を消す(番号が大きい図形が先になくなる)
    app.processEvents()
    assert len(editor.shapes) == count - 3 and len(editor.items) == count - 3
    editor.undo()
    editor.undo()
    app.processEvents()
    assert len(editor.shapes) == count
    editor.redo()
    app.processEvents()
    assert len(editor.shapes) == count - 1
    assert errors == []
    editor.hide()                               # close() は「保存しますか」を聞いて待つので使わない


def test_place_start_pose_with_mouse(app, tmp_path, monkeypatch):
    from field_map import field_editor as fe
    from field_map import field_io as fio
    errors = []
    monkeypatch.setattr(sys, 'excepthook', lambda *e: errors.append(e))
    editor = fe.FieldEditor(str(tmp_path / 'new.yaml'))
    editor.show()
    editor.set_tool('start_red')
    editor.tool_press(fe.scene_point(-2.0, -1.0))           # クリックした所が位置
    editor.tool_move(fe.scene_point(-2.0, 0.0))             # 上(+y)へドラッグ → 向き 90 度
    editor.tool_release(fe.scene_point(-2.0, 0.0))
    app.processEvents()
    assert fio.get_start(editor.info, 'red') == (-2.0, -1.0, 90.0)
    assert editor.tool == 'select'
    editor.match_mirror.setCurrentIndex(editor.match_mirror.findData('y'))
    editor.mirror_start_from('red', 'blue')
    assert fio.get_start(editor.info, 'blue') == (-2.0, 1.0, -90.0)
    editor.st['blue']['x'].setValue(1.5)                    # 欄の数字で直す
    assert fio.get_start(editor.info, 'blue')[0] == 1.5
    editor.undo()
    assert fio.get_start(editor.info, 'blue')[0] == -2.0
    editor.view.viewport().repaint()
    assert errors == []
    editor.hide()
