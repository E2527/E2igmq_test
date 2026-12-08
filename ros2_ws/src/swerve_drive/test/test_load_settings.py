import os

import pytest
from swerve_drive import load_settings as ls
import yaml

NAV2 = os.path.join(os.path.dirname(__file__), '..', '..', 'robot_nav', 'config',
                    'nav2_params.yaml')


def nav2_text():
    with open(NAV2, encoding='utf-8') as f:
        return f.read()


def test_standard_preset_matches_nav2_params():
    # 「標準」は nav2_params.yaml にもともと入っている値(どちらかだけ変えたら気づくように)
    values = ls.read_nav2(nav2_text())
    assert ls.preset_name(values) == '標準(なめらか・重い)'


def test_write_changes_only_values_and_keeps_comments():
    text = nav2_text()
    light = ls.PRESETS['もっと軽く(古い PC)']
    out = ls.write_nav2(text, light)
    assert ls.read_nav2(out) == {key: light[key] for key in ls.NAV_KEYS}
    before, after = text.split('\n'), out.split('\n')
    assert len(before) == len(after)
    changed = [(a, b) for a, b in zip(before, after) if a != b]
    # 値が変わる項目の場所だけが変わる(MPPI の batch_size などは 2 か所ずつ。model_dt も 2 か所)
    now = ls.read_nav2(text)
    expected = sum(len(ls.NAV2_PATHS[key]) for key in ls.NAV_KEYS if light[key] != now[key])
    if light['controller_frequency'] != now['controller_frequency']:
        expected += len(ls.NAV2_PATHS['model_dt'])
    assert len(changed) == expected >= 8
    for a, b in changed:
        assert a.split(':')[0] == b.split(':')[0]
        if '#' in a:
            assert a.index('#') == b.index('#')     # コメントの位置もそのまま


def test_write_sets_model_dt_from_frequency_in_both_controllers():
    data = yaml.safe_load(ls.write_nav2(nav2_text(), ls.PRESETS['もっと軽く(古い PC)']))
    params = data['controller_server']['ros__parameters']
    for name in ('FollowPath', 'FollowPathTurning'):
        assert abs(params[name]['model_dt'] - 1.0 / 15.0) < ls.MPPI_DT_EPS
        assert params[name]['batch_size'] == 400
    assert isinstance(params['controller_frequency'], float)   # Nav2 は型にきびしい
    costmap = data['local_costmap']['local_costmap']['ros__parameters']
    assert costmap['publish_frequency'] == 1.0
    # グローバルのコストマップは変えない
    assert data['global_costmap']['global_costmap']['ros__parameters']['publish_frequency'] == 1.0


def test_write_roundtrip_is_unchanged():
    text = nav2_text()
    assert ls.write_nav2(text, ls.read_nav2(text)) == text


def test_write_reports_missing_place():
    with pytest.raises(KeyError):
        ls.write_nav2('amcl:\n  ros__parameters:\n    max_beams: 60\n',
                      ls.PRESETS['おすすめ(軽い)'])


def test_presets_have_every_item_and_pass_check():
    for values in ls.PRESETS.values():
        assert set(ls.NAV_KEYS + ls.SIM_KEYS) <= set(values)
        assert ls.check(values) == []
        assert 1.5 <= ls.lookahead_s(values) <= 3.0


def test_check_finds_bad_combinations():
    values = dict(ls.PRESETS['おすすめ(軽い)'], min_particles=900, max_particles=500, time_steps=10)
    assert len(ls.check(values)) == 2


def test_sim_file_roundtrip_and_node_params(tmp_path):
    assert ls.load_sim(str(tmp_path)) == {}
    assert ls.sim_node_params('fake_modules', str(tmp_path)) == []
    with open(ls.sim_path(str(tmp_path)), 'w', encoding='utf-8') as f:
        f.write(ls.dump_sim(ls.PRESETS['おすすめ(軽い)']))
    assert ls.load_sim(str(tmp_path)) == ls.PRESETS['おすすめ(軽い)']
    assert ls.sim_node_params('fake_modules', str(tmp_path)) == [{'rate_hz': 50.0}]
    assert ls.sim_node_params('fake_wheels', str(tmp_path)) == [{'rate_hz': 50.0}]
    assert ls.sim_node_params('simulator', str(tmp_path)) == [{'view_fps': 20}]


def test_sim_nav2_params_makes_a_copy_only_when_saved(tmp_path):
    assert ls.sim_nav2_params(NAV2, str(tmp_path)) == NAV2
    with open(ls.sim_path(str(tmp_path)), 'w', encoding='utf-8') as f:
        f.write(ls.dump_sim(ls.PRESETS['おすすめ(軽い)']))
    path = ls.sim_nav2_params(NAV2, str(tmp_path))
    assert path != NAV2 and os.path.dirname(path) == str(tmp_path)
    with open(path, encoding='utf-8') as f:
        assert ls.read_nav2(f.read())['batch_size'] == 500
    assert ls.read_nav2(nav2_text())['batch_size'] == 1000      # 元のファイルは変えない


def test_model_dt_matches_controller_period_for_mppi():
    # MPPI は、計算の間隔との差が 1e-6 秒より小さくないと、使い回しを切って警告を出す
    # (前は 15 Hz で 0.067 になっていた)。選べる回数(0.5 Hz きざみ)の全部で確かめる
    item = next(i for i in ls.NAV_ITEMS if i.key == 'controller_frequency')
    hz = item.low
    while hz <= item.high:
        assert abs(ls.model_dt(hz) - 1.0 / hz) < ls.MPPI_DT_EPS, hz
        hz += 0.5
