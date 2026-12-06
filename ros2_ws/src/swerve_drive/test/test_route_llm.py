import http.server
import json
import math
import threading

import pytest
from swerve_drive import route_llm as rl
from swerve_drive import routes as rt


INFO = {'name': '例', 'x_range': [-3.0, 3.0], 'y_range': [-2.0, 2.0], 'border': 0.05,
        'start_poses': {'red': [-2.5, -1.5, 0.0], 'blue': [-2.5, 1.5, 0.0]}, 'mirror': 'y',
        'shapes': [{'name': '台', 'kind': 'box', 'x_range': [-1.5, -0.9], 'y_range': [0.3, 0.7]},
                   {'name': '柱', 'kind': 'circle', 'x_range': [1.35, 1.65],
                    'y_range': [0.45, 0.75], 'radius': 0.15}]}


def answer(points, extra=()):
    return json.dumps({'plan': '台の下を通って右へ', 'name': '右へ',
                       'steps': [{'type': 'go', 'points': [
                           {'x': x, 'y': y, 'yaw_deg': yaw} for x, y, yaw in points]}]
                       + list(extra)}, ensure_ascii=False)


class FakeClient:
    """決まった答えを順に返す(送られたメッセージを覚える)."""

    def __init__(self, answers):
        self.answers = list(answers)
        self.sent = []

    def chat(self, messages, schema=None):
        self.sent.append((messages, schema))
        return self.answers.pop(0)


# ---- つなぎ先 ----

def test_server_urls(tmp_path):
    assert rl.server_urls({'LLM_URL': 'http://192.168.0.5:1234'}) == ['http://192.168.0.5:1234/v1']
    assert rl.server_urls({'LLM_URL': 'http://pc:1234/v1/'}) == ['http://pc:1234/v1']
    (tmp_path / 'net').mkdir()
    (tmp_path / 'version').write_text('Linux version 6.8.0 (Ubuntu)')
    assert rl.server_urls({}, str(tmp_path)) == ['http://localhost:1234/v1']
    # WSL: 既定の道(行き先 00000000)のゲートウェイが Windows。/proc/net/route は 16 進の逆順
    (tmp_path / 'version').write_text('Linux version 6.6.87.2-microsoft-standard-WSL2')
    (tmp_path / 'net' / 'route').write_text(
        'Iface\tDestination\tGateway\tFlags\n'
        'eth0\t0010A8C0\t00000000\t0001\n'
        'eth0\t00000000\t0110A8C0\t0003\n')
    assert rl.wsl_windows_host(str(tmp_path)) == '192.168.16.1'
    assert rl.server_urls({}, str(tmp_path)) == ['http://localhost:1234/v1',
                                                 'http://192.168.16.1:1234/v1']


def test_pick_model():
    ids = ['text-embedding-nomic', 'google/gemma-3-12b', 'qwen/qwen3-vl-30b']
    assert rl.pick_model(ids) == 'qwen/qwen3-vl-30b'
    assert rl.pick_model(ids, 'google/gemma-3-12b') == 'google/gemma-3-12b'
    assert rl.pick_model(['text-embedding-nomic', 'llama-3']) == 'llama-3'
    with pytest.raises(rl.LlmError):
        rl.pick_model(['text-embedding-nomic'])


# ---- 答えを読む ----

def test_extract_json():
    assert rl.extract_json('{"a": 1}') == {'a': 1}
    assert rl.extract_json('はい。\n```json\n{"a": [1, 2]}\n```\nどうぞ') == {'a': [1, 2]}
    assert rl.extract_json('<think>{"x": 0}</think>{"a": 2}') == {'a': 2}
    with pytest.raises(rl.LlmError):
        rl.extract_json('すみません、わかりません')
    with pytest.raises(rl.LlmError):
        rl.extract_json('{"a": }')


def test_parse_answer():
    extra = [{'type': 'wait', 'seconds': 1.5}, {'type': 'signal', 'text': ' arm_open '}]
    data = json.loads(answer([(0.0, -0.5, 90)], extra))
    name, plan, steps = rl.parse_answer(data)
    assert name == '右へ' and '台' in plan
    assert steps[0]['points'][0] == pytest.approx((0.0, -0.5, math.pi / 2))
    assert steps[1] == {'type': rt.WAIT, 'seconds': 1.5}
    assert steps[2] == {'type': rt.SIGNAL, 'text': 'arm_open'}
    # 手順のファイルに書けて、読み直せる
    route = rt.load_route(rt.dump_route(rt.Route(name=name, steps=steps)))
    assert [s['type'] for s in route.steps] == [rt.GO, rt.WAIT, rt.SIGNAL]


@pytest.mark.parametrize('data', [
    {},
    {'steps': []},
    {'steps': [{'type': 'jump'}]},
    {'steps': [{'type': 'go', 'points': []}]},
    {'steps': [{'type': 'go', 'points': [{'x': 'a', 'y': 0}]}]},
    {'steps': [{'type': 'wait', 'seconds': -1}]},
    {'steps': [{'type': 'signal', 'text': ''}]},
])
def test_parse_bad_answers(data):
    with pytest.raises(rl.LlmError):
        rl.parse_answer(data)


def test_point_problems_with_field_info():
    def go(*points):
        return [{'type': rt.GO, 'points': [(x, y, 0.0) for x, y in points]}]
    assert rl.point_problems(go((0.0, -0.5), (2.0, -1.0)), INFO, 0.35) == []
    problems = rl.point_problems(go((-1.2, 0.5), (1.5, 0.2), (2.9, 0.0)), INFO, 0.35)
    assert len(problems) == 3
    assert '1 番目の点' in problems[0] and '台の中にあります' in problems[0]
    assert '柱に近すぎます' in problems[1]
    assert 'フィールドの外か、壁に近すぎます' in problems[2]


def test_point_problems_with_map():
    """地図(/map)があれば、地図で距離を見る(例のフィールドで)."""
    import os
    import sys
    src = os.path.join(os.path.dirname(__file__), '..', '..')
    field_file = os.path.join(src, 'field_map', 'fields', 'example.yaml')
    if not os.path.exists(field_file):
        pytest.skip('field_map のソースがない')
    sys.path.insert(0, os.path.join(src, 'field_map'))
    from field_map import field as fm
    from swerve_drive import console_state as cs
    field = fm.load_field(field_file)
    cells = fm.rasterize(field, fm.NAV)
    grid = cs.MapData(field.width, field.height, field.resolution, field.x_min, field.y_min,
                      bytes(v & 0xFF for v in cells))
    info = fm.field_info(field)
    steps = [{'type': rt.GO, 'points': [(0.0, 0.0, 0.0), (1.5, 0.6, 0.0)]}]
    problems = rl.point_problems(steps, info, 0.35, grid.clearance)
    assert len(problems) == 1 and '2 番目の点' in problems[0] and '近すぎます' in problems[0]
    # 地図がなくても、/field/info の通れない物で同じ点が見つかる
    assert len(rl.point_problems(steps, info, 0.35)) == 1


# ---- 手順を作る ----

def test_make_route_asks_again_when_a_point_is_bad():
    client = FakeClient([answer([(-1.2, 0.5, 0)]),                  # 台の中
                         answer([(-1.2, -0.2, 0)])])                # 直した
    result = rl.make_route('台の下へ行って', INFO, 'red', client, pose=(-2.5, -1.5, 0.0))
    assert result.tries == 2 and result.problems == []
    assert result.route.team == 'red' and result.route.name == '右へ'
    assert result.route.steps[0]['points'][0][:2] == pytest.approx((-1.2, -0.2))
    first, schema = client.sent[0]
    assert schema['required'] == ['plan', 'name', 'steps']
    assert '赤 チーム' in first[0]['content']
    assert '台(箱): x -1.50〜-0.90' in first[1]['content']
    assert 'スタート位置 red(自分のチーム)' in first[1]['content']
    assert '頼み: 台の下へ行って' in first[1]['content']
    again = client.sent[1][0]
    assert again[-2]['role'] == 'assistant' and '台の中にあります' in again[-1]['content']


def test_make_route_gives_up_with_problems():
    client = FakeClient([answer([(-1.2, 0.5, 0)])] * 3)
    result = rl.make_route('台へ', INFO, 'blue', client)
    assert result.tries == 3 and len(result.problems) == 1
    assert result.route.team == 'blue' and result.route.steps          # 画面で見せて、人が直す


def test_make_route_retries_unreadable_answer_and_sends_current_route():
    current = [{'type': rt.WAIT, 'seconds': 1.0}]
    client = FakeClient(['わかりません', answer([(0.0, -0.5, 0)])])
    result = rl.make_route('最後に右へ', INFO, 'red', client, current=current)
    assert result.tries == 2
    assert '今の手順:\n[{"type": "wait", "seconds": 1.0}]' in client.sent[0][0][1]['content']
    assert 'JSON がありません' in client.sent[1][0][-1]['content']
    with pytest.raises(rl.LlmError):
        rl.make_route('  ', INFO, 'red', FakeClient([]))
    with pytest.raises(rl.LlmError):
        rl.make_route('右へ', INFO, 'red', FakeClient(['だめ'] * 3))


# ---- LM Studio の API(本物の HTTP で) ----

class FakeLmStudio(http.server.BaseHTTPRequestHandler):
    """LM Studio の /v1/models と /v1/chat/completions のまね."""

    bodies = []
    reject_schema = False

    def log_message(self, *_args):
        pass

    def reply(self, code, data):
        raw = json.dumps(data).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        self.reply(200, {'data': [{'id': 'text-embedding-x'}, {'id': 'qwen/qwen3-vl-30b'}]})

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        FakeLmStudio.bodies.append(body)
        if FakeLmStudio.reject_schema and 'response_format' in body:
            self.reply(400, {'error': 'response_format is not supported'})
            return
        self.reply(200, {'choices': [{'message': {'content': answer([(0.0, -0.5, 0)])}}]})


@pytest.fixture
def lm_studio():
    server = http.server.HTTPServer(('127.0.0.1', 0), FakeLmStudio)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    FakeLmStudio.bodies, FakeLmStudio.reject_schema = [], False
    yield f'http://127.0.0.1:{server.server_address[1]}/v1'
    server.shutdown()
    server.server_close()


def test_client_talks_to_lm_studio(lm_studio):
    client = rl.Client(urls=['http://127.0.0.1:9/v1', lm_studio], model='')    # 1 つ目は閉じている
    result = rl.make_route('右へ', INFO, 'red', client)
    assert client.base == lm_studio and client.model == 'qwen/qwen3-vl-30b'
    assert result.route.steps[0]['points'][0][:2] == pytest.approx((0.0, -0.5))
    body = FakeLmStudio.bodies[0]
    assert body['model'] == 'qwen/qwen3-vl-30b'
    assert body['response_format']['type'] == 'json_schema'
    assert body['messages'][0]['role'] == 'system'


def test_client_falls_back_without_schema(lm_studio):
    FakeLmStudio.reject_schema = True
    client = rl.Client(urls=[lm_studio], model='my-model')
    assert '右へ' in client.chat([{'role': 'user', 'content': 'x'}], rl.route_schema())
    assert [('response_format' in b) for b in FakeLmStudio.bodies] == [True, False]
    assert FakeLmStudio.bodies[0]['model'] == 'my-model'


def test_client_explains_when_lm_studio_is_not_running():
    client = rl.Client(urls=['http://127.0.0.1:9/v1'], model='')
    with pytest.raises(rl.LlmError) as error:
        client.chat([{'role': 'user', 'content': 'x'}])
    assert 'LM Studio につながりません' in str(error.value)
    assert 'Serve on Local Network' in str(error.value)
