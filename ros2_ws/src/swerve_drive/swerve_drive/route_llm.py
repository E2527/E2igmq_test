"""
日本語の頼みから、自動の手順を LLM に作らせる(ROS にも画面にも依存しない。test/test_route_llm.py).

PC で動かしている LM Studio(ほかの OpenAI 形式の API でもよい)に聞く。ロボットコンソールの
「自動操縦」タブ → 「自動の手順」の「LLM に頼む」から使う(console_match.py)。

    1. 頼み + フィールド(広さ、通れない物、スタート位置)+ 今の手順 を LLM に送る
    2. 返ってきた JSON を手順(routes.py の Route)にする
    3. 点がフィールドの外や、障害物・壁に近すぎたら、理由を付けて作り直させる(全部で 3 回まで)

できた手順は、地図で見て、シミュレーターで走らせて確かめてから保存する(LLM はまちがえることがある)。

つなぎ先(前から順に試す):
    環境変数 LLM_URL(例: http://192.168.0.5:1234/v1)があれば、それだけ
    http://localhost:1234/v1                  … LM Studio の既定。同じ PC(Linux、WSL の中)で動かすとき
    http://<Windows の IP>:1234/v1            … WSL のときだけ。LM Studio が Windows 側にあるとき
モデルは環境変数 LLM_MODEL(LM Studio の API identifier)。なければ、名前に qwen3-vl が入る物を選ぶ。
"""

import json
import math
import os
import re
import socket
import urllib.error
import urllib.request

from . import routes as rt

LM_STUDIO_PORT = 1234
CONNECT_TIMEOUT = 3.0       # つながるか確かめるとき [s]
ANSWER_TIMEOUT = 300.0      # 答えを待つ [s](30B のモデルは、最初の読み込みや CPU だと時間がかかる)
TRIES = 3                   # 点がおかしいときに作り直させる回数(最初の 1 回を含む)
MARGIN = 0.05               # 障害物・壁から、ロボットの半径よりさらに離す [m]
MAX_STEPS = 30
MAX_POINTS = 20


class LlmError(RuntimeError):
    """LLM につながらない、答えがおかしいなど(画面にそのまま出す文)."""


# ---- つなぎ先 ----

def wsl_windows_host(proc='/proc'):
    """WSL なら、Windows の IP アドレス(既定のゲートウェイ)。WSL でなければ None."""
    try:
        with open(os.path.join(proc, 'version'), encoding='utf-8') as f:
            if 'microsoft' not in f.read().lower():
                return None
        with open(os.path.join(proc, 'net', 'route'), encoding='utf-8') as f:
            for line in f.readlines()[1:]:
                cols = line.split()
                if len(cols) > 2 and cols[1] == '00000000':      # 行き先 0.0.0.0 = 既定の道
                    return socket.inet_ntoa(int(cols[2], 16).to_bytes(4, 'little'))
    except (OSError, ValueError):
        return None
    return None


def server_urls(env=None, proc='/proc'):
    """試すつなぎ先(…/v1)の並び."""
    env = os.environ if env is None else env
    if env.get('LLM_URL'):
        url = env['LLM_URL'].rstrip('/')
        return [url if url.endswith('/v1') else url + '/v1']
    urls = [f'http://localhost:{LM_STUDIO_PORT}/v1']
    host = wsl_windows_host(proc)
    if host:
        urls.append(f'http://{host}:{LM_STUDIO_PORT}/v1')
    return urls


def pick_model(ids, wanted=''):
    """使うモデルの名前。wanted(LLM_MODEL)> 名前に qwen3-vl が入る物 > 埋め込み用でない最初の物."""
    if wanted:
        return wanted
    usable = [i for i in ids if 'embed' not in i.lower()]
    for key in ('qwen3-vl', 'qwen3_vl', 'qwen'):
        for model_id in usable:
            if key in model_id.lower().replace(' ', '-'):
                return model_id
    if usable:
        return usable[0]
    raise LlmError('LM Studio にモデルがありません。LM Studio でモデルを読み込んでください')


def _no_proxy_open(request, timeout):
    """プロキシを通さずに送る(同じ PC や LAN の LM Studio に、プロキシの設定が邪魔をしないように)."""
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(request, timeout=timeout) as response:
        return json.loads(response.read().decode('utf-8'))


class Client:
    """
    OpenAI 形式の API(LM Studio)に聞く.

    send は差し替えられる(テスト用): send(url, body か None, timeout) → 返事の辞書。
    """

    def __init__(self, urls=None, model=None, send=None):
        self.urls = urls or server_urls()
        self.model = model if model is not None else os.environ.get('LLM_MODEL', '')
        self.send = send or self._send
        self.base = None

    @staticmethod
    def _send(url, body, timeout):
        data = None if body is None else json.dumps(body).encode('utf-8')
        request = urllib.request.Request(url, data=data,
                                         headers={'Content-Type': 'application/json'})
        return _no_proxy_open(request, timeout)

    def connect(self):
        """答えるサーバーを探し、モデルを決める."""
        if self.base:
            return
        tried = []
        for base in self.urls:
            try:
                reply = self.send(base + '/models', None, CONNECT_TIMEOUT)
                ids = [str(m.get('id', '')) for m in (reply.get('data') or [])
                       if isinstance(m, dict)]
            except (AttributeError, OSError, TypeError, ValueError) as e:
                tried.append(f'{base}({_reason(e)})')       # つながらない、時間切れ、形がちがう
                continue
            self.model = pick_model(ids, self.model)
            self.base = base
            return
        raise LlmError('LM Studio につながりません: ' + '、'.join(tried) + '\n'
                       'LM Studio の「Developer」でサーバーを Start してください。'
                       'WSL で LM Studio が Windows 側にあるときは、「Serve on Local Network」も'
                       'オンにします(ほかの PC なら、環境変数 LLM_URL にその IP を書く)')

    def chat(self, messages, schema=None, timeout=ANSWER_TIMEOUT):
        """答えの文。schema があれば、その形の JSON で答えさせる(使えないサーバーなら、なしでやり直す)."""
        self.connect()
        body = {'model': self.model, 'messages': messages, 'temperature': 0.2,
                'max_tokens': 4000, 'stream': False}
        if schema:
            body['response_format'] = {'type': 'json_schema',
                                       'json_schema': {'name': 'route', 'strict': True,
                                                       'schema': schema}}
        try:
            reply = self.send(self.base + '/chat/completions', body, timeout)
        except urllib.error.HTTPError as e:
            if schema and e.code in (400, 422):     # JSON の形の指定に対応していない
                return self.chat(messages, None, timeout)
            raise LlmError(f'LM Studio がエラーを返しました: {_reason(e)}')
        except (OSError, ValueError) as e:
            if isinstance(e, socket.timeout) or 'timed out' in str(e):
                raise LlmError(f'{timeout:.0f} 秒待っても答えが来ませんでした'
                               '(モデルの読み込み中かもしれません。もう一度押してください)')
            raise LlmError(f'LM Studio と話せませんでした: {_reason(e)}')
        try:
            return str(reply['choices'][0]['message']['content'] or '')
        except (KeyError, IndexError, TypeError):
            raise LlmError(f'LM Studio の答えの形がおかしい: {str(reply)[:200]}')


def _reason(error):
    if isinstance(error, urllib.error.HTTPError):
        try:
            detail = error.read().decode('utf-8', 'replace')[:200]
        except OSError:
            detail = ''
        return f'HTTP {error.code} {detail}'.strip()
    if isinstance(error, urllib.error.URLError):
        return str(error.reason)
    return str(error) or type(error).__name__


# ---- LLM に渡す説明 ----

def _number():
    return {'type': 'number'}


def route_schema():
    """答えの JSON の形(LM Studio の response_format で、この形でしか答えられないようにする)."""
    point = {'type': 'object',
             'properties': {'x': _number(), 'y': _number(), 'yaw_deg': _number()},
             'required': ['x', 'y', 'yaw_deg'], 'additionalProperties': False}
    go = {'type': 'object',
          'properties': {'type': {'type': 'string', 'enum': [rt.GO]},
                         'points': {'type': 'array', 'items': point, 'minItems': 1,
                                    'maxItems': MAX_POINTS}},
          'required': ['type', 'points'], 'additionalProperties': False}
    wait = {'type': 'object',
            'properties': {'type': {'type': 'string', 'enum': [rt.WAIT]}, 'seconds': _number()},
            'required': ['type', 'seconds'], 'additionalProperties': False}
    signal = {'type': 'object',
              'properties': {'type': {'type': 'string', 'enum': [rt.SIGNAL]},
                             'text': {'type': 'string'}},
              'required': ['type', 'text'], 'additionalProperties': False}
    return {'type': 'object',
            'properties': {'plan': {'type': 'string'}, 'name': {'type': 'string'},
                           'steps': {'type': 'array', 'items': {'anyOf': [go, wait, signal]},
                                     'minItems': 1, 'maxItems': MAX_STEPS}},
            'required': ['plan', 'name', 'steps'], 'additionalProperties': False}


def _range(values):
    return f'{values[0]:+.2f}〜{values[1]:+.2f}'


def field_text(info, team, radius, pose=None):
    """フィールドの説明(LLM に渡す)."""
    lines = [f'フィールド: {info.get("name", "")}']
    if info.get('x_range') and info.get('y_range'):
        border = float(info.get('border', 0.0))
        x0, x1 = info['x_range']
        y0, y1 = info['y_range']
        lines.append(f'- 走れる範囲: x {_range((x0 + border, x1 - border))} m、'
                     f'y {_range((y0 + border, y1 - border))} m(まわりは壁)')
    poses = info.get('start_poses') or {}
    for name, (x, y, yaw) in poses.items():
        mine = '(自分のチーム)' if name == team else ''
        lines.append(f'- スタート位置 {name}{mine}: x {x:+.2f}, y {y:+.2f}, 向き {yaw:.0f}°')
    if pose is not None:
        lines.append(f'- ロボットの今の位置: x {pose[0]:+.2f}, y {pose[1]:+.2f}, '
                     f'向き {math.degrees(pose[2]):.0f}°')
    shapes = info.get('shapes')
    if shapes:
        lines.append('- 通れない物(上から見て、x と y の範囲):')
        for i, shape in enumerate(shapes):
            name = shape.get('name') or f'名前なし {i + 1}'
            kind = {'box': '箱', 'circle': '円', 'polygon': '多角形'}.get(shape.get('kind'), '')
            extra = f'、半径 {shape["radius"]:.2f} m' if 'radius' in shape else ''
            lines.append(f'  - {name}({kind}): x {_range(shape["x_range"])}, '
                         f'y {_range(shape["y_range"])}{extra}')
    elif shapes is None:
        lines.append('- 通れない物: (情報なし。点は作ったあとに地図で確かめる)')
    else:
        lines.append('- 通れない物: なし')
    lines.append(f'- ロボットの半径: {radius:.2f} m。どの点も、壁と通れない物から '
                 f'{radius + MARGIN + 0.05:.2f} m 以上離す')
    return '\n'.join(lines)


SYSTEM_PROMPT = """\
あなたは、ロボコンのロボットの「自動の手順」を作る係です。日本語の頼みを、手順の JSON にします。

座標の決まり: 単位は m。x が前(フィールドの図の右)、y が左(図の上)。
向き yaw_deg は度で、0 が +x の向き、90 が +y の向き(反時計回りが正)。

手順(steps)は、次の 3 種類を上から順に実行します:
- {"type": "go", "points": [{"x": .., "y": .., "yaw_deg": ..}, ...]}
    自動操縦で走る。points は経由地点で、最後の点がゴール。障害物をよけるために経由地点を入れてよい
    (自動操縦が経由地点の間の道を探すので、細かく入れる必要はない)。
- {"type": "wait", "seconds": 秒}  … その場で待つ。
- {"type": "signal", "text": "文字"} … 機構(アームなど)への合図。頼みに書いてある文字をそのまま使う。
    頼みに合図がなければ作らない。

決まり:
- {team} チームのつもりで作る(反対のチームで走るときは、ロボットが自動で反転する)。
- 「右・左・上・下」はフィールドの図で見た向き(右 = +x、左 = -x、上 = +y、下 = -y)。
- 物の「右」「手前」などに行くときは、その物の端から、ロボットの半径より離れた点にする。
- 今の手順が渡されたときは、頼みが「足す・直す」なら、今の手順を元に直した全体を返す。
  頼みが新しい手順なら、今の手順は使わない。
- plan には、どこをどう通るかを 1〜3 文で書く。name は短い手順の名前。
- 答えは JSON だけ。説明の文は plan に書く。"""


def build_messages(request, info, team, radius, pose=None, current=None):
    """LLM に送る最初のメッセージ。current は今の手順(team の向きの steps)."""
    system = SYSTEM_PROMPT.replace('{team}', rt.TEAM_TEXT.get(team, team))
    user = [field_text(info, team, radius, pose)]
    if current:
        user.append('今の手順:\n' + json.dumps(steps_to_json(current), ensure_ascii=False))
    user.append(f'頼み: {request}')
    return [{'role': 'system', 'content': system}, {'role': 'user', 'content': '\n\n'.join(user)}]


# ---- 答えを手順にする ----

def steps_to_json(steps):
    """手順(向きは rad)を、LLM に見せる形(向きは度)にする."""
    out = []
    for step in steps:
        if step['type'] == rt.GO:
            out.append({'type': rt.GO, 'points': [
                {'x': round(x, 2), 'y': round(y, 2), 'yaw_deg': round(math.degrees(yaw))}
                for x, y, yaw in step['points']]})
        else:
            out.append(dict(step))
    return out


def extract_json(text):
    """答えの文から JSON を取り出す(```json の囲みや、考えた跡 <think> が付いていても)."""
    text = re.sub(r'<think>.*?</think>', '', text, flags=re.S).strip()
    fenced = re.search(r'```(?:json)?\s*(.*?)```', text, flags=re.S)
    if fenced:
        text = fenced.group(1).strip()
    start, end = text.find('{'), text.rfind('}')
    if start < 0 or end < start:
        raise LlmError(f'答えに JSON がありません: {text[:200]}')
    try:
        return json.loads(text[start:end + 1])
    except ValueError as e:
        raise LlmError(f'答えの JSON が読めません({e}): {text[:200]}')


def parse_answer(data):
    """答えの辞書 → (名前, plan, 手順)。手順の向きは rad(routes.py と同じ)."""
    if not isinstance(data, dict) or not isinstance(data.get('steps'), list):
        raise LlmError('答えに steps がありません')
    steps = []
    for i, item in enumerate(data['steps'][:MAX_STEPS]):
        where = f'{i + 1} 番目の手順'
        kind = item.get('type') if isinstance(item, dict) else None
        try:
            if kind == rt.GO:
                points = [(float(p['x']), float(p['y']), math.radians(float(p.get('yaw_deg', 0))))
                          for p in item.get('points') or []][:MAX_POINTS]
                if not points:
                    raise LlmError(f'{where}(走る)に点がありません')
                if not all(math.isfinite(v) for p in points for v in p):
                    raise LlmError(f'{where}(走る)の点が数になっていません')
                steps.append({'type': rt.GO, 'points': points})
            elif kind == rt.WAIT:
                seconds = float(item['seconds'])
                if not 0 <= seconds <= 600:
                    raise LlmError(f'{where}(待つ)の秒が 0〜600 ではありません({seconds})')
                steps.append({'type': rt.WAIT, 'seconds': round(seconds, 2)})
            elif kind == rt.SIGNAL:
                text = str(item.get('text', '')).strip()
                if not text:
                    raise LlmError(f'{where}(合図)の文字が空です')
                steps.append({'type': rt.SIGNAL, 'text': text})
            else:
                raise LlmError(f'{where}の type が go / wait / signal ではありません({kind})')
        except (KeyError, TypeError, ValueError) as e:
            raise LlmError(f'{where}の書き方がおかしい: {e}')
    if not steps:
        raise LlmError('手順が空です')
    name = str(data.get('name') or '').strip()[:40] or 'LLM の手順'
    return name, str(data.get('plan') or '').strip(), steps


def _shape_gap(shape, x, y):
    """通れない物(/field/info の、上から見た四角か円)までの距離 [m]。中なら 0."""
    if shape.get('kind') == 'circle' and 'radius' in shape:
        cx = sum(shape['x_range']) / 2
        cy = sum(shape['y_range']) / 2
        return max(0.0, math.hypot(x - cx, y - cy) - shape['radius'])
    dx = max(shape['x_range'][0] - x, 0.0, x - shape['x_range'][1])
    dy = max(shape['y_range'][0] - y, 0.0, y - shape['y_range'][1])
    return math.hypot(dx, dy)


def point_problems(steps, info, radius, clearance=None):
    """
    行けない点の説明の並び(LLM に直させる文).

    clearance(x, y, limit)… 地図(/map)で、いちばん近いふさがっている所までの距離。あればこれで見る
    (正確)。なければ /field/info の広さと、通れない物の四角・円で見る。
    """
    need = radius + MARGIN
    x_range, y_range = info.get('x_range'), info.get('y_range')
    border = float(info.get('border', 0.0))
    out = []
    for i, step in enumerate(steps):
        if step['type'] != rt.GO:
            continue
        for j, (x, y, _yaw) in enumerate(step['points']):
            where = f'{i + 1} 番目の手順(走る)の {j + 1} 番目の点 (x {x:+.2f}, y {y:+.2f})'
            if x_range and y_range and not (
                    x_range[0] + border + need <= x <= x_range[1] - border - need
                    and y_range[0] + border + need <= y <= y_range[1] - border - need):
                out.append(f'{where}が、フィールドの外か、壁に近すぎます')
                continue
            if clearance is not None:
                gap = clearance(x, y, need + 0.1)
                if gap < need:
                    out.append(f'{where}が、障害物か壁に近すぎます({gap * 100:.0f} cm。'
                               f'{need * 100:.0f} cm 以上離す)')
                continue
            for shape in info.get('shapes') or []:
                gap = _shape_gap(shape, x, y)
                if gap < need:
                    name = shape.get('name') or '通れない物'
                    inside = 'の中にあります' if gap == 0 else f'に近すぎます({gap * 100:.0f} cm)'
                    out.append(f'{where}が、{name}{inside}。{need * 100:.0f} cm 以上離す')
                    break
    return out


class Result:
    """作った手順と、画面に出す説明."""

    def __init__(self, route, plan, problems, tries):
        self.route = route          # rt.Route
        self.plan = plan            # LLM の説明(どこをどう通るか)
        self.problems = problems    # 直しきれなかった点(空ならなし)
        self.tries = tries          # 聞いた回数


def make_route(request, info, team, client, radius=0.35, pose=None, current=None,
               clearance=None, tries=TRIES):
    """
    頼み(日本語)から手順を作る。時間がかかるので、画面のスレッドでは呼ばない.

    info … /field/info の辞書。current … 今の手順(team の向きの steps。直すときに渡す)。
    点に問題があれば理由を付けて作り直させ、tries 回でも直らなければ、そのまま problems に入れて返す。
    """
    if not request.strip():
        raise LlmError('頼みが空です')
    messages = build_messages(request, info, team, radius, pose, current)
    schema = route_schema()
    for attempt in range(1, tries + 1):
        answer = client.chat(messages, schema)
        try:
            name, plan, steps = parse_answer(extract_json(answer))
        except LlmError as e:
            if attempt == tries:
                raise
            problems = [str(e)]
        else:
            problems = point_problems(steps, info, radius, clearance)
            if not problems or attempt == tries:
                route = rt.Route(name=name, team=team, steps=steps)
                return Result(route, plan, problems, attempt)
        messages = messages + [
            {'role': 'assistant', 'content': answer},
            {'role': 'user', 'content': '次のところを直して、手順の全体を JSON でもう一度返してください:\n'
                                        + '\n'.join(f'- {p}' for p in problems)}]
    raise LlmError('手順を作れませんでした')       # tries が 0 のときだけ
