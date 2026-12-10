#!/usr/bin/env python3
# llm_mission.py — 한국어 자연어 지시를 LLM 으로 읽어 미션 설정(도킹 표식 · 부표 선회)으로 바꾼다 (가산 F1)
#
#   python3 llm_mission.py --text "빨간색 표지판 베이에 도킹하고 노란 부표만 반시계로 돌아"
#   python3 llm_mission.py --in 지시.txt --out 결과.json      # MATLAB(TP_auto_llm.m) 이 부르는 꼴
#
#   흐름 : 지시 → LLM(JSON 스키마로 답) → 검증(이 파일, 규칙) → 결과 JSON (Simulink 가 쓰는 부호)
#   LLM 답은 그대로 쓰지 않는다. 검증을 통과한 값만 dock · orbit_on · orbit_dir 로 나간다.
#   좌표 · 코드 · 명령은 LLM 에게서 받지 않는다 — 베이 · 부표 좌표는 setup.m 의 것을 그대로 씀.
#
#   회사 · 모델은 환경변수로 (VLM 과 같은 키)
#     LLM_MODEL = 모델 이름 (기본 gemini-3.5-flash-lite)      키 : GEMINI_API_KEY (WSL ~/.bashrc)
#
#   부호 (Simulink 와 같음)
#     표식 색 1 파랑 2 초록 3 빨강 4 노랑 5 주황 · 모양 0 미지정 1 네모 2 원 3 세모
#     부표 순서 [빨강 초록 노랑] · 방향 +1 시계(우현선회) · -1 반시계(좌현선회)
#     공식 (규정 5.2(6)) : 빨강 · 초록 +1, 노랑 -1, 셋 다 돎

import argparse
import datetime
import hashlib
import json
import os
import sys
import time
import urllib.error
import urllib.request
import uuid

PROMPT_VERSION = 'f1-v1'

PLACARD_COLORS = {'blue': 1, 'green': 2, 'red': 3, 'yellow': 4, 'orange': 5}
PLACARD_SHAPES = {'square': 1, 'circle': 2, 'triangle': 3}
BUOY_ORDER = ['red', 'green', 'yellow']           # 월드의 탐색 부표 셋 (Stateflow cv · orbit_on 순서)
OFFICIAL_DIR = {'red': 1, 'green': 1, 'yellow': -1}
KO = {'red': '빨강', 'green': '초록', 'yellow': '노랑', 'blue': '파랑', 'orange': '주황',
      'square': '네모', 'circle': '원', 'triangle': '세모', 1: '시계', -1: '반시계'}

SYSTEM_PROMPT = """너는 자율운항 보트 미션 설정 해석기다. 사용자의 한국어 지시를 읽고 JSON 하나로만 답한다.
좌표 · 코드 · 설명 문장은 만들지 않는다.

[월드]
- 도킹 표지판 : 색 5 종(red · green · blue · orange · yellow) × 모양 3 종(triangle · circle · square). 어느 베이에 무엇이 있는지는 카메라가 정한다. 너는 원하는 표지판의 색 · 모양만 적는다.
- 탐색 부표 : red · green · yellow 셋. 공식 규칙 : red · green 은 clockwise(우현선회), yellow 는 counterclockwise(좌현선회), 셋 다 한 바퀴.

[출력 규칙]
docking.mode
- "target" : 표지판 색(또는 색+모양)을 말함. placard_color 에 영어 색 이름, placard_shape 에 영어 모양 이름(말 안 했으면 null).
- "official" : "공식 규칙대로 도킹", 또는 도킹을 전혀 말하지 않음.
- "skip" : 도킹하지 말라고 함.
orbit.mode
- "official_all" : "공식 규칙대로 세 색 모두", 또는 부표 선회를 전혀 말하지 않음. targets 는 빈 배열.
- "explicit" : 특정 색 부표를 말함. 말한 색마다 targets 에 하나씩. 같은 방향을 여러 색에 말하면 그 색마다 같은 방향.
- "none" : 부표를 돌지 말라고 함.
orbit.unlisted_color_policy (explicit 일 때) : "나머지는 공식(원래) 규칙대로" 라고 하면 "official_default", 그 밖에는 "skip" ("~만" 도 skip).
direction : 시계 · 시계 방향 · 우현 · 오른쪽으로 → "clockwise" / 반시계 · 시계 반대 · 좌현 · 왼쪽으로 → "counterclockwise" / "공식대로" → "official" / 방향을 말하지 않음 → "unspecified". 사용자가 말한 방향을 공식 규칙에 맞춰 바꾸지 말 것.
laps : 말한 바퀴 수 (한 바퀴 · 한 번 = 1). 말하지 않으면 1.
색 이름 : 빨강 → red, 초록 · 녹색 → green, 노랑 · 노란 → yellow, 파랑 → blue, 주황 → orange. 그 밖의 색은 영어 이름 그대로(예: purple). 없는 색을 지어내거나 다른 색으로 바꾸지 말 것.
한 색에 서로 다른 방향을 말했으면 targets 에 둘 다 적는다 (판정은 검증기가 함).

status
- "ok" : 위 규칙으로 정할 수 있음.
- "clarify" : 대상이 불분명함(예: "아무 부표나", "적당히"). question 에 무엇을 정해야 하는지 한국어 한 문장.
- "reject" : 미션과 상관없는 지시. question 에 이유 한국어 한 문장.
ok 이면 question 은 빈 문자열.

[예]
"초록 원형 표지판에 대고, 빨간 부표만 시계 반대 방향으로 돌아"
→ {"status":"ok","question":"","docking":{"mode":"target","placard_color":"green","placard_shape":"circle"},"orbit":{"mode":"explicit","unlisted_color_policy":"skip","targets":[{"buoy_color":"red","direction":"counterclockwise","laps":1}]}}
"도킹은 하지 말고 부표는 규칙대로"
→ {"status":"ok","question":"","docking":{"mode":"skip","placard_color":null,"placard_shape":null},"orbit":{"mode":"official_all","unlisted_color_policy":"skip","targets":[]}}
"""

SCHEMA = {
    'type': 'OBJECT',
    'properties': {
        'status': {'type': 'STRING', 'enum': ['ok', 'clarify', 'reject']},
        'question': {'type': 'STRING'},
        'docking': {
            'type': 'OBJECT',
            'properties': {
                'mode': {'type': 'STRING', 'enum': ['official', 'target', 'skip']},
                'placard_color': {'type': 'STRING', 'nullable': True},
                'placard_shape': {'type': 'STRING', 'nullable': True},
            },
            'required': ['mode', 'placard_color', 'placard_shape'],
        },
        'orbit': {
            'type': 'OBJECT',
            'properties': {
                'mode': {'type': 'STRING', 'enum': ['official_all', 'explicit', 'none']},
                'unlisted_color_policy': {'type': 'STRING', 'enum': ['skip', 'official_default']},
                'targets': {
                    'type': 'ARRAY',
                    'items': {
                        'type': 'OBJECT',
                        'properties': {
                            'buoy_color': {'type': 'STRING'},
                            'direction': {'type': 'STRING',
                                          'enum': ['clockwise', 'counterclockwise', 'official', 'unspecified']},
                            'laps': {'type': 'INTEGER'},
                        },
                        'required': ['buoy_color', 'direction', 'laps'],
                    },
                },
            },
            'required': ['mode', 'unlisted_color_policy', 'targets'],
        },
    },
    'required': ['status', 'question', 'docking', 'orbit'],
}

DEFAULT_MODEL = 'gemini-3.5-flash-lite'
RETRY_CODES = (429, 500, 503)


def call_gemini(text, model, timeout, retries=2):
    key = os.environ.get('GEMINI_API_KEY', '')
    if not key:
        raise RuntimeError('GEMINI_API_KEY 가 없음 — WSL ~/.bashrc 에 export 할 것')
    url = 'https://generativelanguage.googleapis.com/v1beta/models/%s:generateContent' % model
    body = {
        'systemInstruction': {'parts': [{'text': SYSTEM_PROMPT}]},
        'contents': [{'role': 'user', 'parts': [{'text': text}]}],
        'generationConfig': {'temperature': 0, 'responseMimeType': 'application/json',
                             'responseSchema': SCHEMA},
    }
    data = json.dumps(body).encode()
    for k in range(retries + 1):                      # 과부하(503) · 한도(429) 는 잠깐 쉬고 다시
        req = urllib.request.Request(url, data=data, method='POST',
                                     headers={'Content-Type': 'application/json', 'x-goog-api-key': key})
        try:
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                d = json.load(resp)
            return d['candidates'][0]['content']['parts'][0]['text']
        except urllib.error.HTTPError as e:
            if e.code not in RETRY_CODES or k == retries:
                raise
            time.sleep(1.5 * (k + 1))


# ── 검증 : LLM 답(dict) → Simulink 값. 규칙에 어긋나면 status 를 clarify / reject 로 ──
def _norm(s):
    return s.strip().lower() if isinstance(s, str) else s


def validate(p):
    """p = LLM 이 낸 JSON(dict). 반환 dict 의 status 가 'ok' 일 때만 적용해도 됨."""
    out = {'status': 'ok', 'messages': [], 'dock': {'mode': 'official', 'col': 0, 'shp': 0},
           'orbit_on': [1, 1, 1], 'orbit_dir': [1, 1, -1], 'profile': 'official', 'deviations': []}

    def fail(status, msg):
        if out['status'] == 'ok' or (status == 'reject' and out['status'] == 'clarify'):
            out['status'] = status
        out['messages'].append(msg)

    if not isinstance(p, dict) or not all(k in p for k in ('status', 'docking', 'orbit')):
        fail('reject', '필수 필드(status · docking · orbit)가 없음')
        return out
    if p['status'] in ('clarify', 'reject'):
        fail(p['status'], p.get('question') or 'LLM 이 지시를 확정하지 못함')
    elif p['status'] != 'ok':
        fail('reject', 'status 값이 잘못됨 : %r' % p['status'])

    # 도킹
    d = p.get('docking') or {}
    dm = d.get('mode')
    if dm == 'target':
        c, s = _norm(d.get('placard_color')), _norm(d.get('placard_shape'))
        if c in (None, '', 'null'):
            fail('clarify', '도킹 표지판의 색을 알려 주세요 (모양만으로는 고르지 않음)')
        elif c not in PLACARD_COLORS:
            fail('reject', '지원하지 않는 표지판 색 : %s (빨강 · 초록 · 파랑 · 주황 · 노랑)' % c)
        if s not in (None, '', 'null') and s not in PLACARD_SHAPES:
            fail('reject', '지원하지 않는 표지판 모양 : %s (세모 · 원 · 네모)' % s)
        if c in PLACARD_COLORS and (s in (None, '', 'null') or s in PLACARD_SHAPES):
            out['dock'] = {'mode': 'target', 'col': PLACARD_COLORS[c], 'shp': PLACARD_SHAPES.get(s, 0)}
    elif dm == 'skip':
        out['dock'] = {'mode': 'skip', 'col': 0, 'shp': 0}
        out['deviations'].append('도킹 안 함 → A4 · B3 점수 없음')
    elif dm != 'official':
        fail('reject', 'docking.mode 값이 잘못됨 : %r' % dm)

    # 부표 선회
    o = p.get('orbit') or {}
    om, pol, tg = o.get('mode'), o.get('unlisted_color_policy', 'skip'), o.get('targets') or []
    if om == 'none':
        out['orbit_on'] = [0, 0, 0]
    elif om == 'explicit':
        if not tg:
            fail('clarify', '어느 색 부표를 돌지 알려 주세요 (빨강 · 초록 · 노랑)')
        if pol not in ('skip', 'official_default'):
            fail('reject', 'unlisted_color_policy 값이 잘못됨 : %r' % pol)
        on = [1 if pol == 'official_default' else 0] * 3
        dr = [OFFICIAL_DIR[c] for c in BUOY_ORDER]
        seen = {}
        for t in tg:
            c, di, laps = _norm(t.get('buoy_color')), t.get('direction'), t.get('laps', 1)
            if c in ('blue', 'orange'):
                fail('reject', '%s 부표는 월드에 없음 (탐색 부표는 빨강 · 초록 · 노랑)' % KO[c])
                continue
            if c not in BUOY_ORDER:
                fail('reject', '지원하지 않는 부표 색 : %s (빨강 · 초록 · 노랑)' % c)
                continue
            if di == 'unspecified':
                fail('clarify', '%s 부표를 어느 방향으로 돌지 알려 주세요 (시계 · 반시계)' % KO[c])
                continue
            if di not in ('clockwise', 'counterclockwise', 'official'):
                fail('reject', '방향 값이 잘못됨 : %r' % di)
                continue
            if laps != 1:
                fail('clarify', '%s 부표 %s 바퀴 — 지금은 한 바퀴만 돌 수 있음' % (KO[c], laps))
                continue
            v = OFFICIAL_DIR[c] if di == 'official' else (1 if di == 'clockwise' else -1)
            if c in seen and seen[c] != v:
                fail('clarify', '%s 부표에 시계 · 반시계를 함께 지시함 — 하나만 골라 주세요' % KO[c])
                continue
            seen[c] = v
            i = BUOY_ORDER.index(c)
            on[i], dr[i] = 1, v
        out['orbit_on'], out['orbit_dir'] = on, dr
    elif om != 'official_all':
        fail('reject', 'orbit.mode 값이 잘못됨 : %r' % om)

    n0 = len(out['deviations'])
    for i, c in enumerate(BUOY_ORDER):
        if not out['orbit_on'][i]:
            out['deviations'].append('%s 부표 건너뜀 → A5 %s 3 점 없음' % (KO[c], KO[c]))
        elif out['orbit_dir'][i] != OFFICIAL_DIR[c]:
            out['deviations'].append('%s 부표 %s 방향 (공식 %s) → A5 %s 방향 1 점 없음'
                                     % (KO[c], KO[out['orbit_dir'][i]], KO[OFFICIAL_DIR[c]], KO[c]))
    if len(out['deviations']) > n0:
        out['deviations'].append('B2 (3 색 선회 전부) 4 점 없음')
    out['profile'] = 'custom_llm' if out['deviations'] else 'official'
    return out


def preview(v):
    """미리보기 글 (MATLAB 대화상자에 그대로 띄움)."""
    if v['status'] != 'ok':
        return '[LLM 미션 설정 — 적용 안 함]\n' + '\n'.join('- ' + m for m in v['messages'])
    L = ['[LLM 미션 설정]', '', '도킹']
    d = v['dock']
    if d['mode'] == 'target':
        cn = {b: a for a, b in PLACARD_COLORS.items()}[d['col']]
        sn = {b: a for a, b in PLACARD_SHAPES.items()}.get(d['shp'])
        L += ['- 목표 표지판 : %s %s' % (KO[cn], KO[sn] if sn else '(모양 미지정)'),
              '- 카메라(OpenCV / VLM) 후보 확인 뒤 실제 베이 선택. 후보 0 · 2 개 이상이면 멈춰 대기 (cmd.sh)']
    elif d['mode'] == 'skip':
        L += ['- 도킹 안 함']
    else:
        L += ['- 설정판 표식 그대로 (공식)']
    L += ['', '부표 선회']
    for i, c in enumerate(BUOY_ORDER):
        L.append('- %s : %s' % (KO[c], ('%s 방향 1 회' % KO[v['orbit_dir'][i]]) if v['orbit_on'][i] else '건너뜀'))
    L += ['', '모드', '- ' + ('사용자 지정 미션' if v['profile'] == 'custom_llm' else '공식 규칙과 같음')]
    if v['deviations']:
        L += ['', '주의 — 공식 규칙과 다름'] + ['- ' + s for s in v['deviations']]
    return '\n'.join(L)


def run(text, model=None, timeout=15.0, mock_raw=None, log=None):
    model = model or os.environ.get('LLM_MODEL', DEFAULT_MODEL)
    cid = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_') + uuid.uuid4().hex[:6]
    rec = {'time': datetime.datetime.now().isoformat(timespec='seconds'), 'command_id': cid,
           'text': text, 'provider': 'gemini', 'model': model, 'prompt_version': PROMPT_VERSION,
           'prompt_sha1': hashlib.sha1((SYSTEM_PROMPT + json.dumps(SCHEMA)).encode()).hexdigest()[:10],
           'mock': mock_raw is not None, 'raw': '', 'parsed': None, 'latency': 0.0}
    t0 = time.time()
    try:
        raw = mock_raw if mock_raw is not None else call_gemini(text, model, timeout)
        rec['raw'] = raw
        rec['parsed'] = json.loads(raw)
        v = validate(rec['parsed'])
    except json.JSONDecodeError as e:
        v = {'status': 'error', 'messages': ['LLM 답이 JSON 이 아님 (%s) — 적용 안 함' % e.msg]}
    except (urllib.error.URLError, TimeoutError, OSError, KeyError, IndexError, RuntimeError) as e:
        rec['raw'] = 'ERROR %s: %s' % (type(e).__name__, str(e)[:300])
        v = {'status': 'error', 'messages': ['LLM 호출 실패 (%s) — 적용 안 함' % type(e).__name__]}
    rec['latency'] = round(time.time() - t0, 2)
    v.setdefault('dock', {'mode': 'official', 'col': 0, 'shp': 0})
    v.setdefault('orbit_on', [1, 1, 1]); v.setdefault('orbit_dir', [1, 1, -1])
    v.setdefault('profile', 'official'); v.setdefault('deviations', [])
    v['ok'] = v['status'] == 'ok'
    v['preview'] = preview(v)
    rec['validation'] = v
    out = dict(v, command_id=cid, model='gemini/' + model, latency=rec['latency'], text=text)
    if log:
        os.makedirs(os.path.dirname(os.path.abspath(log)), exist_ok=True)
        with open(log, 'a', encoding='utf-8') as f:
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')
    return out


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description='자연어 지시 → 미션 설정 (F1)')
    ap.add_argument('--text')
    ap.add_argument('--in', dest='inp', help='지시가 든 UTF-8 글 파일')
    ap.add_argument('--out', help='결과 JSON 을 쓸 파일 (없으면 화면)')
    ap.add_argument('--model')
    ap.add_argument('--timeout', type=float, default=15.0)
    ap.add_argument('--mock-raw', help='[시험용] LLM 을 부르지 않고 이 파일 내용을 답으로 씀')
    ap.add_argument('--log', default=os.path.join(here, '..', '..', 'exp_runs', 'llm', 'llm_log.jsonl'))
    a = ap.parse_args()
    text = a.text if a.text is not None else open(a.inp, encoding='utf-8-sig').read()
    text = text.strip()
    if not text:
        sys.exit('지시가 비어 있음')
    mock = open(a.mock_raw, encoding='utf-8').read() if a.mock_raw else None
    r = run(text, a.model, a.timeout, mock, a.log)
    s = json.dumps(r, ensure_ascii=False, indent=1)
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as f:
            f.write(s)
    else:
        print(s)


if __name__ == '__main__':
    main()
