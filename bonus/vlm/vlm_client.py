#!/usr/bin/env python3
# vlm_client.py — 카메라 사진 한 장에서 도킹 표식을 VLM 으로 판정한다 (F2)
#
#   from vlm_client import ask_vlm
#   r = ask_vlm(bgr)       # → {'ok': True, 'placards': [{'color': 2, 'shape': 2, 'u': 312.0}, ...] (왼→오),
#                          #    'latency': 1.4, 'model': 'gemini-…', 'raw': '<모델이 낸 글 그대로>'}
#
#   회사는 환경변수로 고른다 — 나머지 코드는 이 함수의 결과만 본다
#     VLM_BACKEND = gemini (기본)          키 : GEMINI_API_KEY
#     VLM_MODEL   = 모델 이름 (기본 gemini-flash-latest)
#   키는 저장소에 넣지 않는다. WSL ~/.bashrc 에 export 해 둔다
#
#   부호 — 색 1 빨강 2 초록 3 파랑 4 노랑 5 주황 · 모양 1 삼각형 2 원형 3 네모 (Simulink 와 같음)
#   u — 표식 가운데의 가로 픽셀 (0 = 왼쪽 끝). 방위 = atan((u - cx)/fx) 로 OpenCV 와 같은 기준이 됨

import base64
import json
import os
import time
import urllib.error
import urllib.request

import cv2

COLORS = {'red': 1, 'green': 2, 'blue': 3, 'yellow': 4, 'orange': 5}
SHAPES = {'triangle': 1, 'circle': 2, 'square': 3}

PROMPT = (
    "This is a camera image from an unmanned surface vessel approaching a docking structure.\n"
    "Above the dock wall there are docking placards: white square boards, each showing ONE colored symbol.\n"
    "Find every such placard (there are usually 1 to 3). Ignore buoys, the dock walls, the water and the sky.\n"
    "For each placard report:\n"
    "  color: the symbol's color, one of red, green, blue, yellow, orange\n"
    "  shape: the symbol's shape, one of triangle, circle, square\n"
    "  box_2d: [ymin, xmin, ymax, xmax] of the whole white board, normalized to 0-1000\n"
    "List the placards from left to right. If a placard is only partly visible at the image edge, "
    "still report it if you can tell its color and shape.")

SCHEMA = {
    "type": "OBJECT",
    "properties": {
        "placards": {
            "type": "ARRAY",
            "items": {
                "type": "OBJECT",
                "properties": {
                    "color": {"type": "STRING", "enum": list(COLORS)},
                    "shape": {"type": "STRING", "enum": list(SHAPES)},
                    "box_2d": {"type": "ARRAY", "items": {"type": "INTEGER"}},
                },
                "required": ["color", "shape", "box_2d"],
            },
        }
    },
    "required": ["placards"],
}


def _gemini(png_b64, model, timeout):
    key = os.environ.get('GEMINI_API_KEY', '')
    if not key:
        raise RuntimeError('GEMINI_API_KEY 가 없음 — WSL ~/.bashrc 에 export 할 것')
    url = 'https://generativelanguage.googleapis.com/v1beta/models/%s:generateContent' % model
    body = {
        "contents": [{"parts": [{"inline_data": {"mime_type": "image/png", "data": png_b64}},
                                {"text": PROMPT}]}],
        "generationConfig": {"temperature": 0, "responseMimeType": "application/json",
                             "responseSchema": SCHEMA},
    }
    req = urllib.request.Request(url, data=json.dumps(body).encode(), method='POST',
                                 headers={'Content-Type': 'application/json', 'x-goog-api-key': key})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        d = json.load(resp)
    return d['candidates'][0]['content']['parts'][0]['text']


#  기본 모델 — 2026-12 에 이 키로 이미지 판정이 된 것. 상위 모델(3.8-flash 등)은 503(과부하)이 잦았다
BACKENDS = {'gemini': (_gemini, 'gemini-3.5-flash-lite')}
RETRY_CODES = (429, 500, 503)


def ask_vlm(bgr, backend=None, model=None, timeout=20.0, retries=2):
    backend = backend or os.environ.get('VLM_BACKEND', 'gemini')
    if backend not in BACKENDS:
        raise ValueError('VLM_BACKEND 는 %s 중 하나' % ', '.join(BACKENDS))
    fn, default_model = BACKENDS[backend]
    model = model or os.environ.get('VLM_MODEL', default_model)
    w = bgr.shape[1]
    ok, png = cv2.imencode('.png', bgr)
    t0 = time.time()
    out = {'ok': False, 'placards': [], 'latency': 0.0, 'model': '%s/%s' % (backend, model), 'raw': ''}
    b64 = base64.b64encode(png.tobytes()).decode()
    try:
        for k in range(retries + 1):                   # 과부하(503) · 한도(429) 는 잠깐 쉬고 다시
            try:
                raw = fn(b64, model, timeout)
                break
            except urllib.error.HTTPError as e:
                if e.code not in RETRY_CODES or k == retries:
                    raise
                time.sleep(1.5 * (k + 1))
        out['raw'] = raw
        items = json.loads(raw).get('placards', [])
        pl = []
        for it in items:
            c, s, b = COLORS.get(it.get('color')), SHAPES.get(it.get('shape')), it.get('box_2d', [])
            if c is None or s is None or len(b) != 4:
                continue
            pl.append({'color': c, 'shape': s, 'u': (b[1] + b[3]) / 2000.0 * w})
        out['placards'] = sorted(pl, key=lambda p: p['u'])
        out['ok'] = True
    except (urllib.error.URLError, TimeoutError, KeyError, IndexError, ValueError, RuntimeError) as e:
        out['raw'] = 'ERROR %s: %s' % (type(e).__name__, str(e)[:300])
    out['latency'] = round(time.time() - t0, 2)
    return out


if __name__ == '__main__':
    import sys
    img = cv2.imread(sys.argv[1])
    r = ask_vlm(img)
    print(json.dumps(r, ensure_ascii=False, indent=1))
