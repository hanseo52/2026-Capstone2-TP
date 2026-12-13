#!/usr/bin/env python3
# rule_parser.py — LLM 을 쓰지 않는 비교 기준 : 키워드 규칙으로 자연어 지시를 읽는다 (가산 F1 비교표용)
#
#   python3 rule_parser.py --text "노란 부표만 반시계로 돌아"
#
#   LLM 과 똑같은 JSON 꼴(llm_mission.SCHEMA)을 내고, 검증도 llm_mission.validate() 를 같이 쓴다.
#   → 비교되는 것은 "지시를 읽는 부분" 하나뿐 (LLM 대 키워드 규칙)
#
#   규칙 (LLM 프롬프트에 준 낱말 목록 + 흔한 동의어)
#     1. 문장을 쉼표 · 마침표 · "~고 " 에서 자름
#     2. 도킹 · 표지판 · 표식 · 베이 · 정박 이 든 조각 = 도킹 조각 (색 · 모양 · 건너뜀 · 공식)
#     3. 그 밖의 조각 = 부표 조각 — 조각 안의 색마다 그 조각의 방향 · 바퀴 수
#     4. "나머지 … 공식 · 규칙 · 원래" = 말 안 한 색은 공식대로 · "돌지 마" = 선회 없음
#     5. "아무 · 적당히 · 알아서" = 재질문 · 미션 낱말이 하나도 없으면 거부

import argparse
import json
import re

COLORS = [  # (낱말, 영어) — 앞에 있는 것부터 찾음
    ('빨강', 'red'), ('빨간', 'red'), ('붉은', 'red'), ('레드', 'red'),
    ('초록', 'green'), ('녹색', 'green'), ('그린', 'green'),
    ('노랑', 'yellow'), ('노란', 'yellow'), ('옐로', 'yellow'),
    ('파랑', 'blue'), ('파란', 'blue'), ('블루', 'blue'),
    ('주황', 'orange'), ('오렌지', 'orange'),
    ('보라', 'purple'), ('검정', 'black'), ('검은', 'black'), ('흰', 'white'), ('하얀', 'white'),
    ('분홍', 'pink'), ('핑크', 'pink'), ('회색', 'gray'),
]
SHAPES = [('네모', 'square'), ('사각', 'square'), ('동그라미', 'circle'), ('원형', 'circle'), ('둥근', 'circle'),
          ('세모', 'triangle'), ('삼각', 'triangle')]
DOCK_WORDS = ('도킹', '표지판', '표식', '베이', '정박')
SKIP_WORDS = ('건너뛰', '생략', '하지 말', '하지마', '안 해', '안해')
CCW_WORDS = ('반시계', '시계 반대', '시계반대', '좌현', '왼쪽', '좌선회')
CW_WORDS = ('시계', '우현', '오른쪽', '우선회')
OFFICIAL_WORDS = ('공식', '규칙', '원래')
NO_ORBIT_WORDS = ('돌지 마', '돌지 말', '돌지마', '선회하지 마', '선회하지 말')
VAGUE_WORDS = ('아무', '적당히', '알아서')
MISSION_WORDS = DOCK_WORDS + ('부표', '돌', '선회', '회전')
LAPS = {'두': 2, '세': 3, '네': 4, '2': 2, '3': 3, '4': 4}


def _colors(seg):
    """조각 안의 색을 나온 순서대로 (같은 색은 한 번)."""
    hits = []
    for w, c in COLORS:
        for m in re.finditer(w, seg):
            hits.append((m.start(), c))
    out = []
    for _, c in sorted(hits):
        if c not in out:
            out.append(c)
    return out


def _has(seg, words):
    return any(w in seg for w in words)


def parse(text):
    """지시 → llm_mission.SCHEMA 꼴 dict (LLM 이 내는 것과 같은 꼴)."""
    out = {'status': 'ok', 'question': '',
           'docking': {'mode': 'official', 'placard_color': None, 'placard_shape': None},
           'orbit': {'mode': 'official_all', 'unlisted_color_policy': 'skip', 'targets': []}}
    if not _has(text, MISSION_WORDS):
        out['status'], out['question'] = 'reject', '미션 낱말(도킹 · 부표 · 선회)이 없음'
        return out
    if _has(text, VAGUE_WORDS):
        out['status'], out['question'] = 'clarify', '대상이 불분명함'
        return out

    segs = [s.strip() for s in re.split(r'[,.!?;]|(?<=[가-힣])고\s+', text) if s.strip()]
    dock_done = False
    targets, policy, orbit_none = [], 'skip', False
    for seg in segs:
        if _has(seg, DOCK_WORDS):
            if dock_done:
                continue
            dock_done = True
            if _has(seg, SKIP_WORDS):
                out['docking']['mode'] = 'skip'
                continue
            cs = _colors(seg)
            if cs:
                shp = next((s for w, s in SHAPES if w in seg), None)
                if shp is None and re.search(r'원\s*(표지판|표식|모양)', seg):
                    shp = 'circle'
                out['docking'] = {'mode': 'target', 'placard_color': cs[0], 'placard_shape': shp}
            continue
        # 부표 조각
        if _has(seg, NO_ORBIT_WORDS):
            orbit_none = True
            continue
        if '나머지' in seg and _has(seg, OFFICIAL_WORDS):
            policy = 'official_default'
        cs = [c for c in _colors(seg)] if '나머지' not in seg else []
        if not cs:
            continue
        if _has(seg, CCW_WORDS):
            d = 'counterclockwise'
        elif _has(seg, CW_WORDS):
            d = 'clockwise'
        elif _has(seg, OFFICIAL_WORDS):
            d = 'official'
        else:
            d = 'unspecified'
        m = re.search(r'(두|세|네|2|3|4)\s*(바퀴|번|회)', seg)
        laps = LAPS[m.group(1)] if m else 1
        for c in cs:
            targets.append({'buoy_color': c, 'direction': d, 'laps': laps})

    if orbit_none:
        out['orbit'] = {'mode': 'none', 'unlisted_color_policy': 'skip', 'targets': []}
    elif targets:
        out['orbit'] = {'mode': 'explicit', 'unlisted_color_policy': policy, 'targets': targets}
    return out


def main():
    ap = argparse.ArgumentParser(description='키워드 규칙 해석기 (LLM 비교 기준)')
    ap.add_argument('--text', required=True)
    a = ap.parse_args()
    from llm_mission import validate
    p = parse(a.text)
    print(json.dumps({'raw': p, 'validation': validate(p)}, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
