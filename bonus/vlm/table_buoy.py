#!/usr/bin/env python3
# table_buoy.py — eval_buoy.py 결과(JSON)로 비교표를 만듦 (VLM 을 다시 부르지 않음)
#   python3 bonus/vlm/table_buoy.py results/eval_buoy_<모델>.json  → results/table_buoy_<모델>.md
import json
import os
import sys
from collections import defaultdict

NAME = {1: '빨강', 2: '초록', 4: '노랑'}
RULES = [('cv', 'OpenCV (가장 큰 덩어리)'), ('vlm_center', 'VLM — 미션 규칙 (가운데에 가까운 것)'),
         ('vlm_largest', 'VLM — 가장 큰 상자 (가까운 것, 다른 규칙)')]


def pct(a, b):
    return '%d/%d (%d%%)' % (a, b, round(100.0 * a / b)) if b else '—'


def acc(rows, key):
    ok = sum(r[key][0] == r['target_color'] for r in rows)
    wrong = sum(r[key][0] not in (0, r['target_color']) for r in rows)
    none = sum(r[key][0] == 0 for r in rows)
    return ok, wrong, none


def main(src):
    D = json.load(open(src, encoding='utf-8'));  F = D['frames']
    inb = [r for r in F if abs(r['target_bearing']) < 20.0]          # 목표가 문턱 안 — 맞게 판정해야 하는 사진
    md = ['# 탐색 부표 판정 — OpenCV 대 VLM (사진 %d 장, 같은 사진)' % len(F), '',
          '판정 규칙은 미션과 같음 — 하나 골라 방위 |b| < 20° 일 때만 받아들임. "맞음" = 고른 색이 목표 부표 색', '',
          '## 1. 미션 판정 정확도', '',
          '| 규칙 | 목표가 ±20° 안 (%d 장) — 맞음 · 다른 색 · 판정 없음 | 목표가 ±35° (%d 장) — 맞음 · 다른 색 |' % (
              len(inb), len(F) - len(inb)), '|---|---|---|']
    out = [r for r in F if abs(r['target_bearing']) >= 20.0]
    for k, nm in RULES:
        a = acc(inb, k);  b = acc(out, k)
        md.append('| %s | %s · %d · %d | %d · %d |' % (nm, pct(a[0], len(inb)), a[1], a[2], b[0], b[1]))
    md += ['', '±35° 사진은 목표가 문턱 밖이라 미션은 "판정 없음" 이 정상. 여기서 **다른 색** 을 고르면 다른 부표로 잘못 판정한 것 (노랑 실패와 같은 꼴)', '',
           '## 2. 목표 색 · 화면 속 방위별 — 맞음 / 다른 색 (미션 규칙)', '',
           '| 목표 | 방위 | 장 | OpenCV | VLM 가운데 | VLM 큰 것 |', '|---|---|---|---|---|---|']
    G = defaultdict(list)
    for r in F:
        G[(r['target_color'], int(r['off_cmd']))].append(r)
    for (c, o) in sorted(G):
        rs = G[(c, o)]
        cells = []
        for k, _ in RULES:
            a = acc(rs, k);  cells.append('%d / %d' % (a[0], a[1]))
        md.append('| %s | %+d° | %d | %s |' % (NAME[c], o, len(rs), ' | '.join(cells)))
    md += ['', '## 3. 거리별 (목표 ±20° 안) — 맞음', '', '| 거리 | 장 | OpenCV | VLM 가운데 | VLM 큰 것 |', '|---|---|---|---|---|']
    for d in sorted({r['dist'] for r in inb}):
        rs = [r for r in inb if r['dist'] == d]
        md.append('| %d m | %d | %s |' % (d, len(rs), ' | '.join(pct(acc(rs, k)[0], len(rs)) for k, _ in RULES)))
    c0 = [r for r in F if int(r['off_cmd']) == 0]
    md += ['', '## 4. 목표가 화면 가운데 (0°, %d 장) — 미션에서 배가 부표를 겨눈 뒤의 상황' % len(c0), '',
           '| 규칙 | 맞음 | 다른 색 | 판정 없음 |', '|---|---|---|---|']
    for k, nm in RULES:
        a = acc(c0, k);  md.append('| %s | %s | %d | %d |' % (nm, pct(a[0], len(c0)), a[1], a[2]))
    #  검출 — 20 m 안 정답 부표를 찾았는가 · 헛검출 = 어느 정답 부표(거리 무관)와도 짝이 안 되는 판정
    L = {f['file']: f for f in json.load(open(os.path.join(os.path.dirname(src), '..', 'data_buoy', 'labels.json'),
                                               encoding='utf-8'))['frames']}
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(src))))
    from eval_buoy import cv_dets, u_of  # noqa: E402
    import cv2  # noqa: E402

    def det(truth, dets):
        n = f = c = 0;  used = set()
        for t in sorted(truth, key=lambda q: q['range']):
            tu = u_of(t['bearing']);  bi, bd = None, 1e9
            for i, d in enumerate(dets):
                tol = max(30.0, d.get('w', 0.0))
                if i not in used and abs(d['u'] - tu) < tol and abs(d['u'] - tu) < bd:
                    bi, bd = i, abs(d['u'] - tu)
            if bi is not None:
                used.add(bi)
            if t['range'] <= 20.0:
                n += 1
                if bi is not None:
                    f += 1;  c += dets[bi]['color'] == t['color']
        return n, f, c, len(dets) - len(used)
    tot = {'OpenCV': [0, 0, 0, 0], 'VLM': [0, 0, 0, 0]}
    for r in F:
        t = L[r['file']]['buoys']
        img = cv2.imread(os.path.join(os.path.dirname(src), '..', 'data_buoy', r['file']))
        for nm, d in (('OpenCV', cv_dets(img)[0]), ('VLM', r['vlm_buoys'])):
            tot[nm] = [a + b for a, b in zip(tot[nm], det(t, d))]
    md += ['', '## 5. 검출 (20 m 안 정답 부표마다) · 헛검출 = 어떤 실제 부표와도 짝이 안 되는 것', '',
           '| | 정답 부표 | 찾음 | 색 맞음 | 헛검출 |', '|---|---|---|---|---|']
    for nm in ('OpenCV', 'VLM'):
        n, f, c, fp = tot[nm]
        md.append('| %s | %d | %s | %s | %d |' % (nm, n, pct(f, n), pct(c, n), fp))
    lat = [r['latency'] for r in F if r['vlm_ok']]
    md += ['', '## 6. VLM 호출', '', '| 호출 | 실패 | 지연 평균 · 최대 [s] |', '|---|---|---|',
           '| %d | %d | %.2f · %.2f |' % (len(F), sum(not r['vlm_ok'] for r in F), sum(lat) / max(len(lat), 1), max(lat or [0])), '',
           '프롬프트 (사진과 함께 보낸 글 그대로):', '', '```', D['prompt'], '```']
    dst = src.replace('eval_buoy_', 'table_buoy_').replace('.json', '.md')
    open(dst, 'w', encoding='utf-8').write('\n'.join(md) + '\n')
    print('\n'.join(md[:40]))
    print('→', dst)


if __name__ == '__main__':
    main(sys.argv[1])
