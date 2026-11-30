#!/usr/bin/env python3
# eval_placard.py — 같은 사진으로 OpenCV(인지 노드 그대로)와 VLM 의 표식 판정을 채점한다 (F2 비교표 ①)
#
#   python3 bonus/vlm/eval_placard.py                 # VLM 은 VLM_BACKEND · VLM_MODEL 환경변수 (기본 gemini)
#   python3 bonus/vlm/eval_placard.py --cv-only       # OpenCV 만 (키 없이)
#   → bonus/vlm/results/eval_<모델>.json (사진마다 판정 · 프롬프트 출력 그대로)
#     bonus/vlm/results/table_<모델>.md  (비교표)
#
#   정답 — capture.py 가 찍은 순간의 실제 자세로 계산한 '화면에 든 표식' (data/labels.json)
#   짝짓기 — 정답 표식의 방위를 화면 가로 픽셀로 바꿔, 판정 중 가장 가까운 것(40 px 안)과 짝
#   베이 선택 — 지정 표식이 그 정답 표식일 때, 같은 [색 모양] 판정이 '그 자리 하나뿐'이면 맞음
#              (Simulink pickBay 가 하는 일과 같음 — 다른 자리에 같은 판정이 있으면 헷갈린 것으로 봄)

import argparse
import json
import math
import os
import sys

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ros'))
sys.path.insert(0, HERE)
from tp_auto_percep import placards_cv  # noqa: E402
from vlm_client import ask_vlm, PROMPT  # noqa: E402

FX, CX, CY = 381.4, 320.0, 180.0       # 카메라 640x360, HFOV 80°
MATCH_PX = 40.0
CNAME = {1: '빨강', 2: '초록', 3: '파랑', 4: '노랑', 5: '주황'}
SNAME = {0: '모름', 1: '삼각', 2: '원', 3: '네모'}


def u_of(bearing_deg):
    return CX + FX * math.tan(math.radians(bearing_deg))


def score(truth, dets):
    """truth [{color shape bearing range}], dets [{color shape u}] → 정답 표식마다 결과"""
    used, rows = set(), []
    for t in truth:
        tu = u_of(t['bearing'])
        best, bd = None, MATCH_PX
        for i, d in enumerate(dets):
            if i not in used and abs(d['u'] - tu) < bd:
                best, bd = i, abs(d['u'] - tu)
        if best is None:
            rows.append({'found': False, 'color': False, 'shape': False, 'pick': False, 'range': t['range']})
            continue
        used.add(best)
        d = dets[best]
        same = [j for j, o in enumerate(dets) if o['color'] == t['color'] and o['shape'] == t['shape']]
        rows.append({'found': True, 'color': d['color'] == t['color'], 'shape': d['shape'] == t['shape'],
                     'pick': same == [best], 'range': t['range'],
                     'got': [d['color'], d['shape']], 'want': [t['color'], t['shape']]})
    return rows, len(dets) - len(used)


def summarize(rows_all, extra, n_frames, frame_ok, lat=None):
    n = len(rows_all)
    f = sum(r['found'] for r in rows_all)
    s = {'표식 수': n,
         '검출': '%d/%d (%.0f%%)' % (f, n, 100.0 * f / n),
         '색 맞음': '%d/%d (%.0f%%)' % (sum(r['color'] for r in rows_all), n, 100.0 * sum(r['color'] for r in rows_all) / n),
         '모양 맞음': '%d/%d (%.0f%%)' % (sum(r['shape'] for r in rows_all), n, 100.0 * sum(r['shape'] for r in rows_all) / n),
         '베이 선택 맞음': '%d/%d (%.0f%%)' % (sum(r['pick'] for r in rows_all), n, 100.0 * sum(r['pick'] for r in rows_all) / n),
         '헛검출': extra,
         '사진 전부 맞음': '%d/%d' % (frame_ok, n_frames)}
    if lat:
        s['지연 평균/최대 [s]'] = '%.2f / %.2f' % (sum(lat) / len(lat), max(lat))
    return s


def by_range(rows_all):
    bins = [(0, 14), (14, 16), (16, 18), (18, 99)]
    out = []
    for lo, hi in bins:
        rs = [r for r in rows_all if lo <= r['range'] < hi]
        if rs:
            out.append(('%g~%g m' % (lo, hi) if hi < 99 else '%g m 넘음' % lo, len(rs),
                        100.0 * sum(r['shape'] for r in rs) / len(rs),
                        100.0 * sum(r['pick'] for r in rs) / len(rs)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cv-only', action='store_true')
    a = ap.parse_args()
    lab = json.load(open(os.path.join(HERE, 'data', 'labels.json'), encoding='utf-8'))
    os.makedirs(os.path.join(HERE, 'results'), exist_ok=True)
    res = {'cv': {'rows': [], 'extra': 0, 'ok': 0}, 'vlm': {'rows': [], 'extra': 0, 'ok': 0, 'lat': [], 'fail': 0}}
    frames = []
    model = None
    for k, fr in enumerate(lab['frames']):
        img = cv2.imread(os.path.join(HERE, 'data', fr['file']))
        truth = fr['placards']
        cv = [{'color': c, 'shape': s, 'u': u} for _, c, s, _, u in placards_cv(img, FX, CX, CY)]
        r_cv, x_cv = score(truth, cv)
        res['cv']['rows'] += r_cv
        res['cv']['extra'] += x_cv
        res['cv']['ok'] += all(r['color'] and r['shape'] for r in r_cv) and x_cv == 0
        rec = {'file': fr['file'], 'pose': [fr['north'], fr['east'], fr['psi']], 'truth': truth,
               'cv': cv, 'cv_score': r_cv}
        line = '[%2d/%d] %-22s 정답 %s | CV %s' % (
            k + 1, len(lab['frames']), fr['file'][:-4],
            ' '.join(CNAME[t['color']] + SNAME[t['shape']] for t in truth),
            ' '.join(CNAME[d['color']] + SNAME[d['shape']] for d in sorted(cv, key=lambda d: d['u'])))
        if not a.cv_only:
            v = ask_vlm(img)
            model = v['model']
            rec['vlm'] = v
            if v['ok']:
                r_v, x_v = score(truth, v['placards'])
                res['vlm']['lat'].append(v['latency'])
            else:
                r_v, x_v = score(truth, [])
                res['vlm']['fail'] += 1
            res['vlm']['rows'] += r_v
            res['vlm']['extra'] += x_v
            res['vlm']['ok'] += v['ok'] and all(r['color'] and r['shape'] for r in r_v) and x_v == 0
            rec['vlm_score'] = r_v
            line += ' | VLM %s (%.1fs)' % (' '.join(CNAME[d['color']] + SNAME[d['shape']] for d in v['placards'])
                                          if v['ok'] else '실패', v['latency'])
        print(line, flush=True)
        frames.append(rec)

    nf = len(lab['frames'])
    tag = (model or 'cv-only').replace('/', '_')
    S = {'OpenCV (규칙 기반)': summarize(res['cv']['rows'], res['cv']['extra'], nf, res['cv']['ok'])}
    if not a.cv_only:
        S['VLM ' + model] = summarize(res['vlm']['rows'], res['vlm']['extra'], nf, res['vlm']['ok'], res['vlm']['lat'])
        S['VLM ' + model]['호출 실패'] = res['vlm']['fail']
    keys = list(next(iter(S.values())).keys())
    for v in S.values():
        keys += [k for k in v if k not in keys]
    md = ['# 도킹 표식 판정 — OpenCV 대 VLM (사진 %d 장, 기본 월드)' % nf, '',
          '| 항목 | ' + ' | '.join(S) + ' |', '|---|' + '---|' * len(S)]
    for kk in keys:
        md.append('| %s | %s |' % (kk, ' | '.join(str(v.get(kk, '')) for v in S.values())))
    md += ['', '## 거리별 — 모양 맞음 · 베이 선택 맞음 [%]', '',
           '| 거리 | 표식 수 | ' + ' | '.join('%s 모양 | %s 베이' % (n.split()[0], n.split()[0]) for n in S) + ' |',
           '|---|---|' + '---|---|' * len(S)]
    br = {n: by_range(res['cv' if n.startswith('OpenCV') else 'vlm']['rows']) for n in S}
    first = next(iter(br.values()))
    for i, (lbl, cnt, _, _) in enumerate(first):
        md.append('| %s | %d | %s |' % (lbl, cnt, ' | '.join('%.0f | %.0f' % (br[n][i][2], br[n][i][3]) for n in S)))
    md += ['', '프롬프트 (VLM 에 사진과 함께 보낸 글 그대로):', '', '```', PROMPT, '```']
    open(os.path.join(HERE, 'results', 'table_%s.md' % tag), 'w', encoding='utf-8').write('\n'.join(md) + '\n')
    json.dump({'summary': S, 'frames': frames}, open(os.path.join(HERE, 'results', 'eval_%s.json' % tag), 'w',
              encoding='utf-8'), ensure_ascii=False, indent=1)
    print('\n'.join(md[:len(keys) + 4 + 4 + len(first)]))


if __name__ == '__main__':
    main()
