#!/usr/bin/env python3
# eval_buoy.py — 같은 부표 사진으로 OpenCV(인지 노드 규칙 그대로)와 VLM 의 탐색 부표 판정을 채점 (F2 비교표 ② 부표)
#
#   python3 bonus/vlm/eval_buoy.py            # 사진 = data_buoy/ (capture_buoy.py)
#   → results/eval_buoy_<모델>.json (사진마다 판정 · VLM 출력 그대로) · results/table_buoy_<모델>.md
#
#   미션 판정 (SearchLook 에서 차트가 받는 값과 같게)
#     OpenCV : 빨강 · 초록 · 노랑 중 가장 큰 덩어리 하나 (면적 300 px 넘음, 화면 폭 절반 넘는 것 뺌) — tp_auto_percep.Percep.buoy
#     VLM    : VLM 이 낸 부표 중 화면 가운데에 가장 가까운 것 — tp_auto_percep.vlm_buoy_call
#     둘 다 방위 |b| < 20° 일 때만 차트가 받음 (TP_auto_setup prm_f 의 부표 방위 문턱) — 밖이면 '판정 없음'
#     맞음 = 판정 색 == 목표 부표 색
#   같은 VLM 답으로 다른 규칙도 셈 (추가 호출 없음) : VLM-가장 큰 상자 (가장 가까운 부표)
#   검출 — 20 m 안의 정답 부표마다, 판정 상자 가운데가 정답 방위의 화면 위치에서 max(30 px, 상자 폭) 안이면 찾음

import json
import math
import os
import sys
import time

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ros'))
sys.path.insert(0, HERE)
import tp_percep as tp  # noqa: E402
from tp_auto_percep import BUOY  # noqa: E402
from vlm_client import ask_vlm_buoy, BUOY_PROMPT  # noqa: E402

FX, CX = 381.4, 320.0
BTH = 20.0
NAME = {0: '없음', 1: '빨강', 2: '초록', 4: '노랑'}


def u_of(b):
    return CX + FX * math.tan(math.radians(b))


def brg(u):
    return math.degrees(math.atan2(u - CX, FX))


def cv_dets(bgr):
    """OpenCV — 색마다 덩어리 전부 (검출 채점용) 와 미션 규칙 판정"""
    dets, best = [], None
    for col, code in BUOY.items():
        for b in tp.find_blobs(bgr, col, 300, top=6):
            if b['w'] > 0.5 * bgr.shape[1]:
                continue
            dets.append({'color': code, 'u': float(b['u']), 'w': float(b['w']), 'area': float(b['면적'])})
    for d in dets:
        if best is None or d['area'] > best['area']:
            best = d
    return dets, best


def decide(d):
    if d is None:
        return 0, None
    b = brg(d['u'])
    return (d['color'] if abs(b) < BTH else 0), round(b, 1)


def detect_score(truth, dets):
    found = col = 0
    n = 0
    used = set()
    for t in truth:
        if t['range'] > 20.0:
            continue
        n += 1
        tu = u_of(t['bearing'])
        bi, bd = None, 1e9
        for i, d in enumerate(dets):
            tol = max(30.0, d.get('w', 0.0))
            if i not in used and abs(d['u'] - tu) < tol and abs(d['u'] - tu) < bd:
                bi, bd = i, abs(d['u'] - tu)
        if bi is not None:
            used.add(bi);  found += 1;  col += dets[bi]['color'] == t['color']
    return n, found, col, len(dets) - len(used)


def main():
    lab = json.load(open(os.path.join(HERE, 'data_buoy', 'labels.json'), encoding='utf-8'))
    frames = []
    model = ''
    for k, f in enumerate(lab['frames'], 1):
        bgr = cv2.imread(os.path.join(HERE, 'data_buoy', f['file']))
        cd, cb = cv_dets(bgr)
        r = ask_vlm_buoy(bgr)
        model = r['model']
        vd = r['buoys']
        vc = min(vd, key=lambda q: abs(q['u'] - CX)) if vd else None
        vl = max(vd, key=lambda q: q['w']) if vd else None
        row = {'file': f['file'], 'target': f['target'], 'target_color': f['target_color'], 'dist': f['dist'],
               'az': f['az'], 'off_cmd': f['off_cmd'], 'target_bearing': f['target_bearing'],
               'cv': decide(cb), 'vlm_center': decide(vc), 'vlm_largest': decide(vl),
               'cv_det': detect_score(f['buoys'], cd), 'vlm_det': detect_score(f['buoys'], vd),
               'vlm_ok': r['ok'], 'latency': r['latency'], 'vlm_raw': r['raw'], 'vlm_buoys': vd,
               'n_truth': len(f['buoys'])}
        frames.append(row)
        print('[%3d/%d] %s 목표 %s %+5.1f° | OpenCV %s · VLM가운데 %s · VLM큰것 %s | %.1fs'
              % (k, len(lab['frames']), f['file'], NAME[f['target_color']], f['target_bearing'],
                 NAME[row['cv'][0]], NAME[row['vlm_center'][0]], NAME[row['vlm_largest'][0]], r['latency']))
        time.sleep(0.3)
    tag = model.replace('/', '_')
    os.makedirs(os.path.join(HERE, 'results'), exist_ok=True)
    json.dump({'prompt': BUOY_PROMPT, 'frames': frames},
              open(os.path.join(HERE, 'results', 'eval_buoy_%s.json' % tag), 'w', encoding='utf-8'),
              ensure_ascii=False, indent=1)
    print('저장 — results/eval_buoy_%s.json' % tag)


if __name__ == '__main__':
    main()
