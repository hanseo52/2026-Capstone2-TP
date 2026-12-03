#!/usr/bin/env python3
# capture_buoy.py — 탐색 부표 데이터셋 (F2 VLM 비교표 ② 부표). 가제보가 떠 있어야 함 (배는 풀지 않음)
#
#   python3 bonus/vlm/capture_buoy.py
#   → bonus/vlm/data_buoy/<이름>.png  +  labels.json
#
#   세 탐색 부표마다 : 다가오는 방향 4 (부표에서 본 배의 방위 0 · 90 · 180 · 270°) × 거리 6 · 10 · 14 m
#                      × 화면 속 부표 방위 0 · ±20 · ±35° (+ 는 화면 오른쪽) = 부표당 60 장 (월드 밖 · 다른 부표에 너무 가까운 자리는 뺌)
#   정답 = 찍는 순간의 실제 자세로 계산한, 화면에 든 빨강 · 초록 · 노랑 부표 전부 (탐색 부표 · 게이트 부표 · 장애물 게이트 부표)
#          그중 '목표' = 이 사진에서 배가 바라보려던 탐색 부표

import json
import math
import os
import sys

import cv2
import rclpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from capture import set_pose, Grab, HALF_FOV  # noqa: E402

OUT = os.path.join(HERE, 'data_buoy')
GEOM = os.path.join(HERE, '..', '..', 'tools', 'exp', 'world_geom.json')
SEARCH = {'search_red': 1, 'search_green': 2, 'search_yellow': 4}
COLOR_OF = lambda name: 1 if name.endswith('red') else (2 if name.endswith('green') else (4 if name.endswith('yellow') else 0))
AZ = [0.0, 90.0, 180.0, 270.0]
DIST = [6.0, 10.0, 14.0]
OFF = [0.0, -20.0, 20.0, -35.0, 35.0]


def buoys():
    J = json.load(open(GEOM, encoding='utf-8'))
    out = []
    for o in J['objects']:
        c = COLOR_OF(o['model'])
        if o['type'] == 'circle' and c and o['model'] != 'wp1_buoy':
            out.append({'name': o['model'], 'color': c, 'n': o['n'], 'e': o['e'], 'r': o['r']})
    return out


def truth(B, n, e, psi):
    seen = []
    for b in B:
        dn, de = b['n'] - n, b['e'] - e
        brg = (math.degrees(math.atan2(de, dn)) - psi + 180.0) % 360.0 - 180.0
        rng = math.hypot(dn, de)
        if abs(brg) < HALF_FOV - 1.0 and rng < 45.0:
            seen.append({'name': b['name'], 'color': b['color'], 'bearing': round(brg, 1), 'range': round(rng, 1)})
    return sorted(seen, key=lambda t: t['bearing'])


def main():
    os.makedirs(OUT, exist_ok=True)
    B = buoys()
    S = {b['name']: b for b in B if b['name'] in SEARCH}
    plan = []
    for name in SEARCH:
        b = S[name]
        for az in AZ:
            for d in DIST:
                n = b['n'] + d * math.cos(math.radians(az))
                e = b['e'] + d * math.sin(math.radians(az))
                if n > 36.0 or n < -6.0 or e > -20.0 or e < -66.0:
                    continue                                       # 도크 · 기슭 · 게이트 줄에서 멀리
                if any(math.hypot(o['n'] - n, o['e'] - e) < 4.0 for o in B):
                    continue                                       # 다른 부표 바로 옆은 뺌
                to_b = math.degrees(math.atan2(b['e'] - e, b['n'] - n))
                for off in OFF:
                    plan.append((name, az, d, off, n, e, (to_b - off + 180.0) % 360.0 - 180.0))
    rclpy.init()
    g = Grab()
    labels = []
    for k, (name, az, d, off, n, e, psi) in enumerate(plan, 1):
        tag = '%s_a%03d_d%02d_o%+03d' % (name.replace('search_', ''), int(az), int(d), int(off))
        if not set_pose(e, n, psi):
            print('[%3d/%d] %s set_pose 실패' % (k, len(plan), tag))
            continue
        g.spin_for(2.0)
        img, pose = g.settled(n, e, psi)
        if img is None:
            print('[%3d/%d] %s 자리에 안 옴 (자세 %s)' % (k, len(plan), tag, pose))
            continue
        cv2.imwrite(os.path.join(OUT, tag + '.png'), img)
        an, ae, ap = pose
        t = truth(B, an, ae, ap)
        tb = S[name]
        tbrg = (math.degrees(math.atan2(tb['e'] - ae, tb['n'] - an)) - ap + 180.0) % 360.0 - 180.0
        labels.append({'file': tag + '.png', 'target': name, 'target_color': SEARCH[name], 'az': az, 'dist': d,
                       'off_cmd': off, 'target_bearing': round(tbrg, 1), 'north': round(an, 2), 'east': round(ae, 2),
                       'psi': round(ap, 1), 'buoys': t})
        print('[%3d/%d] %s 목표 방위 %+.1f° · 화면 부표 %d 개' % (k, len(plan), tag, tbrg, len(t)))
    json.dump({'codes': '1 빨강 2 초록 4 노랑', 'frames': labels},
              open(os.path.join(OUT, 'labels.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    print('저장 %d 장 → %s' % (len(labels), OUT))
    set_pose(0.0, -32.0, 0.0)
    g.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
