#!/usr/bin/env python3
# tp_auto_percep.py — 텀프로젝트 자율주행의 인지 노드 (WSL 에서 돈다)
#
#   bash run_percep.sh            # ROS 를 소스하고 이 파일을 띄운다
#
#   하는 일 — **인지만** 한다. 지령(선수각·속도·추력)은 내지 않는다 (요구조건 4-C2)
#     카메라 → /tp/placard   표식 [n, (색 모양 방위deg) x 6]       19 칸
#              /tp/buoy      가장 큰 탐색 부표 [색 방위deg 면적]     3 칸
#     라이다 → /tp/ranges    선체 중심 기준 5° 간격 72 방향 최근접 거리 [m]
#                            1 번 칸이 -180°, 우현이 + (Simulink Guidance 의 VFH 가 읽음)
#              /tp/dock      도크 벽까지 [가운데 맞춤 가능, 앞, 뒤, 우현, 좌현] [m] (dock_measure)
#   부호 — 표식 : 색 1 파랑 2 초록 3 빨강 4 노랑 5 주황 · 모양 1 네모 2 원형 3 삼각형 0 모름
#          (파랑 네모 = 1 1 · 초록 원 = 2 2 · 빨강 세모 = 3 3 — 월드의 서 · 가운데 · 동 베이)
#          탐색 부표 : 색 1 빨강 2 초록 4 노랑 (Stateflow SearchLook 이 쓰는 값, 표식과 따로)
#
#   색·모양 판정은 같은 폴더의 tp_percep.py (제공 예제 공용부를 복사해 둔 것)
#   (HSV 문턱 · 덩어리 · 꼭짓점 수로 모양). 여기서 더한 것
#     표식  수평선 위(카메라보다 높음)의 덩어리만 — 표식 판은 높이 3.0 m, 카메라는 1.6 m.
#           게이트·탐색 부표(1.5 m 아래)와 도크 벽(2.0 m)을 이것으로 거른다
#     라이다 수면 위 0.6 ~ 3.3 m 의 점만 (수면 반사·경계 로프 0.3 m 를 뺌), 자기 배 상자를 뺌

import math
import os
import sys

import numpy as np
import json
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, Imu
from sensor_msgs_py import point_cloud2 as pc2
from cv_bridge import CvBridge
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'bonus', 'vlm'))
import tp_percep as tp  # noqa: E402

#  VLM (가산 F2) — Simulink 가 /tp/percep_mode > 0 을 보내고, 상태가 DockLook(/tp/sf_mode = 5) 일 때만 부른다
#  결과는 /tp/placard_vlm — /tp/placard 와 같은 19 칸 [n, (색 모양 방위deg) x 6]
#  부를 때마다 프롬프트 출력(모델이 낸 글 그대로)을 VLM_LOG 에 한 줄씩 남긴다 (요구조건 F 의 로그)
VLM_STATE = 5         # DockLook
VLM_PERIOD = 3.0      # 같은 상태에서 다시 부르기까지 최소 간격 [s] — 한 번에 하나만 돎
VLM_LOG = '/tmp/tp_vlm_log.jsonl'
#  탐색 부표 VLM — 상태가 SearchLook(12) 일 때. 부표마다(상태에 들어올 때마다) 새로 물음
#    촬영 시점 : 배가 부표 쪽으로 다 돈 뒤 — 상태에 들어오고 BUOY_MIN_S 초가 지났고, IMU 선회율이 BUOY_CALM_RATE °/s 아래로
#                BUOY_CALM_S 초 이어질 때 그 순간의 사진을 보냄 (IMU 가 안 들어오면 들어오고 BUOY_CALM_FALLBACK 초 뒤)
#                — 들어오자마자 찍으면 배가 아직 돌고 있어 목표 부표가 화면 옆에 있고, 가운데에 가까운 다른 부표를 고름 (12-03 노랑 실패)
#    percep_mode 1 : VLM 답이 오면 /tp/buoy 를 VLM 색으로 냄. 답이 오기 전 VLM_BUOY_WAIT 초는 /tp/buoy = 없음(0) — 차트가 기다림
#                    그 뒤에도 답이 없으면 OpenCV 로 (차트 SearchLook 은 10 초면 넘어감)
#    percep_mode 2 : VLM 답이 있으면 VLM, 없으면 OpenCV (기다리지 않음)
VLM_BUOY_STATE = 12   # SearchLook
VLM_BUOY_WAIT = 9.0
BUOY_MIN_S = 1.0
BUOY_CALM_RATE = 3.0  # [deg/s]
BUOY_CALM_S = 0.5
BUOY_CALM_FALLBACK = 3.0
IMU_TOPIC = '/wamv/sensors/imu/imu/data'
#  도킹 표식 VLM 촬영 시점 — DockLook 에 들어오고 DOCK_MIN_S 초 뒤, 선수가 북쪽 ±DOCK_FACE_DEG 안이고 선회율이 잦아든 사진만 보냄
#    (들어오자마자 찍으면 배가 아직 북쪽을 다 보지 않아 서쪽 표식 하나만 보이고, 그 한 장(= vlm_weight 표)으로 판정이 끝남 — 12-03 ③ 도킹 오선택)
#    IMU 자세가 안 들어오면 들어오고 BUOY_CALM_FALLBACK 초 뒤
DOCK_MIN_S = 1.0
DOCK_FACE_DEG = 10.0

CODE = {'파랑': 1, '초록': 2, '빨강': 3, '노랑': 4, '주황': 5}      # 표식 색
SHAPE = {'네모': 1, '원형': 2, '삼각형': 3}                         # 표식 모양
BUOY = {'빨강': 1, '초록': 2, '노랑': 4}                            # 탐색 부표 색 (따로)
LIDAR_X = 0.70        # 라이다가 선체 중심보다 앞에 있는 거리 [m] (요구조건 7-5-1)
LIDAR_H = 1.80        # 라이다의 수면 위 높이 [m] (요구조건 7-1)
NB = 72


def placards_cv(bgr, fx, cx, cy, blobs=None):
    """OpenCV 규칙 기반 표식 판정 — 인지 노드와 VLM 비교 스크립트(bonus/vlm)가 같이 쓴다.
    반환 [(면적, 색, 모양, 방위deg, 가로픽셀 u)] — 면적 큰 순
    blobs 에 빈 목록을 주면 그림용 덩어리(전체 화면 좌표, '모양' 붙임)를 채워 준다 — /tp/vision_image"""
    h, w = bgr.shape[:2]
    v0, v1 = int(h * 0.15), int(cy - 3)                # 하늘 조금 아래 ~ 수평선 바로 위
    band = bgr[v0:v1, :]
    area = float(band.shape[0] * band.shape[1])
    found = []
    for col in CODE:
        for b in tp.find_blobs(band, col, 120, top=6):
            if b['면적'] > 0.04 * area or b['w'] > 0.25 * w:
                continue                                 # 하늘·도크 벽처럼 넓은 것
            shp = tp.shape_of(b)
            found.append((b['면적'], CODE[col], SHAPE.get(shp, 0),
                          tp.bearing_deg(b['u'], fx, cx), float(b['u'])))
            if blobs is not None:
                blobs.append(dict(b, y=b['y'] + v0, v=b['v'] + v0, 모양=shp, 코드=(CODE[col], SHAPE.get(shp, 0))))
    found.sort(key=lambda t: -t[0])
    return found


SHAPE_EN = {'네모': 'SQUARE', '원형': 'CIRCLE', '삼각형': 'TRIANGLE', '모름': '?'}


def _txt(img, s, xy, col=(255, 255, 255), sc=0.45):
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, sc, (0, 0, 0), 3, cv2.LINE_AA)   # 검은 테두리 — 밝은 배경에서도 읽힘
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, sc, col, 1, cv2.LINE_AA)


def vision_draw(bgr, fx, cx, cy, pl_blobs, found, buoy_blob, buoy, gb, dets, gt, state):
    """색 · 도형 인식 결과를 한 장에 모두 그림 → /tp/vision_image
       표식(도킹) : 노란 선 두 줄 = 찾는 띠, 네모 + 색 + 모양 + 코드 [색 모양]
       게이트     : 방식 2 부표 상자(굵은 것 = 고른 한 쌍) · 가운데 점 / 방식 1 통과 방위 = 하늘색 세로선
       탐색 부표  : 주황 상자 BUOY
       글씨       : 위 = 상태 · 게이트, 아래 = 표식 · 탐색 부표 (판정 숫자 그대로)"""
    img = gate_draw_lidar(bgr, dets, gt)                # 방식 2 상자 · 가운데 (윗줄 글씨는 아래에서 덮어 씀)
    h, w = img.shape[:2]
    cv2.rectangle(img, (0, 0), (w, 30), (0, 0, 0), -1)
    #  표식
    for v in (int(h * 0.15), int(cy - 3)):
        cv2.line(img, (0, v), (w, v), (0, 220, 220), 1)
    for b in pl_blobs:
        col = tp.DRAW_BGR.get(b['색'], (255, 255, 255))
        cv2.rectangle(img, (b['x'], b['y']), (b['x'] + b['w'], b['y'] + b['h']), col, 2)
        _txt(img, '%s %s' % ({'빨강': 'RED', '초록': 'GREEN', '노랑': 'YELLOW', '파랑': 'BLUE', '주황': 'ORANGE'}.get(b['색'], '?'),
                             SHAPE_EN.get(b['모양'], '?')), (b['x'], max(44, b['y'] - 6)), col)
        _txt(img, '[%d %d] %+.0fdeg' % (b['코드'][0], b['코드'][1], tp.bearing_deg(b['u'], fx, cx)),
             (b['x'], b['y'] + b['h'] + 14))
    #  게이트 방식 1 — 통과 방위 세로선
    if gb[0] > 0.5:
        u = int(cx + fx * math.tan(math.radians(gb[1])))
        cv2.line(img, (u, 30), (u, h - 40), (255, 200, 0), 2)
        _txt(img, 'pass %+.1fdeg' % gb[1], (min(max(u + 4, 0), w - 110), 48), (255, 200, 0))
    #  탐색 부표
    if buoy_blob is not None:
        b = buoy_blob
        cv2.rectangle(img, (b['x'], b['y']), (b['x'] + b['w'], b['y'] + b['h']), (0, 140, 255), 2)
        _txt(img, 'BUOY %d %+.0fdeg' % (buoy[0], buoy[1]), (b['x'], b['y'] + b['h'] + 14), (0, 140, 255))
    #  글씨
    g1 = 'm1 %+.1fdeg' % gb[1] if gb[0] > 0.5 else 'm1 -'
    g2 = 'm2 fwd %.1f stbd %+.1f m' % (gt[1], gt[2]) if gt[0] > 0.5 else 'm2 -'
    _txt(img, 'state %d   GATE  %s   %s' % (state, g1, g2), (8, 20), (255, 255, 255), 0.5)
    pl = '  '.join('[%d %d] %+.0f' % f[1:4] for f in found[:3]) or 'none'
    _txt(img, 'PLACARD [color shape] deg: %s' % pl, (8, h - 26))
    _txt(img, 'BUOY: %s' % ('code %d %+.0fdeg' % (buoy[0], buoy[1]) if buoy[0] > 0 else 'none'), (8, h - 8))
    return img


#  도킹 — 라이다로 베이 벽까지의 거리 (/tp/dock). 접안 제어는 Simulink 몫 (see_dock_cloud.py 와 같은 나눔)
#    접안할 때 선수는 서쪽(-90°) — 선수 쪽 = 서쪽 칸막이 · 선미 쪽 = 동쪽 칸막이 · 우현 = 뒷벽
#    베이 안쪽 폭 8.0 m · 깊이 7.0 m · 벽 두께 0.6 · 높이 2.0 m (월드 make_haeyang_world.py)
DOCK_CORR = 1.0       # 선체 축 좌우 이 폭 안의 점만 앞·뒤 벽으로 봄 [m]
DOCK_SIDE = 1.5       # 선체 중심 앞뒤 이 폭 안의 점만 옆 벽으로 봄 [m]
DOCK_MAX = 15.0       # 이보다 먼 것은 '없음'
DOCK_HMIN, DOCK_HMAX = 0.9, 1.9   # 벽(높이 2.0 m) 가운데 띠 — 칸막이 데크(0.5 m)와 표식 판(2.4 m 위)을 뺌
BAY_W = 8.0           # 베이 안쪽 폭 — 앞 + 뒤 거리가 이것과 맞아야 칸막이 둘 사이로 봄
BAY_TOL = 1.0


def _near(d):
    """가까운 점 셋의 평균 — 한 점짜리 튐을 거름. 점이 없으면 DOCK_MAX"""
    if d.size == 0:
        return DOCK_MAX
    return float(np.mean(np.sort(d)[:3]))


def dock_measure(xc, yc):
    """선체 중심 기준 점 (xc 앞+, yc 좌현+) [m] → [가운데 맞춤 가능, 앞, 뒤, 우현, 좌현] 벽까지 거리 [m]
    가운데 맞춤 가능 = 앞·뒤 벽이 둘 다 보이고 그 합이 베이 폭(8 m)에 맞음 → 동쪽 보정 = (뒤 - 앞)/2"""
    ax = np.abs(yc) < DOCK_CORR
    sd = np.abs(xc) < DOCK_SIDE
    d_bow = _near(xc[ax & (xc > 0)])
    d_stern = _near(-xc[ax & (xc < 0)])
    d_stbd = _near(-yc[sd & (yc < 0)])
    d_port = _near(yc[sd & (yc > 0)])
    ok = d_bow < DOCK_MAX and d_stern < DOCK_MAX and abs(d_bow + d_stern - BAY_W) < BAY_TOL
    return [1.0 if ok else 0.0, d_bow, d_stern, d_stbd, d_port]


#  게이트 (방식 1 · gate_mode = 1 , 제공 예제 TP_vrx_lite/see_gate.py 그대로) — /tp/gate_brg · /tp/gate_image
#    see_gate.py 의 판정을 함수로 옮긴 것 : 색마다 가장 큰 덩어리 하나(red[0] · grn[0]) → 두 방위의 평균 = 통과 방위
#    빨강 방위 > 초록 방위 일 때만 "바른 자세"(빨강 우현) 로 보고 씀. 그림은 tp.draw_blobs 그대로 (see_gate.py 와 같은 그림)
#    see_gate.py 가 팀에 남긴 "이 상대방위를 목표 선수각으로 바꿔 Simulink 로 보내는 한 줄" 은 Simulink GateHdg · Guide 가 함
#    /tp/gate_brg = [찾음, 통과 방위 deg, 빨강 방위, 초록 방위, 두 부표 화면 거리 px]  (방위는 선수 기준, 우현 +)
GATE_MIN_AREA = 80        # see_gate.py --min-area 기본값


def gate_bearing(bgr, fx, cx):
    red = tp.find_blobs(bgr, '빨강', GATE_MIN_AREA, top=3)
    grn = tp.find_blobs(bgr, '초록', GATE_MIN_AREA, top=3)
    out = [0.0, 0.0, 0.0, 0.0, 0.0]
    if red and grn:
        br = tp.bearing_deg(red[0]['u'], fx, cx)
        bg = tp.bearing_deg(grn[0]['u'], fx, cx)
        mid = (br + bg) / 2.0
        note = 'gate: red %+.1f / green %+.1f -> pass %+.1f deg' % (br, bg, mid)
        if br > bg:                                    # 빨강이 우현 — 규정대로 들어가는 자세 (see_gate.py)
            out = [1.0, mid, br, bg, abs(red[0]['u'] - grn[0]['u'])]
        else:
            note += '  (red on port - not used)'
    else:
        note = 'gate: pair NOT found'
    img = tp.draw_blobs(bgr, red + grn, note, fx, cx)
    return out, img


#  게이트 (방식 2 · gate_mode = 2 , 카메라 + 라이다) — 빨강 · 초록 부표를 찾고 라이다로 거리를 재서, 한 쌍의 가운데를 선체 기준으로 냄 (/tp/gate)
#    [찾음, 가운데 앞 f, 가운데 우현 s, 빨강 f, 빨강 s, 초록 f, 초록 s, 두 부표 간격] [m]
#    항로추종 게이트는 폭 9 m (반폭 4.5), 북진할 때 빨강이 우현 · 초록이 좌현 (월드 make_haeyang_world.py)
#    방향을 정하는 일은 Simulink (Perception/GateFuse → Stateflow Gate) — 여기는 재기만 한다
GATE_COL = {'빨강': 1, '초록': 2}
GATE_SEP = (6.0, 12.0)    # 한 쌍으로 볼 두 부표 간격 [m]
GATE_MAX = 22.0           # 이보다 먼 부표는 안 봄 [m]
BUOY_D = 1.5              # 부표 지름 [m] — 라이다가 못 잡을 때 화면 폭으로 거리를 어림


def gate_measure_lidar(bgr, fx, cx, cy, pts, dets=None):
    """dets 에 목록을 주면 찾은 부표마다 {'code','f','s','x','y','w','h'} 를 채워 줌 (그림 · RViz 용)"""
    h, w = bgr.shape[:2]
    v0 = max(0, int(cy) - 8)
    band = bgr[v0:, :]                                 # 수평선 조금 위부터 아래 — 부표 윗면(1.5 m)이 카메라(1.6 m)보다 낮음
    det = {1: [], 2: []}
    for col, code in GATE_COL.items():
        for b in tp.find_blobs(band, col, 40, top=6):
            if b['w'] > 0.25 * w:
                continue
            brg = tp.bearing_deg(b['u'], fx, cx)       # 우현 +
            d = None
            if pts is not None and pts[0].size:
                a = np.degrees(np.arctan2(-pts[1], pts[0]))
                m = (np.abs(a - brg) < 3.0) & (pts[0] > 0)
                if m.any():
                    d = float(np.min(np.hypot(pts[0][m], pts[1][m]))) + BUOY_D / 2.0   # 라이다는 앞 표면까지 — 구 중심은 반지름만큼 더 멂
            if d is None:
                d = fx * BUOY_D / max(float(b['w']), 1.0)
            if d > GATE_MAX:
                continue
            th = math.radians(brg)
            det[code].append((d * math.cos(th), d * math.sin(th)))
            if dets is not None:
                dets.append({'code': code, 'f': d * math.cos(th), 's': d * math.sin(th),
                             'x': b['x'], 'y': b['y'] + v0, 'w': b['w'], 'h': b['h']})
    best = None
    for r in det[1]:
        for g in det[2]:
            sep = math.hypot(r[0] - g[0], r[1] - g[1])
            if not (GATE_SEP[0] < sep < GATE_SEP[1]) or r[1] <= g[1]:
                continue                                # 간격이 안 맞거나 빨강이 초록보다 우현이 아님
            mf, ms = (r[0] + g[0]) / 2.0, (r[1] + g[1]) / 2.0
            if mf < 1.0:
                continue                                # 이미 지나간 쌍
            dm = math.hypot(mf, ms)
            if best is None or dm < best[0]:
                best = (dm, mf, ms, r, g, sep)
    if best is None:
        return [0.0] * 8
    _, mf, ms, r, g, sep = best
    return [1.0, mf, ms, r[0], r[1], g[0], g[1], sep]


def gate_draw_lidar(bgr, dets, gt):
    """[방식 2] 찾은 부표(얇은 상자)와 고른 한 쌍(굵은 상자) · 가운데를 그림 → /tp/gate_lidar_image"""
    img = bgr.copy()
    col = {1: (40, 40, 230), 2: (60, 200, 60)}
    pick = []
    if gt[0] > 0.5:
        for code, (f, s) in ((1, (gt[3], gt[4])), (2, (gt[5], gt[6]))):
            pick.append(min((d for d in dets if d['code'] == code),
                            key=lambda d: math.hypot(d['f'] - f, d['s'] - s), default=None))
    for d in dets:
        chosen = any(p is d for p in pick)
        cv2.rectangle(img, (d['x'], d['y']), (d['x'] + d['w'], d['y'] + d['h']), col[d['code']], 3 if chosen else 1)
        cv2.putText(img, '%.1fm' % math.hypot(d['f'], d['s']), (d['x'], max(12, d['y'] - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, col[d['code']], 1)
    if gt[0] > 0.5 and all(p is not None for p in pick):
        c = [(p['x'] + p['w'] // 2, p['y'] + p['h'] // 2) for p in pick]
        cv2.line(img, c[0], c[1], (0, 220, 255), 2)
        mid = ((c[0][0] + c[1][0]) // 2, (c[0][1] + c[1][1]) // 2)
        cv2.circle(img, mid, 7, (0, 220, 255), -1)
        txt = 'GATE  fwd %.1f m  stbd %+.1f m  width %.1f m' % (gt[1], gt[2], gt[7])
    else:
        txt = 'GATE  no pair  (red %d, green %d)' % (sum(d['code'] == 1 for d in dets), sum(d['code'] == 2 for d in dets))
    cv2.putText(img, txt, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return img


def gate_markers_lidar(dets, gt, frame='wamv/wamv/base_link'):
    """[방식 2] 선체 기준 자리에 부표(구) · 게이트 가운데(노랑) · 진행 화살표 → /tp/gate_markers (RViz Fixed Frame 과 같은 좌표계)"""
    ma = MarkerArray()
    clr = Marker();  clr.header.frame_id = frame;  clr.action = Marker.DELETEALL
    ma.markers.append(clr)

    def mk(i, typ, x, y, z, sx, rgba):
        k = Marker()
        k.header.frame_id = frame;  k.ns = 'tp_gate';  k.id = i;  k.type = typ;  k.action = Marker.ADD
        k.pose.position.x, k.pose.position.y, k.pose.position.z = float(x), float(y), float(z)
        k.pose.orientation.w = 1.0
        k.scale.x = k.scale.y = k.scale.z = float(sx)
        k.color.r, k.color.g, k.color.b, k.color.a = rgba
        k.lifetime.nanosec = 700000000                 # 0.7 s 안 오면 사라짐
        return k
    for i, d in enumerate(dets):                       # 선체 좌표 : x 앞, y 좌현 (= −우현)
        rgba = (1.0, 0.1, 0.1, 0.8) if d['code'] == 1 else (0.1, 0.9, 0.1, 0.8)
        ma.markers.append(mk(i + 1, Marker.SPHERE, d['f'], -d['s'], 0.75, 1.5, rgba))
    if gt[0] > 0.5:
        ma.markers.append(mk(100, Marker.SPHERE, gt[1], -gt[2], 0.75, 0.8, (1.0, 0.85, 0.0, 1.0)))
        a = mk(101, Marker.ARROW, 0, 0, 0.75, 1.0, (1.0, 0.85, 0.0, 1.0))
        a.scale.x, a.scale.y, a.scale.z = 0.15, 0.4, 0.4                # 화살대 굵기 · 촉 폭 · 촉 길이
        a.points = [Point(x=0.0, y=0.0, z=0.75), Point(x=float(gt[1]), y=float(-gt[2]), z=0.75)]
        ma.markers.append(a)
    return ma


class Percep(Node):
    def __init__(self):
        super().__init__('tp_auto_percep')
        self.br = CvBridge()
        self.fx = self.cx = self.cy = None
        self.n_img = self.n_pc = 0
        self.create_subscription(CameraInfo, tp.CAM_INFO, self.on_info, tp.SENSOR_QOS)
        self.create_subscription(Image, tp.CAM_IMAGE, self.on_image, tp.SENSOR_QOS)
        self.create_subscription(PointCloud2, tp.LIDAR_POINTS, self.on_cloud, tp.SENSOR_QOS)
        self.p_pl = self.create_publisher(Float64MultiArray, '/tp/placard', 10)
        self.p_by = self.create_publisher(Float64MultiArray, '/tp/buoy', 10)
        self.p_rg = self.create_publisher(Float64MultiArray, '/tp/ranges', 10)
        self.p_dk = self.create_publisher(Float64MultiArray, '/tp/dock', 10)
        self.create_timer(5.0, self.report)
        self.last = ''
        self.dock_note = ''
        #  VLM
        self.sf_mode, self.percep_mode = -1, 0
        self.frame = None
        self.vlm_busy, self.vlm_t = False, 0.0
        self.vlm_note = ''
        self.vb_shot = (None, None)
        self.dl_t0, self.dl_shot, self.psi_ned, self.psi_t = 0.0, (None, None, None), 0.0, 0.0   # 도킹 표식 촬영 시점용
        self.vb, self.vb_t0, self.vb_visit = None, 0.0, 0                 # 탐색 부표 VLM 답 (색 부호, 방위deg) · 이 부표 시작 시각 · 몇 번째 부표
        self.create_subscription(Float64, '/tp/sf_mode', self.on_sf, 10)
        self.create_subscription(Float64, '/tp/percep_mode', self.on_pm, 10)
        self.imu_t, self.yaw_rate, self.calm_t0 = 0.0, 0.0, None           # 부표 촬영 시점용 — 마지막 IMU 시각 · 선회율 deg/s · 잔잔해진 시각
        self.create_subscription(Imu, IMU_TOPIC, self.on_imu, tp.SENSOR_QOS)
        self.p_vl = self.create_publisher(Float64MultiArray, '/tp/placard_vlm', 10)
        self.create_timer(0.5, self.vlm_tick)
        #  게이트 방식 1 (제공 예제 see_gate.py) — 통과 방위
        self.p_gb = self.create_publisher(Float64MultiArray, '/tp/gate_brg', 10)
        self.p_gimg = self.create_publisher(Image, '/tp/gate_image', 2)          # RViz Image — see_gate.py 그림
        #  게이트 방식 2 — 카메라 부표 + 라이다 거리
        self.pts_buoy = None
        self.gate_note = ''
        self.p_gt = self.create_publisher(Float64MultiArray, '/tp/gate', 10)
        self.p_glimg = self.create_publisher(Image, '/tp/gate_lidar_image', 2)   # RViz Image — 방식 2 그림
        self.p_gmk = self.create_publisher(MarkerArray, '/tp/gate_markers', 2)   # RViz MarkerArray — 방식 2
        #  색 · 도형 인식 한 장 그림 (표식 · 게이트 방식 1·2 · 탐색 부표) — RViz 가 볼 때만 보냄
        self.p_vimg = self.create_publisher(Image, '/tp/vision_image', 2)
        self.get_logger().info('인지 노드 시작 — /tp/placard · /tp/buoy · /tp/ranges · /tp/dock · /tp/gate_brg · /tp/gate')

    # ---------------------------------------------------------------- VLM
    def on_sf(self, m):
        s = int(round(m.data))
        if s == VLM_BUOY_STATE and self.sf_mode != VLM_BUOY_STATE:
            self.vb, self.vb_t0, self.vb_visit = None, time.time(), self.vb_visit + 1   # 새 부표 — 지난 부표의 VLM 답은 버림
        if s == VLM_STATE and self.sf_mode != VLM_STATE:
            self.dl_t0 = time.time()                                   # DockLook 에 들어온 때 — 표식 촬영 시점용
        self.sf_mode = s

    def on_pm(self, m):
        self.percep_mode = int(round(m.data))

    def on_imu(self, m):
        now = time.time()
        self.imu_t, self.yaw_rate = now, abs(math.degrees(m.angular_velocity.z))
        q = m.orientation
        if abs(q.x) + abs(q.y) + abs(q.z) + abs(q.w) > 0.5:          # 자세가 들어오는 IMU — 선수각(NED, 북 0 · 동 +)
            yaw_enu = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
            self.psi_ned = (90.0 - yaw_enu + 180.0) % 360.0 - 180.0
            self.psi_t = now
        if self.yaw_rate < BUOY_CALM_RATE:
            self.calm_t0 = self.calm_t0 or now
        else:
            self.calm_t0 = None

    def buoy_ready(self):
        """SearchLook 에서 부표 사진을 VLM 에 보내도 되는가 — 배가 부표 쪽으로 다 돌았는가 (위 BUOY_* 설명)"""
        now = time.time()
        if now - self.vb_t0 < BUOY_MIN_S:
            return False
        if now - self.imu_t < 1.0:
            return self.calm_t0 is not None and now - self.calm_t0 >= BUOY_CALM_S
        return now - self.vb_t0 >= BUOY_CALM_FALLBACK

    def dock_ready(self):
        """DockLook 에서 표식 사진을 VLM 에 보내도 되는가 — 배가 북쪽(±DOCK_FACE_DEG)을 보고 선회가 잦아들었는가 (위 DOCK_* 설명)"""
        now = time.time()
        if now - self.dl_t0 < DOCK_MIN_S:
            return False
        if now - self.psi_t < 1.0:
            return (abs(self.psi_ned) < DOCK_FACE_DEG and self.calm_t0 is not None
                    and now - self.calm_t0 >= BUOY_CALM_S)
        return now - self.dl_t0 >= BUOY_CALM_FALLBACK

    def vlm_tick(self):
        if (self.percep_mode > 0 and not self.vlm_busy and self.frame is not None and self.fx is not None
                and time.time() - self.vlm_t >= VLM_PERIOD):
            if self.sf_mode == VLM_STATE and self.dock_ready():
                self.vlm_busy, self.vlm_t = True, time.time()
                self.dl_shot = (round(time.time() - self.dl_t0, 2), round(self.psi_ned, 1), round(self.yaw_rate, 2))
                threading.Thread(target=self.vlm_call, args=(self.frame.copy(),), daemon=True).start()
            elif self.sf_mode == VLM_BUOY_STATE and self.vb is None and self.buoy_ready():
                self.vlm_busy, self.vlm_t = True, time.time()
                self.vb_shot = (round(time.time() - self.vb_t0, 2), round(self.yaw_rate, 2))   # 찍은 때 · 그때 선회율 (로그용)
                threading.Thread(target=self.vlm_buoy_call, args=(self.frame.copy(), self.vb_visit),
                                 daemon=True).start()

    def vlm_buoy_call(self, bgr, visit):
        """탐색 부표 — 화면 가운데에 가장 가까운 부표의 색 (배는 SearchLook 에서 부표를 정면으로 겨눔)"""
        try:
            from vlm_client import ask_vlm_buoy
            r = ask_vlm_buoy(bgr)
        except Exception as e:
            r = {'ok': False, 'buoys': [], 'latency': 0.0, 'model': '?', 'raw': 'ERROR %r' % e}
        nm = {1: '빨강', 2: '초록', 4: '노랑'}
        if r['ok'] and r['buoys'] and visit == self.vb_visit:
            b = min(r['buoys'], key=lambda q: abs(q['u'] - self.cx))
            self.vb = (float(b['color']), tp.bearing_deg(b['u'], self.fx, self.cx))
            self.vlm_note = 'VLM 부표 %s %+.0f° %.1fs' % (nm.get(b['color'], '?'), self.vb[1], r['latency'])
        elif r['ok']:
            self.vlm_note = 'VLM 부표 못 찾음 %.1fs' % r['latency']
        else:
            self.vlm_note = 'VLM 부표 실패 %.1fs %s' % (r['latency'], r['raw'][:60])
        try:
            with open(VLM_LOG, 'a', encoding='utf-8') as f:
                f.write(json.dumps({'time': time.time(), 'sf_mode': self.sf_mode, 'kind': 'buoy', 'shot_after_s': self.vb_shot[0], 'shot_yaw_rate': self.vb_shot[1], 'model': r['model'],
                                    'ok': r['ok'], 'latency': r['latency'], 'buoys': r['buoys'],
                                    'raw': r['raw']}, ensure_ascii=False) + '\n')
        except OSError:
            pass
        self.get_logger().info(self.vlm_note)
        self.vlm_busy = False

    def vlm_call(self, bgr):
        try:
            from vlm_client import ask_vlm          # 키·모델은 환경변수 (GEMINI_API_KEY · VLM_BACKEND · VLM_MODEL)
            r = ask_vlm(bgr)
        except Exception as e:                      # 모듈이 없거나 예상 못 한 오류 — 노드는 계속 돈다
            r = {'ok': False, 'placards': [], 'latency': 0.0, 'model': '?', 'raw': 'ERROR %r' % e}
        if r['ok']:
            pl = r['placards'][:6]
            out = [float(len(pl))]
            for p in pl:
                out += [float(p['color']), float(p['shape']), tp.bearing_deg(p['u'], self.fx, self.cx)]
            out += [0.0] * (19 - len(out))
            self.p_vl.publish(Float64MultiArray(data=out))
            self.vlm_note = 'VLM %s %.1fs' % (' | '.join('%d/%d' % (p['color'], p['shape']) for p in pl), r['latency'])
        else:
            self.vlm_note = 'VLM 실패 %.1fs %s' % (r['latency'], r['raw'][:60])
        try:
            with open(VLM_LOG, 'a', encoding='utf-8') as f:
                f.write(json.dumps({'time': time.time(), 'sf_mode': self.sf_mode, 'shot_after_s': self.dl_shot[0], 'shot_psi': self.dl_shot[1], 'shot_yaw_rate': self.dl_shot[2], 'model': r['model'],
                                    'ok': r['ok'], 'latency': r['latency'], 'placards': r['placards'],
                                    'raw': r['raw']}, ensure_ascii=False) + '\n')
        except OSError:
            pass
        self.get_logger().info(self.vlm_note)
        self.vlm_busy = False

    # ---------------------------------------------------------------- 카메라
    def on_info(self, m):
        self.fx, self.cx, self.cy = float(m.k[0]), float(m.k[2]), float(m.k[5])

    def on_image(self, m):
        if self.fx is None:
            return
        self.n_img += 1
        bgr = self.br.imgmsg_to_cv2(m, desired_encoding='bgr8')
        self.frame = bgr                              # VLM 이 가져갈 가장 최근 사진
        h, w = bgr.shape[:2]
        draw = self.p_vimg.get_subscription_count() > 0
        pl_blobs = [] if draw else None
        pl, found = self.placards(bgr, h, w, pl_blobs)
        self.p_pl.publish(Float64MultiArray(data=pl))
        by = self.buoy(bgr)
        self.p_by.publish(Float64MultiArray(data=by))
        #  게이트 방식 1 — 제공 예제 see_gate.py (그림은 RViz 가 볼 때만 보냄)
        gb, gimg = gate_bearing(bgr, self.fx, self.cx)
        self.p_gb.publish(Float64MultiArray(data=gb))
        if self.p_gimg.get_subscription_count() > 0:
            out = self.br.cv2_to_imgmsg(gimg, encoding='bgr8')
            out.header = m.header
            self.p_gimg.publish(out)
        #  게이트 방식 2 — 카메라 + 라이다
        dets = []
        gt = gate_measure_lidar(bgr, self.fx, self.cx, self.cy, self.pts_buoy, dets)
        self.p_gt.publish(Float64MultiArray(data=gt))
        if self.p_glimg.get_subscription_count() > 0:
            out = self.br.cv2_to_imgmsg(gate_draw_lidar(bgr, dets, gt), encoding='bgr8')
            out.header = m.header
            self.p_glimg.publish(out)
        if self.p_gmk.get_subscription_count() > 0:
            self.p_gmk.publish(gate_markers_lidar(dets, gt))
        if gb[0] > 0.5 or gt[0] > 0.5:
            self.gate_note = '게이트 [방식1] 통과 방위 %s · [방식2] 가운데 %s' % (
                '%+.1f°' % gb[1] if gb[0] > 0.5 else '-',
                '앞 %.1f 우현 %+.1f m' % (gt[1], gt[2]) if gt[0] > 0.5 else '-')
        #  색 · 도형 인식 한 장 (/tp/vision_image)
        if draw:
            out = self.br.cv2_to_imgmsg(vision_draw(bgr, self.fx, self.cx, self.cy, pl_blobs, found,
                                                    self.buoy_blob, by, gb, dets, gt, self.sf_mode), encoding='bgr8')
            out.header = m.header
            self.p_vimg.publish(out)

    def placards(self, bgr, h, w, blobs=None):
        found = placards_cv(bgr, self.fx, self.cx, self.cy, blobs)
        out = [float(min(6, len(found)))]
        for i in range(6):
            out += list(found[i][1:4]) if i < len(found) else [0.0, 0.0, 0.0]
        if found:
            self.last = '표식 ' + ' | '.join('%d/%d %+.0f°' % f[1:4] for f in found[:3])
        return [float(v) for v in out], found

    def buoy(self, bgr):
        best = None
        self.buoy_blob = None
        for col in BUOY:
            for b in tp.find_blobs(bgr, col, 300, top=1):
                if b['w'] > 0.5 * bgr.shape[1]:
                    continue
                if best is None or b['면적'] > best[2]:
                    best = (BUOY[col], tp.bearing_deg(b['u'], self.fx, self.cx), b['면적'])
                    self.buoy_blob = b
        if self.percep_mode > 0 and self.sf_mode == VLM_BUOY_STATE:     # 탐색 부표 VLM (위 VLM_BUOY_* 설명)
            if self.vb is not None:
                return [self.vb[0], self.vb[1], 1.0e4]
            if self.percep_mode == 1 and time.time() - self.vb_t0 < VLM_BUOY_WAIT:
                return [0.0, 0.0, 0.0]
        return [float(v) for v in (best if best else (0, 0, 0))]

    # ---------------------------------------------------------------- 라이다
    def on_cloud(self, m):
        self.n_pc += 1
        rec = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.stack([rec['x'], rec['y'], rec['z']], axis=-1).astype(np.float64)
        x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        hgt = z + LIDAR_H
        own = (x > -3.4) & (x < 2.0) & (np.abs(y) < 1.7)
        keep = (hgt > 0.6) & (hgt < 3.3) & ~own
        xc, yc = x[keep] + LIDAR_X, y[keep]
        r = np.hypot(xc, yc)
        ang = np.degrees(np.arctan2(-yc, xc))               # 우현 + (라이다 y 는 좌현 +)
        k = np.round((ang + 180.0) / 5.0).astype(int) % NB
        rg = np.full(NB, 40.0)
        np.minimum.at(rg, k, r)
        self.p_rg.publish(Float64MultiArray(data=[float(v) for v in rg]))
        self.nearest = (float(rg.min()), -180.0 + 5.0 * float(np.argmin(rg)))
        low = (hgt > 0.3) & (hgt < 1.7) & ~own                  # 부표 높이 (구 반지름 0.75, 윗면 1.5 m)
        self.pts_buoy = (x[low] + LIDAR_X, y[low])
        wall = (hgt > DOCK_HMIN) & (hgt < DOCK_HMAX) & ~own     # 벽 가운데 높이만 — 데크(0.5 m)·표식 판을 뺌
        dk = dock_measure(x[wall] + LIDAR_X, y[wall])
        self.p_dk.publish(Float64MultiArray(data=dk))
        self.dock_note = ('도크 앞 %.2f 뒤 %.2f 우 %.2f 좌 %.2f %s' % tuple(dk[1:5] + ['가운데 맞춤 가능' if dk[0] else '']))

    def report(self):
        near = getattr(self, 'nearest', (40.0, 0.0))
        self.get_logger().info('영상 %d 장 · 점군 %d 스캔 · 최근접 %.1f m @ %+.0f° · %s %s'
                               % (self.n_img, self.n_pc, near[0], near[1], self.last, self.vlm_note))
        if self.dock_note:
            self.get_logger().info(self.dock_note)
        if self.gate_note:
            self.get_logger().info(self.gate_note)
        self.n_img = self.n_pc = 0


def main():
    rclpy.init()
    rclpy.spin(Percep())


if __name__ == '__main__':
    main()
