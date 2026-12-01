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
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from cv_bridge import CvBridge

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

CODE = {'파랑': 1, '초록': 2, '빨강': 3, '노랑': 4, '주황': 5}      # 표식 색
SHAPE = {'네모': 1, '원형': 2, '삼각형': 3}                         # 표식 모양
BUOY = {'빨강': 1, '초록': 2, '노랑': 4}                            # 탐색 부표 색 (따로)
LIDAR_X = 0.70        # 라이다가 선체 중심보다 앞에 있는 거리 [m] (요구조건 7-5-1)
LIDAR_H = 1.80        # 라이다의 수면 위 높이 [m] (요구조건 7-1)
NB = 72


def placards_cv(bgr, fx, cx, cy):
    """OpenCV 규칙 기반 표식 판정 — 인지 노드와 VLM 비교 스크립트(bonus/vlm)가 같이 쓴다.
    반환 [(면적, 색, 모양, 방위deg, 가로픽셀 u)] — 면적 큰 순"""
    h, w = bgr.shape[:2]
    v0, v1 = int(h * 0.15), int(cy - 3)                # 하늘 조금 아래 ~ 수평선 바로 위
    band = bgr[v0:v1, :]
    area = float(band.shape[0] * band.shape[1])
    found = []
    for col in CODE:
        for b in tp.find_blobs(band, col, 120, top=6):
            if b['면적'] > 0.04 * area or b['w'] > 0.25 * w:
                continue                                 # 하늘·도크 벽처럼 넓은 것
            found.append((b['면적'], CODE[col], SHAPE.get(tp.shape_of(b), 0),
                          tp.bearing_deg(b['u'], fx, cx), float(b['u'])))
    found.sort(key=lambda t: -t[0])
    return found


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
        self.create_subscription(Float64, '/tp/sf_mode', self.on_sf, 10)
        self.create_subscription(Float64, '/tp/percep_mode', self.on_pm, 10)
        self.p_vl = self.create_publisher(Float64MultiArray, '/tp/placard_vlm', 10)
        self.create_timer(0.5, self.vlm_tick)

    # ---------------------------------------------------------------- VLM
    def on_sf(self, m):
        self.sf_mode = int(round(m.data))

    def on_pm(self, m):
        self.percep_mode = int(round(m.data))

    def vlm_tick(self):
        if (self.percep_mode > 0 and self.sf_mode == VLM_STATE and not self.vlm_busy
                and self.frame is not None and self.fx is not None
                and time.time() - self.vlm_t >= VLM_PERIOD):
            self.vlm_busy, self.vlm_t = True, time.time()
            threading.Thread(target=self.vlm_call, args=(self.frame.copy(),), daemon=True).start()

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
                f.write(json.dumps({'time': time.time(), 'sf_mode': self.sf_mode, 'model': r['model'],
                                    'ok': r['ok'], 'latency': r['latency'], 'placards': r['placards'],
                                    'raw': r['raw']}, ensure_ascii=False) + '\n')
        except OSError:
            pass
        self.get_logger().info(self.vlm_note)
        self.vlm_busy = False
        self.get_logger().info('인지 노드 시작 — /tp/placard · /tp/buoy · /tp/ranges')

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
        self.p_pl.publish(Float64MultiArray(data=self.placards(bgr, h, w)))
        self.p_by.publish(Float64MultiArray(data=self.buoy(bgr)))

    def placards(self, bgr, h, w):
        found = placards_cv(bgr, self.fx, self.cx, self.cy)
        out = [float(min(6, len(found)))]
        for i in range(6):
            out += list(found[i][1:4]) if i < len(found) else [0.0, 0.0, 0.0]
        if found:
            self.last = '표식 ' + ' | '.join('%d/%d %+.0f°' % f[1:4] for f in found[:3])
        return [float(v) for v in out]

    def buoy(self, bgr):
        best = None
        for col in BUOY:
            for b in tp.find_blobs(bgr, col, 300, top=1):
                if b['w'] > 0.5 * bgr.shape[1]:
                    continue
                if best is None or b['면적'] > best[2]:
                    best = (BUOY[col], tp.bearing_deg(b['u'], self.fx, self.cx), b['면적'])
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
        self.n_img = self.n_pc = 0


def main():
    rclpy.init()
    rclpy.spin(Percep())


if __name__ == '__main__':
    main()
