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
#   부호 — 색 1 빨강 2 초록 3 파랑 4 노랑 5 주황 · 모양 1 삼각형 2 원형 3 네모 0 모름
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
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from cv_bridge import CvBridge

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tp_percep as tp  # noqa: E402

CODE = {'빨강': 1, '초록': 2, '파랑': 3, '노랑': 4, '주황': 5}
SHAPE = {'삼각형': 1, '원형': 2, '네모': 3}
LIDAR_X = 0.70        # 라이다가 선체 중심보다 앞에 있는 거리 [m] (요구조건 7-5-1)
LIDAR_H = 1.80        # 라이다의 수면 위 높이 [m] (요구조건 7-1)
NB = 72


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
        self.create_timer(5.0, self.report)
        self.last = ''
        self.get_logger().info('인지 노드 시작 — /tp/placard · /tp/buoy · /tp/ranges')

    # ---------------------------------------------------------------- 카메라
    def on_info(self, m):
        self.fx, self.cx, self.cy = float(m.k[0]), float(m.k[2]), float(m.k[5])

    def on_image(self, m):
        if self.fx is None:
            return
        self.n_img += 1
        bgr = self.br.imgmsg_to_cv2(m, desired_encoding='bgr8')
        h, w = bgr.shape[:2]
        self.p_pl.publish(Float64MultiArray(data=self.placards(bgr, h, w)))
        self.p_by.publish(Float64MultiArray(data=self.buoy(bgr)))

    def placards(self, bgr, h, w):
        v0, v1 = int(h * 0.15), int(self.cy - 3)          # 하늘 조금 아래 ~ 수평선 바로 위
        band = bgr[v0:v1, :]
        area = float(band.shape[0] * band.shape[1])
        found = []
        for col in CODE:
            for b in tp.find_blobs(band, col, 120, top=6):
                if b['면적'] > 0.04 * area or b['w'] > 0.25 * w:
                    continue                                 # 하늘·도크 벽처럼 넓은 것
                found.append((b['면적'], CODE[col], SHAPE.get(tp.shape_of(b), 0),
                              tp.bearing_deg(b['u'], self.fx, self.cx)))
        found.sort(key=lambda t: -t[0])
        out = [float(min(6, len(found)))]
        for i in range(6):
            out += list(found[i][1:]) if i < len(found) else [0.0, 0.0, 0.0]
        if found:
            self.last = '표식 ' + ' | '.join('%d/%d %+.0f°' % f[1:] for f in found[:3])
        return [float(v) for v in out]

    def buoy(self, bgr):
        best = None
        for col in ('빨강', '초록', '노랑'):
            for b in tp.find_blobs(bgr, col, 300, top=1):
                if b['w'] > 0.5 * bgr.shape[1]:
                    continue
                if best is None or b['면적'] > best[2]:
                    best = (CODE[col], tp.bearing_deg(b['u'], self.fx, self.cx), b['면적'])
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

    def report(self):
        near = getattr(self, 'nearest', (40.0, 0.0))
        self.get_logger().info('영상 %d 장 · 점군 %d 스캔 · 최근접 %.1f m @ %+.0f° · %s'
                               % (self.n_img, self.n_pc, near[0], near[1], self.last))
        self.n_img = self.n_pc = 0


def main():
    rclpy.init()
    rclpy.spin(Percep())


if __name__ == '__main__':
    main()
