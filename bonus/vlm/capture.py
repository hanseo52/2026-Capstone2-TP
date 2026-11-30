#!/usr/bin/env python3
# capture.py — 도킹 표식 데이터셋을 모은다 (F2 VLM 비교표용). 가제보가 떠 있어야 한다
#
#   cd <저장소> && bash run_all.sh          # 다른 터미널에서 가제보 + 인지 노드
#   python3 bonus/vlm/capture.py            # 배를 격자 자리로 옮겨 가며 원본 카메라 프레임을 저장
#   → bonus/vlm/data/<이름>.png  +  labels.json (자리 · 선수각 · 화면에 든 표식의 정답, 왼→오)
#
#   배는 풀지 않는다(/vrx/release 를 보내지 않음) — 풀지 않은 배는 옮긴 자리에 떠 있다.
#   월드는 기본 월드 그대로: 서 파랑 네모 · 가운데 초록 원 · 동 빨강 삼각 (표식 판 북 29.38)

import json
import math
import os
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from cv_bridge import CvBridge
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ros'))
import tp_percep as tp  # noqa: E402

OUT = os.path.join(HERE, 'data')
PARTITION = os.environ.get('GZ_PARTITION', 'hy1')
PLATE_N = 29.38
PLACARDS = [(-8.6, 3, 3), (0.0, 2, 2), (8.6, 1, 1)]   # (동, 색, 모양) — 색 3 파랑 2 초록 1 빨강 · 모양 3 네모 2 원 1 삼각
HALF_FOV = 40.0                                        # 카메라 반화각 [deg] (HFOV 80°)
CAM_FWD = 0.0                                          # 카메라 앞뒤 위치는 무시 (수 m 거리에 비해 작음)

#  격자 — 북 · 동 [m], 선수각 psi [deg] (NED, 북 0 · 동 +)
#  WP1 부표(10, 0)와 겹치지 않게 북 8 ~ 12 는 뺀다. 북 22.5 부터는 도크 입구라 20 까지만
NORTH = [6.0, 14.0, 16.0, 18.0, 20.0]
EAST = [-4.0, 0.0, 4.0]
PSI = [-15.0, 0.0, 15.0]


def truth(n, e, psi):
    """그 자리에서 화면에 드는 표식 — 왼쪽(방위 작은 쪽)부터 [(색, 모양, 방위deg, 거리m)]"""
    seen = []
    for pe, col, shp in PLACARDS:
        dn, de = PLATE_N - n, pe - e
        brg = math.degrees(math.atan2(de, dn)) - psi
        brg = (brg + 180.0) % 360.0 - 180.0
        if abs(brg) < HALF_FOV - 1.0:
            seen.append((col, shp, round(brg, 1), round(math.hypot(dn, de), 1)))
    return sorted(seen, key=lambda t: t[2])


def set_pose(e, n, psi_ned):
    yaw = math.radians(90.0 - psi_ned)                 # NED 선수각 → ENU yaw (동 0, 북 90)
    qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
    req = ('name: "wamv", position: {x: %.3f, y: %.3f, z: 0.0}, orientation: {z: %.9f, w: %.9f}'
           % (e, n, qz, qw))
    cmd = ['gz', 'service', '-s', '/world/haeyangnuri/set_pose', '--reqtype', 'gz.msgs.Pose',
           '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req]
    env = dict(os.environ, GZ_PARTITION=PARTITION)
    r = subprocess.run(cmd, env=env, capture_output=True, text=True)
    return r.returncode == 0 and 'true' in r.stdout


class Grab(Node):
    def __init__(self):
        super().__init__('tp_vlm_capture')
        self.br = CvBridge()
        self.img = None
        self.stamp = 0.0
        self.pose = None                                # 찍는 순간의 실제 (북, 동, 선수각deg) — 가제보 참값
        self.create_subscription(Image, tp.CAM_IMAGE, self.on_img, tp.SENSOR_QOS)
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry',
                                 self.on_odom, 10)

    def on_img(self, m):
        self.img = self.br.imgmsg_to_cv2(m, desired_encoding='bgr8')
        self.stamp = time.time()

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        self.pose = (p.y, p.x, (90.0 - yaw + 180.0) % 360.0 - 180.0)   # ENU → NED

    def spin_for(self, sec):
        """기다리는 동안에도 메시지를 받는다 — time.sleep 이면 영상·자세가 밀려 한 자리씩 늦게 들어옴"""
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.05)

    def settled(self, n, e, psi, timeout=15.0):
        """실제 자세가 지시한 자리에 온 뒤 1 초 넘게 지나 들어온 영상과 그때의 자세"""
        t0 = time.time()
        arrived = None
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.pose is None:
                continue
            an, ae, ap = self.pose
            dpsi = (ap - psi + 180.0) % 360.0 - 180.0
            if math.hypot(an - n, ae - e) < 0.4 and abs(dpsi) < 2.0:
                arrived = arrived or time.time()
                if self.img is not None and self.stamp > arrived + 1.0:
                    return self.img.copy(), self.pose
            else:
                arrived = None
        return None, self.pose


def main():
    os.makedirs(OUT, exist_ok=True)
    rclpy.init()
    g = Grab()
    labels = []
    total = len(NORTH) * len(EAST) * len(PSI)
    k = 0
    for n in NORTH:
        for e in EAST:
            for psi in PSI:
                k += 1
                name = 'n%04.1f_e%+04.1f_p%+03d' % (n, e, int(psi))
                if not set_pose(e, n, psi):
                    print('[%2d/%d] %s  set_pose 실패 — 가제보 · GZ_PARTITION 확인' % (k, total, name))
                    continue
                g.spin_for(2.0)                         # 흔들림이 가라앉기를 기다림 (메시지는 계속 받음)
                img, pose = g.settled(n, e, psi)
                if img is None:
                    print('[%2d/%d] %s  자리에 안 오거나 영상이 안 옴 (자세 %s)' % (k, total, name, pose))
                    continue
                cv2.imwrite(os.path.join(OUT, name + '.png'), img)
                an, ae, ap = pose                       # 정답은 찍은 순간의 실제 자세로 계산
                t = truth(an, ae, ap)
                labels.append({'file': name + '.png', 'north': round(an, 2), 'east': round(ae, 2),
                               'psi': round(ap, 1), 'cmd': [n, e, psi],
                               'placards': [{'color': c, 'shape': s, 'bearing': b, 'range': r}
                                            for c, s, b, r in t]})
                print('[%2d/%d] %s  실제 북 %.1f 동 %+.1f 선수 %+.1f°  표식 %d 개'
                      % (k, total, name, an, ae, ap, len(t)))
    with open(os.path.join(OUT, 'labels.json'), 'w', encoding='utf-8') as f:
        json.dump({'plate_north': PLATE_N, 'placards_world': PLACARDS,
                   'codes': {'color': '1 빨강 2 초록 3 파랑 4 노랑 5 주황', 'shape': '1 삼각 2 원 3 네모'},
                   'frames': labels}, f, ensure_ascii=False, indent=1)
    print('저장 %d 장 → %s' % (len(labels), OUT))
    set_pose(0.0, -32.0, 0.0)                          # 출발선으로 되돌림
    g.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
