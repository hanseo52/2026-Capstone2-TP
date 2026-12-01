#!/usr/bin/env python3
# check_dock_lidar.py — /tp/dock (라이다로 잰 도크 벽 거리) 가 맞는지 가제보에서 확인한다
#
#   bash run_all.sh                       # 다른 터미널 — 가제보 + 인지 노드
#   python3 ros/check_dock_lidar.py       # 배를 베이 안 여러 자리(선수 서쪽)에 옮겨 놓고 잰 값과 정답을 비교
#
#   정답 — 월드 치수로 계산 (베이 안쪽 폭 8.0 · 뒷벽 남쪽 면 북 29.5 · 베이 중심 동 -8.6 / 0 / +8.6)
#   배는 풀지 않는다 (/vrx/release 를 보내지 않음) — 옮긴 자리에 떠 있다

import math
import os
import subprocess
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from nav_msgs.msg import Odometry

PARTITION = os.environ.get('GZ_PARTITION', 'hy1')
BACK_N = 29.5
BAY_HALF = 4.0
#  (베이 중심 동, 배 북, 배 동 오프셋, 선수각 NED deg)
CASES = [(0.0, 25.5, 0.0, -90), (0.0, 25.5, 0.8, -90), (0.0, 25.5, -0.8, -90), (0.0, 24.0, 0.0, -90),
         (0.0, 26.5, 0.4, -90), (0.0, 25.5, 0.0, -84), (-8.6, 25.5, 0.0, -90), (-8.6, 25.0, 0.6, -90),
         (8.6, 25.5, 0.0, -90), (8.6, 25.5, -0.6, -90), (0.0, 21.0, 0.0, -90), (0.0, 17.0, 0.0, -90)]


def set_pose(e, n, psi_ned):
    yaw = math.radians(90.0 - psi_ned)
    req = ('name: "wamv", position: {x: %.3f, y: %.3f, z: 0.0}, orientation: {z: %.9f, w: %.9f}'
           % (e, n, math.sin(yaw / 2), math.cos(yaw / 2)))
    r = subprocess.run(['gz', 'service', '-s', '/world/haeyangnuri/set_pose', '--reqtype', 'gz.msgs.Pose',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req],
                       env=dict(os.environ, GZ_PARTITION=PARTITION), capture_output=True, text=True)
    return r.returncode == 0 and 'true' in r.stdout


class Grab(Node):
    def __init__(self):
        super().__init__('tp_check_dock')
        self.dk, self.t_dk, self.pose = None, 0.0, None
        self.create_subscription(Float64MultiArray, '/tp/dock', self.on_dk, 10)
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry', self.on_od, 10)

    def on_dk(self, m):
        self.dk, self.t_dk = list(m.data), time.time()

    def on_od(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        self.pose = (p.y, p.x, (90.0 - yaw + 180.0) % 360.0 - 180.0)

    def wait(self, n, e, psi, timeout=15.0):
        t0, arrived, got = time.time(), None, []
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.pose is None:
                continue
            an, ae, ap = self.pose
            if math.hypot(an - n, ae - e) < 0.3 and abs((ap - psi + 180) % 360 - 180) < 2.0:
                arrived = arrived or time.time()
                if self.dk and self.t_dk > arrived + 0.5:
                    got.append((self.dk, self.pose))
                    if len(got) >= 5:                   # 다섯 스캔의 가운데값
                        return got
            else:
                arrived, got = None, []
        return got


def main():
    rclpy.init()
    g = Grab()
    print('%-22s | %-27s | %-27s | %s' % ('자리 (베이·북·동·선수)', '잰 값  앞 / 뒤 / 우현', '정답  앞 / 뒤 / 우현', '가운데 맞춤 · 동 오차'))
    errs = []
    for be, n, de, psi in CASES:
        e = be + de
        if not set_pose(e, n, psi):
            print('set_pose 실패 — 가제보 · GZ_PARTITION 확인'); break
        got = g.wait(n, e, psi)
        if not got:
            print('%-22s | 값이 안 옴' % ('%+.1f %.1f %+.1f %d' % (be, n, de, psi))); continue
        med = [sorted(x[0][i] for x in got)[len(got) // 2] for i in range(5)]
        an, ae, ap = got[-1][1]
        inside = an > 22.5 + 1.0                       # 칸막이가 선체 옆에 있음
        th = math.radians(ap + 90.0)                   # 선수가 서쪽에서 돈 각 — 작으면 무시해도 됨
        t_bow = (BAY_HALF + (ae - be)) / math.cos(th) if inside else float('nan')
        t_stern = (BAY_HALF - (ae - be)) / math.cos(th) if inside else float('nan')
        t_stbd = (BACK_N - an) / math.cos(th)
        est = (med[2] - med[1]) / 2.0 if med[0] > 0.5 else float('nan')   # 동쪽으로 옮겨야 할 양
        true_corr = -(ae - be)
        if med[0] > 0.5:
            errs.append(abs(est - true_corr))
        print('%-22s | %6.2f / %6.2f / %6.2f   | %6.2f / %6.2f / %6.2f   | %s  잰 %+.2f  정답 %+.2f'
              % ('%+.1f %.1f %+.1f %d' % (be, n, de, psi), med[1], med[2], med[3], t_bow, t_stern, t_stbd,
                 '가능' if med[0] > 0.5 else '불가', est, true_corr))
    if errs:
        print('가운데 맞춤 보정량 오차 — 평균 %.2f m · 최대 %.2f m (%d 자리)' % (sum(errs) / len(errs), max(errs), len(errs)))
    set_pose(0.0, -32.0, 0.0)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
