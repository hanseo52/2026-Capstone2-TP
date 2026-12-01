#!/usr/bin/env python3
# see_dock_lidar.py — 베이 안에서 라이다 점군을 찍어 그림으로 남긴다 (/tp/dock 이 왜 그 값인지 보기)
#
#   bash run_all.sh                         # 다른 터미널 — 가제보
#   python3 ros/see_dock_lidar.py           # → img/dock_lidar_<자리>.png
#
#   왼쪽  위에서 본 그림 (선체 좌표 : 가로 = 선수 방향 x, 세로 = 좌현 y). 선수는 서쪽(-90°)
#         회색 = 수면 위 0.3 ~ 3.3 m 점 · 파랑 = 벽 띠(0.9 ~ 1.9 m) · 빨강/초록/주황 = 앞/뒤/우현 거리를 정한 점
#         점선 = 월드 치수로 계산한 벽 면 (정답)
#   오른쪽 옆에서 본 그림 — 선체 축 띠(|y| < 1 m) 의 점을 거리 x · 높이로. 무엇이 앞 거리를 짧게 만드는지 봄

import math
import os
import sys
import time

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rclpy  # noqa: E402
import tp_percep as tp  # noqa: E402
from tp_auto_percep import (LIDAR_X, LIDAR_H, DOCK_CORR, DOCK_SIDE, DOCK_HMIN, DOCK_HMAX,  # noqa: E402
                            dock_measure)
from check_dock_lidar import set_pose, Grab  # noqa: E402

for f in ('/mnt/c/Windows/Fonts/malgun.ttf',):
    if os.path.exists(f):
        font_manager.fontManager.addfont(f)
        plt.rcParams['font.family'] = font_manager.FontProperties(fname=f).get_name()
plt.rcParams['axes.unicode_minus'] = False

OUT = os.path.join(HERE, '..', 'img')
BACK_N, BAY_HALF = 29.5, 4.0
#  (이름, 베이 중심 동, 배 북, 동 오프셋, 선수 NED deg)
CASES = [('center_e+0.8', 0.0, 25.5, 0.8, -90), ('west_e+0.6', -8.6, 25.0, 0.6, -90),
         ('center_0', 0.0, 25.5, 0.0, -90)]


def scans(n=3):
    pts = [tp.grab_cloud()[0] for _ in range(n)]
    return np.vstack(pts)


def draw(name, xyz, pose, be):
    x, y, z = xyz[:, 0] + LIDAR_X, xyz[:, 1], xyz[:, 2]
    h = z + LIDAR_H
    own = (xyz[:, 0] > -3.4) & (xyz[:, 0] < 2.0) & (np.abs(y) < 1.7)
    vis = (h > 0.3) & (h < 3.3) & ~own
    wall = (h > DOCK_HMIN) & (h < DOCK_HMAX) & ~own
    dk = dock_measure(x[wall], y[wall])
    an, ae, ap = pose
    th = math.radians(ap + 90.0)
    t_bow = (BAY_HALF + (ae - be)) / math.cos(th)
    t_stern = (BAY_HALF - (ae - be)) / math.cos(th)
    t_stbd = (BACK_N - an) / math.cos(th)

    fig, (a, b) = plt.subplots(1, 2, figsize=(15, 6.5), gridspec_kw={'width_ratios': [1.25, 1]})
    a.scatter(x[vis], y[vis], s=2, c='0.75', label='수면 위 0.3~3.3 m')
    a.scatter(x[wall], y[wall], s=3, c='tab:blue', label='벽 띠 %.1f~%.1f m' % (DOCK_HMIN, DOCK_HMAX))
    ax_m = wall & (np.abs(y) < DOCK_CORR)
    sd_m = wall & (np.abs(x) < DOCK_SIDE)
    a.scatter(x[ax_m & (x > 0)], y[ax_m & (x > 0)], s=10, c='tab:red', label='앞 거리 점 (선수 축 |y|<1)')
    a.scatter(x[ax_m & (x < 0)], y[ax_m & (x < 0)], s=10, c='tab:green', label='뒤 거리 점')
    a.scatter(x[sd_m & (y < 0)], y[sd_m & (y < 0)], s=10, c='tab:orange', label='우현 거리 점 (|x|<1.5)')
    a.axvline(t_bow, ls='--', c='tab:red', lw=1);  a.axvline(-t_stern, ls='--', c='tab:green', lw=1)
    a.axhline(-t_stbd, ls='--', c='tab:orange', lw=1)
    a.axvline(dk[1], c='tab:red', lw=2, alpha=.5);  a.axvline(-dk[2], c='tab:green', lw=2, alpha=.5)
    a.add_patch(plt.Rectangle((-2.45, -1.23), 4.9, 2.46, fill=False, ec='k', lw=1.5))
    a.plot(LIDAR_X, 0, 'k^', ms=9, label='라이다 (선체 중심 앞 0.7 m)')
    a.annotate('선수 → 서쪽', (2.45, 0), (3.0, 0.4), arrowprops={'arrowstyle': '->'}, fontsize=9)
    a.set_xlim(-7, 7);  a.set_ylim(-6, 4);  a.set_aspect('equal');  a.grid(alpha=.3)
    a.set_xlabel('x 선수 방향 [m] (선체 중심 기준)');  a.set_ylabel('y 좌현 + [m]  (우현 쪽 = 북 = 뒷벽)')
    a.set_title('위에서 본 점군 — 굵은 선 = 잰 값, 점선 = 정답\n앞 %.2f (정답 %.2f) · 뒤 %.2f (%.2f) · 우현 %.2f (%.2f)'
                % (dk[1], t_bow, dk[2], t_stern, dk[3], t_stbd), fontsize=10)
    a.legend(loc='lower left', fontsize=8, markerscale=2)

    m = (np.abs(y) < DOCK_CORR) & ~own & (h > 0.0) & (h < 3.5)
    b.scatter(x[m], h[m], s=4, c=np.where(wall[m], 'tab:blue', '0.6'))
    b.axhspan(DOCK_HMIN, DOCK_HMAX, color='tab:blue', alpha=.08, label='벽 띠 (거리에 쓰는 높이)')
    b.axvline(t_bow, ls='--', c='tab:red', lw=1, label='정답 앞 벽 면');  b.axvline(-t_stern, ls='--', c='tab:green', lw=1, label='정답 뒤 벽 면')
    b.axhline(2.0, c='k', lw=.8, ls=':', label='벽 윗면 2.0 m')
    b.plot(LIDAR_X, LIDAR_H, 'k^', ms=9)
    b.set_xlim(-7, 7);  b.set_ylim(-0.2, 3.6);  b.grid(alpha=.3)
    b.set_xlabel('x 선수 방향 [m]');  b.set_ylabel('수면 위 높이 [m]')
    b.set_title('옆에서 본 선체 축 띠 (|y| < %.1f m)' % DOCK_CORR, fontsize=10)
    b.legend(loc='upper left', fontsize=8)
    fig.suptitle('도킹 라이다 — %s  (배 북 %.2f · 동 %+.2f · 선수 %+.1f°, 베이 중심 동 %+.1f)'
                 % (name, an, ae, ap, be), fontsize=12)
    fig.tight_layout()
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, 'dock_lidar_%s.png' % name)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    print('%s  앞 %.2f/%.2f 뒤 %.2f/%.2f 우현 %.2f/%.2f → %s' % (name, dk[1], t_bow, dk[2], t_stern, dk[3], t_stbd,
                                                          os.path.normpath(path)))


def main():
    rclpy.init()
    g = Grab()
    for name, be, n, de, psi in CASES:
        e = be + de
        if not set_pose(e, n, psi):
            print('set_pose 실패'); break
        got = g.wait(n, e, psi)
        if not got:
            print(name, '자리에 안 옴'); continue
        draw(name, scans(3), got[-1][1], be)
    set_pose(0.0, -32.0, 0.0)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
