#!/usr/bin/env python3
# exp_xclick.py <제목 일부> <창 안 x> <창 안 y> [횟수] — X11(WSLg) 창 안의 한 점을 XTest 로 클릭 (Windows 쪽 가짜 클릭은 WSLg 창이 안 받음)
#   창 안 좌표 = X 창(클라이언트) 왼쪽 위 기준. 위치는 X 서버가 아는 절대 위치(xwininfo) 로 계산
import ctypes, subprocess, sys, time
pat, cx, cy = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
n = int(sys.argv[4]) if len(sys.argv) > 4 else 1
ax = ay = None
for line in subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True).stdout.splitlines():
    if pat in line and '"' in line:
        ax, ay = [int(v) for v in line.split()[-1].lstrip('+').split('+')]; break
if ax is None:
    print('MISS', pat); sys.exit(1)
X = ctypes.cdll.LoadLibrary('libX11.so.6');  T = ctypes.cdll.LoadLibrary('libXtst.so.6')
X.XOpenDisplay.restype = ctypes.c_void_p
d = ctypes.c_void_p(X.XOpenDisplay(None))
for i in range(n):
    T.XTestFakeMotionEvent(d, -1, ax + cx, ay + cy, 0);  X.XFlush(d);  time.sleep(0.25)
    T.XTestFakeButtonEvent(d, 1, 1, 0);  X.XFlush(d);  time.sleep(0.08)
    T.XTestFakeButtonEvent(d, 1, 0, 0);  X.XFlush(d);  time.sleep(1.6)
print('OK', pat, ax + cx, ay + cy, n)
