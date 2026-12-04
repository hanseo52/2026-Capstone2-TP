#!/usr/bin/env python3
# exp_xresize.py <제목 일부> <폭> <높이> — X11(WSLg) 창 크기를 X 쪽에서 바꿈 (앱이 크기 변경을 정상으로 받음)
#   Windows 쪽 SetWindowPos 로 WSLg 창 크기를 바꾸면 가제보 · rqt 가 다시 그리지 않고 멈춤 — 그래서 크기는 여기서, 위치는 Windows 쪽에서
import ctypes, subprocess, sys
pat, w, h = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
tree = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True).stdout
wid = None
for line in tree.splitlines():
    if pat in line and '"' in line and 'x' in line.split(')')[-1]:
        wid = int(line.split()[0], 16); break
if wid is None:
    print('MISS', pat); sys.exit(1)
X = ctypes.cdll.LoadLibrary('libX11.so.6')
X.XOpenDisplay.restype = ctypes.c_void_p
d = X.XOpenDisplay(None)
X.XResizeWindow(ctypes.c_void_p(d), ctypes.c_ulong(wid), w, h)
X.XFlush(ctypes.c_void_p(d))
print('OK', pat, hex(wid), w, h)
