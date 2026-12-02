#!/usr/bin/env python3
# exp_world_geom.py — 월드 sdf 의 모든 collision 형상을 수면 높이 띠의 2D 도형으로 뽑아 JSON 으로 냄 (실험 충돌 판정용)
#   좌표 : 가제보 ENU(x 동, y 북, yaw 동에서 반시계) → 출력은 NED 쪽 (n 북, e 동, yaw_ne = 북에서 동쪽으로)
#   python3 exp_world_geom.py world.sdf out.json
import sys, json, math
import xml.etree.ElementTree as ET

ZMIN, ZMAX = -0.3, 1.5          # 선체(폰툰 · 데크)가 차지하는 높이 띠 [m] — 이 띠와 겹치는 형상만 씀

def pose(el):
    p = el.find('pose') if el is not None else None
    if p is None or not (p.text or '').strip():
        return [0.0] * 6
    v = [float(a) for a in p.text.split()]
    return v + [0.0] * (6 - len(v))

def compose(a, b):              # 2D + z 만 (roll · pitch 는 0 으로 봄 — 이 월드 물체는 모두 서 있음)
    c, s = math.cos(a[5]), math.sin(a[5])
    return [a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2], 0, 0, a[5] + b[5]]

def main(src, dst):
    root = ET.parse(src).getroot()
    out, skipped = [], []
    for m in root.iter('model'):
        name = m.get('name')
        mp = pose(m)
        for ln in m.findall('link'):
            lp = compose(mp, pose(ln))
            for co in ln.findall('collision'):
                cp = compose(lp, pose(co))
                g = co.find('geometry')
                if g is None:
                    continue
                kind = g[0].tag
                rec = {'model': name, 'col': co.get('name'), 'n': cp[1], 'e': cp[0],
                       'yaw_ne': math.pi / 2 - cp[5]}
                if kind == 'box':
                    sx, sy, sz = [float(a) for a in g.find('box/size').text.split()]
                    z0, z1 = cp[2] - sz / 2, cp[2] + sz / 2
                    # 가제보 박스의 x 축(길이 sx)은 ENU yaw 방향 → NED 로 그 방향이 북에서 yaw_ne
                    rec.update(type='box', hx=sx / 2, hy=sy / 2)
                elif kind == 'sphere':
                    r = float(g.find('sphere/radius').text)
                    z0, z1 = cp[2] - r, cp[2] + r
                    rec.update(type='circle', r=r, kind='sphere', zc=cp[2])
                elif kind == 'cylinder':
                    r = float(g.find('cylinder/radius').text); L = float(g.find('cylinder/length').text)
                    z0, z1 = cp[2] - L / 2, cp[2] + L / 2
                    rec.update(type='circle', r=r, kind='cylinder', zc=cp[2])
                else:
                    skipped.append('%s/%s:%s' % (name, co.get('name'), kind))
                    continue
                if z1 < ZMIN or z0 > ZMAX:
                    skipped.append('%s/%s:높이 %.2f~%.2f' % (name, co.get('name'), z0, z1))
                    continue
                if rec.get('hx', 0) > 150 or rec.get('hy', 0) > 150:
                    skipped.append('%s/%s:너무 큼' % (name, co.get('name')))
                    continue
                rec.update(z0=z0, z1=z1)
                out.append(rec)
    json.dump({'objects': out, 'skipped': skipped, 'zband': [ZMIN, ZMAX]}, open(dst, 'w'), ensure_ascii=False, indent=0)
    print('형상 %d 개 · 뺀 것 %d 개' % (len(out), len(skipped)))
    for s in skipped:
        print('  뺌', s)

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
