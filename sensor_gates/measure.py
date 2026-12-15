"""Dedicated VRX gate sensor. No world positions, GPS, gate list or simulator poses."""
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np

RADIUS = 0.75
WIDTH = 9.0
MAX_DIST = 22.0


def centers(xyz):
    """Fit known-radius buoy spheres to connected patches of 3-D LiDAR returns."""
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    x, y, z = xyz.T
    keep = ((z > -1.63) & (z < -0.12) & (x*x+y*y < MAX_DIST**2)
            & ~((x > -3.4) & (x < 2.0) & (np.abs(y) < 1.7)))
    pts = xyz[keep].astype(float)
    if len(pts) < 5:
        return []
    # Rasterize in the scanner frame. A single component may cover many rays.
    cells = np.floor(pts[:, :2]/.16).astype(int) + 142
    raster = np.zeros((285, 285), np.uint8)
    raster[cells[:, 0], cells[:, 1]] = 1
    _, labels = cv2.connectedComponents(cv2.dilate(raster, np.ones((3, 3), np.uint8)))
    group = labels[cells[:, 0], cells[:, 1]]
    out = []
    for k in np.unique(group):
        p = pts[group == k]
        if len(p) < 5 or max(np.ptp(p, axis=0)) > 1.85:
            continue
        # The cluster faces the scanner. Refine all three sphere coordinates
        # with a bounded Gauss-Newton step so pitch and roll do not bias range.
        near = p[np.argmin(np.linalg.norm(p, axis=1))]
        c = near * (1 + RADIUS/np.linalg.norm(near))
        for _ in range(4):
            v = c-p
            dist = np.maximum(np.linalg.norm(v, axis=1), 1e-6)
            J = v/dist[:, None]
            c -= np.linalg.solve(J.T@J + .08*np.eye(3), J.T@(dist-RADIUS))
        residual = np.abs(np.linalg.norm(p-c, axis=1) - RADIUS)
        if np.median(residual) > .09 or np.linalg.norm(c-near) > 1.0:
            continue
        # The scanner sits 0.70 m ahead of the reference point. Starboard is +.
        out.append((float(c[0]+.70), float(-c[1])))
    return out


def pair(points, colors, yaw, memory):
    """Red to starboard, green to port. Project into the launch heading frame."""
    ca, sa = math.cos(yaw), math.sin(yaw)
    observations = []
    for f, s in points:
        a, b = ca*f - sa*s, sa*f + ca*s
        if a < .65 or abs(b) > 12:
            continue
        theta = math.degrees(math.atan2(s, f))
        color = min(colors, key=lambda c: abs(c[1]-theta), default=None)
        tag = color[0] if color and abs(color[1]-theta) < 8 else 0
        observations.append((a, b, tag, f, s))

    pairs = []
    for a, b, red, rf, rs in observations:
        for u, v, green, gf, gs in observations:
            # Gate posts are abreast. Reject diagonals joining neighbouring pairs.
            if abs(a-u) > 1.45 or abs((b-v)-WIDTH) > 1.25:
                continue
            along, cross = (a+u)/2, (b+v)/2
            if along < 2.0 or abs(cross) > 6.5:
                continue
            count = int(red == 1) + int(green == 2)
            pairs.append((along, cross, count, rf, rs, gf, gs))

    if not pairs:
        return None, 'none'
    # Track in relative coordinates only. Previously identified posts leave
    # the forward camera as they approach the port/starboard sides.
    evidence = [(a,b) for a,b,n,*_ in pairs if n]
    tracked = []
    for a, b, n, rf, rs, gf, gs in pairs:
        old = any(math.hypot(x-a, y-b) < 1.0 for x,y in memory)
        if n or old:
            tracked.append((a,b))
    a,b,n,rf,rs,gf,gs = min(pairs, key=lambda q:q[0])
    old = any(math.hypot(x-a,y-b) < 1.0 for x,y in memory)
    memory[:] = tracked
    if n:
        source = 'both' if n==2 else 'one'
    elif old:
        source = 'tracked'
    elif a < 8 and evidence:
        # At launch the nearest pair can already be outside camera FOV.
        # A color-confirmed gate ahead establishes the lane, LiDAR locates
        # the near cross-section. Report this weaker evidence explicitly.
        source = 'near_lidar'
    else:
        return None, 'unconfirmed'
    return [1., (rf+gf)/2, (rs+gs)/2, rf, rs, gf, gs, math.hypot(rf-gf,rs-gs)], source


def main():
    import rclpy
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Image, CameraInfo, Imu, PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Float64, Float64MultiArray
    from rclpy.node import Node
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros'))
    import tp_percep as tp

    class Sensor(Node):
        def __init__(self):
            super().__init__('tp_sensor_gates')
            self.fx = self.yaw = self.start_yaw = None
            self.last_img = self.last_imu = self.last_log = 0
            self.colors, self.memory = [], []
            self.done = False
            self.bridge = CvBridge()
            self.pub = self.create_publisher(Float64MultiArray, '/tp/sensed_gate', 10)
            for msg, topic, cb in [(CameraInfo,tp.CAM_INFO,self.info),(Image,tp.CAM_IMAGE,self.image),
                                   (PointCloud2,tp.LIDAR_POINTS,self.cloud),
                                   (Imu,'/wamv/sensors/imu/imu/data',self.imu)]:
                self.create_subscription(msg, topic, cb, tp.SENSOR_QOS)
            self.create_subscription(Float64, '/tp/sf_mode', self.state, 10)

        def state(self, m):
            if m.data >= 2:
                self.done=True

        def info(self, m):
            self.fx, self.cx, self.cy = m.k[0], m.k[2], m.k[5]

        def imu(self, m):
            q = m.orientation
            if q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w < .5:
                return
            self.yaw = -math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            if self.start_yaw is None:
                self.start_yaw = self.yaw
            self.last_imu = time.monotonic()

        def image(self, m):
            if not self.fx:
                return
            image = self.bridge.imgmsg_to_cv2(m, desired_encoding='bgr8')
            band = image[max(0,int(self.cy)-15):]
            self.colors = [(code,tp.bearing_deg(blob['u'], self.fx, self.cx))
                           for name,code in [('빨강',1),('초록',2)]
                           for blob in tp.find_blobs(band,name,40,top=6)]
            self.last_img = time.monotonic()

        def cloud(self, m):
            now = time.monotonic()
            if self.yaw is None or now-min(self.last_imu,self.last_img)>1.5:
                self.memory.clear()
                self.pub.publish(Float64MultiArray(data=[0.]*8))
                return
            rec = point_cloud2.read_points(m, field_names=('x','y','z'),skip_nans=True)
            pts = centers(np.stack([rec['x'],rec['y'],rec['z']],axis=-1).reshape(-1,3))
            data, source = pair(pts,self.colors,self.yaw-self.start_yaw,self.memory)
            self.pub.publish(Float64MultiArray(data=data or [0.]*8))
            if now-self.last_log>.35:
                self.last_log=now
                print(f'{time.time():.3f} {source} objects={len(pts)} colors={len(self.colors)}',
                      ' '.join(f'{x:.3f}' for x in (data or [])),flush=True)

    rclpy.init()
    node=Sensor()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node,timeout_sec=1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
