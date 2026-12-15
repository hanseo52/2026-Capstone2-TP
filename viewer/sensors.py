"""Read-only ROS 2 sensor bridge. stdout is a private pipe to server.js."""
import base64
import json
import time
import sys
import math
import cv2
import rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray
from rclpy.qos import qos_profile_sensor_data


def send(kind, value):
    print(json.dumps([kind, value], separators=(',', ':')), flush=True)


def main():
    rclpy.init()
    node = rclpy.create_node('tp_viewer', enable_rosout=False, start_parameter_services=False)
    bridge = CvBridge()
    last = 0.0

    def ranges(msg):
        if len(msg.data) == 72 and all(math.isfinite(v) and v >= 0 for v in msg.data):
            send('ranges', list(msg.data))

    def camera(msg):
        nonlocal last
        now = time.monotonic()
        if now - last < 0.035:
            return
        last = now
        try:
            image = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            if msg.width > 1280:
                image = cv2.resize(image, (1280, round(msg.height * 1280 / msg.width)), interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 94])
        except Exception as exc:
            print(exc, file=sys.stderr)
            return
        if ok:
            send('camera', base64.b64encode(buf).decode('ascii'))

    node.create_subscription(Float64MultiArray, '/tp/ranges', ranges, qos_profile_sensor_data)
    node.create_subscription(Image, '/tp/vision_image', camera, 2)
    node.create_timer(1.0, lambda: send('ready', True))
    try:
        send('ready', True)
        rclpy.spin(node)
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
