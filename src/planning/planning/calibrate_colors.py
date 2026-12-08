"""Click each cup to set its color range from the real camera image.

Run with bringup (or just the RealSense) up:  ros2 run planning calibrate_colors
Press 1-8 to choose a button, click on that cup's top, repeat. s saves, q quits.
Then colcon build and restart bringup.
"""
import os

import cv2
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from planning.color_geometry import overlapping, range_from_samples

try:
    from planning.tag_geometry import TagDetector
except (ImportError, AttributeError):  # OpenCV without the aruco module
    TagDetector = None

WINDOW = 'calibrate_colors'
PATCH = 7  # pixels on each side of the click


class Calibrator(Node):
    def __init__(self):
        super().__init__('calibrate_colors')
        self.declare_parameter('colors_config', os.path.expanduser(
            '~/106a-final-project/src/planning/config/colors.yaml'))
        self.declare_parameter('image_topic', '/camera/camera/color/image_raw')
        self.path = self.get_parameter('colors_config').value
        with open(self.path, encoding='utf-8') as f:
            self.cfg = yaml.safe_load(f)
        self.buttons = {int(k): v for k, v in self.cfg['buttons'].items()}
        self.selected = min(self.buttons)
        self.done = set()
        self.image = None
        # 5x5: one tag per cup (aruco mode). 4x4: tag 23 on button 4.
        self.tags = [TagDetector(), TagDetector('DICT_4X4_50')] if TagDetector else []
        self.bridge = CvBridge()
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        self.image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def click(self, event, x, y, *_):
        if event != cv2.EVENT_LBUTTONDOWN or self.image is None:
            return
        patch = self.image[max(y - PATCH, 0):y + PATCH, max(x - PATCH, 0):x + PATCH]
        hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV).reshape(-1, 3)
        color = self.buttons[self.selected]
        self.cfg['colors'][color] = range_from_samples(hsv)
        self.done.add(color)
        print(f'button {self.selected} {color}: {self.cfg["colors"][color]}')
        for other in self.buttons.values():
            if other != color and overlapping(self.cfg['colors'][color], self.cfg['colors'][other]):
                note = '' if other in self.done else ' (not clicked yet)'
                print(f'  warning: overlaps {other}{note}')

    def save(self):
        with open(self.path, 'w', encoding='utf-8') as f:
            yaml.safe_dump(self.cfg, f, sort_keys=False, default_flow_style=None)
        print(f'saved {self.path}. Now colcon build and restart bringup.')

    def show(self):
        view = self.image.copy()
        color = self.buttons[self.selected]
        text = f'click button {self.selected}: {color}  (1-8 choose, s save, q quit)'
        cv2.putText(view, text, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 2)
        rng = self.cfg['colors'][color]
        hsv = cv2.cvtColor(view, cv2.COLOR_BGR2HSV)
        low, high = rng['low'], rng['high']
        spans = [(low[0], high[0])] if low[0] <= high[0] else [(low[0], 179), (0, high[0])]
        mask = sum(cv2.inRange(hsv, (a, low[1], low[2]), (b, high[1], high[2])) for a, b in spans)
        view[mask > 0] = (0, 255, 0)  # what the detector would count as this color
        if self.tags:  # shows whether tags on the cups are readable, for aruco mode
            gray = cv2.cvtColor(self.image, cv2.COLOR_BGR2GRAY)
            found = {}
            for detector in self.tags:
                found.update(detector.detect(gray))
            for tag_id, corners in found.items():
                cv2.polylines(view, [corners.astype(int)], True, (0, 0, 255), 3)
                x, y = corners.mean(axis=0).astype(int)
                cv2.putText(view, f'tag {tag_id}', (x - 30, y), cv2.FONT_HERSHEY_SIMPLEX,
                            1.0, (0, 0, 255), 3)
            cv2.putText(view, f'tags seen: {sorted(found)}', (20, 90),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        cv2.imshow(WINDOW, view)


def main(args=None):
    rclpy.init(args=args)
    node = Calibrator()
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(WINDOW, node.click)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.03)
            if node.image is not None:
                node.show()
            key = cv2.waitKey(10) & 0xFF
            if key == ord('q'):
                break
            if key == ord('s'):
                node.save()
            elif ord('1') <= key <= ord('9') and key - ord('0') in node.buttons:
                node.selected = key - ord('0')
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()
