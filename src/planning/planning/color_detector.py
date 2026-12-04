"""RealSense colored point cloud -> /button_pose/button_<n> for each colored cup.

Like button_localizer, each position is latched from the viewing pose after
enough consistent samples. Restart to look again.
"""
import os

import cv2
import numpy as np
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from planning.color_geometry import find_cup
from planning.press_geometry import button_topic, median_position, quat_to_matrix


def cloud_to_arrays(msg):
    """(N, 3) xyz in the camera frame and (N, 3) HSV, NaN points dropped."""
    pts = pc2.read_points(msg, field_names=('x', 'y', 'z', 'rgb'), skip_nans=False)
    xyz = np.column_stack((pts['x'], pts['y'], pts['z'])).astype(float)
    valid = np.isfinite(xyz).all(axis=1)
    packed = np.ascontiguousarray(pts['rgb'][valid], dtype=np.float32).view(np.uint32)
    rgb = np.stack([(packed >> 16) & 255, (packed >> 8) & 255, packed & 255], axis=1)
    hsv = cv2.cvtColor(rgb.astype(np.uint8).reshape(-1, 1, 3), cv2.COLOR_RGB2HSV)
    return xyz[valid], hsv.reshape(-1, 3)


class ColorDetector(Node):
    def __init__(self):
        super().__init__('color_detector')
        default = os.path.join(get_package_share_directory('planning'), 'config', 'colors.yaml')
        self.declare_parameter('colors_config', default)
        self.declare_parameter('samples', 10)
        with open(self.get_parameter('colors_config').value, encoding='utf-8') as f:
            self.cfg = yaml.safe_load(f)
        self.buttons = {int(k): v for k, v in self.cfg['buttons'].items()}
        self.samples = {n: [] for n in self.buttons}
        self.latched = {}
        self.pubs = {n: self.create_publisher(PointStamped, button_topic(n), 10)
                     for n in self.buttons}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PointCloud2, '/camera/camera/depth/color/points',
                                 self.on_cloud, 1)
        self.create_timer(0.1, self.publish)

    def publish(self):
        for n, p in self.latched.items():
            msg = PointStamped()
            msg.header.frame_id = 'base_link'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.point.x, msg.point.y, msg.point.z = (float(v) for v in p)
            self.pubs[n].publish(msg)

    def on_cloud(self, msg):
        if len(self.latched) == len(self.buttons):
            return
        try:
            tf = self.tf_buffer.lookup_transform('base_link', msg.header.frame_id, Time())
        except TransformException as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=2.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        xyz, hsv = cloud_to_arrays(msg)
        points = xyz @ quat_to_matrix((q.x, q.y, q.z, q.w)).T + (t.x, t.y, t.z)
        bounds = self.cfg['workspace']
        inside = np.ones(len(points), bool)
        for axis, name in enumerate('xyz'):
            low, high = bounds[name]
            inside &= (points[:, axis] >= low) & (points[:, axis] <= high)
        points, hsv = points[inside], hsv[inside]

        for n, color in self.buttons.items():
            if n in self.latched:
                continue
            rng = self.cfg['colors'][color]
            found = find_cup(points, hsv, rng['low'], rng['high'])
            if found is None:
                self.get_logger().info(f'Looking for the {color} cup', throttle_duration_sec=3.0)
                continue
            self.samples[n].append(found)
            if len(self.samples[n]) < self.get_parameter('samples').value:
                continue
            position = median_position(self.samples[n], max_spread=0.01)
            self.samples[n] = []
            if position is None:
                self.get_logger().warn(f'{color} cup position is jittery, resampling')
                continue
            self.latched[n] = position
            self.get_logger().info(f'Button {n} ({color}): {position.round(3)}')


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
