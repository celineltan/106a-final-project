"""ArUco marker TF + measured offsets -> button positions in base_link.

Positions are latched once enough consistent samples arrive, because the wrist
camera loses sight of the marker when the arm moves over the buttons.
Publishes /button_pose/button_<n> (geometry_msgs/PointStamped).
"""
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from planning.press_geometry import button_in_base, button_topic, median_position


class ButtonLocalizer(Node):
    def __init__(self):
        super().__init__('button_localizer')
        default = os.path.join(get_package_share_directory('planning'), 'config', 'buttons.yaml')
        self.declare_parameter('buttons_config', default)
        self.declare_parameter('samples', 20)
        with open(self.get_parameter('buttons_config').value, encoding='utf-8') as f:
            cfg = yaml.safe_load(f)
        self.marker_frame = f"ar_marker_{cfg['marker_id']}"
        self.buttons = {int(k): v for k, v in cfg['buttons'].items()}
        self.samples = []
        self.last_stamp = None
        self.latched = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pubs = {n: self.create_publisher(PointStamped, button_topic(n), 10)
                     for n in self.buttons}
        self.create_timer(0.1, self.tick)

    def tick(self):
        if self.latched is None:
            self.collect()
            return
        for n, p in self.latched.items():
            msg = PointStamped()
            msg.header.frame_id = 'base_link'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.point.x, msg.point.y, msg.point.z = (float(v) for v in p)
            self.pubs[n].publish(msg)

    def collect(self):
        try:
            tf = self.tf_buffer.lookup_transform('base_link', self.marker_frame, Time())
        except TransformException:
            self.get_logger().info(f'Waiting for {self.marker_frame}', throttle_duration_sec=2.0)
            return
        stamp = (tf.header.stamp.sec, tf.header.stamp.nanosec)
        if stamp == self.last_stamp:
            return  # same detection as last tick
        self.last_stamp = stamp
        t, q = tf.transform.translation, tf.transform.rotation
        pos, quat = (t.x, t.y, t.z), (q.x, q.y, q.z, q.w)
        self.samples.append([button_in_base(pos, quat, o) for o in self.buttons.values()])
        if len(self.samples) < self.get_parameter('samples').value:
            return
        medians = [median_position([s[i] for s in self.samples]) for i in range(len(self.buttons))]
        self.samples = []
        if any(m is None for m in medians):
            self.get_logger().warn('Marker pose is jittery, resampling')
            return
        self.latched = dict(zip(self.buttons, medians))
        for n, p in self.latched.items():
            self.get_logger().info(f'Button {n}: {p.round(3)}')


def main(args=None):
    rclpy.init(args=args)
    node = ButtonLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
