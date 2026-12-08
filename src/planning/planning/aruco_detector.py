"""One ArUco tag per cup -> /button_pose/button_<n> (tag id = button number).

Tag 23 also stands for button 4. With only_extra (color mode) it is the only tag used,
so other tags in view cannot move a color-detected button.

Use when colors cannot be told apart (bad tint, lighting). Put each tag flat on
the top of its cup. Positions are latched like the color detector, so restart
from the viewing pose to look again.
"""
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from planning.press_geometry import button_topic, median_position, quat_to_matrix
from planning.tag_geometry import TagDetector, tag_center


class ArucoButtonDetector(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        self.declare_parameter('image_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('info_topic', '/camera/camera/color/camera_info')
        self.declare_parameter('tag_size', 0.04)  # printed black square, meters: MEASURE
        self.declare_parameter('dictionary', 'DICT_5X5_250')
        self.declare_parameter('num_buttons', 8)
        self.declare_parameter('samples', 15)
        self.declare_parameter('extra_tag', 23)
        self.declare_parameter('extra_button', 4)
        self.declare_parameter('only_extra', False)
        self.n = self.get_parameter('num_buttons').value
        self.extra_tag = self.get_parameter('extra_tag').value
        self.extra_button = self.get_parameter('extra_button').value
        self.only_extra = self.get_parameter('only_extra').value
        self.detector = TagDetector(self.get_parameter('dictionary').value)
        self.bridge = CvBridge()
        self.camera_matrix = self.distortion = None
        self.samples = {i: [] for i in range(1, self.n + 1)}
        self.latched = {}
        self.pubs = {i: self.create_publisher(PointStamped, button_topic(i), 10)
                     for i in self.samples}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.info_sub = self.create_subscription(
            CameraInfo, self.get_parameter('info_topic').value, self.on_info,
            qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.on_image, qos_profile_sensor_data)
        self.create_timer(0.1, self.publish)

    def on_info(self, msg):
        self.camera_matrix = np.reshape(msg.k, (3, 3))
        self.distortion = np.array(msg.d)
        self.destroy_subscription(self.info_sub)

    def publish(self):
        for i, p in self.latched.items():
            msg = PointStamped()
            msg.header.frame_id = 'base_link'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.point.x, msg.point.y, msg.point.z = (float(v) for v in p)
            self.pubs[i].publish(msg)

    def on_image(self, msg):
        if self.camera_matrix is None or len(self.latched) == (1 if self.only_extra else self.n):
            return
        try:
            tf = self.tf_buffer.lookup_transform('base_link', msg.header.frame_id, Time())
        except TransformException as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=2.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        rotation = quat_to_matrix((q.x, q.y, q.z, q.w))
        gray = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        tags = self.detector.detect(gray)
        if self.only_extra:
            tags = {i: c for i, c in tags.items() if i == self.extra_tag}
        if not tags:
            self.get_logger().info('No tags in view', throttle_duration_sec=3.0)
        for tag_id, corners in tags.items():
            if tag_id == self.extra_tag:
                tag_id = self.extra_button
            if tag_id not in self.samples or tag_id in self.latched:
                continue
            center = tag_center(corners, self.get_parameter('tag_size').value,
                                self.camera_matrix, self.distortion)
            if center is None or not 0.1 < center[2] < 2.0:
                continue
            self.samples[tag_id].append(rotation @ center + (t.x, t.y, t.z))
            if len(self.samples[tag_id]) < self.get_parameter('samples').value:
                continue
            position = median_position(self.samples[tag_id], max_spread=0.01)
            self.samples[tag_id] = []
            if position is None:
                self.get_logger().warn(f'Tag {tag_id} is jittery, resampling')
                continue
            self.latched[tag_id] = position
            self.get_logger().info(f'Button {tag_id} (tag): {position.round(3)}')


def main(args=None):
    rclpy.init(args=args)
    node = ArucoButtonDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
