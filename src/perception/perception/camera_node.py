"""Base node that hands frames to process(), from an image topic or a webcam."""
import copy

import cv2
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class CameraNode(Node):
    def __init__(self, name):
        super().__init__(name)
        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('show', True)
        self.show = self.get_parameter('show').value
        self.cap = None
        self.got_frame = False

    def start_camera(self):
        """Call at the end of the subclass __init__."""
        topic = self.get_parameter('image_topic').value
        if topic:
            self.bridge = CvBridge()
            # depth 1: drop old frames instead of lagging behind the hand
            qos = copy.copy(qos_profile_sensor_data)
            qos.depth = 1
            self.create_subscription(Image, topic, self.on_image, qos)
            self.create_timer(3.0, self.check_frames)
            self.get_logger().info(f'Reading images from {topic}')
        else:
            index = self.get_parameter('camera_index').value
            self.cap = cv2.VideoCapture(index)
            if not self.cap.isOpened():
                raise RuntimeError(f'Could not open camera {index}')
            self.create_timer(1.0 / 30.0, self.read_camera)

    def on_image(self, msg):
        self.got_frame = True
        self.process(self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8'))

    def check_frames(self):
        if not self.got_frame:
            self.get_logger().warn('No images received. Is usb_cam running? Check `ros2 topic list`')
        self.got_frame = False

    def read_camera(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('No frame from camera', throttle_duration_sec=2.0)
            return
        self.process(frame)

    def display(self, frame, text):
        if self.show:
            cv2.putText(frame, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.imshow(self.get_name(), frame)
            cv2.waitKey(1)

    def process(self, frame):
        raise NotImplementedError


def run(node_class, args=None):
    import rclpy
    rclpy.init(args=args)
    node = node_class()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.cap is not None:
            node.cap.release()
        node.destroy_node()
        rclpy.try_shutdown()
