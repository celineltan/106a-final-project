"""Webcam -> finger count -> /button_command (std_msgs/Int32).

This should be a camera pointed at the person, not the wrist RealSense.
"""
import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32

from perception.gestures import GestureTrigger, count_fingers
from perception.hand_tracker import HandTracker


class GestureNode(Node):
    def __init__(self):
        super().__init__('gesture')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('hold_frames', 10)
        self.declare_parameter('release_frames', 5)
        self.declare_parameter('show', True)

        index = self.get_parameter('camera_index').value
        self.cap = cv2.VideoCapture(index)
        if not self.cap.isOpened():
            raise RuntimeError(f'Could not open camera {index}')
        self.show = self.get_parameter('show').value
        self.tracker = HandTracker()
        self.trigger = GestureTrigger(self.get_parameter('hold_frames').value,
                                      self.get_parameter('release_frames').value)
        self.pub = self.create_publisher(Int32, '/button_command', 10)
        self.create_timer(1.0 / 30.0, self.tick)

    def tick(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('No frame from camera', throttle_duration_sec=2.0)
            return
        points = self.tracker.landmarks(frame)
        count = None if points is None else count_fingers(points)
        fired = self.trigger.update(count)
        if fired is not None:
            self.get_logger().info(f'Button {fired}')
            self.pub.publish(Int32(data=fired))
        if self.show:
            text = f'fingers: {count}  {"ready" if self.trigger.armed else "make a fist"}'
            cv2.putText(frame, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            cv2.imshow('gesture', frame)
            cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = GestureNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cap.release()
        node.destroy_node()
        rclpy.try_shutdown()
