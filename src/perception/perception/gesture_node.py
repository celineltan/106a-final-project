"""One hand -> /button_command (std_msgs/Int32), one press per gesture.

mode:='both' (default): fingers 1-5, thumbs up/down and I-love-you send 6-8.
mode:='gesture' uses named gestures only, mode:='count' counts fingers only.
Reads the usb_cam image topic by default; image_topic:='' opens the webcam with
OpenCV (camera_index). Use a camera facing the person, not the wrist RealSense.
"""
from std_msgs.msg import Int32

from perception.camera_node import CameraNode, run
from perception.gestures import GestureTrigger
from perception.recognizers import make_reader


class GestureNode(CameraNode):
    def __init__(self):
        super().__init__('gesture')
        self.declare_parameter('mode', 'both')
        self.declare_parameter('model_path', '~/106a-final-project/models/gesture_recognizer.task')
        self.declare_parameter('hold_frames', 10)
        self.declare_parameter('release_frames', 5)
        self.reader = make_reader(self.get_parameter('mode').value,
                                  self.get_parameter('model_path').value)
        self.trigger = GestureTrigger(self.get_parameter('hold_frames').value,
                                      self.get_parameter('release_frames').value)
        self.pub = self.create_publisher(Int32, '/button_command', 10)
        self.start_camera()

    def process(self, frame):
        value, label = self.reader.read(frame)
        fired = self.trigger.update(value)
        if fired is not None:
            self.get_logger().info(f'Button {fired}')
            self.pub.publish(Int32(data=fired))
        self.display(frame, f'{label}  {"ready" if self.trigger.armed else "make a fist"}')


def main(args=None):
    run(GestureNode, args)
