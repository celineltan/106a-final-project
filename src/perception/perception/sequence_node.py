"""Two hands -> recorded sequence -> /sequence (std_msgs/String, JSON).

Published once when recording stops, as a score for `play`:
{"bpm": ..., "notes": [[button, beats], ...]}. Set `speed` to the pendant slider.
"""
import json

from std_msgs.msg import String

from perception.camera_node import CameraNode, run
from perception.gestures import GestureTrigger
from perception.sequence import SequenceRecorder, to_score
from perception.two_hand_reader import TwoHandReader


class SequenceNode(CameraNode):
    def __init__(self):
        super().__init__('sequence')
        self.declare_parameter('hold_frames', 15)
        self.declare_parameter('release_frames', 5)
        self.declare_parameter('swap_hands', False)
        self.declare_parameter('speed', 50.0)  # pendant slider, percent
        to_score([], self.get_parameter('speed').value)  # fail at startup if invalid
        self.reader = TwoHandReader(self.get_parameter('swap_hands').value)
        self.trigger = GestureTrigger(self.get_parameter('hold_frames').value,
                                      self.get_parameter('release_frames').value)
        self.recorder = SequenceRecorder()
        self.pub = self.create_publisher(String, '/sequence', 10)
        self.start_camera()

    def process(self, frame):
        command, label, view = self.reader.read(frame)
        fired = self.trigger.update(command)
        if fired is not None:
            message, finished = self.recorder.handle(fired)
            self.get_logger().info(message)
            if finished:
                score = to_score(finished, self.get_parameter('speed').value)
                self.pub.publish(String(data=json.dumps(score)))
                self.get_logger().info(f'sent {json.dumps(score)}')
        state = 'REC' if self.recorder.recording else 'idle'
        ready = 'ready' if self.trigger.armed else 'make fists'
        self.display(view, f'{state} {len(self.recorder.steps)} | {label} | {ready}')


def main(args=None):
    run(SequenceNode, args)
