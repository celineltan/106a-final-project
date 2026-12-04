"""Record a two-hand sequence on a laptop webcam, no ROS or model file needed.

    python tools/sequence_demo.py [camera_index] [--swap-hands] [--beat 4]
"""
import argparse
import os
import sys

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                                'src', 'perception'))
from perception.gestures import GestureTrigger  # noqa: E402
from perception.sequence import SequenceRecorder, schedule  # noqa: E402
from perception.two_hand_reader import TwoHandReader  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument('camera', type=int, nargs='?', default=0)
parser.add_argument('--swap-hands', action='store_true')
parser.add_argument('--beat', type=float, default=4.0)
args = parser.parse_args()

reader, recorder = TwoHandReader(args.swap_hands), SequenceRecorder()
trigger, message = GestureTrigger(hold_frames=15), 'show one open palm to start'
cap = cv2.VideoCapture(args.camera)
while True:
    ok, frame = cap.read()
    if not ok:
        sys.exit('No frame from camera')
    command, label, view = reader.read(frame)
    fired = trigger.update(command)
    if fired is not None:
        message, finished = recorder.handle(fired)
        print(message)
        if finished:
            for t, button in schedule(finished, args.beat):
                print(f'  t={t:5.2f}s  button {button}')
    lines = [f'{"REC" if recorder.recording else "idle"} {len(recorder.steps)}  '
             f'{"ready" if trigger.armed else "make fists"}', label, message]
    for i, text in enumerate(lines):
        cv2.putText(view, text, (10, 30 + 35 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    cv2.imshow('sequence demo', view)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break
