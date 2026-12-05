"""Try gesture sensing on a laptop webcam, no ROS needed. Press q to quit.

    python tools/gesture_demo.py [camera_index] [--mode both|gesture|count]
"""
import argparse
import os
import sys

import cv2

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src', 'perception'))
from perception.gestures import GestureTrigger  # noqa: E402
from perception.recognizers import make_reader  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument('camera', type=int, nargs='?', default=0)
parser.add_argument('--mode', choices=['both', 'gesture', 'count'], default='count')
parser.add_argument('--model', default=os.path.join(ROOT, 'models', 'gesture_recognizer.task'))
args = parser.parse_args()

reader, trigger, last = make_reader(args.mode, args.model), GestureTrigger(), '-'
cap = cv2.VideoCapture(args.camera)
while True:
    ok, frame = cap.read()
    if not ok:
        sys.exit('No frame from camera')
    value, label = reader.read(frame)
    fired = trigger.update(value)
    if fired is not None:
        last = fired
        print('button', fired, f'({label})')
    text = f'{label}  last: {last}  {"ready" if trigger.armed else "make a fist"}'
    cv2.putText(frame, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    cv2.imshow('gesture demo', frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break
