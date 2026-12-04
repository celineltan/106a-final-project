"""Try gesture sensing on a laptop webcam, no ROS needed. Press q to quit."""
import os
import sys

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'perception'))
from perception.gestures import GestureTrigger, count_fingers  # noqa: E402
from perception.hand_tracker import HandTracker  # noqa: E402

cap = cv2.VideoCapture(int(sys.argv[1]) if len(sys.argv) > 1 else 0)
tracker, trigger, last = HandTracker(), GestureTrigger(), '-'
while True:
    ok, frame = cap.read()
    if not ok:
        sys.exit('No frame from camera')
    points = tracker.landmarks(frame)
    count = None if points is None else count_fingers(points)
    fired = trigger.update(count)
    if fired is not None:
        last = fired
        print('button', fired)
    text = f'fingers: {count}  last: {last}  {"ready" if trigger.armed else "make a fist"}'
    cv2.putText(frame, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    cv2.imshow('gesture demo', frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break
