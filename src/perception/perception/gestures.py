"""Finger gesture logic. No ROS or MediaPipe imports, so it can be tested anywhere.

Landmarks use MediaPipe Hands indexing: 21 points, wrist = 0, thumb = 1-4,
index = 5-8, middle = 9-12, ring = 13-16, pinky = 17-20.
"""
import math

WRIST = 0
THUMB_IP, THUMB_TIP = 3, 4
INDEX_MCP, PINKY_MCP = 5, 17
FINGERS = [(8, 6), (12, 10), (16, 14), (20, 18)]  # (tip, pip)


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def count_fingers(landmarks, margin=1.1):
    """Number of extended fingers (0-5) from 21 (x, y) landmarks in pixels.

    A finger is extended when its tip is clearly farther from the wrist than its
    middle joint. The thumb is compared against the pinky base instead. Both
    tests work for either hand and for a rotated hand.
    """
    if len(landmarks) != 21:
        raise ValueError(f'expected 21 landmarks, got {len(landmarks)}')
    wrist = landmarks[WRIST]
    count = sum(_dist(landmarks[tip], wrist) > margin * _dist(landmarks[pip], wrist)
                for tip, pip in FINGERS)
    base = landmarks[PINKY_MCP]
    count += _dist(landmarks[THUMB_TIP], base) > margin * _dist(landmarks[THUMB_IP], base)
    return int(count)


class GestureTrigger:
    """Turns noisy per-frame counts into single button events.

    A count of 1-5 fires once after being seen for `hold_frames` frames in a row.
    Nothing else can fire until a fist or no hand is held for `release_frames`.
    """

    def __init__(self, hold_frames=10, release_frames=5):
        self.hold_frames = hold_frames
        self.release_frames = release_frames
        self.armed = False  # must see a release before the first press
        self._last = None
        self._run = 0

    def update(self, count):
        """count: 0-5, or None if no hand. Returns the fired count or None."""
        value = count or 0
        self._run = self._run + 1 if value == self._last else 1
        self._last = value
        if value == 0:
            if self._run >= self.release_frames:
                self.armed = True
            return None
        if self.armed and self._run >= self.hold_frames:
            self.armed = False
            return value
        return None
