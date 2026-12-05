"""Finger gesture logic. No ROS or MediaPipe imports, so it can be tested anywhere.

Landmarks use MediaPipe Hands indexing: 21 points, wrist = 0, thumb = 1-4,
index = 5-8, middle = 9-12, ring = 13-16, pinky = 17-20.
"""
import math

WRIST = 0
THUMB_IP, THUMB_TIP = 3, 4
INDEX_MCP, PINKY_MCP = 5, 17
FINGERS = [(8, 6), (12, 10), (16, 14), (20, 18)]  # (tip, pip)


# MediaPipe Gesture Recognizer names -> button number. 0 releases (re-arms).
GESTURE_BUTTONS = {
    'Closed_Fist': 0,
    'Pointing_Up': 1,
    'Victory': 2,
    'Thumb_Up': 3,
    'Thumb_Down': 4,
    'Open_Palm': 5,
}
UNKNOWN = -1  # a hand is visible but shows no mapped gesture


def gesture_to_button(name, score, min_score=0.6):
    """name: recognizer label, or None if no hand. Returns None, 0-5 or UNKNOWN."""
    if name is None:
        return None
    if score < min_score:
        return UNKNOWN
    return GESTURE_BUTTONS.get(name, UNKNOWN)


# 'both' mode: these gestures override the finger count and send extra commands.
EXTRA_COMMANDS = {'Thumb_Up': 6, 'Thumb_Down': 7, 'ILoveYou': 8}


def combine(name, score, count, min_score=0.6):
    """Finger count for 0-5, except confident special gestures send 6-8."""
    if name is None:
        return None
    if score >= min_score:
        if name == 'Closed_Fist':
            return 0
        if name in EXTRA_COMMANDS:
            return EXTRA_COMMANDS[name]
    return count


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


# (thumb, index, middle, ring, pinky) shapes that mean buttons 6-8
SPECIAL_SHAPES = {
    (True, False, False, False, True): 6,   # thumb + pinky ("call me")
    (False, True, False, False, True): 7,   # index + pinky (horns)
    (True, True, False, False, True): 8,    # thumb + index + pinky (I love you)
}


def finger_states(landmarks, margin=1.1):
    """[thumb, index, middle, ring, pinky] extended, from 21 (x, y) landmarks.

    A finger is extended when its tip is clearly farther from the wrist than its
    middle joint. The thumb is compared against the pinky base instead. Both
    tests work for either hand and for a rotated hand.
    """
    if len(landmarks) != 21:
        raise ValueError(f'expected 21 landmarks, got {len(landmarks)}')
    wrist, base = landmarks[WRIST], landmarks[PINKY_MCP]
    thumb = _dist(landmarks[THUMB_TIP], base) > margin * _dist(landmarks[THUMB_IP], base)
    return [thumb] + [_dist(landmarks[tip], wrist) > margin * _dist(landmarks[pip], wrist)
                      for tip, pip in FINGERS]


def count_fingers(landmarks, margin=1.1):
    """Number of extended fingers (0-5)."""
    return int(sum(finger_states(landmarks, margin)))


def hand_number(landmarks):
    """Button number 0-8: a special shape for 6-8, otherwise the finger count."""
    states = finger_states(landmarks)
    return SPECIAL_SHAPES.get(tuple(bool(v) for v in states), int(sum(states)))


class GestureTrigger:
    """Turns noisy per-frame counts into single button events.

    A positive value fires once after being seen for `hold_frames` frames in a row.
    Nothing else can fire until a fist or no hand is held for `release_frames`.
    """

    def __init__(self, hold_frames=10, release_frames=5):
        self.hold_frames = hold_frames
        self.release_frames = release_frames
        self.armed = False  # must see a release before the first press
        self._last = None
        self._run = 0

    def update(self, count):
        """count: 0 (release), a command number, UNKNOWN, or None if no hand. Returns the fired count or None.

        UNKNOWN neither fires nor releases.
        """
        value = count or 0
        self._run = self._run + 1 if value == self._last else 1
        self._last = value
        if value < 0:
            return None
        if value == 0:
            if self._run >= self.release_frames:
                self.armed = True
            return None
        if self.armed and self._run >= self.hold_frames:
            self.armed = False
            return value
        return None
