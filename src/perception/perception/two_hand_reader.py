"""Raw camera frame -> two-hand command, shared by the node and the laptop demo."""
import cv2

from perception.gestures import UNKNOWN, count_fingers, hand_number
from perception.hand_tracker import TwoHandTracker
from perception.sequence import two_hand_command


class TwoHandReader:
    def __init__(self, swap_hands=False):
        self.tracker = TwoHandTracker()
        self.swap = swap_hands

    def read(self, bgr):
        """Returns (command, label text, mirrored frame to display)."""
        view = cv2.flip(bgr, 1)
        hands = self.tracker.landmarks(view)
        if hands is None:
            return UNKNOWN, 'cannot tell hands apart', view
        button_side, repeat_side = ('Left', 'Right') if self.swap else ('Right', 'Left')
        right = hand_number(hands[button_side]) if button_side in hands else None
        left = count_fingers(hands[repeat_side]) if repeat_side in hands else None
        show = ['-' if v is None else v for v in (left, right)]
        return two_hand_command(right, left), f'L(repeats): {show[0]}  R(button): {show[1]}', view
