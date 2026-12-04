"""Thin wrapper around MediaPipe Hands."""
import cv2
import mediapipe as mp


class HandTracker:
    def __init__(self, min_confidence=0.7):
        self._hands = mp.solutions.hands.Hands(
            max_num_hands=1,
            min_detection_confidence=min_confidence,
            min_tracking_confidence=min_confidence)

    def landmarks(self, bgr):
        """21 (x, y) pixel landmarks for one hand, or None."""
        result = self._hands.process(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        if not result.multi_hand_landmarks:
            return None
        h, w = bgr.shape[:2]
        return [(p.x * w, p.y * h) for p in result.multi_hand_landmarks[0].landmark]


class TwoHandTracker:
    """Both hands, keyed by 'Right' / 'Left'.

    Expects a mirrored (selfie) image, which is what MediaPipe's labels assume.
    """

    def __init__(self, min_confidence=0.7):
        self._hands = mp.solutions.hands.Hands(
            max_num_hands=2,
            min_detection_confidence=min_confidence,
            min_tracking_confidence=0.4,
            model_complexity=0,
            static_image_mode=False,)

    def landmarks(self, mirrored_bgr):
        """{label: 21 (x, y) points}, or None if both hands got the same label."""
        result = self._hands.process(cv2.cvtColor(mirrored_bgr, cv2.COLOR_BGR2RGB))
        if not result.multi_hand_landmarks:
            return {}
        h, w = mirrored_bgr.shape[:2]
        hands = {}
        for points, side in zip(result.multi_hand_landmarks, result.multi_handedness):
            label = side.classification[0].label
            if label in hands:
                return None
            hands[label] = [(p.x * w, p.y * h) for p in points.landmark]
        return hands
