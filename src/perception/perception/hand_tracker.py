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
