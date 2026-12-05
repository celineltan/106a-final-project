"""Frame -> (button value, label), using either sensing method.

mode 'both': finger count for 1-5 plus special gestures for 6-8 (needs the model).
mode 'gesture': MediaPipe Gesture Recognizer (needs the .task model file).
mode 'count': hand landmarks plus our finger-counting rule.
"""
import os

import cv2

from perception.gestures import combine, count_fingers, gesture_to_button, hand_number

MODEL_URL = ('https://storage.googleapis.com/mediapipe-models/gesture_recognizer/'
             'gesture_recognizer/float16/latest/gesture_recognizer.task')


class CountReader:
    def __init__(self):
        from perception.hand_tracker import HandTracker
        self.tracker = HandTracker()

    def read(self, bgr):
        points = self.tracker.landmarks(bgr)
        if points is None:
            return None, 'no hand'
        n = hand_number(points)
        return n, f'number {n}'


class GestureReader:
    def __init__(self, model_path):
        path = os.path.expanduser(model_path)
        if not os.path.isfile(path):
            raise FileNotFoundError(f'No model at {path}. Download it from {MODEL_URL}')
        import mediapipe as mp
        from mediapipe.tasks.python import BaseOptions, vision
        self.mp = mp
        self.recognizer = vision.GestureRecognizer.create_from_options(
            vision.GestureRecognizerOptions(
                base_options=BaseOptions(model_asset_path=path), num_hands=1))

    def _recognize(self, bgr):
        image = self.mp.Image(image_format=self.mp.ImageFormat.SRGB,
                              data=cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        return self.recognizer.recognize(image)

    def read(self, bgr):
        result = self._recognize(bgr)
        if not result.gestures:
            return None, 'no hand'
        top = result.gestures[0][0]
        return (gesture_to_button(top.category_name, top.score),
                f'{top.category_name} {top.score:.2f}')


class CombinedReader(GestureReader):
    """One model gives both the gesture name and the landmarks to count."""

    def read(self, bgr):
        result = self._recognize(bgr)
        if not result.gestures:
            return None, 'no hand'
        top = result.gestures[0][0]
        h, w = bgr.shape[:2]
        n = count_fingers([(p.x * w, p.y * h) for p in result.hand_landmarks[0]])
        value = combine(top.category_name, top.score, n)
        return value, f'{n} fingers, {top.category_name} {top.score:.2f} -> {value}'


def make_reader(mode, model_path):
    if mode == 'both':
        return CombinedReader(model_path)
    if mode == 'count':
        return CountReader()
    if mode == 'gesture':
        return GestureReader(model_path)
    raise ValueError(f"mode must be 'both', 'gesture' or 'count', got {mode!r}")
