import math

import pytest

from perception.gestures import (UNKNOWN, GestureTrigger, combine, count_fingers,
                                 gesture_to_button)


def hand(extended):
    """Synthetic hand, wrist at origin. extended: 5 bools, thumb first."""
    pts = [(0.0, 0.0)] * 21
    pts[17] = (40.0, 80.0)
    pts[3] = (-40.0, 50.0)
    pts[4] = (-80.0, 70.0) if extended[0] else (0.0, 70.0)
    for i, (tip, pip) in enumerate([(8, 6), (12, 10), (16, 14), (20, 18)]):
        x = -30.0 + 20.0 * i
        pts[pip] = (x, 120.0)
        pts[tip] = (x, 180.0 if extended[i + 1] else 70.0)
    return pts


def rotate(pts, a):
    return [(x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a))
            for x, y in pts]


@pytest.mark.parametrize('n', range(6))
def test_count(n):
    pts = hand([i < n for i in range(5)])
    assert count_fingers(pts) == n
    assert count_fingers(rotate(pts, 2.0)) == n
    assert count_fingers([(-x, y) for x, y in pts]) == n  # other hand


def test_trigger_fires_once_until_released():
    t = GestureTrigger(hold_frames=3, release_frames=2)
    assert [t.update(2) for _ in range(5)] == [None] * 5  # not armed at start
    t.update(0)
    t.update(None)
    assert [t.update(2) for _ in range(6)] == [None, None, 2, None, None, None]
    assert [t.update(3) for _ in range(5)] == [None] * 5  # no release in between


def test_trigger_ignores_flicker():
    t = GestureTrigger(hold_frames=3, release_frames=1)
    t.update(0)
    assert all(t.update(c) is None for c in [1, 1, 2, 1, 1, 2])


def test_gesture_mapping():
    assert gesture_to_button(None, 0.0) is None
    assert gesture_to_button('Closed_Fist', 0.9) == 0
    assert gesture_to_button('Victory', 0.9) == 2
    assert gesture_to_button('Victory', 0.3) == UNKNOWN
    assert gesture_to_button('ILoveYou', 0.9) == UNKNOWN


def test_unknown_neither_arms_nor_fires():
    t = GestureTrigger(hold_frames=2, release_frames=2)
    assert all(t.update(UNKNOWN) is None for _ in range(5))
    assert not t.armed
    t.update(0)
    t.update(0)
    assert [t.update(v) for v in [UNKNOWN, UNKNOWN, 3, 3]] == [None, None, None, 3]


def test_combine():
    assert combine(None, 0.0, 0) is None
    assert combine('Thumb_Up', 0.9, 1) == 6  # overrides the count
    assert combine('Thumb_Up', 0.3, 1) == 1  # unsure: fall back to count
    assert combine('Victory', 0.9, 2) == 2
    assert combine('None', 0.9, 3) == 3
    assert combine('Closed_Fist', 0.9, 1) == 0  # fist wins over a stray thumb


def test_hand_numbers_for_eight_buttons():
    from perception.gestures import hand_number
    shapes = {6: (1, 0, 0, 0, 1), 7: (0, 1, 0, 0, 1), 8: (1, 1, 0, 0, 1),
              2: (0, 1, 1, 0, 0), 3: (0, 1, 1, 1, 0), 5: (1, 1, 1, 1, 1), 0: (0, 0, 0, 0, 0)}
    for number, shape in shapes.items():
        assert hand_number(hand([bool(v) for v in shape])) == number
