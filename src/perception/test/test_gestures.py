import math

import pytest

from perception.gestures import GestureTrigger, count_fingers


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
