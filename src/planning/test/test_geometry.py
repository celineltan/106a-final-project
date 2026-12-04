from types import SimpleNamespace as NS

import numpy as np
import pytest

from planning.press_geometry import button_in_base, button_topic, median_position, press_heights
from planning.trajectory_utils import slow_down


def test_button_in_base_rotated_marker():
    s = np.sqrt(0.5)  # 90 degrees about z
    p = button_in_base((0.4, 0.1, 0.0), (0, 0, s, s), (0.1, 0.0, 0.01))
    np.testing.assert_allclose(p, (0.4, 0.2, 0.01), atol=1e-9)


def test_press_heights():
    hover, down = press_heights(0.02, 0.17, 0.05, 0.003)
    assert hover == pytest.approx(0.24)
    assert down == pytest.approx(0.187)
    with pytest.raises(ValueError):
        press_heights(0.02, 0.17, 0.05, 0.05)


def test_median_rejects_jitter():
    assert median_position([(0, 0, 0)] * 3 + [(0.05, 0, 0)]) is None
    assert median_position([(0, 0, 0)] * 3) is not None


def test_slow_down():
    pt = NS(time_from_start=NS(sec=1, nanosec=500_000_000), velocities=[1.0], accelerations=[1.0])
    slow_down(NS(points=[pt]), 0.5)
    assert (pt.time_from_start.sec, pt.time_from_start.nanosec) == (3, 0)
    assert pt.velocities == [0.5] and pt.accelerations == [0.25]


def test_button_topic_is_a_valid_ros_name():
    for n in range(1, 9):
        assert all(part and not part[0].isdigit() for part in button_topic(n)[1:].split('/'))
