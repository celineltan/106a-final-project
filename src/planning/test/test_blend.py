import numpy as np

from planning.blend import round_corners

UP_OVER_DOWN = [(0, 0, 0.0), (0, 0, 0.05), (0.1, 0, 0.05), (0.1, 0, 0.03)]


def test_corners_are_rounded_and_ends_kept():
    out = np.array(round_corners(UP_OVER_DOWN, 0.015))
    np.testing.assert_allclose(out[-1], (0.1, 0, 0.03))
    # no point is above the travel height or outside the span between the cups
    assert out[:, 2].max() <= 0.05 + 1e-12
    assert out[:, 0].min() >= -1e-12 and out[:, 0].max() <= 0.1 + 1e-12
    # the sharp corners themselves are not visited
    for corner in ((0, 0, 0.05), (0.1, 0, 0.05)):
        assert np.linalg.norm(out - corner, axis=1).min() > 0.002
    # direction changes gradually
    d = np.diff(np.vstack(([UP_OVER_DOWN[0]], out)), axis=0)
    d = d[np.linalg.norm(d, axis=1) > 1e-9]
    d /= np.linalg.norm(d, axis=1)[:, None]
    assert np.degrees(np.arccos(np.clip((d[1:] * d[:-1]).sum(axis=1), -1, 1))).max() < 25


def test_short_leg_limits_the_radius():
    out = np.array(round_corners(UP_OVER_DOWN, 1.0))
    assert out[:, 2].max() <= 0.05 + 1e-12
    np.testing.assert_allclose(out[-1], (0.1, 0, 0.03))


def test_zero_radius_keeps_sharp_corners():
    assert round_corners(UP_OVER_DOWN, 0.0) == [(0.0, 0.0, 0.05), (0.1, 0.0, 0.05), (0.1, 0.0, 0.03)]
