import numpy as np

from planning.color_geometry import find_cup

LOW, HIGH = [40, 80, 50], [85, 255, 255]


def cup(x, y, top=0.0, hue=60, n=600, seed=0):
    """Points on the flat top of an upside-down cup."""
    rng = np.random.default_rng(seed)
    r, a = 0.035 * np.sqrt(rng.random(n)), 2 * np.pi * rng.random(n)
    pts = np.column_stack((x + r * np.cos(a), y + r * np.sin(a), np.full(n, top)))
    return pts, np.tile([hue, 200, 200], (n, 1))


def join(*cups):
    return [np.vstack(parts) for parts in zip(*cups)]


def test_finds_center_among_other_colors():
    points, hsv = join(cup(0.3, 0.5, top=-0.05), cup(0.0, 0.5, hue=15, seed=1))
    np.testing.assert_allclose(find_cup(points, hsv, LOW, HIGH), (0.3, 0.5, -0.05), atol=0.004)


def test_rejects_missing_and_duplicate():
    points, hsv = cup(0.3, 0.5, hue=15)
    assert find_cup(points, hsv, LOW, HIGH) is None
    points, hsv = join(cup(0.3, 0.5), cup(-0.1, 0.5, seed=1))
    assert find_cup(points, hsv, LOW, HIGH) is None
