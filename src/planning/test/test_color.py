import numpy as np
import pytest

from planning.color_geometry import find_cup, range_from_samples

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


def test_configured_colors_do_not_overlap():
    from pathlib import Path

    yaml = pytest.importorskip('yaml')

    from planning.color_geometry import color_mask
    cfg = yaml.safe_load((Path(__file__).parents[1] / 'config' / 'colors.yaml').read_text())
    h, s, v = np.meshgrid(np.arange(180), np.arange(0, 256, 5), np.arange(0, 256, 15))
    hsv = np.column_stack((h.ravel(), s.ravel(), v.ravel()))
    hits = sum(color_mask(hsv, **cfg['colors'][c]).astype(int) for c in cfg['buttons'].values())
    assert len(cfg['buttons']) == 8 and hits.max() == 1


def test_red_wraps_around():
    from planning.color_geometry import color_mask
    hsv = np.array([[2, 200, 200], [176, 200, 200], [90, 200, 200]])
    assert list(color_mask(hsv, [173, 130, 50], [6, 255, 255])) == [True, True, False]


def test_calibrated_range_covers_samples_including_red_wrap():
    from planning.color_geometry import color_mask, overlapping, range_from_samples
    rng = np.random.default_rng(0)
    for hue in (1, 60, 178):
        hsv = np.column_stack(((hue + rng.integers(-3, 4, 200)) % 180,
                               rng.integers(150, 200, 200), rng.integers(120, 200, 200)))
        r = range_from_samples(hsv)
        assert color_mask(hsv, **r).all()
        assert not color_mask(np.array([[(hue + 40) % 180, 170, 160]]), **r).any()
        assert overlapping(r, r)
    assert not overlapping({'low': [10, 50, 50], 'high': [20, 255, 255]},
                           {'low': [170, 50, 50], 'high': [5, 255, 255]})


def test_white_calibration_keeps_zero_saturation():
    samples = [[h, s, 230] for h, s in zip((3, 60, 120, 170), (2, 8, 12, 20))]
    rng = range_from_samples(samples)
    assert rng['low'] == [0, 0, 195]
    assert rng['high'][0] == 179 and rng['high'][1] < 40
