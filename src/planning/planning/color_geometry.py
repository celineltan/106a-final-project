"""Find a colored cup in a point cloud. No ROS imports."""
import numpy as np


def color_mask(hsv, low, high):
    """hsv: (N, 3) in OpenCV scale. low/high: inclusive [h, s, v] bounds.

    low hue > high hue means the range wraps around 179 -> 0 (reds).
    """
    h = hsv[:, 0]
    if low[0] <= high[0]:
        hue = (h >= low[0]) & (h <= high[0])
    else:
        hue = (h >= low[0]) | (h <= high[0])
    return hue & np.all((hsv[:, 1:] >= np.asarray(low[1:])) & (hsv[:, 1:] <= np.asarray(high[1:])), axis=1)


def find_cup(points, hsv, low, high, min_points=200, max_radius=0.08,
             max_outliers=0.1, top_slab=0.01):
    """Top-center (x, y, z) of the one cup of this color, or None.

    points: (N, 3) in base_link, already cropped to the workspace. Returns None if
    there are too few colored points, or they are too spread out to be one cup
    (for example two cups of the same color).
    """
    pts = points[color_mask(hsv, low, high)]
    if len(pts) < min_points:
        return None
    dist = np.linalg.norm(pts[:, :2] - np.median(pts[:, :2], axis=0), axis=1)
    if np.mean(dist > max_radius) > max_outliers:
        return None
    pts = pts[dist <= max_radius]
    z_top = np.percentile(pts[:, 2], 98)
    top = pts[np.abs(pts[:, 2] - z_top) <= top_slab]
    if len(top) == 0:
        return None
    # middle of the extent, so uneven point density does not pull the center
    low_xy, high_xy = np.percentile(top[:, :2], [2, 98], axis=0)
    x, y = (low_xy + high_xy) / 2
    return np.array([x, y, z_top])


def range_from_samples(hsv, hue_margin=5, sv_margin=35):
    """{'low', 'high'} around sampled pixels (N, 3). Handles hues that wrap."""
    hsv = np.asarray(hsv, int)
    if np.median(hsv[:, 1]) < 40:  # white or grey: hue is noise, saturation is near zero
        high_s = int(np.percentile(hsv[:, 1], 98)) + 10
        low_v = max(int(np.percentile(hsv[:, 2], 2)) - 35, 30)
        return {'low': [0, 0, low_v], 'high': [179, high_s, 255]}
    # shift hues so the circular mean sits at 90, away from the 0/179 seam
    angle = hsv[:, 0] * (2 * np.pi / 180)
    mean = np.arctan2(np.sin(angle).mean(), np.cos(angle).mean()) * 180 / (2 * np.pi)
    shifted = (hsv[:, 0] - mean + 90) % 180
    low_h, high_h = np.percentile(shifted, [2, 98])
    low_h = int(round(low_h - hue_margin + mean - 90)) % 180
    high_h = int(round(high_h + hue_margin + mean - 90)) % 180
    low_sv = np.clip(np.percentile(hsv[:, 1:], 2, axis=0) - sv_margin, 30, 255)
    high_s = int(np.clip(np.percentile(hsv[:, 1], 98) + sv_margin, 0, 255))
    # brightness is left open upward: lighting and glare change it most
    return {'low': [low_h, int(low_sv[0]), int(low_sv[1])], 'high': [high_h, high_s, 255]}


def overlapping(a, b):
    """True if two {'low', 'high'} ranges share any HSV value."""
    def hues(r):
        low, high = r['low'][0], r['high'][0]
        return set(range(low, high + 1)) if low <= high else \
            set(range(low, 180)) | set(range(0, high + 1))
    return bool(hues(a) & hues(b)) and all(
        a['low'][i] <= b['high'][i] and b['low'][i] <= a['high'][i] for i in (1, 2))
