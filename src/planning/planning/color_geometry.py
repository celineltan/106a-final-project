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
    # middle of the extent, so uneven point density does not pull the center
    low_xy, high_xy = np.percentile(top[:, :2], [2, 98], axis=0)
    x, y = (low_xy + high_xy) / 2
    return np.array([x, y, z_top])
