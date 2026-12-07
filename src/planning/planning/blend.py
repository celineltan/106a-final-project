"""Round the corners of a tool path so it can be driven without stopping."""
import numpy as np


def round_corners(points, radius, steps=8):
    """Waypoints after points[0], with each corner replaced by a smooth curve.

    points: [(x, y, z), ...]. The curve starts up to `radius` before a corner and
    ends the same distance after it, never using more than 45% of either leg, so
    it stays inside the corner and neighbouring curves cannot overlap.
    """
    pts = [np.asarray(points[0], float)]
    for p in points[1:]:
        if np.linalg.norm(np.asarray(p, float) - pts[-1]) > 1e-6:
            pts.append(np.asarray(p, float))
    out = []
    for before, corner, after in zip(pts, pts[1:], pts[2:]):
        into, away = corner - before, after - corner
        r = min(radius, 0.45 * np.linalg.norm(into), 0.45 * np.linalg.norm(away))
        if r <= 0.0:
            out.append(corner)
            continue
        a = corner - r * into / np.linalg.norm(into)
        b = corner + r * away / np.linalg.norm(away)
        for s in np.linspace(0.0, 1.0, steps + 1):  # quadratic Bezier a -> b
            out.append((1 - s) ** 2 * a + 2 * s * (1 - s) * corner + s ** 2 * b)
    if len(pts) > 1:
        out.append(pts[-1])
    return [tuple(float(v) for v in p) for p in out]
