"""Button and press geometry. No ROS imports."""
import numpy as np

MAX_PRESS_DEPTH = 0.03  # meters below the corrected button surface


def button_topic(n):
    """ROS 2 name parts may not start with a digit, so not /button_pose/1."""
    return f'/button_pose/button_{n}'


def quat_to_matrix(q):
    """(x, y, z, w) -> 3x3 rotation matrix."""
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def button_in_base(marker_pos, marker_quat, offset):
    """offset is in the marker frame: x right, y up, z out of the marker face."""
    return np.asarray(marker_pos, float) + quat_to_matrix(marker_quat) @ np.asarray(offset, float)


def press_heights(button_z, tool_length, hover, depth, max_depth=MAX_PRESS_DEPTH):
    """tool0 z for (hovering, pressed). Assumes a flat board and tool pointing down.

    hover: fingertip height above the button. depth: travel below the button top.
    """
    if not 0.0 <= depth <= max_depth:
        raise ValueError(f'press depth {depth} outside [0, {max_depth}] m')
    if hover <= 0.0:
        raise ValueError('hover must be positive')
    return button_z + hover + tool_length, button_z - depth + tool_length


def median_position(samples, max_spread=0.005):
    """Median of position samples, or None if they disagree by more than max_spread."""
    pts = np.asarray(samples, float)
    med = np.median(pts, axis=0)
    if np.max(np.linalg.norm(pts - med, axis=1)) > max_spread:
        return None
    return med
