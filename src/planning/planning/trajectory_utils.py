"""Slow a trajectory down in place. Works on any JointTrajectory-shaped object."""


def slow_down(trajectory, scale):
    """scale in (0, 1]: 0.25 means a quarter of the planned speed."""
    if not 0.0 < scale <= 1.0:
        raise ValueError('scale must be in (0, 1]')
    for pt in trajectory.points:
        t = (pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9) / scale
        total_ns = int(round(t * 1e9))
        pt.time_from_start.sec, pt.time_from_start.nanosec = divmod(total_ns, 10**9)
        pt.velocities = [v * scale for v in pt.velocities]
        pt.accelerations = [a * scale * scale for a in pt.accelerations]
    return trajectory
