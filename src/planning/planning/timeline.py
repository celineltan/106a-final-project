"""Fit planned motion segments onto a beat. No ROS imports.

A point is (time, positions, velocities, accelerations); a segment is a list of
points starting at time 0.
"""


class TimingError(ValueError):
    pass


def parse_sequence(text_data, buttons, max_repeats=4, max_steps=16):
    """Validate already-decoded JSON [[button, repeats], ...]."""
    if not isinstance(text_data, list) or not 1 <= len(text_data) <= max_steps:
        raise ValueError(f'sequence must have 1-{max_steps} steps')
    steps = []
    for item in text_data:
        if (not isinstance(item, list) or len(item) != 2
                or not all(type(v) is int for v in item)):
            raise ValueError(f'bad step {item!r}')
        button, repeats = item
        if button not in buttons:
            raise ValueError(f'no position for button {button}')
        if not 1 <= repeats <= max_repeats:
            raise ValueError(f'repeats must be 1-{max_repeats}, got {repeats}')
        steps.append((button, repeats))
    return steps


def place(durations, targets, margin=1.0):
    """Start time for each segment.

    targets[i] is None (start as soon as the previous segment ends) or the beat
    time at which segment i must END, i.e. the moment of contact. All targets are
    shifted by one offset so the approach before the first contact fits.
    """
    first = next(i for i, t in enumerate(targets) if t is not None)
    offset = sum(durations[:first + 1]) + margin - targets[first]
    starts, cursor = [], 0.0
    for i, (duration, target) in enumerate(zip(durations, targets)):
        start = cursor
        if target is not None:
            start = target + offset - duration
            if start < cursor - 1e-6:
                raise TimingError(
                    f'press at beat time {target:.2f}s is {cursor - start:.2f}s too late: '
                    'raise the beat or use fewer repeats')
        starts.append(start)
        cursor = start + duration
    return starts


def merge(segments, starts):
    """One strictly increasing list of points. Gaps between segments are holds."""
    out = []
    for segment, start in zip(segments, starts):
        for i, (t, pos, vel, acc) in enumerate(segment):
            t += start
            if out and t <= out[-1][0] + 1e-6:
                if i == 0:
                    continue  # same instant as the previous segment's last point
                raise ValueError('trajectory times are not increasing')
            out.append((t, pos, vel, acc))
    return out


def max_joint_step(segment):
    """Largest single-joint change between neighbouring points (radians)."""
    return max((abs(b - a) for p, q in zip(segment, segment[1:])
                for a, b in zip(p[1], q[1])), default=0.0)
