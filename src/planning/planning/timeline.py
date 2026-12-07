"""Fit planned motion segments onto a beat. No ROS imports.

A point is (time, positions, velocities, accelerations); a segment is a list of
points starting at time 0.
"""

from math import isclose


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


def parse_score(data, buttons, max_notes=64):
    """Validate {"bpm": 80, "notes": [[button, beats until the next note], ...]}.

    Returns (notes, bpm). bpm is None if it was left out.
    """
    def positive(v):
        return type(v) in (int, float) and 0 < v < float('inf')

    notes = data.get('notes')
    if set(data) - {'bpm', 'notes'}:
        raise ValueError(f'unknown keys: {sorted(set(data) - {"bpm", "notes"})}')
    if not isinstance(notes, list) or not 1 <= len(notes) <= max_notes:
        raise ValueError(f'score needs 1-{max_notes} notes')
    for item in notes:
        if (not isinstance(item, list) or len(item) != 2
                or type(item[0]) is not int or not positive(item[1])):
            raise ValueError(f'bad note {item!r}: use [button, beats]')
        if item[0] not in buttons:
            raise ValueError(f'no position for button {item[0]}')
    bpm = data.get('bpm')
    if bpm is not None and not positive(bpm):
        raise ValueError(f'bpm must be a positive number, got {bpm!r}')
    return [(button, beats) for button, beats in notes], bpm


def score_times(notes, bpm, durations, press_segments, headroom=0.9):
    """Contact time in seconds for every note.

    durations: length of every planned segment. press_segments[i]: index of the
    segment that presses note i. With bpm None, uses `headroom` of the fastest
    tempo that fits. Returns (times, bpm, fastest_bpm); raises TimingError if bpm
    is faster than the arm can manage.
    """
    beats = [0.0]
    for _, length in notes[:-1]:
        beats.append(beats[-1] + length)
    fastest, limit = float('inf'), None
    for i in range(1, len(notes)):
        needed = sum(durations[press_segments[i - 1] + 1:press_segments[i] + 1])
        allowed = 60.0 * (beats[i] - beats[i - 1]) / needed
        if allowed < fastest:
            fastest, limit = allowed, i
    if bpm is None:
        bpm = 60.0 if limit is None else headroom * fastest
    elif bpm > fastest:
        raise TimingError(
            f'{bpm:g} bpm is too fast: note {limit} (button {notes[limit - 1][0]}) to note '
            f'{limit + 1} (button {notes[limit][0]}) allows at most {fastest:.1f} bpm. '
            'Lower the bpm or give that note more beats')
    return [b * 60.0 / bpm for b in beats], bpm, fastest


def place(durations, targets, margin=1.0):
    """Start time for each segment.

    targets[i] is None (start as soon as the previous segment ends) or the beat
    time at which segment i must END, i.e. the moment of contact. All targets are
    shifted by one offset so the approach before the first contact fits.
    """
    first = next((i for i, t in enumerate(targets) if t is not None), None)
    offset = 0.0
    if first is not None:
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
    """Join rest-to-rest segments and hold position during gaps."""
    out = []
    for segment, start in zip(segments, starts):
        for i, (t, pos, vel, acc) in enumerate(segment):
            t += start
            if i == 0 and out:
                previous = out[-1][1]
                if len(previous) != len(pos) or not all(
                    isclose(a, b, rel_tol=0.0, abs_tol=1e-6) for a, b in zip(previous, pos)
                ):
                    raise ValueError('Playback trajectory has a position jump between segments')
                pos = previous
            if out and t <= out[-1][0] + 1e-6:
                if i == 0:
                    continue  # same instant as the previous segment's last point
                raise ValueError('trajectory times are not increasing')
            if i == 0 or i == len(segment) - 1:
                vel = [0.0] * len(vel)
                acc = [0.0] * len(acc)
            out.append((t, pos, vel, acc))
    return out


def max_joint_step(segment):
    """Largest single-joint change between neighbouring points (radians)."""
    return max((abs(b - a) for p, q in zip(segment, segment[1:])
                for a, b in zip(p[1], q[1])), default=0.0)
