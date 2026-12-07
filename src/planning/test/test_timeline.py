import pytest

from planning.timeline import (TimingError, max_joint_step, merge, parse_score, parse_sequence,
                               place, score_times)


def test_place_puts_contact_on_the_beat():
    # approach, press, release, press, release
    starts = place([3.0, 0.5, 0.5, 0.5, 0.5], [None, 0.0, None, 2.0, None], margin=1.0)
    contacts = [starts[1] + 0.5, starts[3] + 0.5]
    assert contacts[1] - contacts[0] == pytest.approx(2.0)
    assert starts[1] >= 3.0


def test_place_rejects_fast_beat():
    with pytest.raises(TimingError):
        place([0.5, 0.5, 0.5], [0.0, None, 0.6])


def test_merge_holds_and_deduplicates():
    seg = [(0.0, [0.0], [], []), (1.0, [1.0], [], [])]
    back = [(0.0, [1.0], [], []), (1.0, [0.0], [], [])]
    assert [p[0] for p in merge([seg, back], [0.0, 1.0])] == [0.0, 1.0, 2.0]
    assert [p[0] for p in merge([seg, back], [0.0, 3.0])] == [0.0, 1.0, 3.0, 4.0]
    assert max_joint_step(seg) == 1.0


def test_parse_sequence():
    assert parse_sequence([[1, 2]], {1}) == [(1, 2)]
    for bad in [[], [[4, 1]], [[1, 9]], [[1]], [[1.0, 1]], 'x']:
        with pytest.raises(ValueError):
            parse_sequence(bad, {1})


def test_parse_score():
    assert parse_score({'notes': [[1, 2], [2, 0.5]]}, {1, 2}) == ([(1, 2), (2, 0.5)], None)
    assert parse_score({'bpm': 80, 'notes': [[1, 1]]}, {1})[1] == 80
    for bad in [{}, {'notes': []}, {'notes': [[3, 1]]}, {'notes': [[1, 0]]},
                {'notes': [[1, True]]}, {'notes': [[1]]}, {'notes': [[1, 1]], 'bpm': 0},
                {'notes': [[1, 1]], 'tempo': 80}]:
        with pytest.raises(ValueError):
            parse_score(bad, {1, 2})


# approach, press, release (1 s), press (0.5 s), move (2.5 s), press (0.5 s), leave
DURATIONS = [3.0, 0.5, 1.0, 0.5, 2.5, 0.5, 1.0]
PRESSES = [1, 3, 5]


def test_score_times_lands_each_note_on_its_beat():
    notes = [(1, 2), (1, 4), (2, 1)]
    times, bpm, fastest = score_times(notes, 60, DURATIONS, PRESSES)
    assert times == [0.0, 2.0, 6.0] and bpm == 60
    assert fastest == pytest.approx(60 * 2 / 1.5)  # 1.5 s for 2 beats beats 3.0 s for 4
    targets = [None] * len(DURATIONS)
    for segment, time in zip(PRESSES, times):
        targets[segment] = time
    starts = place(DURATIONS, targets)
    contacts = [starts[i] + DURATIONS[i] for i in PRESSES]
    assert [c - contacts[0] for c in contacts] == pytest.approx(times)


def test_score_times_tempo_limit():
    notes = [(1, 1), (1, 2), (2, 1)]  # limit: 1.5 s in 1 beat = 40 bpm
    with pytest.raises(TimingError, match=r'note 1 \(button 1\) to note 2.*40\.0 bpm'):
        score_times(notes, 41, DURATIONS, PRESSES)
    for bpm in (40.0, None):  # exactly the limit, and automatic
        times, used, fastest = score_times(notes, bpm, DURATIONS, PRESSES)
        assert fastest == pytest.approx(40.0)
        assert used == pytest.approx(bpm or 36.0)
        targets = [None] * len(DURATIONS)
        for segment, time in zip(PRESSES, times):
            targets[segment] = time
        place(DURATIONS, targets)  # must not raise
