import pytest

from perception.gestures import UNKNOWN, GestureTrigger
from perception.sequence import (CANCEL, TOGGLE, SequenceRecorder, schedule, to_score,
                                 two_hand_command)


def test_commands():
    assert two_hand_command(None, None) == 0
    assert two_hand_command(0, 0) == 0
    assert two_hand_command(5, None) == TOGGLE
    assert two_hand_command(0, 5) == TOGGLE
    assert two_hand_command(5, 5) == CANCEL
    assert two_hand_command(1, 2) == 12
    assert two_hand_command(5, 2) == 52  # right open palm with a left count is button 5
    assert two_hand_command(8, 6) == 86
    assert two_hand_command(8, None) == UNKNOWN  # half a step
    assert two_hand_command(1, 1) == UNKNOWN  # too short for the arm
    assert two_hand_command(1, 5) == UNKNOWN  # open palm is not a length
    assert two_hand_command(3, 2) == UNKNOWN  # disabled cup


def test_record_through_trigger():
    trigger, rec, finished = GestureTrigger(2, 1), SequenceRecorder(), []
    for r, l in [(1, 2), (5, 0), (1, 2), (4, 6), (0, 5)]:
        for cmd in [two_hand_command(0, 0)] + [two_hand_command(r, l)] * 4:
            fired = trigger.update(cmd)
            if fired is not None:
                finished.append(rec.handle(fired)[1])
    # first (1, 2) came before start, so it is ignored
    assert finished[-1] == [(1, 2), (4, 6)]
    assert not rec.recording


def test_cancel_and_ignored_when_idle():
    rec = SequenceRecorder()
    rec.handle(12)
    assert rec.steps == []
    rec.handle(TOGGLE)
    rec.handle(12)
    rec.handle(CANCEL)
    assert rec.steps == [] and not rec.recording
    rec.handle(TOGGLE)
    assert rec.handle(TOGGLE)[1] is None


def test_schedule():
    assert schedule([(1, 1), (3, 2)], 4.0) == [(0.0, 1), (4.0, 3), (6.0, 3)]
    with pytest.raises(ValueError):
        schedule([(1, 1)], 0)


def test_to_score():
    assert to_score([(8, 2), (5, 6)], 50) == {'bpm': 144.0, 'notes': [[8, 6], [5, 18]]}
    assert to_score([(1, 2)], 100)['bpm'] == 72.0
    with pytest.raises(ValueError):
        to_score([(1, 2)], 0)
