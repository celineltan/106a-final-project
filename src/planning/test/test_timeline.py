import pytest

from planning.timeline import TimingError, max_joint_step, merge, parse_sequence, place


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
