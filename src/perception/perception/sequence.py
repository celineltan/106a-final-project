"""Two-hand commands -> recorded sequence -> score. No ROS or MediaPipe.

Right hand number (see gestures.hand_number): which button. Left hand number: how
many measures until the next press (one measure = 3 beats). 6, 7 and 8 use the
same hand shapes on both hands. One open palm (5) with the other hand down or in a
fist: start, and again to stop. Both open palms: cancel. Fists or no hands: ready
for the next one.
"""
from perception.gestures import UNKNOWN

BUTTONS = (1, 2, 4, 5, 6, 8)  # cups with a clip; 3 and 7 are disabled
# Under 2 measures the arm cannot get there; 5 is left out because an open palm
# means start/stop/cancel.
MEASURES = (2, 3, 4, 6, 7, 8)
BEATS_PER_MEASURE = 3
MUSIC_BPM = 72
TOGGLE = 100
CANCEL = 200


def two_hand_command(right, left):
    """right, left: hand numbers 0-8, None if not visible.

    Returns 0 (release), TOGGLE, CANCEL, a step code (10*button + measures)
    or UNKNOWN. Feed the result to GestureTrigger.
    """
    r, l = right or 0, left or 0
    if r == 0 and l == 0:
        return 0
    if r == 5 and l == 5:
        return CANCEL
    if (r, l) in ((5, 0), (0, 5)):
        return TOGGLE
    if r in BUTTONS and l in MEASURES:
        return 10 * r + l
    return UNKNOWN


class SequenceRecorder:
    def __init__(self, max_steps=16):
        self.max_steps = max_steps
        self.recording = False
        self.steps = []  # (button, measures)

    def handle(self, command):
        """Apply a fired command. Returns (message, finished sequence or None)."""
        if command == CANCEL:
            self.recording, self.steps = False, []
            return 'cancelled', None
        if command == TOGGLE:
            if not self.recording:
                self.recording, self.steps = True, []
                return 'recording started', None
            self.recording = False
            if not self.steps:
                return 'stopped, nothing recorded', None
            return f'finished: {len(self.steps)} steps', list(self.steps)
        if not self.recording:
            return 'ignored: show one open palm to start', None
        if len(self.steps) >= self.max_steps:
            return 'ignored: sequence is full', None
        button, measures = divmod(command, 10)
        self.steps.append((button, measures))
        return f'step {len(self.steps)}: button {button}, {measures} measures', None


def to_score(steps, speed):
    """[(button, measures)] -> score for `play`.

    speed: pendant slider percent. The slider stretches the whole trajectory, so the
    score asks for a proportionally faster tempo to come out at MUSIC_BPM.
    """
    if not 0 < speed <= 100:
        raise ValueError(f'speed must be above 0 and at most 100, got {speed}')
    return {'bpm': round(MUSIC_BPM * 100 / speed, 2),
            'notes': [[button, measures * BEATS_PER_MEASURE] for button, measures in steps]}


def schedule(steps, beat):
    """[(seconds, button)]: each step lasts one beat, its presses evenly spaced."""
    if beat <= 0:
        raise ValueError('beat must be positive')
    return [(i * beat + k * beat / repeats, button)
            for i, (button, repeats) in enumerate(steps)
            for k in range(repeats)]
