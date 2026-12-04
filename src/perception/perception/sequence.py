"""Two-hand commands -> recorded sequence -> press times. No ROS or MediaPipe.

Right hand fingers (1-3): which button. Left hand fingers (1-4): how many presses
in that beat. One open palm (5) with the other hand down or in a fist: start, and
again to stop. Both open palms: cancel. Fists or no hands: ready for the next one.
"""
from perception.gestures import UNKNOWN

NUM_BUTTONS = 3  # set to 4 once there is a fourth cup
MAX_REPEATS = 4
TOGGLE = 100
CANCEL = 200


def two_hand_command(right, left):
    """right/left: finger count 0-5 or None if that hand is not visible.

    Returns 0 (release), TOGGLE, CANCEL, a step code (10*button + repeats)
    or UNKNOWN. Feed the result to GestureTrigger.
    """
    r, l = right or 0, left or 0
    if r == 0 and l == 0:
        return 0
    if r == 5 and l == 5:
        return CANCEL
    if (r, l) in ((5, 0), (0, 5)):
        return TOGGLE
    if 1 <= r <= NUM_BUTTONS and 1 <= l <= MAX_REPEATS:
        return 10 * r + l
    return UNKNOWN


class SequenceRecorder:
    def __init__(self, max_steps=16):
        self.max_steps = max_steps
        self.recording = False
        self.steps = []  # (button, repeats)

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
        button, repeats = divmod(command, 10)
        self.steps.append((button, repeats))
        return f'step {len(self.steps)}: button {button} x{repeats}', None


def schedule(steps, beat):
    """[(seconds, button)]: each step lasts one beat, its presses evenly spaced."""
    if beat <= 0:
        raise ValueError('beat must be positive')
    return [(i * beat + k * beat / repeats, button)
            for i, (button, repeats) in enumerate(steps)
            for k in range(repeats)]
