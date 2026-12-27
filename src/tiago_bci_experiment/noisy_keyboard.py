#!/usr/bin/env python3
"""noisy_keyboard.py -- simulated BCI errors for the keyboard terminal.

The operator presses LEFT or RIGHT; with probability `flip_prob` the
command is swapped before it is sent on /bci_decision, to mimic a
decoder misreading the participant. Same idea as the command perturbation
in Simonetto et al. (IROS 2026), which flipped commands with p = 0.2 and
allowed one command per 3 s.

No ROS in this file, so it can be unit-tested anywhere
(hardware_checks/tests/test_noisy_keyboard.py).
"""
import random
import time

OPPOSITE = {'LEFT': 'RIGHT', 'RIGHT': 'LEFT'}


def to_prob(p):
    """0.2, 20 or '20' -> 0.2. Values above 1 are read as percent."""
    p = float(p)
    if p > 1.0:
        p /= 100.0
    if not 0.0 <= p <= 1.0:
        raise ValueError(f'flip rate must be 0-100 %, got {p}')
    return p


class NoisyKeyboard:
    def __init__(self, flip_prob=0.0, min_interval_s=3.0, seed=None, clock=time.monotonic):
        self.set_flip_prob(flip_prob)
        self.min_interval_s = float(min_interval_s)
        self.rng = random.Random(seed)      # seed=None -> random; int -> repeatable runs
        self.clock = clock
        self.last_sent = None

    def set_flip_prob(self, p):
        self.flip_prob = to_prob(p)

    def wait_left(self):
        """Seconds until the next command is allowed (0 if allowed now)."""
        if self.last_sent is None:
            return 0.0
        return max(0.0, self.min_interval_s - (self.clock() - self.last_sent))

    def apply(self, pressed):
        """pressed: 'LEFT' or 'RIGHT'.
        Returns (sent, flipped), or None if inside the refractory period."""
        if pressed not in OPPOSITE:
            raise ValueError(pressed)
        if self.wait_left() > 0:
            return None
        flipped = self.rng.random() < self.flip_prob
        self.last_sent = self.clock()
        return (OPPOSITE[pressed] if flipped else pressed), flipped

    def source_tag(self, flipped):
        """Goes in the decision's 'source' field; the coordinator writes it to the
        trial CSV notes as '[decided by ...]', e.g. NOISY_KB_P20_FLIPPED."""
        return f'NOISY_KB_P{round(self.flip_prob * 100)}_{"FLIPPED" if flipped else "KEPT"}'
