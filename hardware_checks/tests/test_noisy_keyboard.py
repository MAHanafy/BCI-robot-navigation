#!/usr/bin/env python3
"""test_noisy_keyboard.py -- unit test of the noisy keyboard (simulated BCI
errors) without ROS or the robot.

    python3 test_noisy_keyboard.py
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src'))
from tiago_bci_experiment.noisy_keyboard import NoisyKeyboard, to_prob  # noqa: E402


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def measured_rate(p, n=20000, seed=1):
    clk = Clock()
    nk = NoisyKeyboard(flip_prob=p, min_interval_s=3.0, seed=seed, clock=clk)
    flips = 0
    for i in range(n):
        clk.t += 3.0
        sent, flipped = nk.apply('LEFT' if i % 2 else 'RIGHT')
        assert flipped == (sent != ('LEFT' if i % 2 else 'RIGHT'))
        flips += flipped
    return flips / n


def main():
    # 1. flip rate comes out as set (20000 presses -> within +-1.5 points)
    for p in (0.0, 0.15, 0.2, 0.5, 1.0):
        r = measured_rate(p)
        assert abs(r - p) < 0.015, (p, r)
        print(f'  set {p:.0%} -> measured {r:.1%}')

    # 2. same seed -> same flips (repeatable runs); different seed -> different
    def seq(seed):
        clk = Clock()
        nk = NoisyKeyboard(0.2, 3.0, seed=seed, clock=clk)
        out = []
        for _ in range(50):
            clk.t += 3.0
            out.append(nk.apply('LEFT')[1])
        return out
    assert seq(7) == seq(7) and seq(7) != seq(8)

    # 3. one command per 3 s: a second press inside the window is ignored
    clk = Clock()
    nk = NoisyKeyboard(0.0, 3.0, clock=clk)
    assert nk.apply('LEFT') == ('LEFT', False)
    clk.t = 2.9
    assert nk.apply('RIGHT') is None and abs(nk.wait_left() - 0.1) < 1e-9
    clk.t = 3.0
    assert nk.apply('RIGHT') == ('RIGHT', False)

    # 4. rate can change mid-session; '20' and 0.2 mean the same
    assert to_prob('20') == to_prob(0.2) == 0.2
    nk.set_flip_prob(15)
    assert nk.flip_prob == 0.15
    for bad in (-0.1, 101):
        try:
            to_prob(bad)
            raise AssertionError(bad)
        except ValueError:
            pass

    # 5. what the trial CSV will say
    nk.set_flip_prob(0.2)
    assert nk.source_tag(True) == 'NOISY_KB_P20_FLIPPED'
    assert nk.source_tag(False) == 'NOISY_KB_P20_KEPT'
    print('test_noisy_keyboard: all checks passed')


if __name__ == '__main__':
    main()
