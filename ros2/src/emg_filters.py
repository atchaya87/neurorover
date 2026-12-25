"""EMG filters in plain Python, so the Pi needs no extra packages.

Each filter keeps its own memory, so feed it samples in order and use one
filter per electrode.
"""

import math


class Biquad:
    """Second-order filter: y[n] depends on the last two inputs and outputs."""

    def __init__(self, b, a):
        self.b = [value / a[0] for value in b]
        self.a = [value / a[0] for value in a]
        self.z1 = self.z2 = 0.0

    def step(self, x):
        y = self.b[0] * x + self.z1
        self.z1 = self.b[1] * x - self.a[1] * y + self.z2
        self.z2 = self.b[2] * x - self.a[2] * y
        return y


def _angle(cutoff_hz, sample_rate_hz, q):
    if not 0 < cutoff_hz < sample_rate_hz / 2:
        raise ValueError(f"{cutoff_hz} Hz needs a sample rate above {2 * cutoff_hz} Hz")
    w = 2 * math.pi * cutoff_hz / sample_rate_hz
    return math.cos(w), math.sin(w) / (2 * q)


def highpass(cutoff_hz, sample_rate_hz, q=0.7071):
    c, alpha = _angle(cutoff_hz, sample_rate_hz, q)
    return Biquad([(1 + c) / 2, -(1 + c), (1 + c) / 2], [1 + alpha, -2 * c, 1 - alpha])


def lowpass(cutoff_hz, sample_rate_hz, q=0.7071):
    c, alpha = _angle(cutoff_hz, sample_rate_hz, q)
    return Biquad([(1 - c) / 2, 1 - c, (1 - c) / 2], [1 + alpha, -2 * c, 1 - alpha])


def notch(center_hz, sample_rate_hz, q=15):
    c, alpha = _angle(center_hz, sample_rate_hz, q)
    return Biquad([1, -2 * c, 1], [1 + alpha, -2 * c, 1 - alpha])


class EmgFilter:
    """20-450 Hz band, with 60 Hz mains hum removed. For one electrode."""

    def __init__(self, sample_rate_hz):
        self.stages = [
            highpass(20, sample_rate_hz),  # sensor offset, cable movement
            notch(60, sample_rate_hz),     # mains hum (use 50 outside North America)
            lowpass(450, sample_rate_hz),
        ]

    def step(self, x):
        for stage in self.stages:
            x = stage.step(x)
        return x
