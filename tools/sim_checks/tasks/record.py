# SPDX-License-Identifier: Apache-2.0
"""The clock of a recorded run, for every judge that reads one.

A run has one sample per step, and sample i belongs at i * dt.
The recorded times may each be up to CLOCK_TOL of a step off, so a judge counts intervals in steps and not in times.
"""
import numpy as np

CLOCK_TOL = 1e-3  # Of a step.


def on_grid(t, dt, seconds):
    """Whether the times t are those of a whole run of seconds with a sample every dt from zero on.

    Every sample is held to its own place on the grid, so small errors cannot add up to a short record.
    """
    n = len(t)
    return bool(abs((n - 1) * dt - seconds) < dt / 2
                and np.allclose(t, np.arange(n) * dt, rtol=0.0, atol=dt * CLOCK_TOL))


def final(n, seconds, dt):
    """The last of n samples, from the one exactly seconds before the end on, or from the one just before that."""
    return slice(n - 1 - int(np.ceil(seconds / dt - 1e-6)), None)
