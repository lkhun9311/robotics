# SPDX-License-Identifier: Apache-2.0
"""Runs a render script in its own process with MuJoCo's headless EGL backend.

MUJOCO_GL is read when mujoco is imported, and CI has no display.
So a render in the pytest process would fall back to GLFW and fail to create a context.
"""
import os
import pathlib
import subprocess
import sys

HERE = str(pathlib.Path(__file__).resolve().parent)


def run(script, timeout=300):
    """Runs script with tools/sim_checks on sys.path and returns its stdout; fails the test on a non-zero exit."""
    env = dict(os.environ, MUJOCO_GL="egl", PYOPENGL_PLATFORM="egl")
    prelude = f"import sys\nsys.path.insert(0, {HERE!r})\n"
    r = subprocess.run([sys.executable, "-c", prelude + script], env=env, capture_output=True, text=True,
                       timeout=timeout)
    assert r.returncode == 0, r.stderr[-2000:]
    return r.stdout
