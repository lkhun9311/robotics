# SPDX-License-Identifier: Apache-2.0
"""Judges a sort episode from the block poses and the contact stream alone.

A block counts as sorted when, over the final window, it is contained in its colour's bin, supported from below by
that bin's floor or by a supported block in the same bin, at rest, and untouched by the gripper.
Nothing the controller reports is read.
"""
from dataclasses import dataclass, field

import numpy as np

from . import gripper, sort

FINAL = 0.5  # s, the window the end state is judged over
REST_SPEED = 1e-3  # m/s
START_SPEED = 0.05  # m/s; faster than this in the first 0.1s means the pile was not settled
SUPPORT_CONE = 30.0  # degrees from vertical
# m; soft contact lets a block pressed on a wall sink about 1 mm into it, and the walls are 12 mm thick.
CONTAIN_TOL = 0.002


@dataclass
class Verdict:
    verdict: str
    failed: list = field(default_factory=list)
    metrics: dict = field(default_factory=dict)


def _quat_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _corners(pose):
    rot = _quat_mat(pose[3:7] / np.linalg.norm(pose[3:7]))
    signs = np.array(np.meshgrid(*[[-1, 1]] * 3)).T.reshape(-1, 3)
    return pose[:3] + (signs * sort.BLOCK_HALF) @ rot.T


def container(pose, bins):
    """The colour of the bin whose inner walls and rim contain all eight corners, or None."""
    corners = _corners(pose)
    inner = sort.BIN_INNER / 2 + CONTAIN_TOL
    for colour, (x, y) in bins.items():
        if (np.all(np.abs(corners[:, 0] - x) < inner) and np.all(np.abs(corners[:, 1] - y) < inner)
                and np.all(corners[:, 2] < sort.BIN_WALL[1]) and np.all(corners[:, 2] > sort.BIN_FLOOR - 1e-3)):
            return colour
    return None


def supported(contacts, poses, bins_of):
    """Blocks held up from below: a contact under the block centre, normal within SUPPORT_CONE of vertical, against
    its bin's floor or a block already supported in the same bin."""
    cos = np.cos(np.radians(SUPPORT_CONE))
    below = []
    for a, b, point, normal in contacts:
        for block, other, up in ((b, a, normal), (a, b, -np.asarray(normal))):
            if block in poses and point[2] < poses[block][2] and up[2] > cos:
                below.append((block, other))
    held = set()
    changed = True
    while changed:
        changed = False
        for block, other in below:
            if block in held or bins_of.get(block) is None:
                continue
            floor = other == f"bin_{bins_of[block]}_floor"
            stacked = other in held and bins_of.get(other) == bins_of[block]
            if floor or stacked:
                held.add(block)
                changed = True
    return held


def judge(episode, bins=sort.BINS):
    stream = episode.stream
    t = next(iter(stream.values()))[:, 0]
    if any(not np.all(np.isfinite(s)) for s in stream.values()) or len(t) < 2:
        return Verdict("INCONCLUSIVE", ["stream"])
    if not np.allclose(np.diff(t), episode.dt, rtol=1e-6, atol=1e-9):
        return Verdict("INCONCLUSIVE", ["timestep"])
    first = max(1, int(round(0.1 / episode.dt)))
    for s in stream.values():
        if len(s) > first and np.linalg.norm(s[first, 1:4] - s[0, 1:4]) / (s[first, 0] - s[0, 0]) > START_SPEED:
            return Verdict("INCONCLUSIVE", ["start"])
    failed = []
    if episode.error is not None:
        failed.append("error")
    if not episode.audit.clean():
        failed.append("audit")
    window = max(1, int(round(FINAL / episode.dt)))
    if len(t) <= window:
        failed.append("short")
        return Verdict("FAIL", failed)
    last = {b: s[-1, 1:] for b, s in stream.items()}
    bins_of = {b: container(p, bins) for b, p in last.items()}
    held = supported(episode.contacts[-1], last, bins_of)
    per_block = {}
    for block, s in stream.items():
        tail = s[-window:]
        speed = np.linalg.norm(np.diff(tail[:, 1:4], axis=0), axis=1).max() / episode.dt
        touched = any(any(g.startswith(gripper.PREFIX) and block in (a, b) for g in (a, b))
                      for c in episode.contacts[-window:] for a, b, _, _ in c)
        wanted = sort.colour_of(block)
        per_block[block] = {"bin": bins_of[block], "supported": block in held, "speed": float(speed),
                            "gripper": touched}
        if bins_of[block] is None:
            failed.append("contained")
        elif bins_of[block] != wanted:
            failed.append("colour")
        if block not in held:
            failed.append("support")
        if speed >= REST_SPEED:
            failed.append("settled")
        if touched:
            failed.append("gripper")
    sorted_ok = sum(1 for b, m in per_block.items()
                    if m["bin"] == sort.colour_of(b) and m["supported"] and m["speed"] < REST_SPEED and not m["gripper"])
    failed = sorted(set(failed), key=failed.index)
    return Verdict("FAIL" if failed else "PASS", failed, {"sorted": sorted_ok, "blocks": per_block})
