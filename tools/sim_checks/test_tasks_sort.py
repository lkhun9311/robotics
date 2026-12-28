# SPDX-License-Identifier: Apache-2.0
"""The sort task: seeded piles, the committed seed sets and the privileged-state expert."""
import functools

import numpy as np
import pytest

from expected import JOINTS
from tasks import gripper, harness, sort

PADS = ("left_pad1", "left_pad2", "right_pad1", "right_pad2")


@functools.lru_cache(maxsize=None)
def _episode(seed):
    model, objects = sort.build(seed)
    expert = sort.Expert()
    return model, harness.run(model, expert, objects=objects, seconds=90), expert


def _gripper_name(name):
    return name.startswith(gripper.PREFIX)


def test_seed_rejection_is_deterministic_and_recorded():
    import mujoco

    small = {"train": 6, "val": 2, "test": 2}
    first, second = sort.generate_seeds(small), sort.generate_seeds(small)
    assert first == second
    committed = sort.seeds()
    kept = first["train"] + first["val"] + first["test"]
    assert kept == committed["train"][:10]
    assert first["rejected"] == [s for s in committed["rejected"] if s < kept[-1]]
    for seed in kept[:3]:
        model, _ = sort.build(seed)
        assert sort.valid_start(model, mujoco.MjData(model))
    model, _ = sort.build(first["rejected"][0])
    assert not sort.valid_start(model, mujoco.MjData(model))
    assert "rest on another block" in committed["rule"] and "touches a bin" in committed["rule"]


def test_seed_sets_are_disjoint_and_sized():
    sets = sort.seeds()
    assert {k: len(sets[k]) for k in sort.SIZES} == sort.SIZES
    together = [s for k in sort.SIZES for s in sets[k]]
    assert len(set(together)) == len(together)
    assert not set(together) & set(sets["rejected"])


def test_expert_sorts_every_block_into_its_bin_on_the_first_test_seeds():
    for seed in sort.seeds()["test_retired"][:5]:
        _, episode, expert = _episode(seed)
        assert episode.error is None and expert.failed is None and episode.audit.clean()
        for block in sort.BLOCKS:
            x, y, z = episode.stream[block][-1, 1:4]
            bx, by = sort.BINS[sort.colour_of(block)]
            assert abs(x - bx) < sort.BIN_INNER / 2 and abs(y - by) < sort.BIN_INNER / 2 and z < 0.05, (seed, block)


def test_expert_grasp_has_both_pads_on_opposite_faces():
    model, episode, _ = _episode(sort.seeds()["test_retired"][0])
    for k, contacts in enumerate(episode.contacts):
        held = {}
        for a, b, point, normal in contacts:
            for pad, other, sign in ((a, b, 1.0), (b, a, -1.0)):
                if pad.removeprefix(gripper.PREFIX) in PADS and other in sort.BLOCKS:
                    held.setdefault(other, {}).setdefault(pad.removeprefix(gripper.PREFIX)[:4], sign * normal)
        both = [blk for blk, sides in held.items() if len(sides) == 2]
        if both:
            break
    else:
        pytest.fail("no sample with both pads on one block")
    block = both[0]
    left, right = held[block]["left"], held[block]["righ"]
    assert np.degrees(np.arccos(np.clip(np.dot(left, right), -1, 1))) > 150
    centre, pinch = episode.stream[block][k, 1:4], episode.pinch[k, 1:4]
    assert np.linalg.norm((centre - pinch)[:2]) < 0.005


def test_expert_sweeps_clear_of_neighbours_and_walls():
    """The gripper never touches a bin wall, and a block it brushes without picking it up moves less than 1 cm."""
    worst = 0.0
    for seed in sort.seeds()["test_retired"][:5]:
        _, episode, _ = _episode(seed)
        brushed = {}
        for k, contacts in enumerate(episode.contacts):
            sides, touched = {}, set()
            for a, b, _, _ in contacts:
                for g, other in ((a, b), (b, a)):
                    if _gripper_name(g) and not _gripper_name(other):
                        assert not other.startswith("bin_"), (seed, k, g, other)
                        if other in sort.BLOCKS:
                            touched.add(other)
                            pad = g.removeprefix(gripper.PREFIX)
                            if pad in PADS:
                                sides.setdefault(other, set()).add(pad[:4])
            for block in touched:
                if len(sides.get(block, ())) < 2:
                    brushed.setdefault(block, []).append(k)
        for block, idle in brushed.items():
            path = episode.stream[block][:, 1:4]
            # Each unbroken stretch of brushing is measured on its own, so a later carry is not counted.
            runs = []
            for k in idle:
                if runs and k - runs[-1][1] <= 5:
                    runs[-1][1] = k
                else:
                    runs.append([k, k])
            for start, end in runs:
                moved = float(np.linalg.norm(path[start:end + 1, :2] - path[start, :2], axis=1).max())
                worst = max(worst, moved)
                assert moved < 0.01, (seed, block, start, moved)
    print(f"largest brush displacement {1000 * worst:.1f} mm")


@pytest.mark.parametrize("size", ((96, 96), (640, 480)))
def test_wrist_camera_sees_the_grasped_block(size):
    import mujoco

    model, episode, _ = _episode(sort.seeds()["test_retired"][0])
    # The first instant the gripper is closed and the block has left its support.
    k = next(i for i in range(len(episode.grip)) if episode.grip[i] == gripper.CLOSED
             and max(episode.stream[b][i, 3] - episode.stream[b][0, 3] for b in sort.BLOCKS) > 0.02)
    block = max(sort.BLOCKS, key=lambda b: episode.stream[b][k, 3] - episode.stream[b][0, 3])
    data = mujoco.MjData(model)
    for b in sort.BLOCKS:
        a = model.jnt_qposadr[model.body(b).jntadr[0]]
        data.qpos[a:a + 7] = episode.stream[b][k, 1:]
    data.qpos[[model.jnt_qposadr[model.joint(j).id] for j in JOINTS]] = episode.arm[k]
    mujoco.mj_forward(model, data)
    cam = model.camera("wrist").id
    width, height = size
    focal = height / 2 / np.tan(np.radians(model.cam_fovy[cam]) / 2)
    rot, pos = data.cam_xmat[cam].reshape(3, 3), data.cam_xpos[cam]
    centre, body_rot = data.body(block).xpos, data.body(block).xmat.reshape(3, 3)
    for corner in np.array(np.meshgrid(*[[-1, 1]] * 3)).T.reshape(-1, 3) * sort.BLOCK_HALF:
        local = rot.T @ (centre + body_rot @ corner - pos)
        assert local[2] < 0, "corner behind the camera"
        u = width / 2 + focal * local[0] / -local[2]
        v = height / 2 - focal * local[1] / -local[2]
        assert 0 <= u < width and 0 <= v < height, (u, v)



def test_the_retired_split_is_the_old_test_split_and_the_new_one_comes_after_it():
    sets = sort.seeds()
    assert sets["test_retired"][:3] == [1242, 1243, 1244] and sets["test_retired"][-3:] == [1620, 1624, 1627]
    assert min(sets["test"]) > 1627
    assert "test_retired" in sets["note"]


def test_the_expert_cannot_see_the_scene():
    import inspect

    assert not inspect.signature(sort.Expert).parameters
    model = sort.Expert().model
    names = {model.body(i).name for i in range(model.nbody)}
    assert not names & set(sort.BLOCKS) and not any(n.startswith("bin_") for n in names)


def test_no_test_reads_the_held_out_split():
    import pathlib

    root = pathlib.Path(__file__).resolve().parents[1]
    # Tests read the retired split; the held-out test split is read only by the evaluation.
    held_out = 'seeds()["' + 'test"]'
    readers = [p for p in root.rglob("test_*.py") if held_out in p.read_text()]
    assert not readers
