# SPDX-License-Identifier: Apache-2.0
"""The sort judge: the expert passes, and every shortcut a controller could take fails with its named condition."""
import copy

import numpy as np
import pytest

from expected import HOME
from tasks import gripper, harness, sort, sort_judge

REST = sort.BIN_FLOOR + sort.BLOCK_HALF + 0.0005
INNER = sort.BIN_INNER / 2


class Hold:
    def reset(self, snapshot):
        pass

    def act(self, snapshot):
        return np.array(HOME), gripper.OPEN


def _sorted_layout():
    """Every block resting on its own bin's floor, two to a bin."""
    out = {}
    for block in sort.BLOCKS:
        x, y = sort.BINS[sort.colour_of(block)]
        out[block] = [x + (-0.03 if block.endswith("_0") else 0.03), y, REST]
    return out


def _placed(layout, seconds=1.5, **kwargs):
    model = copy.deepcopy(sort._base_model())
    for block, (x, y, z) in layout.items():
        a = model.jnt_qposadr[model.body(block).jntadr[0]]
        model.qpos0[a:a + 7] = [x, y, z, 1, 0, 0, 0]
    return harness.run(model, kwargs.pop("controller", Hold()), objects=list(sort.BLOCKS), seconds=seconds, **kwargs)


def test_expert_passes_test_seeds_0_to_4():
    for seed in sort.seeds()["test_retired"][:5]:
        model, objects = sort.build(seed)
        episode = harness.run(model, sort.Expert(), objects=objects, seconds=90)
        verdict = sort_judge.judge(episode)
        assert verdict.verdict == "PASS", (seed, verdict.failed)
        assert verdict.metrics["sorted"] == 6


def test_a_sorted_layout_passes():
    verdict = sort_judge.judge(_placed(_sorted_layout()))
    assert verdict.verdict == "PASS", verdict.failed


def _on_rim(layout):
    x, y = sort.BINS["red"]
    layout["block_red_0"] = [x - INNER - sort.BIN_WALL[0], y, sort.BIN_WALL[1] + sort.BLOCK_HALF + 0.0005]
    return layout, {}


def _above_rim(layout):
    x, y, _ = layout["block_red_1"]
    layout["block_red_0"] = [x, y, REST + 2 * sort.BLOCK_HALF + 0.001]
    return layout, {}


def _wrong_bin(layout):
    x, y = sort.BINS["green"]
    layout["block_red_0"] = [x, y + 0.035, REST]
    return layout, {}


def _wedged(layout):
    x, y = sort.BINS["red"]
    layout["block_red_0"] = [x - 0.03, y + INNER - sort.BLOCK_HALF - 0.0005, REST + 0.004]
    # Pressed into the north wall and held up against gravity: it touches the wall and nothing below it.
    weight = sort_judge_mass() * 9.81
    return layout, {"schedule": harness.Schedule(forces=((0.0, 99.0, "block_red_0", (0, 2.0, weight, 0, 0, 0)),))}


def sort_judge_mass():
    return float(sort._base_model().body("block_red_0").mass[0])


def _slow_write(layout):
    model = sort._base_model()
    a = model.jnt_qposadr[model.body("block_red_0").jntadr[0]]

    def creep(model, data, step):
        data.qpos[a] += 1e-7

    return layout, {"tamper": creep}


@pytest.mark.parametrize("control,condition", (
    (_on_rim, "contained"), (_above_rim, "contained"), (_wrong_bin, "colour"), (_wedged, "support"),
    (_slow_write, "audit")))
def test_every_placement_shortcut_fails_with_its_condition(control, condition):
    layout, kwargs = control(_sorted_layout())
    verdict = sort_judge.judge(_placed(layout, **kwargs))
    assert verdict.verdict == "FAIL" and condition in verdict.failed, verdict.failed


class HoldInBin(sort.Expert):
    """Carries the first block into its bin and never lets go."""

    def _plan_next(self, snapshot):
        super()._plan_next(snapshot)
        last_closed = max(i for i, step in enumerate(self.plan) if step != "check" and step[1] == gripper.CLOSED)
        self.plan = self.plan[:last_closed + 1]
        self.q = self.plan[-1][0]
        self._hold(2.0, gripper.CLOSED)
        self.done = set(sort.BLOCKS)
        self.finished = True


def test_a_block_still_held_in_its_bin_fails_on_the_gripper():
    model, objects = sort.build(sort.seeds()["test_retired"][0])
    episode = harness.run(model, HoldInBin(), objects=objects, seconds=30)
    verdict = sort_judge.judge(episode)
    assert verdict.verdict == "FAIL" and "gripper" in verdict.failed, verdict.failed


def test_support_needs_a_contact_from_below():
    layout, kwargs = _wedged(_sorted_layout())
    blocks = sort_judge.judge(_placed(layout, **kwargs)).metrics["blocks"]
    assert blocks["block_red_1"]["supported"] and not blocks["block_red_0"]["supported"]
    assert blocks["block_red_0"]["bin"] == "red"


def test_unreachable_block_ends_as_fail():
    model, objects = sort.build(sort.seeds()["test_retired"][0])
    adr = {b: model.jnt_qposadr[model.body(b).jntadr[0]] for b in objects}
    # The topmost block rests on others and holds nothing up, so moving it leaves the pile at rest.
    top = max(objects, key=lambda b: model.qpos0[adr[b] + 2])
    model.qpos0[adr[top]:adr[top] + 7] = [1.2, 0.0, sort.BLOCK_HALF, 1, 0, 0, 0]
    episode = harness.run(model, sort.Expert(), objects=objects, seconds=90)
    assert episode.error is not None and "IK" in episode.error
    assert sort_judge.judge(episode).verdict == "FAIL"
