# SPDX-License-Identifier: Apache-2.0
"""The task evaluation runner: the interval, the counting rules, crashes, partial runs and the README table."""
import json
import pathlib
from types import SimpleNamespace

import numpy as np
import pytest

import task_eval

ROOT = pathlib.Path(__file__).resolve().parents[3]
RESULT = ROOT / "tools" / "evidence" / "results" / "sort-expert.json"


def _outcomes(**counts):
    return [{"seed": i, "verdict": v, "failed": [] if v == "PASS" else ["x"]}
            for i, v in enumerate(v for v, n in counts.items() for _ in range(n))]


def test_wilson_interval_matches_known_values():
    lo, hi = task_eval.wilson(95, 100)
    assert (round(lo, 3), round(hi, 3)) == (0.888, 0.978)
    lo, hi = task_eval.wilson(0, 120)
    assert lo == 0.0 and round(hi, 3) == 0.031


def test_inconclusive_counts_against_and_over_five_percent_invalidates():
    six = task_eval.summarise(_outcomes(PASS=100, INCONCLUSIVE=6))
    assert not six["valid"] and six["n"] == 106
    five = task_eval.summarise(_outcomes(PASS=100, INCONCLUSIVE=5, FAIL=1))
    assert five["valid"] and five["rate"] == 100 / 106 and five["failed"] == 1


def _fake_task(monkeypatch, crash_on):
    from expected import HOME
    from tasks import gripper, sort

    class Hold:
        built_with = []

        def __init__(self, *args):
            Hold.built_with.append(args)

        def reset(self, snapshot):
            pass

        def act(self, snapshot):
            if self.seed == crash_on:
                raise RuntimeError("boom")
            return np.array(HOME), gripper.OPEN

    seeds = sort.seeds()["test_retired"][:4]

    def build(seed):
        Hold.seed = seed
        return sort.build(seed)

    def judge(episode):
        return SimpleNamespace(verdict="FAIL" if episode.error else "PASS", failed=["error"] if episode.error else [],
                               metrics={})

    task = task_eval.Task(build, {"hold": Hold}, judge, lambda: {"test": seeds}, 0.05)
    monkeypatch.setitem(task_eval.TASKS, "fake", lambda: task)
    _fake_task.hold = Hold
    return seeds


def test_crash_is_a_fail_not_an_abort(monkeypatch):
    seeds = _fake_task(monkeypatch, crash_on=None)
    crash = seeds[1]
    _fake_task(monkeypatch, crash_on=crash)
    result = task_eval.evaluate("fake", "hold", workers=1)
    assert result["n"] == 4 and result["passed"] == 3
    bad = next(r for r in result["per_seed"] if r["seed"] == crash)
    assert bad["verdict"] == "FAIL" and "boom" in bad["error"]


def test_partial_run_publishes_nothing(monkeypatch, tmp_path):
    _fake_task(monkeypatch, crash_on=None)
    calls = []

    def interrupted(job):
        calls.append(job)
        if len(calls) > 3:
            raise KeyboardInterrupt
        return task_eval._star(job)

    out = tmp_path / "out.json"
    with pytest.raises(KeyboardInterrupt):
        task_eval.main(["fake", "hold", "--out", str(out)], runner=interrupted)
    assert not out.exists() and list(tmp_path.iterdir()) == []


def test_readme_sort_table_is_what_the_results_give():
    result = json.loads(RESULT.read_text())
    assert result["n"] == len(json.loads((ROOT / "tools/sim_checks/tasks/seeds/sort.json").read_text())["test"])
    assert len(result["per_seed"]) == result["n"]
    assert task_eval.table(result) in (ROOT / "README.md").read_text()


def test_a_controller_is_built_from_nothing_of_the_scene(monkeypatch):
    seeds = _fake_task(monkeypatch, crash_on=None)
    task_eval.run_seed("fake", "hold", seeds[0])
    assert _fake_task.hold.built_with == [()]
