# SPDX-License-Identifier: Apache-2.0
"""Evaluates a controller on every committed seed of a task split and reports the success rate with a Wilson
interval.

Every seed counts: a crash is a FAIL, and an INCONCLUSIVE run counts against the rate.
More than 5% INCONCLUSIVE makes the whole evaluation invalid.
The result file is written once, atomically, after the last seed, so an interrupted run publishes nothing.

    python3 tools/evidence/task_eval.py sort expert --out tools/evidence/results/sort-expert.json
"""
import argparse
import json
import math
import multiprocessing
import os
import pathlib
import sys
import tempfile
from dataclasses import dataclass

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "sim_checks"))

INCONCLUSIVE_LIMIT = 0.05
Z95 = 1.959963984540054


@dataclass(frozen=True)
class Task:
    build: object  # seed -> (model, objects)
    controllers: dict  # name -> () -> controller; a controller is built from nothing of the scene
    judge: object  # episode -> verdict with .verdict, .failed, .metrics
    seeds: object  # () -> {"train": [...], "val": [...], "test": [...]}
    seconds: float


def _sort():
    from tasks import sort, sort_judge

    return Task(sort.build, {"expert": sort.Expert}, sort_judge.judge, sort.seeds, 90.0)


TASKS = {"sort": _sort}


def wilson(passed, n, z=Z95):
    """The Wilson score interval for passed successes out of n."""
    if n == 0:
        return (0.0, 1.0)
    p = passed / n
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return (max(0.0, centre - half), min(1.0, centre + half))


def run_seed(task_name, controller, seed):
    """One seed's outcome; any exception, from the build or the judge as well, is that seed's FAIL."""
    from tasks import harness

    try:
        task = TASKS[task_name]()
        model, objects = task.build(seed)
        episode = harness.run(model, task.controllers[controller](), objects=objects, seconds=task.seconds)
        verdict = task.judge(episode)
        return {"seed": seed, "verdict": verdict.verdict, "failed": list(verdict.failed),
                "metrics": {k: v for k, v in verdict.metrics.items() if k != "blocks"}, "error": episode.error,
                "seconds": float(episode.pinch[-1, 0])}
    except Exception as exc:  # noqa: BLE001 - a crash is scored, never an abort.
        return {"seed": seed, "verdict": "FAIL", "failed": ["error"], "metrics": {},
                "error": f"{type(exc).__name__}: {exc}", "seconds": 0.0}


def summarise(per_seed):
    n = len(per_seed)
    passed = sum(1 for r in per_seed if r["verdict"] == "PASS")
    inconclusive = sum(1 for r in per_seed if r["verdict"] == "INCONCLUSIVE")
    conditions = {}
    for r in per_seed:
        if r["verdict"] != "PASS":
            for c in r["failed"]:
                conditions[c] = conditions.get(c, 0) + 1
    lo, hi = wilson(passed, n)
    return {"n": n, "passed": passed, "failed": n - passed - inconclusive, "inconclusive": inconclusive,
            "rate": passed / n if n else 0.0, "wilson95": [lo, hi],
            "valid": n > 0 and inconclusive / n <= INCONCLUSIVE_LIMIT, "conditions": dict(sorted(conditions.items()))}


def _star(args):
    return run_seed(*args)


def evaluate(task, controller, split="test", workers=16, runner=None):
    seeds = TASKS[task]().seeds()[split]
    jobs = [(task, controller, s) for s in seeds]
    if runner is not None or workers <= 1:
        per_seed = [(runner or _star)(job) for job in jobs]
    else:
        with multiprocessing.get_context("fork").Pool(workers) as pool:
            per_seed = pool.map(_star, jobs, chunksize=1)
    return {"task": task, "controller": controller, "split": split, **summarise(per_seed), "per_seed": per_seed}


def publish(result, out):
    """Writes result to out in one step: a temporary file in the same directory, then a rename."""
    out = pathlib.Path(out)
    fd, tmp = tempfile.mkstemp(prefix=".partial-", dir=out.parent)
    try:
        with os.fdopen(fd, "w") as f:
            json.dump(result, f, indent=1)
            f.write("\n")
        os.replace(tmp, out)
    except BaseException:
        os.unlink(tmp)
        raise


def table(result):
    """The README table row for one evaluation."""
    lo, hi = result["wilson95"]
    conditions = ", ".join(f"{k} {v}" for k, v in result["conditions"].items()) or "none"
    return ("| Controller | Test seeds | PASS | FAIL | INCONCLUSIVE | Success rate | Wilson 95% | Failed conditions |\n"
            "|---|---|---|---|---|---|---|---|\n"
            f"| {result['controller']} | {result['n']} | {result['passed']} | {result['failed']} | "
            f"{result['inconclusive']} | {100 * result['rate']:.1f}% | {100 * lo:.1f}% to {100 * hi:.1f}% | "
            f"{conditions} |")


def main(argv=None, runner=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("task", choices=sorted(TASKS))
    parser.add_argument("controller")
    parser.add_argument("--split", default="test")
    parser.add_argument("--workers", type=int, default=16)
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)
    result = evaluate(args.task, args.controller, args.split, args.workers, runner=runner)
    publish(result, args.out)
    print(table(result))
    return 0 if result["valid"] else 1


if __name__ == "__main__":
    sys.exit(main())
