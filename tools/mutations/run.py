#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Runs a mutation list and reports whether each mutation makes its named test fail.

Usage: tools/mutations/run.py LIST.jsonl [LIST.jsonl ...]   (run from the repository root)
Each line is JSON with name, file, old, new, test and expect.
The text old must occur exactly once in file.
Every test runs in a private copy of the tree, so the work tree is never written, even while a test runs.
Each test must pass without its mutation first, or a failure under the mutation would show nothing.
A mutation counts as killed only when its test exits non-zero and its output contains expect.
Exits 0 when every mutation is killed, 1 when one survives, 2 when a list cannot be used.
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

# Build outputs are not sources, and a worktree's .git points outside the tree.
SKIP = shutil.ignore_patterns(".git", "build", "install", "log", "artifacts", "__pycache__")


def tail(r):
    return [f"    {line}" for line in (r.stdout + r.stderr).splitlines()[-15:]]


def run(cmd, copy):
    # A bytecode file left by the unmutated run could stand in for a mutated source of the same size and second.
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    return subprocess.run(cmd, shell=True, cwd=copy, env=env, capture_output=True, text=True)


def run_list(path, copy, baseline):
    """True when every mutation is killed, False when one survives, None when the list cannot be used."""
    with open(path) as f:
        mutations = [json.loads(line) for line in f if line.strip()]
    if not mutations:
        # A truncated or empty list would otherwise pass without running a test.
        print(f"BROKEN   {path}: the list holds no mutation")
        return None
    all_killed = True
    for m in mutations:
        target = os.path.join(copy, m["file"])
        # A symlink or an absolute path would write through to a file outside the private copy.
        real = os.path.realpath(target)
        if os.path.isabs(m["file"]) or os.path.islink(target) or os.path.commonpath([real, copy]) != copy:
            print(f"BROKEN   {m['name']}: {m['file']} resolves outside the private copy")
            return None
        with open(target) as f:
            src = f.read()
        if src.count(m["old"]) != 1:
            print(f"BROKEN   {m['name']}: old occurs {src.count(m['old'])} times in {m['file']}")
            return None
        if m["test"] not in baseline:
            baseline[m["test"]] = run(m["test"], copy)
        if baseline[m["test"]].returncode != 0:
            print(f"BROKEN   {m['name']}: its test fails without the mutation")
            print("\n".join(tail(baseline[m["test"]])))
            return None
        try:
            with open(target, "w") as f:
                f.write(src.replace(m["old"], m["new"]))
            r = run(m["test"], copy)
        finally:
            with open(target, "w") as f:
                f.write(src)
        killed = r.returncode != 0 and m["expect"] in r.stdout + r.stderr
        all_killed &= killed
        print(f"{'KILLED  ' if killed else 'SURVIVED'} rc={r.returncode} {m['name']}")
        if not killed:
            # The tail tells a build error apart from a test that really passed.
            print("\n".join(tail(r)))
    return all_killed


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    with tempfile.TemporaryDirectory(prefix="mutations-") as tmp:
        copy = os.path.realpath(os.path.join(tmp, "tree"))
        shutil.copytree(os.getcwd(), copy, ignore=SKIP, symlinks=True)
        baseline = {}
        results = []
        for p in sys.argv[1:]:
            result = run_list(os.path.abspath(p), copy, baseline)
            if result is None:
                return 2
            results.append(result)
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
