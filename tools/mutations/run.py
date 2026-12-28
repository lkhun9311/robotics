#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Runs a mutation list and reports whether each mutation makes its named test fail.

Usage: tools/mutations/run.py LIST.jsonl [LIST.jsonl ...]   (run from the repository root)
Each line is JSON with name, file, old, new, test and expect.
The text old must occur exactly once in file.
Every test run, unmutated or mutated, gets a fresh private copy of the tree.
So the work tree is never written, and files one run leaves behind cannot decide the next.
Each test must pass without its mutation first, or a failure under the mutation would show nothing.
A mutation counts as killed only when its test exits non-zero and a line of its output is expect,
or starts with expect followed by a space (gtest appends the time to its FAILED line).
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
FIELDS = ("name", "file", "old", "new", "test", "expect")


class Broken(Exception):
    """A list that cannot be used."""


def fresh_copy(source, tmp):
    """A new copy of source under tmp, refused when it would land inside source."""
    copy = os.path.realpath(tempfile.mkdtemp(prefix="tree-", dir=tmp))
    # Both sides are resolved, so a symlinked temporary directory cannot hide a copy inside the tree.
    if os.path.commonpath([copy, source]) == source:
        raise Broken(f"the private copy {copy} is inside the source tree {source}")
    os.rmdir(copy)
    shutil.copytree(source, copy, ignore=SKIP, symlinks=True)
    return copy


def killed_by(r, expect):
    # Each stream is split on its own.
    # Joined, the end of one stream could glue onto the start of the other and make or hide a marker.
    lines = r.stdout.splitlines() + r.stderr.splitlines()
    return r.returncode != 0 and any(line == expect or line.startswith(expect + " ") for line in lines)


def load(path):
    mutations = []
    with open(path) as f:
        for number, line in enumerate(f, 1):
            if not line.strip():
                continue
            try:
                m = json.loads(line)
            except ValueError as exc:
                raise Broken(f"{path} line {number} is not valid JSON: {exc}") from None
            missing = [k for k in FIELDS if not isinstance(m, dict) or not isinstance(m.get(k), str)]
            if missing:
                raise Broken(f"{path} line {number} lacks {', '.join(missing)}")
            if not m["expect"].strip():
                # A blank marker would match any output line that starts with a space.
                raise Broken(f"{path} line {number} has a blank expect")
            mutations.append(m)
    return mutations


def tail(r):
    return [f"    {line}" for line in (r.stdout + r.stderr).splitlines()[-15:]]


def run(cmd, copy):
    # A bytecode file left by the unmutated run could stand in for a mutated source of the same size and second.
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    return subprocess.run(cmd, shell=True, cwd=copy, env=env, capture_output=True, text=True)


def run_list(path, source, tmp, baseline):
    """True when every mutation is killed, False when one survives; raises Broken when the list cannot be used."""
    mutations = load(path)
    if not mutations:
        # A truncated or empty list would otherwise pass without running a test.
        raise Broken(f"{path}: the list holds no mutation")
    all_killed = True
    for m in mutations:
        copy = fresh_copy(source, tmp)
        target = os.path.join(copy, m["file"])
        # A symlink or an absolute path would write through to a file outside the private copy.
        real = os.path.realpath(target)
        if os.path.isabs(m["file"]) or os.path.islink(target) or os.path.commonpath([real, copy]) != copy:
            raise Broken(f"{m['name']}: {m['file']} resolves outside the private copy")
        with open(target) as f:
            src = f.read()
        if src.count(m["old"]) != 1:
            raise Broken(f"{m['name']}: old occurs {src.count(m['old'])} times in {m['file']}")
        if m["test"] not in baseline:
            # Only the result is kept, so one copy per distinct test does not pile up over a long list.
            clean = fresh_copy(source, tmp)
            baseline[m["test"]] = run(m["test"], clean)
            shutil.rmtree(clean)
        if baseline[m["test"]].returncode != 0:
            raise Broken(f"{m['name']}: its test fails without the mutation\n" + "\n".join(tail(baseline[m["test"]])))
        with open(target, "w") as f:
            f.write(src.replace(m["old"], m["new"]))
        r = run(m["test"], copy)
        killed = killed_by(r, m["expect"])
        all_killed &= killed
        print(f"{'KILLED  ' if killed else 'SURVIVED'} rc={r.returncode} {m['name']}")
        if not killed:
            # The tail tells a build error apart from a test that really passed.
            print("\n".join(tail(r)))
        shutil.rmtree(copy)
    return all_killed


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    source = os.path.realpath(os.getcwd())
    with tempfile.TemporaryDirectory(prefix="mutations-") as tmp:
        baseline = {}
        results = []
        try:
            for p in sys.argv[1:]:
                results.append(run_list(os.path.abspath(p), source, tmp, baseline))
        except Broken as exc:
            print(f"BROKEN   {exc}")
            return 2
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
