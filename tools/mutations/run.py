#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Runs a mutation list and reports whether each mutation makes its named test fail.

Usage: tools/mutations/run.py LIST.jsonl [LIST.jsonl ...]
Each line is JSON with name, file, old, new, test and expect.
The text old must occur exactly once in file.
A mutation counts as killed only when its test exits non-zero and its output contains expect.
The file is restored after every mutation, also when the test command crashes.
Exits 0 when every mutation is killed, 1 when one survives, 2 when a list cannot be applied.
"""
import json
import subprocess
import sys


def run_list(path: str) -> bool:
    all_killed = True
    with open(path) as f:
        mutations = [json.loads(line) for line in f if line.strip()]
    for m in mutations:
        with open(m["file"]) as f:
            src = f.read()
        if src.count(m["old"]) != 1:
            print(f"BROKEN   {m['name']}: old occurs {src.count(m['old'])} times in {m['file']}")
            sys.exit(2)
        try:
            with open(m["file"], "w") as f:
                f.write(src.replace(m["old"], m["new"]))
            r = subprocess.run(m["test"], shell=True, capture_output=True, text=True)
        finally:
            with open(m["file"], "w") as f:
                f.write(src)
        killed = r.returncode != 0 and m["expect"] in r.stdout + r.stderr
        all_killed &= killed
        print(f"{'KILLED  ' if killed else 'SURVIVED'} rc={r.returncode} {m['name']}")
        if not killed:
            # The tail tells a build error apart from a test that really passed.
            for line in (r.stdout + r.stderr).splitlines()[-15:]:
                print(f"    {line}")
    return all_killed


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    ok = all([run_list(p) for p in sys.argv[1:]])
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
