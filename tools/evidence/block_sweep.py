#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Block task (#71) over the published start set, and the negative controls: prints the verdicts.

With --write-readme it also rewrites the block task table in README.md;
tools/sim_checks/test_block_task.py checks that table against a fresh sweep.

  python3 tools/evidence/block_sweep.py [--write-readme]
"""
import argparse
import sys

from common import ROOT

sys.path.insert(0, str(ROOT / "tools" / "sim_checks"))
import block_task  # noqa: E402

README = ROOT / "README.md"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--write-readme", action="store_true")
    args = parser.parse_args(argv)
    for name in sorted(block_task.CONTROLS):
        v = block_task.control(name)
        expected = sorted(block_task.CONTROLS[name][1])
        print(f"control {name:20s} {v.verdict:12s} failed {', '.join(v.failed) or '-'} (must include {', '.join(expected)})")
    block = block_task.table(block_task.sweep())
    print(block)
    if args.write_readme:
        text = README.read_text(encoding="utf-8")
        old = block_task.readme_block(text)
        README.write_text(text.replace(block_task.BEGIN + "\n" + old + "\n" + block_task.END,
                                       block_task.BEGIN + "\n" + block + "\n" + block_task.END), encoding="utf-8")
        print(f"wrote {README}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
