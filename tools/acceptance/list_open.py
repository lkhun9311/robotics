#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Print the acceptance items that do not pass yet, one line each, for the session start routine.

Usage: list_open.py [DIR]   (default: the directory of this script)

Each line is "#<issue> <id>: <text>".
Nothing is printed when every item passes.
Exits 2 when a list cannot be read, so a broken list is never mistaken for an empty one.
"""
import json
import os
import pathlib
import sys


def main() -> int:
    directory = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else pathlib.Path(__file__).parent
    # A glob over a missing directory yields nothing, which would read as every item passing.
    if not directory.is_dir():
        print(f"list_open: no acceptance directory at {directory}", file=sys.stderr)
        return 2
    try:
        # listdir raises on an unreadable directory, where a glob would quietly yield nothing.
        names = sorted(n for n in os.listdir(directory) if n.endswith(".acceptance.json"))
    except OSError as exc:
        print(f"list_open: cannot list {directory}: {exc!r}", file=sys.stderr)
        return 2
    for path in (directory / n for n in names):
        try:
            items = json.loads(path.read_text())["items"]
            open_items = [(i["id"], i["text"]) for i in items if i["passes"] is not True]
        except (OSError, ValueError, KeyError, TypeError) as exc:
            print(f"list_open: cannot read {path.name}: {exc!r}", file=sys.stderr)
            return 2
        issue = path.name.removesuffix(".acceptance.json")
        for item_id, text in open_items:
            print(f"#{issue} {item_id}: {text}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
