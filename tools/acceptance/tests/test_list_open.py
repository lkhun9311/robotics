# SPDX-License-Identifier: Apache-2.0
import json
import pathlib
import subprocess
import sys

SCRIPT = pathlib.Path(__file__).resolve().parents[1] / "list_open.py"


def run(directory):
    return subprocess.run([sys.executable, str(SCRIPT), str(directory)], capture_output=True, text=True)


def write(directory, name, items):
    (directory / name).write_text(json.dumps({"items": items}))


def item(item_id, passes):
    return {"id": item_id, "text": f"text of {item_id}", "verify": "true", "passes": passes}


def test_lists_only_items_that_do_not_pass(tmp_path):
    write(tmp_path, "74.acceptance.json", [item("a", False), item("b", True)])
    write(tmp_path, "80.acceptance.json", [item("c", False)])
    r = run(tmp_path)
    assert r.returncode == 0
    assert r.stdout.splitlines() == ["#74 a: text of a", "#80 c: text of c"]


def test_prints_nothing_when_every_item_passes(tmp_path):
    write(tmp_path, "74.acceptance.json", [item("a", True)])
    r = run(tmp_path)
    assert r.returncode == 0 and r.stdout == ""


def test_a_broken_list_fails_loudly(tmp_path):
    (tmp_path / "74.acceptance.json").write_text("{not json")
    r = run(tmp_path)
    assert r.returncode == 2
    assert "74.acceptance.json" in r.stderr


def test_an_item_without_passes_is_broken(tmp_path):
    write(tmp_path, "74.acceptance.json", [{"id": "a", "text": "t", "verify": "true"}])
    assert run(tmp_path).returncode == 2


def test_contract_files_are_not_acceptance_lists(tmp_path):
    (tmp_path / "plantd.contract.json").write_text(json.dumps({"items": [{"statement": "s", "verify": "v"}]}))
    r = run(tmp_path)
    assert r.returncode == 0 and r.stdout == ""


def test_a_missing_directory_fails_loudly(tmp_path):
    r = run(tmp_path / "absent")
    assert r.returncode == 2
    assert "absent" in r.stderr


def test_items_that_are_not_a_list_fail_loudly(tmp_path):
    (tmp_path / "74.acceptance.json").write_text(json.dumps({"items": {}}))
    r = run(tmp_path)
    assert r.returncode == 2 and "74.acceptance.json" in r.stderr, (r.returncode, r.stdout, r.stderr)


def test_a_passing_item_without_an_id_fails_loudly(tmp_path):
    bad = item("b", True)
    del bad["id"]
    write(tmp_path, "74.acceptance.json", [item("a", False), bad])
    r = run(tmp_path)
    assert r.returncode == 2, (r.returncode, r.stdout, r.stderr)


def test_passes_that_is_not_a_boolean_fails_loudly(tmp_path):
    write(tmp_path, "74.acceptance.json", [item("a", "false")])
    r = run(tmp_path)
    assert r.returncode == 2, (r.returncode, r.stdout, r.stderr)
