# SPDX-License-Identifier: Apache-2.0
import json
import os
import pathlib
import subprocess
import sys

RUNNER = pathlib.Path(__file__).resolve().parents[1] / "run.py"


def repo(tmp_path):
    root = tmp_path / "repo"
    (root / "pkg").mkdir(parents=True)
    (root / "pkg" / "rule.py").write_text("LIMIT = 10\n")
    return root


def mutation(test, expect="FAILED"):
    return {"name": "limit doubled", "file": "pkg/rule.py", "old": "LIMIT = 10", "new": "LIMIT = 20",
            "test": test, "expect": expect}


def run(root, *mutations):
    lst = root.parent / "list.jsonl"
    lst.write_text("".join(json.dumps(m) + "\n" for m in mutations))
    return subprocess.run([sys.executable, str(RUNNER), str(lst)], cwd=root, capture_output=True, text=True)


def test_a_mutation_its_test_catches_is_killed(tmp_path):
    root = repo(tmp_path)
    r = run(root, mutation("grep -q 'LIMIT = 10' pkg/rule.py || { echo FAILED; exit 1; }"))
    assert r.returncode == 0, r.stdout
    assert r.stdout.startswith("KILLED")


def test_a_mutation_its_test_misses_survives(tmp_path):
    root = repo(tmp_path)
    r = run(root, mutation("true"))
    assert r.returncode == 1
    assert r.stdout.startswith("SURVIVED")


def test_a_test_that_fails_unmutated_cannot_kill(tmp_path):
    root = repo(tmp_path)
    r = run(root, mutation("echo FAILED; exit 1"))
    assert r.returncode == 2
    assert "fails without the mutation" in r.stdout


def test_the_work_tree_is_never_written(tmp_path):
    root = repo(tmp_path)
    original = root / "pkg" / "rule.py"
    marker = tmp_path / "work-tree-was-mutated"
    # While the mutation is applied, the test leaves a marker if the work tree's own file changed.
    probe = (f"grep -q 'LIMIT = 10' {original} || touch {marker}; "
             "grep -q 'LIMIT = 10' pkg/rule.py || { echo FAILED; exit 1; }")
    r = run(root, mutation(probe))
    assert r.stdout.startswith("KILLED"), r.stdout
    assert not marker.exists()
    assert original.read_text() == "LIMIT = 10\n"


def test_an_empty_list_is_refused(tmp_path):
    root = repo(tmp_path)
    r = run(root)
    assert r.returncode == 2
    assert "no mutation" in r.stdout


def test_a_target_outside_the_copy_is_refused(tmp_path):
    root = repo(tmp_path)
    (root / "pkg" / "link.py").symlink_to(root / "pkg" / "rule.py")
    m = dict(mutation("grep -q 'LIMIT = 10' pkg/rule.py || { echo FAILED; exit 1; }"), file="pkg/link.py")
    r = run(root, m)
    assert r.returncode == 2
    assert "outside" in r.stdout
    assert (root / "pkg" / "rule.py").read_text() == "LIMIT = 10\n"


GTEST = "grep -q 'LIMIT = 10' pkg/rule.py || { echo '[  FAILED  ] Suite.Other (3 ms)'; exit 1; }"


def test_expect_must_be_a_whole_line_or_a_line_prefix_ending_at_a_space(tmp_path):
    root = repo(tmp_path)
    assert run(root, mutation(GTEST, expect="[  FAILED  ] Suite.Other")).stdout.startswith("KILLED")
    # A prefix of a longer test name names another test, so it does not kill.
    r = run(root, mutation(GTEST, expect="[  FAILED  ] Suite.Oth"))
    assert r.returncode == 1 and r.stdout.startswith("SURVIVED"), r.stdout


def test_a_line_that_is_not_json_is_refused(tmp_path):
    root = repo(tmp_path)
    lst = root.parent / "list.jsonl"
    lst.write_text("{not json\n")
    r = subprocess.run([sys.executable, str(RUNNER), str(lst)], cwd=root, capture_output=True, text=True)
    assert r.returncode == 2 and "line 1" in r.stdout, (r.returncode, r.stdout, r.stderr)


def test_a_mutation_without_a_field_is_refused(tmp_path):
    root = repo(tmp_path)
    m = mutation(GTEST)
    del m["expect"]
    r = run(root, m)
    assert r.returncode == 2 and "expect" in r.stdout, (r.returncode, r.stdout, r.stderr)


def test_each_run_starts_from_a_fresh_copy(tmp_path):
    root = repo(tmp_path)
    # The unmutated run leaves a file behind; in a shared copy the mutated run would see it and pass.
    probe = "test -e leftover && exit 0; touch leftover; grep -q 'LIMIT = 10' pkg/rule.py || { echo FAILED; exit 1; }"
    r = run(root, mutation(probe))
    assert r.returncode == 0 and r.stdout.startswith("KILLED"), r.stdout


def test_a_copy_inside_the_tree_is_refused_even_through_a_symlink(tmp_path):
    root = repo(tmp_path)
    (root / "scratch").mkdir()
    (tmp_path / "tmplink").symlink_to(root / "scratch")
    lst = root.parent / "list.jsonl"
    lst.write_text(json.dumps(mutation(GTEST, expect="[  FAILED  ] Suite.Other")) + "\n")
    env = dict(os.environ, TMPDIR=str(tmp_path / "tmplink"))
    r = subprocess.run([sys.executable, str(RUNNER), str(lst)], cwd=root, capture_output=True, text=True, env=env)
    assert r.returncode == 2 and "inside the source tree" in r.stdout, (r.returncode, r.stdout, r.stderr)


def test_a_marker_split_across_stdout_and_stderr_does_not_kill(tmp_path):
    root = repo(tmp_path)
    # Joined, the two streams would read FAILED, but neither stream holds that line.
    r = run(root, mutation("grep -q 'LIMIT = 10' pkg/rule.py || { printf FAIL; printf 'ED\\n' >&2; exit 1; }"))
    assert r.stdout.startswith("SURVIVED"), r.stdout


def test_a_marker_on_its_own_stderr_line_kills_after_unterminated_stdout(tmp_path):
    root = repo(tmp_path)
    # Joined, stdout's last text would glue onto the marker and hide it.
    r = run(root, mutation("grep -q 'LIMIT = 10' pkg/rule.py || { printf log; echo FAILED >&2; exit 1; }"))
    assert r.stdout.startswith("KILLED"), r.stdout


def test_an_empty_expect_is_refused(tmp_path):
    root = repo(tmp_path)
    r = run(root, mutation("grep -q 'LIMIT = 10' pkg/rule.py || { echo ' build error'; exit 1; }", expect=" "))
    assert r.returncode == 2
    assert "expect" in r.stdout


def test_baseline_copies_are_removed_after_their_test(tmp_path):
    root = repo(tmp_path)
    # Each test counts the tree copies alive while it runs; the first test's baseline copy must be gone by the second.
    count = "ls -d $(dirname $PWD)/tree-* | wc -l > {out}; grep -q 'LIMIT = 10' pkg/rule.py || {{ echo FAILED; exit 1; }}"
    first, second = tmp_path / "first", tmp_path / "second"
    a = mutation(count.format(out=first))
    b = dict(mutation(count.format(out=second) + " #second"), name="second")
    r = run(root, a, b)
    assert r.returncode == 0, r.stdout
    assert int(second.read_text()) == 1
