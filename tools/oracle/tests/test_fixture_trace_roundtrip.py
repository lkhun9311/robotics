# SPDX-License-Identifier: Apache-2.0
"""The manager_fixture trace read back by the oracle.

`manager_fixture --self-test` runs one manager conversation without a socket and prints, as C99
hex floats, every double its trace should hold.
The trace must load through oracle.trace.load_trace (v5 Task 5) and through stream `manager` of
oracle.bpath_schema, and every double, array and nested array must equal the C++ value bit for
bit.
A missing binary fails the test: a skip is never a pass.
"""
import json
import os
import struct
import subprocess

import pytest

from oracle.bpath_schema import load_stream
from oracle.trace import load_trace

INT64_MIN = -(1 << 63)
UINT64_MAX = (1 << 64) - 1


def _binary() -> str:
    path = os.environ.get("MANAGER_FIXTURE_BIN")
    if not path:
        pytest.fail("MANAGER_FIXTURE_BIN is not set; this test must run, not skip")
    return path


def _bits(v: float) -> bytes:
    return struct.pack("<d", v)


def _same(trace_values, hex_values):
    assert len(trace_values) == len(hex_values)
    for got, want in zip(trace_values, hex_values):
        assert type(got) is float, got
        assert _bits(got) == _bits(float.fromhex(want)), (got, want)


@pytest.fixture(name="self_test")
def _self_test(tmp_path):
    trace = tmp_path / "manager.jsonl"
    run = subprocess.run([_binary(), "--self-test", "--trace", str(trace)],
                         capture_output=True, text=True, timeout=30)
    assert run.returncode == 0, run.stderr
    return trace, json.loads(run.stdout)


def test_self_test_trace_loads_and_round_trips(self_test):
    trace, expected = self_test
    loaded = load_trace(trace)
    assert loaded.status == "ok", loaded.error
    stream = load_stream(trace, "manager")
    assert stream.status == "ok", stream.error
    records = stream.records
    assert records == loaded.events
    kinds = [r["kind"] for r in records]
    assert kinds[0] == "scenario_begin" and kinds[-1] == "scenario_end"
    for kind in ("link_up", "arm_requested", "arm_confirmed", "permit_issued", "trajectory_sent",
                 "permit_revoked"):
        assert kinds.count(kind) == 1, kind
    assert kinds.count("status") == 2

    begin = records[0]
    assert begin["scenario"] == "self_test"
    assert begin["manager"] == expected["manager"] == UINT64_MAX
    idle, hold = [r for r in records if r["kind"] == "status"]
    assert idle["controller_ns"] == expected["controller_ns"] == INT64_MIN
    assert idle["rejected"] == expected["rejected"] == UINT64_MAX
    assert idle["hal_stop"] == [0, 1, 2, 3, 4, 255]
    _same(idle["measured"], expected["idle_measured"])
    _same(idle["output"], expected["idle_output"])
    _same(hold["measured"], expected["hold_measured"])

    sent = next(r for r in records if r["kind"] == "trajectory_sent")
    assert len(sent["points"]) == len(expected["points"]) > 1
    for row, want in zip(sent["points"], expected["points"]):
        _same(row, want)
    # The plan starts at the hold and ends exactly at the target.
    _same(sent["points"][0], expected["hold_measured"])
    assert sent["points"][-1] == [0.35, 0.2, 0.25, -0.4, 0.5, 0.6]


def test_every_send_record_names_its_message(self_test):
    trace, _ = self_test
    records = load_stream(trace, "manager").records
    sends = [r for r in records
             if r["kind"] in ("arm_requested", "permit_issued", "permit_revoked",
                              "trajectory_sent")]
    assert [r["msg_seq"] for r in sends] == list(range(1, len(sends) + 1))
    link = next(r for r in records if r["kind"] == "link_up")
    assert {r["link_session"] for r in sends} == {link["link_session"]}
    # The policy reached ENABLED before the permit, every transition accepted.
    policy = [(r["event"], r["accepted"], r["state"]) for r in records if r["kind"] == "policy"]
    assert policy[:4] == [("BOOT_OK", True, "INITIALIZING"), ("INIT_READY", True, "READY"),
                          ("ENABLE_REQUEST", True, "ARMING"),
                          ("ARMING_CONFIRMED", True, "ENABLED")]
    assert all(accepted for _, accepted, _ in policy)


def test_a_gap_in_msg_seq_is_invalid(self_test, tmp_path):
    trace, _ = self_test
    lines = trace.read_text(encoding="utf-8").splitlines()
    index = next(k for k, line in enumerate(lines) if '"kind":"permit_issued"' in line)
    record = json.loads(lines[index])
    record["msg_seq"] += 1
    lines[index] = json.dumps(record)
    broken = tmp_path / "gap.jsonl"
    broken.write_text("\n".join(lines) + "\n", encoding="utf-8")
    result = load_stream(broken, "manager")
    assert result.status == "invalid"
    assert "msg_seq" in result.error


def test_a_ragged_points_array_is_invalid(self_test, tmp_path):
    trace, _ = self_test
    lines = trace.read_text(encoding="utf-8").splitlines()
    index = next(k for k, line in enumerate(lines) if '"kind":"trajectory_sent"' in line)
    record = json.loads(lines[index])
    record["points"][1] = record["points"][1][:5]
    lines[index] = json.dumps(record)
    broken = tmp_path / "ragged.jsonl"
    broken.write_text("\n".join(lines) + "\n", encoding="utf-8")
    result = load_stream(broken, "manager")
    assert result.status == "invalid"
    assert "points" in result.error


def test_cut_short_trace_is_incomplete(self_test, tmp_path):
    trace, _ = self_test
    text = trace.read_text(encoding="utf-8")
    cut = tmp_path / "cut.jsonl"
    cut.write_text(text[: text.rindex('{"kind":"scenario_end"') + 20], encoding="utf-8")
    result = load_stream(cut, "manager")
    assert result.status == "incomplete"
    assert result.dropped_partial_line


@pytest.mark.parametrize("args", [
    [],
    ["--scenario", "normal", "--trace", "t"],
    ["--ipc", "s", "--scenario", "nope", "--trace", "t", "--target", "0,0,0,0,0,0"],
    ["--ipc", "s", "--scenario", "normal", "--trace", "t"],
    ["--ipc", "s", "--scenario", "normal", "--trace", "t", "--target", "0,0,0,0,0"],
    ["--ipc", "s", "--scenario", "normal", "--trace", "t", "--target", "0,0,0,0,0,7"],
    ["--ipc", "s", "--scenario", "generation_switch", "--trace", "t", "--target", "0,0,0,0,0,0"],
    ["--ipc", "s", "--scenario", "bypass", "--trace", "t"],
    ["--ipc", "s", "--scenario", "stream", "--trace", "t", "--target", "0,0,0,0,0,0",
     "--manager", "0"],
])
def test_bad_arguments_exit_2(tmp_path, args):
    run = subprocess.run([_binary(), *args], cwd=tmp_path, capture_output=True, timeout=30)
    assert run.returncode == 2
    # Nothing ran, so no trace was started.
    assert not (tmp_path / "t").exists()


def test_no_controller_is_scenario_failed(tmp_path):
    trace = tmp_path / "m.jsonl"
    run = subprocess.run([_binary(), "--ipc", str(tmp_path / "absent"), "--scenario", "normal",
                          "--trace", str(trace), "--target", "0.1,0,0,0,0,0", "--manager", "5"],
                         capture_output=True, timeout=30)
    assert run.returncode == 1
    result = load_stream(trace, "manager")
    assert result.status == "incomplete"
    assert [r["kind"] for r in result.records] == ["scenario_begin", "scenario_failed"]
    assert result.records[1]["reason"] == "connect_failed"
