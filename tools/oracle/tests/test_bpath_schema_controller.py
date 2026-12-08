# SPDX-License-Identifier: Apache-2.0
"""Stream `controller` of oracle.bpath_schema against a trace the controller wrote.

data/controller_trace_unit.jsonl is the trace of permit_trajectory_controller's
PermitTrajectoryController.TraceRecordsEveryUpdate (one link, arm, hold freeze, one admitted and
one rejected trajectory, 30 updates, deactivate, the link dropped at cleanup), saved by running
that test with PTC_TRACE_SAMPLE_OUT=<path>.
"""
import json
from pathlib import Path

import pytest

from oracle.bpath_schema import STREAMS, load_stream

SAMPLE = Path(__file__).parent / "data" / "controller_trace_unit.jsonl"


def _records():
    return [json.loads(line) for line in SAMPLE.read_text(encoding="utf-8").splitlines()]


def _write(path, records, tail="\n"):
    path.write_text("\n".join(json.dumps(r) for r in records) + tail, encoding="utf-8")
    return path


def _first(records, kind):
    return next(k for k, r in enumerate(records) if r["kind"] == kind)


def test_recorded_trace_loads():
    result = load_stream(SAMPLE, "controller")
    assert result.status == "ok", result.error
    kinds = [r["kind"] for r in result.records]
    assert kinds[-1] == "exit"
    assert kinds.count("cycle") == 30
    assert kinds.count("lifecycle") == 2
    for kind in ("hold_freeze", "admit", "reject"):
        assert kinds.count(kind) == 1, kind
    links = [r for r in result.records if r["kind"] == "link"]
    assert [(r["event"], r["reason"]) for r in links] == [("up", "none"), ("down", "shutdown")]
    assert kinds[-2] == "link"
    cycles = [r for r in result.records if r["kind"] == "cycle"]
    assert [c["ordinal"] for c in cycles] == list(range(1, 31))
    assert all(type(p) is float for c in cycles for p in c["positions"])
    assert {c["output_state"] for c in cycles} >= {"following", "holding", "executing"}
    assert result.records[-1]["trace_overflow"] == 0


def test_trace_without_exit_is_incomplete(tmp_path):
    result = load_stream(_write(tmp_path / "t.jsonl", _records()[:-1]), "controller")
    assert result.status == "incomplete"
    assert "exit" in result.error


def test_cut_short_last_line_is_dropped_and_incomplete(tmp_path):
    records = _records()[:-1]
    p = tmp_path / "t.jsonl"
    p.write_text("".join(json.dumps(r) + "\n" for r in records) + '{"kind":"cycle","t_n',
                 encoding="utf-8")
    result = load_stream(p, "controller")
    assert result.status == "incomplete"
    assert result.dropped_partial_line
    assert len(result.records) == len(records)


def test_field_set_and_types_are_exact(tmp_path):
    base = _records()
    at = _first(base, "cycle")
    cases = {
        "missing": lambda r: r.pop("torn"),
        "extra": lambda r: r.update(origin=0),
        "bool for int": lambda r: r.update(seq=True),
        "int for bool": lambda r: r.update(hal_eval_ok=1),
        "int position": lambda r: r["positions"].__setitem__(0, 1),
        "five positions": lambda r: r["positions"].pop(),
        "float urad": lambda r: r["measured_urad"].__setitem__(2, 0.5),
        "unknown output state": lambda r: r.update(output_state="moving"),
        "past uint8": lambda r: r.update(hal_verdict=256),
        "negative uint64": lambda r: r.update(epoch=-1),
        "unknown kind": lambda r: r.update(kind="update"),
    }
    for name, edit in cases.items():
        records = json.loads(json.dumps(base))
        edit(records[at])
        result = load_stream(_write(tmp_path / "t.jsonl", records), "controller")
        assert result.status == "invalid", name
        assert result.error.startswith(f"line {at + 1}:"), (name, result.error)


def test_non_finite_position_is_null(tmp_path):
    records = _records()
    records[_first(records, "cycle")]["positions"][3] = None
    assert load_stream(_write(tmp_path / "t.jsonl", records), "controller").status == "ok"


@pytest.mark.parametrize("token", ["NaN", "Infinity", "-Infinity", "1e400"])
def test_non_finite_float_token_invalid(tmp_path, token):
    # JSON has no non-finite number; the trace writes null for one.
    # Python's json module still parses these tokens (1e400 overflows to infinity).
    records = _records()
    at = _first(records, "cycle")
    records[at]["positions"][3] = 0.125
    lines = [json.dumps(r) for r in records]
    assert lines[at].count("0.125") == 1
    lines[at] = lines[at].replace("0.125", token)
    p = tmp_path / "t.jsonl"
    p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    result = load_stream(p, "controller")
    assert result.status == "invalid", token
    assert result.error.startswith(f"line {at + 1}:"), result.error


def test_enumerations_are_closed(tmp_path):
    for kind, field, value in (("lifecycle", "event", "pause"), ("link", "event", "lost"),
                               ("reject", "reason", "too_fast")):
        records = _records()
        records[_first(records, kind)][field] = value
        result = load_stream(_write(tmp_path / "t.jsonl", records), "controller")
        assert result.status == "invalid", (kind, field)


def test_a_lost_cycle_breaks_the_ordinals(tmp_path):
    records = _records()
    cycles = [k for k, r in enumerate(records) if r["kind"] == "cycle"]
    del records[cycles[5]]
    result = load_stream(_write(tmp_path / "t.jsonl", records), "controller")
    assert result.status == "invalid"
    assert "ordinals" in result.error
    # Counted as dropped by a full ring, the same file is consistent.
    records[-1]["trace_overflow"] = 1
    assert load_stream(_write(tmp_path / "t.jsonl", records), "controller").status == "ok"
    # Dropped or not, ordinals never go back.
    cycles = [k for k, r in enumerate(records) if r["kind"] == "cycle"]
    records[cycles[7]]["ordinal"] = 2
    assert load_stream(_write(tmp_path / "t.jsonl", records), "controller").status == "invalid"


def test_cycle_before_any_lifecycle_is_invalid(tmp_path):
    records = [r for r in _records() if r["kind"] != "lifecycle"]
    result = load_stream(_write(tmp_path / "t.jsonl", records), "controller")
    assert result.status == "invalid"
    assert "cycle before any lifecycle" in result.error


def test_exit_last(tmp_path):
    records = _records()
    after = records + [records[_first(records, "cycle")]]
    result = load_stream(_write(tmp_path / "t.jsonl", after), "controller")
    assert result.status == "invalid"
    assert "after exit" in result.error


def test_hal_stream_is_unchanged():
    assert set(STREAMS["hal"].kinds) == {"start", "activate", "eval", "dispatch", "exit"}
    assert STREAMS["hal"].first == "start"
    assert set(STREAMS["controller"].kinds) == {"cycle", "lifecycle", "link", "admit", "reject",
                                                "hold_freeze", "exit"}
