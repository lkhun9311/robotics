# SPDX-License-Identifier: Apache-2.0
"""Stream `hal` of oracle.bpath_schema against a HAL trace that arm_hw wrote.

data/hal_trace_direct.jsonl is the trace of arm_hw's HalTrace.RecordsEveryEvalAndDispatch
(DirectArmHw: one activation, arm, then 20 sealed sends), saved by running that test with
HAL_TRACE_SAMPLE_OUT=<path>.
data/hal_trace_inactive_writes.jsonl is the trace of HalTrace.InactiveWritesAreNotTraced (writes
before the activation and after the deactivation), saved with HAL_TRACE_INACTIVE_SAMPLE_OUT=<path>.
"""
import json
from pathlib import Path

import pytest

from oracle.bpath_schema import STREAMS, load_stream

SAMPLE = Path(__file__).parent / "data" / "hal_trace_direct.jsonl"
INACTIVE = Path(__file__).parent / "data" / "hal_trace_inactive_writes.jsonl"


def _records():
    return [json.loads(line) for line in SAMPLE.read_text(encoding="utf-8").splitlines()]


def _write(path, records, tail="\n"):
    path.write_text("\n".join(json.dumps(r) for r in records) + tail, encoding="utf-8")
    return path


def test_recorded_trace_loads():
    result = load_stream(SAMPLE, "hal")
    assert result.status == "ok", result.error
    kinds = [r["kind"] for r in result.records]
    assert kinds[0] == "start" and kinds[-1] == "exit"
    assert kinds.count("activate") == 1
    assert kinds.index("activate") < kinds.index("eval")
    ordinals = [r["ordinal"] for r in result.records if r["kind"] == "eval"]
    assert ordinals == list(range(1, len(ordinals) + 1))
    assert len(ordinals) == 21
    sent = {r["seq"] for r in result.records if r["kind"] == "eval" and r["verdict"] == 0}
    dispatched = {r["source_seq"] for r in result.records
                  if r["kind"] == "dispatch" and r["approved"]}
    assert sent and sent <= dispatched
    assert result.records[-1]["trace_overflow"] == 0


def test_recorded_trace_with_inactive_writes_loads():
    result = load_stream(INACTIVE, "hal")
    assert result.status == "ok", result.error
    assert [r["kind"] for r in result.records] == ["start", "activate", "eval", "eval", "exit"]


def test_trace_without_exit_is_incomplete(tmp_path):
    p = _write(tmp_path / "t.jsonl", _records()[:-1])
    result = load_stream(p, "hal")
    assert result.status == "incomplete"
    assert "exit" in result.error


def test_cut_short_last_line_is_dropped_and_incomplete(tmp_path):
    records = _records()[:-1]
    p = tmp_path / "t.jsonl"
    p.write_text("".join(json.dumps(r) + "\n" for r in records) + '{"kind":"eval","ordi',
                 encoding="utf-8")
    result = load_stream(p, "hal")
    assert result.status == "incomplete"
    assert result.dropped_partial_line
    assert len(result.records) == len(records)


@pytest.mark.parametrize("tail", ['{"kind":"eval"', "garbage"])
def test_cut_short_line_after_exit_is_invalid(tmp_path, tail):
    # A complete trace followed by unterminated data is not a complete trace.
    p = tmp_path / "t.jsonl"
    p.write_text(SAMPLE.read_text(encoding="utf-8") + tail, encoding="utf-8")
    result = load_stream(p, "hal")
    assert result.status == "invalid", result.status
    assert "after exit" in result.error
    assert result.dropped_partial_line


def test_unparsable_line_with_newline_is_invalid(tmp_path):
    p = tmp_path / "t.jsonl"
    lines = [json.dumps(r) for r in _records()]
    lines.insert(3, '{"kind":"eval"')
    p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    result = load_stream(p, "hal")
    assert result.status == "invalid"
    assert result.error.startswith("line 4:")


def test_field_set_and_types_are_exact(tmp_path):
    base = _records()
    eval_at = next(k for k, r in enumerate(base) if r["kind"] == "eval")
    cases = {
        "missing": lambda r: r.pop("valid_until_ns"),
        "extra": lambda r: r.update(origin=0),
        "bool for int": lambda r: r.update(verdict=True),
        "float for int": lambda r: r.update(ns=1.5),
        "past uint8": lambda r: r.update(verdict=256),
        "negative uint64": lambda r: r.update(seq=-1),
        "unknown kind": lambda r: r.update(kind="evaluation"),
    }
    for name, edit in cases.items():
        records = json.loads(json.dumps(base))
        edit(records[eval_at])
        result = load_stream(_write(tmp_path / "t.jsonl", records), "hal")
        assert result.status == "invalid", name
        assert result.error.startswith(f"line {eval_at + 1}:"), (name, result.error)


def test_dispatch_approved_must_be_bool(tmp_path):
    records = _records()
    at = next(k for k, r in enumerate(records) if r["kind"] == "dispatch")
    records[at]["approved"] = 1
    assert load_stream(_write(tmp_path / "t.jsonl", records), "hal").status == "invalid"


def test_start_first_and_exit_last(tmp_path):
    records = _records()
    assert load_stream(_write(tmp_path / "a.jsonl", records[1:]), "hal").status == "invalid"
    after = records + [records[1]]
    result = load_stream(_write(tmp_path / "b.jsonl", after), "hal")
    assert result.status == "invalid"
    assert "after exit" in result.error


def test_a_lost_record_breaks_the_exit_counts(tmp_path):
    records = _records()
    at = next(k for k, r in enumerate(records) if r["kind"] == "eval")
    del records[at]
    result = load_stream(_write(tmp_path / "t.jsonl", records), "hal")
    assert result.status == "invalid"
    assert "exit counts" in result.error
    # Counted as dropped, the same file is consistent.
    records[-1]["trace_overflow"] = 1
    assert load_stream(_write(tmp_path / "t.jsonl", records), "hal").status == "ok"


def test_missing_and_empty(tmp_path):
    assert load_stream(tmp_path / "nope.jsonl", "hal").status == "missing"
    (tmp_path / "e.jsonl").write_text("", encoding="utf-8")
    assert load_stream(tmp_path / "e.jsonl", "hal").status == "empty"


def test_eval_before_any_activate_is_invalid(tmp_path):
    records = [r for r in _records() if r["kind"] != "activate"]
    records[-1]["activations"] = 0
    result = load_stream(_write(tmp_path / "t.jsonl", records), "hal")
    assert result.status == "invalid"
    assert "eval before any activate" in result.error


def test_second_activation_restarts_ordinals(tmp_path):
    records = _records()
    evals = [r for r in records if r["kind"] == "eval"]
    again = [{"kind": "activate", "t_ns": records[-1]["t_ns"]}]
    again += [dict(r, ordinal=k + 1) for k, r in enumerate(evals[:3])]
    end = dict(records[-1], evals=records[-1]["evals"] + 3,
               activations=records[-1]["activations"] + 1)
    result = load_stream(_write(tmp_path / "t.jsonl", records[:-1] + again + [end]), "hal")
    assert result.status == "ok", result.error
    assert [r["kind"] for r in result.records].count("activate") == 2


def test_streams_are_registered_by_name():
    assert set(STREAMS["hal"].kinds) == {"start", "activate", "eval", "dispatch", "exit"}
