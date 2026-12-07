# SPDX-License-Identifier: Apache-2.0
"""The B-path evidence schema: one JSON-lines stream per process, each record an object whose
"kind" names its record kind and whose other members are exactly that kind's fields.

Streams are registered in STREAMS by name. This module defines `hal` (the arm_hw HAL trace) and
`controller` (the permit_trajectory_controller trace); `manager` is added beside them by the task
that produces it.

load_stream(path, name) checks the shape only: the first and last record kinds, the exact field
set and type of every record, the kinds a record needs before it, and the stream's own
consistency check. Rules over the values belong to the judge.

Statuses: ok; missing, empty, invalid (with the line number in `error`); incomplete (the stream
did not reach its last record kind, the mark of a process that did not end cleanly). A last line
without its newline that does not parse (a write cut short by a kill) is dropped and the stream is
then incomplete.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

INT64 = "int64"
UINT64 = "uint64"
UINT8 = "uint8"
BOOL = "bool"
STR = "str"
# A JSON float; null stands for a non-finite value (JSON has no NaN or infinity).
FLOAT64 = "float64"
FLOAT64_6 = ("array", FLOAT64, 6)
INT64_6 = ("array", INT64, 6)

_RANGES = {
    INT64: (-(1 << 63), (1 << 63) - 1),
    UINT64: (0, (1 << 64) - 1),
    UINT8: (0, 255),
}


def _type_ok(value, kind) -> bool:
    if isinstance(kind, frozenset):  # one of these names
        return isinstance(value, str) and value in kind
    if isinstance(kind, tuple):  # ("array", element type, length)
        _, element, length = kind
        return (isinstance(value, list) and len(value) == length
                and all(_type_ok(v, element) for v in value))
    if kind == FLOAT64:
        return value is None or type(value) is float
    if kind == BOOL:
        return type(value) is bool
    if kind == STR:
        return isinstance(value, str)
    if type(value) is not int:  # bool is not an integer here
        return False
    low, high = _RANGES[kind]
    return low <= value <= high


@dataclass(frozen=True)
class Stream:
    first: str | None  # None: any record kind may come first
    last: str
    kinds: dict  # record kind -> {field: type}
    # record kind -> the kind that must appear somewhere before it
    after: dict = field(default_factory=dict)
    # Over the records of a complete stream: "" when consistent, else the reason.
    check: Callable[[list], str] | None = None


@dataclass
class StreamResult:
    status: str  # "ok" | "missing" | "empty" | "invalid" | "incomplete"
    records: list = field(default_factory=list)
    error: str = ""
    dropped_partial_line: bool = False


def _hal_check(records: list) -> str:
    # Every produced record is either in the file or counted as dropped.
    end = records[-1]
    written = sum(1 for r in records if r["kind"] in ("eval", "dispatch", "activate"))
    produced = end["evals"] + end["dispatches"] + end["activations"]
    if produced - end["trace_overflow"] != written:
        return (f"exit counts {end['evals']} evals + {end['dispatches']} dispatches + "
                f"{end['activations']} activations - {end['trace_overflow']} dropped, but "
                f"{written} records are in the file")
    return ""


def _controller_check(records: list) -> str:
    # One cycle per update, ordinals 1, 2, ... in order; a full trace ring may drop some (counted).
    ordinals = [r["ordinal"] for r in records if r["kind"] == "cycle"]
    if records[-1]["trace_overflow"] == 0:
        if ordinals != list(range(1, len(ordinals) + 1)):
            at = next(k for k, o in enumerate(ordinals) if o != k + 1)
            return (f"cycle ordinals are not 1..{len(ordinals)}: cycle {at + 1} has ordinal "
                    f"{ordinals[at]} with no record dropped")
    elif any(b <= a for a, b in zip(ordinals, ordinals[1:])):
        return "cycle ordinals do not increase"
    return ""


OUTPUT_STATES = frozenset({"idle", "following", "holding", "executing", "final_hold",
                           "end_limit_exceeded"})
REJECT_REASONS = frozenset({"replay", "identity_mismatch", "not_adopted",
                            "accept_deadline_passed", "wrong_period", "empty", "non_finite",
                            "position_limit", "discontinuity", "velocity_limit",
                            "acceleration_limit", "end_limit_too_soon", "busy"})

STREAMS: dict[str, Stream] = {
    # arm_hw/hal_trace.hpp: what the hardware evaluated and what the device side dispatched.
    # Eval ordinals restart at 1 after each activate.
    "hal": Stream(
        first="start",
        last="exit",
        kinds={
            "start": {"t_ns": INT64},
            "activate": {"t_ns": INT64},
            "eval": {"ordinal": UINT64, "seq": UINT64, "ns": INT64, "verdict": UINT8,
                     "valid_until_ns": INT64},
            "dispatch": {"wire_seq": UINT64, "approved": BOOL, "source_seq": UINT64,
                         "at_ns": INT64},
            "exit": {"t_ns": INT64, "trace_overflow": UINT64, "evals": UINT64,
                     "dispatches": UINT64, "activations": UINT64},
        },
        after={"eval": "activate"},
        check=_hal_check,
    ),
    # permit_trajectory_controller/trace_writer.hpp: every update, the manager link, admissions
    # and rejections, the frozen hold; written by the controller's I/O thread.
    "controller": Stream(
        first=None,
        last="exit",
        kinds={
            "cycle": {
                "t_ns": INT64, "ordinal": UINT64, "epoch": UINT64, "written": BOOL,
                "suppressed": BOOL, "seq": UINT64, "manager": UINT64, "session": UINT64,
                "generation": UINT64, "output_state": OUTPUT_STATES, "trajectory_id": UINT64,
                "point_index": UINT64, "positions": FLOAT64_6, "measured_urad": INT64_6,
                "permit_present": UINT8, "permit_manager": UINT64, "permit_session": UINT64,
                "permit_generation": UINT64, "permit_expires_ns": INT64,
                "forwarded_request_id": UINT64, "hal_eval_ok": BOOL,
                "hal_eval_ordinal": UINT64, "hal_eval_seq": UINT64, "hal_eval_ns": INT64,
                "hal_verdict": UINT8, "hal_applied_seq": UINT64, "hal_sampled_ns": INT64,
                "hal_arm_state": UINT8, "torn": BOOL,
            },
            "lifecycle": {"event": frozenset({"activate", "deactivate"})},
            "link": {"t_ns": INT64, "event": frozenset({"up", "down", "refused"}),
                     "reason": STR, "old_epoch": UINT64, "new_epoch": UINT64},
            "admit": {"trajectory_id": UINT64, "manager": UINT64, "session": UINT64,
                      "generation": UINT64, "link_session": UINT64, "msg_seq": UINT64},
            "reject": {"reason": REJECT_REASONS, "trajectory_id": UINT64, "manager": UINT64,
                       "session": UINT64, "generation": UINT64, "link_session": UINT64,
                       "msg_seq": UINT64},
            "hold_freeze": {"generation": UINT64, "measured_urad": INT64_6,
                            "hal_sampled_ns": INT64},
            "exit": {"t_ns": INT64, "trace_overflow": UINT64},
        },
        # The first update of an activation comes after its activate record.
        after={"cycle": "lifecycle"},
        check=_controller_check,
    ),
}


def check_record(stream: Stream, record) -> str:
    """"" when `record` is one of the stream's record kinds with exactly its fields."""
    if not isinstance(record, dict):
        return "not an object"
    kind = record.get("kind")
    if not isinstance(kind, str) or kind not in stream.kinds:
        return f"unknown record kind {kind!r}"
    fields = stream.kinds[kind]
    present = set(record) - {"kind"}
    if present != set(fields):
        missing = sorted(set(fields) - present)
        extra = sorted(present - set(fields))
        return f"{kind}: missing {missing}, unexpected {extra}"
    for name, kind_of in fields.items():
        if not _type_ok(record[name], kind_of):
            return f"{kind}.{name} must be {kind_of}, got {record[name]!r}"
    return ""


def load_stream(path, name: str) -> StreamResult:
    stream = STREAMS[name]
    p = Path(path)
    if not p.exists():
        return StreamResult("missing", error=f"{p} does not exist")
    try:
        text = p.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as exc:
        return StreamResult("invalid", error=f"{p} unreadable: {exc}")
    lines = text.split("\n")
    cut_short = lines[-1] != ""  # the last line has no newline
    if not cut_short:
        lines.pop()
    if not any(line.strip() for line in lines):
        return StreamResult("empty", error=f"{p} has no records")
    records: list[dict] = []
    seen: set[str] = set()
    dropped = False
    for number, line in enumerate(lines, start=1):
        try:
            record = json.loads(line)
        except json.JSONDecodeError as exc:
            if cut_short and number == len(lines):
                dropped = True
                break
            return StreamResult("invalid", records, f"line {number}: {exc}")
        reason = check_record(stream, record)
        if reason:
            return StreamResult("invalid", records, f"line {number}: {reason}")
        kind = record["kind"]
        if not records and stream.first is not None and kind != stream.first:
            return StreamResult("invalid", records,
                                f"line {number}: the first record must be {stream.first}")
        if records and stream.first is not None and kind == stream.first:
            return StreamResult("invalid", records, f"line {number}: a second {stream.first}")
        if records and records[-1]["kind"] == stream.last:
            return StreamResult("invalid", records,
                                f"line {number}: a record after {stream.last}")
        needed = stream.after.get(kind)
        if needed is not None and needed not in seen:
            return StreamResult("invalid", records,
                                f"line {number}: {kind} before any {needed}")
        seen.add(kind)
        records.append(record)
    if not records:
        return StreamResult("empty", error=f"{p} has no complete record",
                            dropped_partial_line=dropped)
    if records[-1]["kind"] != stream.last:
        return StreamResult("incomplete", records, f"no {stream.last} record",
                            dropped_partial_line=dropped)
    if stream.check is not None:
        reason = stream.check(records)
        if reason:
            return StreamResult("invalid", records, reason)
    return StreamResult("ok", records)
