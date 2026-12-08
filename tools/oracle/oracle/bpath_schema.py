# SPDX-License-Identifier: Apache-2.0
"""The B-path evidence schema: one JSON-lines stream per process, each record an object whose
"kind" names its record kind and whose other members are exactly that kind's fields.

Streams are registered in STREAMS by name.
This module defines `hal` (the arm_hw HAL trace), `controller` (the permit_trajectory_controller
trace) and `manager` (the manager_fixture trace).

load_stream(path, name) checks the shape only: the first and last record kinds, the exact field
set and type of every record, the kinds a record needs before it, and the stream's own
consistency check.
Rules over the values belong to the judge.

Statuses: ok; missing, empty, invalid (with the line number in `error`); incomplete (the stream
did not reach its last record kind, the mark of a process that did not end cleanly).
A last line without its newline that does not parse (a write cut short by a kill) is dropped and
the stream is then incomplete.
After the stream's last record kind such a line is invalid, as any record there is.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

INT64 = "int64"
UINT64 = "uint64"
UINT8 = "uint8"
BOOL = "bool"
STR = "str"
# A finite JSON float; null stands for a non-finite value (JSON has no NaN or infinity).
FLOAT64 = "float64"
FLOAT64_6 = ("array", FLOAT64, 6)
INT64_6 = ("array", INT64, 6)
UINT8_6 = ("array", UINT8, 6)
# ("rows", element type, row length, most rows): a non-empty array of equal-length arrays.
POINTS = ("rows", FLOAT64, 6, 512)

_RANGES = {
    INT64: (-(1 << 63), (1 << 63) - 1),
    UINT64: (0, (1 << 64) - 1),
    UINT8: (0, 255),
}


def _type_ok(value, kind) -> bool:
    if isinstance(kind, frozenset):  # one of these names
        return isinstance(value, str) and value in kind
    if isinstance(kind, tuple) and kind[0] == "rows":
        _, element, width, most = kind
        return (isinstance(value, list) and 1 <= len(value) <= most
                and all(_type_ok(row, ("array", element, width)) for row in value))
    if isinstance(kind, tuple):  # ("array", element type, length)
        _, element, length = kind
        return (isinstance(value, list) and len(value) == length
                and all(_type_ok(v, element) for v in value))
    if kind == FLOAT64:
        # A number too large for a double (1e400) parses as infinity.
        return value is None or (type(value) is float and math.isfinite(value))
    if kind == BOOL:
        return type(value) is bool
    if kind == STR:
        return isinstance(value, str)
    if type(value) is not int:  # bool is not an integer here
        return False
    low, high = _RANGES[kind]
    return low <= value <= high


class _NonFiniteToken(ValueError):
    pass


def _refuse_constant(token: str):
    # json.loads accepts NaN, Infinity and -Infinity, which are not JSON.
    raise _NonFiniteToken(f"{token} is not a JSON number")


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


def _manager_check(records: list) -> str:
    # Every message after a Hello is named by its record, so on each link the records that precede
    # a send carry msg_seq 1, 2, 3 and so on (the Hello has 0 and its link_up record).
    links: dict[int, int] = {}
    for number, r in enumerate(records, start=1):
        if r["kind"] == "link_up":
            if r["link_session"] in links:
                return f"record {number}: link_session {r['link_session']} started twice"
            links[r["link_session"]] = 0
        elif r["kind"] in SEND_KINDS:
            session = r["link_session"]
            if session not in links:
                return f"record {number}: {r['kind']} on link_session {session} with no link_up"
            if r["msg_seq"] != links[session] + 1:
                return (f"record {number}: {r['kind']} msg_seq {r['msg_seq']} after "
                        f"{links[session]} on link_session {session}")
            links[session] = r["msg_seq"]
    return ""


OUTPUT_STATES = frozenset({"idle", "following", "holding", "executing", "final_hold",
                           "end_limit_exceeded"})
REJECT_REASONS = frozenset({"replay", "identity_mismatch", "not_adopted",
                            "accept_deadline_passed", "wrong_period", "empty", "non_finite",
                            "position_limit", "discontinuity", "velocity_limit",
                            "acceleration_limit", "end_limit_too_soon", "busy"})

SCENARIOS = frozenset({"normal", "stream", "generation_switch", "generation_block", "bypass",
                       "self_test"})
ROBOT_STATES = frozenset({"BOOT", "INITIALIZING", "READY", "ARMING", "ENABLED", "STOPPING",
                          "FAULT_LATCHED", "RECOVERING", "SHUTDOWN"})
POLICY_EVENTS = frozenset({"BOOT_OK", "BOOT_FAILED", "INIT_READY", "INIT_FAILED",
                           "ENABLE_REQUEST", "ARMING_CONFIRMED", "ARMING_FAILED",
                           "TRAJECTORY_DONE", "DISABLE_REQUEST", "FAULT", "STOP_CONFIRMED",
                           "STOP_UNCONFIRMED", "RESET_REQUEST", "RECOVERY_VERIFIED",
                           "RECOVERY_FAILED", "SHUTDOWN_REQUEST"})
RENEWAL_REFUSALS = frozenset({"FOREIGN_MANAGER", "NOT_ENABLED", "ALREADY_EXPIRED",
                              "GENERATION_NOT_ADOPTED", "CONTROLLER_STALLED", "FEEDBACK_STALE"})
# The records written and flushed before the message they name is sent.
SEND_KINDS = ("arm_requested", "permit_issued", "permit_revoked", "trajectory_sent")
_IDENTITY = {"manager": UINT64, "session": UINT64, "generation": UINT64}
_ATTEMPT = {"link_session": UINT64, "msg_seq": UINT64}


def _manager_kinds() -> dict:
    # Every manager record also carries t_ns and clock, the fields oracle.trace.load_trace needs.
    common = {"t_ns": INT64, "clock": frozenset({"monotonic"})}
    kinds = {
        "scenario_begin": {"scenario": SCENARIOS, "harness_version": UINT64, "manager": UINT64,
                           "lease_ns": INT64},
        "link_up": {"link_session": UINT64},
        "link_down": {"link_session": UINT64, "reason": STR},
        "policy": {"event": POLICY_EVENTS, "accepted": BOOL, "state": ROBOT_STATES},
        "status": {
            "controller_ns": INT64, "adopted_manager": UINT64, "adopted_session": UINT64,
            "adopted_generation": UINT64, "forwarded_request_id": UINT64,
            "manager_request_id": UINT64, "progress_seq": UINT64, "output_state": OUTPUT_STATES,
            "trajectory_id": UINT64, "point_index": UINT64, "origin": UINT64,
            "measured": FLOAT64_6, "output": FLOAT64_6, "hal_verdict": UINT8,
            "hal_arm_state": UINT8, "hal_armed_request_id": UINT64, "hal_applied_seq": UINT64,
            "hal_faults": UINT64, "hal_sampled_ns": INT64, "hal_stop": UINT8_6,
            "goal_reached": BOOL, "rejected": UINT64, "last_reject": UINT64,
            "last_reject_msg_seq": UINT64, "torn_writes": UINT64, "status_overwrites": UINT64,
            "refused_connections": UINT64, "link_drops": UINT64, "trace_drops": UINT64,
            "hal_eval_ok": BOOL, "hal_eval_gaps": UINT64,
        },
        "arm_requested": {**_IDENTITY, "request_id": UINT64, "hold_until_ns": INT64, **_ATTEMPT},
        "arm_confirmed": {**_IDENTITY, "request_id": UINT64, "forwarded_request_id": UINT64,
                          "progress_seq": UINT64},
        "permit_issued": {**_IDENTITY, "expires_ns": INT64, **_ATTEMPT},
        "renewal_refused": {"reason": RENEWAL_REFUSALS},
        "permit_revoked": {**_IDENTITY, **_ATTEMPT},
        "trajectory_sent": {"trajectory_id": UINT64, **_IDENTITY, "request_seq": UINT64,
                            "origin": UINT64, "accept_by_ns": INT64, "end_limit_ns": INT64,
                            "period_ns": INT64, "points": POINTS, **_ATTEMPT},
        "scenario_failed": {"reason": STR},
        "scenario_end": {},
    }
    return {kind: {**common, **fields} for kind, fields in kinds.items()}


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
                "hal_eval_gaps": UINT64, "hal_verdict": UINT8, "hal_applied_seq": UINT64,
                "hal_sampled_ns": INT64, "hal_arm_state": UINT8, "torn": BOOL,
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
    # manager_fixture/manager_core.hpp: what the manager saw and every message it sent, each
    # record before its send.
    # A killed fixture leaves an incomplete stream, possibly cut short in its last line.
    "manager": Stream(
        first="scenario_begin",
        last="scenario_end",
        kinds=_manager_kinds(),
        after={"arm_requested": "link_up", "permit_issued": "link_up",
               "permit_revoked": "link_up", "trajectory_sent": "link_up",
               "arm_confirmed": "arm_requested"},
        check=_manager_check,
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
            record = json.loads(line, parse_constant=_refuse_constant)
        except _NonFiniteToken as exc:
            return StreamResult("invalid", records, f"line {number}: {exc}")
        except json.JSONDecodeError as exc:
            if cut_short and number == len(lines):
                if records and records[-1]["kind"] == stream.last:
                    # The stream had ended: nothing, cut short or not, may follow its last record.
                    return StreamResult("invalid", records,
                                        f"line {number}: a cut-short line after {stream.last}",
                                        dropped_partial_line=True)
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
