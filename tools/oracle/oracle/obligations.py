# SPDX-License-Identifier: Apache-2.0
"""Per-scenario evidence that the claimed path actually ran, and its deadlines.

check() returns (violations, missing). A violation is a timing rule broken by evidence that
is present (FAIL). Missing evidence means the trace never reached the path it claims to test
(INCONCLUSIVE, never PASS). Field types are validated by rules.judge() before this runs."""
from __future__ import annotations


def _find(events, kind, start=0, **match):
    # Index of the first matching event at or after index start, in trace order, or None.
    # Trace order, not the timestamp, says what came first: events of one tick share a timestamp.
    for i in range(start, len(events)):
        e = events[i]
        if e["kind"] == kind and all(e.get(k) == v for k, v in match.items()):
            return i
    return None


def _outcomes(events):
    # Each redelivery's own outcome: the next outcome for its seq, paired first in, first out.
    pending: dict = {}
    paired: dict = {}
    for i, e in enumerate(events):
        if e["kind"] == "command_redelivered":
            pending.setdefault(e["seq"], []).append(i)
        elif e["kind"] in ("command_applied", "command_rejected_drive") and pending.get(e["seq"]):
            paired[pending[e["seq"]].pop(0)] = e
    return paired


def _session_end(events, permit):
    # The first event after the new session's permit that ends that session.
    session = events[permit]["session"]
    for i in range(permit + 1, len(events)):
        e = events[i]
        if e["kind"] in ("permit_revoked", "fault_injected", "scenario_end"):
            return i
        if e["kind"] == "state_transition" and e["to"] in ("STOPPING", "FAULT_LATCHED"):
            return i
        if e["kind"] == "permit_issued" and e["session"] != session:
            return i
    return len(events)


def _late(label, start, stop, deadline):
    if stop - start > deadline:
        return [f"{label}: took {stop - start} ns, deadline {deadline} ns"]
    return []


def check(scenario: str, events: list, deadline: int) -> tuple:
    violations: list[str] = []
    missing: list[str] = []
    if scenario == "unit":
        return violations, missing
    if scenario == "normal":
        if _find(events, "command_applied") is None:
            missing.append("normal: no command was applied")
        done = _find(events, "state_transition", event="TRAJECTORY_DONE")
        stop = None if done is None else _find(events, "state_transition", done + 1, event="STOP_CONFIRMED")
        if done is None:
            missing.append("normal: trajectory never completed")
        elif stop is None:
            missing.append("normal: stop never confirmed")
        else:
            violations += _late("normal: stop confirmation", events[done]["t_ns"], events[stop]["t_ns"], deadline)
    elif scenario == "manager_stall":
        stall = _find(events, "fault_injected", name="manager_stall")
        if stall is None:
            missing.append("manager_stall: injection manager_stall not found")
        # The harness injects the stall before the manager step, so pre-stall evidence comes before it in
        # trace order: a renewal logged at the stall's time but after it is the stalled manager's.
        before = events[:stall] if stall is not None else []
        after = stall + 1 if stall is not None else 0
        if not any(e["kind"] == "command_applied" for e in before):
            missing.append("manager_stall: no command applied before the stall")
        if _find(events, "guard_block", after, verdict="PERMIT_EXPIRED") is None:
            missing.append("manager_stall: no guard_block PERMIT_EXPIRED after the stall")
        permits = [e for e in before if e["kind"] == "permit_issued"]
        if stall is not None and not permits:
            # The stop deadline runs from the last permit's expiry, so without one it cannot be measured.
            missing.append("manager_stall: no permit issued before the stall")
        if stall is not None:
            # No trace record ends the stall, so it lasts to the end of the scenario.
            # A manager that issues or renews a permit in that time has not stalled.
            for e in events[after:]:
                if e["kind"] == "permit_issued":
                    violations.append(f"manager_stall: permit issued while the manager is stalled at t={e['t_ns']}")
        stop = _find(events, "drive_local_stop", after)
        if stop is None:
            missing.append("manager_stall: no drive_local_stop after the stall")
        elif stall is not None and permits:
            violations += _late("manager_stall: drive stop after permit expiry",
                                permits[-1]["expires_ns"], events[stop]["t_ns"], deadline)
    elif scenario == "generation_switch":
        generations = sorted({e["generation"] for e in events if e["kind"] == "permit_issued"})
        if len(generations) < 2:
            missing.append("generation_switch: fewer than two generations issued")
        if _find(events, "guard_block", verdict="GENERATION_MISMATCH") is None:
            missing.append("generation_switch: no GENERATION_MISMATCH block")
        if not generations or _find(events, "command_applied", generation=generations[-1]) is None:
            missing.append("generation_switch: newest generation never applied")
    elif scenario == "fault_reset_reenable":
        fault = _find(events, "fault_injected", name="injected_fault")
        if fault is None:
            missing.append("fault_reset_reenable: injected_fault not found")
            return violations, missing
        latch = _find(events, "state_transition", fault + 1, to="FAULT_LATCHED")
        if latch is None:
            missing.append("fault_reset_reenable: no FAULT_LATCHED after the fault")
            return violations, missing
        reset = _find(events, "state_transition", latch + 1, to="RECOVERING")
        if reset is None:
            missing.append("fault_reset_reenable: no accepted reset after the latch")
            return violations, missing
        enable = _find(events, "enable_request", reset + 1)
        if enable is None:
            missing.append("fault_reset_reenable: no enable_request after the accepted reset")
            return violations, missing
        if _find(events, "command_applied", enable + 1) is None:
            missing.append("fault_reset_reenable: no command applied after the new enable")
        # Only a command sent before the fault carries the pre-fault session.
        pre_fault = {e["seq"] for e in events[:fault] if e["kind"] == "command_sent"}
        # The rejection shows stale-session protection only while the new session holds its permit.
        # Before that, or after the session closed, it may only mean that no session is open.
        enabled = _find(events, "state_transition", enable + 1, to="ENABLED")
        permit = None if enabled is None else _find(events, "permit_issued", enabled + 1)
        window = [] if permit is None else range(permit + 1, _session_end(events, permit))
        outcomes = _outcomes(events)
        if not any(events[i]["kind"] == "command_redelivered" and events[i]["seq"] in pre_fault
                   and outcomes.get(i, {}).get("kind") == "command_rejected_drive"
                   and outcomes[i].get("reason") == "stale_session" for i in window):
            missing.append("fault_reset_reenable: no stale_session rejection of a redelivered command")
    else:
        missing.append(f"no obligations defined for scenario {scenario!r}")
    return violations, missing
