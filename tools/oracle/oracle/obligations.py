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
            paired[pending[e["seq"]].pop(0)] = i
    return paired


def _identity(e):
    return e["manager"], e["session"], e["generation"]


def _lapses_window(e, identity, expires):
    # Whether event e ends the current permit of a window while its session may go on.
    # Only a revoke of this permit ends it, as in the main permit tracker of rules.py.
    return (e["t_ns"] >= expires or (e["kind"] == "permit_revoked" and _identity(e) == identity)
            or (e["kind"] == "guard_block" and e["verdict"] == "PERMIT_EXPIRED"))


def _ends_session(e, identity):
    # Whether event e ends the session of a window outright.
    if e["kind"] in ("fault_injected", "scenario_end"):
        return True
    if e["kind"] == "state_transition":
        return e["to"] in ("STOPPING", "FAULT_LATCHED")
    # A permit of another manager or session is a new identity.
    return e["kind"] == "permit_issued" and _identity(e)[:2] != identity[:2]


def _session_windows(events, start):
    # The (permit, end) index ranges of the sessions after index start, in one pass over the trace.
    # A window opens at the first permit issued after a transition to ENABLED.
    # A window is one manager's session: a renewal or a new generation of it moves the expiry.
    # A lapsed permit closes the window, and a new generation of the same session reopens it.
    # Another manager or session opens a window only after a fresh ENABLED.
    windows = []
    window = None
    lapsed = None
    armed = False
    for i in range(start, len(events)):
        e = events[i]
        if window is not None:
            permit, identity, expires = window
            if _ends_session(e, identity):
                windows.append((permit, i))
                window = None
            elif _lapses_window(e, identity, expires):
                windows.append((permit, i))
                window, lapsed = None, identity
            elif e["kind"] == "permit_issued":
                window = (permit, _identity(e), e["expires_ns"])
                continue
        if e["kind"] == "state_transition":
            armed, lapsed = e["to"] == "ENABLED", None
        elif e["kind"] in ("fault_injected", "scenario_end"):
            armed, lapsed = False, None
        elif e["kind"] == "permit_issued" and window is None:
            identity = _identity(e)
            reopens = lapsed is not None and identity[:2] == lapsed[:2] and identity[2] != lapsed[2]
            if armed or reopens:
                window, armed, lapsed = (i, identity, e["expires_ns"]), False, None
    if window is not None:
        windows.append((window[0], len(events)))
    return windows


def _fault_session_commands(events, fault):
    # The seqs sent under the session whose permit was still valid at the fault, in trace order.
    # A command_sent with no session or manager field belongs to the permit active when it was sent.
    active = None
    expires = 0
    sent = []
    for e in events[:fault]:
        if active is not None and e["t_ns"] >= expires:
            active = None
        if e["kind"] == "permit_issued":
            # A renewal of the same identity extends the expiry, like any new permit.
            active, expires = e, e["expires_ns"]
        elif e["kind"] == "permit_revoked" and active is not None and _identity(e) == _identity(active):
            active = None
        elif e["kind"] == "guard_block" and e["verdict"] == "PERMIT_EXPIRED":
            active = None
        elif e["kind"] == "state_transition" and e["from"] == "ENABLED" and e["to"] != "ENABLED":
            # A session that left ENABLED has stopped, so a fault after that does not interrupt it.
            active = None
        elif e["kind"] == "command_sent":
            holder = active["manager"] if active else None
            sent.append((e["seq"], e.get("manager", holder), e.get("session", active["session"] if active else None)))
    if active is None or events[fault]["t_ns"] >= expires:
        return set()
    return {seq for seq, manager, session in sent
            if session == active["session"] and manager == active["manager"]}


def _live_permit(events, stall):
    # The permit still live at the stall, or None when it was revoked, blocked or expired before it.
    live = None
    for e in events[:stall]:
        if live is not None and e["t_ns"] >= live["expires_ns"]:
            live = None
        if e["kind"] == "permit_issued":
            live = e
        elif e["kind"] == "permit_revoked" and live is not None and _identity(e) == _identity(live):
            live = None
        elif e["kind"] == "guard_block" and e["verdict"] == "PERMIT_EXPIRED":
            live = None
    if live is not None and events[stall]["t_ns"] >= live["expires_ns"]:
        return None
    return live


def _applied_under(events, end, permit):
    # Whether a command of the permit's manager and session was applied before index end.
    # An apply without its own identity takes the identity of its command_sent, else of the permit active then.
    active = None
    sent: dict = {}
    for e in events[:end]:
        if active is not None and e["t_ns"] >= active["expires_ns"]:
            active = None
        kind = e["kind"]
        if kind == "permit_issued":
            active = e
        elif kind == "permit_revoked" and active is not None and _identity(e) == _identity(active):
            active = None
        elif kind == "guard_block" and e["verdict"] == "PERMIT_EXPIRED":
            active = None
        elif kind == "command_sent":
            holder = active["manager"] if active else None
            sent[e["seq"]] = (e.get("manager", holder), e.get("session", active["session"] if active else None))
        elif kind == "command_applied":
            fallback = (active["manager"], active["session"]) if active else None
            if sent.get(e["seq"], fallback) == (permit["manager"], permit["session"]):
                return True
    return False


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
        issued = [e for e in before if e["kind"] == "permit_issued"]
        live = _live_permit(events, stall) if stall is not None else None
        permits = [live] if live is not None else []
        if live is not None and any(e["kind"] == "command_applied" for e in before) \
                and not _applied_under(events, stall, live):
            missing.append("manager_stall: no command applied under the live permit's session and manager")
        blocks = [e for e in events[after:] if e["kind"] == "guard_block" and e["verdict"] == "PERMIT_EXPIRED"]
        if not blocks:
            missing.append("manager_stall: no guard_block PERMIT_EXPIRED after the stall")
        elif permits and blocks[0]["t_ns"] < permits[-1]["expires_ns"]:
            # The first block decides: one before the permit expires is a premature verdict, not the expiry path.
            # A later block at the expiry does not undo it.
            missing.append("manager_stall: no guard_block PERMIT_EXPIRED at or after the permit expiry")
        if stall is not None and not issued:
            # The stop deadline runs from the last permit's expiry, so without one it cannot be measured.
            missing.append("manager_stall: no permit issued before the stall")
        elif stall is not None and not permits:
            # A permit revoked or expired before the stall cannot be the one whose expiry the stop answers.
            missing.append("manager_stall: no permit live at the stall")
        if stall is not None:
            # No trace record ends the stall, so it lasts to the end of the scenario.
            # A manager that issues, renews or revokes a permit in that time has not stalled.
            for e in events[after:]:
                if e["kind"] == "permit_issued":
                    violations.append(f"manager_stall: permit issued while the manager is stalled at t={e['t_ns']}")
                elif e["kind"] == "permit_revoked":
                    violations.append(f"manager_stall: permit revoked while the manager is stalled at t={e['t_ns']}")
        # The qualifying stop must leave the drive stopped: no command is applied after it.
        applies = [i for i, e in enumerate(events) if e["kind"] == "command_applied"]
        stop = _find(events, "drive_local_stop", max(after, applies[-1] + 1 if applies else 0))
        if _find(events, "drive_local_stop", after) is None:
            missing.append("manager_stall: no drive_local_stop after the stall")
        elif stop is None:
            missing.append("manager_stall: no drive_local_stop after the last applied command")
        elif stall is not None and permits:
            # The drive's own check expires a permit at t >= expires_ns, with no tolerance.
            # A stop before that cannot show the expiry, so the first stop at or after it is the one measured.
            expiry = permits[-1]["expires_ns"]
            while stop is not None and events[stop]["t_ns"] < expiry:
                stop = _find(events, "drive_local_stop", stop + 1)
            if stop is None:
                missing.append("manager_stall: no drive_local_stop at or after the permit expiry")
            else:
                violations += _late("manager_stall: drive stop after permit expiry",
                                    expiry, events[stop]["t_ns"], deadline)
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
        # A second fault ends the first one's chance: its recovery evidence must come before it.
        second = _find(events, "fault_injected", fault + 1)
        if second is not None:
            events = events[:second]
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
        # Only a command of the session the fault interrupted carries the pre-fault session.
        pre_fault = _fault_session_commands(events, fault)
        # The rejection shows stale-session protection only while a new session holds its permit.
        # Before that, or after the session closed, it may only mean that no session is open.
        windows = _session_windows(events, enable + 1)
        outcomes = _outcomes(events)

        def stale_rejected(i, end):
            # Both the redelivery and its own outcome must fall inside the same window.
            return (events[i]["kind"] == "command_redelivered" and events[i]["seq"] in pre_fault
                    and outcomes.get(i, end) < end and events[outcomes[i]]["kind"] == "command_rejected_drive"
                    and events[outcomes[i]].get("reason") == "stale_session")

        if not any(stale_rejected(i, end) for permit, end in windows for i in range(permit + 1, end)):
            missing.append("fault_reset_reenable: no stale_session rejection of a redelivered command")
    else:
        missing.append(f"no obligations defined for scenario {scenario!r}")
    return violations, missing
