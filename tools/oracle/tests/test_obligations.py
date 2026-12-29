# SPDX-License-Identifier: Apache-2.0
from oracle.obligations import check

MS = 1_000_000
DEADLINE = 4 * MS


def ev(t, kind, **fields):
    return {"t_ns": t, "clock": "c", "kind": kind, **fields}


def tr(t, frm, to, event):
    return ev(t, "state_transition", **{"from": frm, "to": to, "event": event})


def test_normal_run_where_everything_is_rejected_has_no_evidence():
    events = [ev(1, "command_sent", seq=1), ev(1, "command_rejected_drive", seq=1, reason="expired")]
    violations, missing = check("normal", events, DEADLINE)
    assert violations == [] and missing


def test_normal_stop_must_meet_the_deadline():
    events = [ev(1, "command_applied", seq=1), tr(10 * MS, "ENABLED", "STOPPING", "TRAJECTORY_DONE"),
              tr(20 * MS, "STOPPING", "READY", "STOP_CONFIRMED")]
    violations, missing = check("normal", events, DEADLINE)
    assert missing == [] and any("deadline" in v for v in violations)


def test_manager_stall_without_injection_or_block_has_no_evidence():
    _, missing = check("manager_stall", [ev(1, "command_applied", seq=1)], DEADLINE)
    assert any("manager_stall" in m for m in missing)
    assert any("PERMIT_EXPIRED" in m for m in missing)


def _stall(stop_t):
    return [ev(1, "permit_issued", manager=1, session=1, generation=1, expires_ns=39 * MS),
            ev(2, "command_applied", seq=1), ev(30 * MS, "fault_injected", name="manager_stall"),
            ev(39 * MS, "guard_block", seq=2, verdict="PERMIT_EXPIRED"), ev(stop_t, "drive_local_stop")]


def test_manager_stall_with_timely_stop():
    assert check("manager_stall", _stall(40 * MS), DEADLINE) == ([], [])


def test_manager_stall_late_stop_is_a_violation():
    violations, _ = check("manager_stall", _stall(50 * MS), DEADLINE)
    assert any("deadline" in v for v in violations)


def test_manager_stall_apply_after_the_stall_is_not_pre_stall_evidence():
    events = _stall(40 * MS)
    events[1]["t_ns"] = 31 * MS
    events.sort(key=lambda e: e["t_ns"])
    _, missing = check("manager_stall", events, DEADLINE)
    assert any("no command applied before the stall" in m for m in missing)


def test_manager_stall_without_a_pre_stall_permit_cannot_measure_the_stop():
    # With no permit before the stall there is no expiry to measure a stop 1 s late against.
    events = _stall(1040 * MS)[1:]
    violations, missing = check("manager_stall", events, DEADLINE)
    assert violations == [] and any("no permit issued before the stall" in m for m in missing)


def test_manager_stall_renewal_logged_after_the_stall_at_the_same_time_does_not_count():
    # The stall is injected before the manager step, so a renewal at the stall's time but after it is not pre-stall.
    events = _stall(71 * MS)
    events[3:3] = [ev(30 * MS, "permit_issued", manager=1, session=1, generation=1, expires_ns=69 * MS)]
    events[4]["t_ns"] = 69 * MS
    violations, _ = check("manager_stall", events, DEADLINE)
    assert any("drive stop after permit expiry: took 32000000 ns" in v for v in violations)


def test_generation_switch_evidence():
    events = [ev(1, "permit_issued", manager=1, session=1, generation=1, expires_ns=48 * MS),
              ev(2, "permit_issued", manager=1, session=1, generation=2, expires_ns=60 * MS),
              ev(3, "guard_block", seq=5, verdict="GENERATION_MISMATCH"),
              ev(4, "command_applied", seq=6, session=1, generation=2, valid_until_ns=10 * MS)]
    assert check("generation_switch", events, DEADLINE) == ([], [])
    assert check("generation_switch", events[:3], DEADLINE)[1]


def _recovery(enable_before_reset=False, redelivered_seq=1, redeliver_with_enable=False):
    events = [ev(1, "enable_request"), ev(2, "command_sent", seq=1), ev(2, "command_applied", seq=1),
              ev(10 * MS, "fault_injected", name="injected_fault"),
              tr(12 * MS, "STOPPING", "FAULT_LATCHED", "STOP_CONFIRMED"),
              ev(20 * MS, "reset_request"), tr(20 * MS, "FAULT_LATCHED", "RECOVERING", "RESET_REQUEST")]
    if not enable_before_reset:
        redelivery = [ev(30 * MS if redeliver_with_enable else 35 * MS, "command_redelivered", seq=redelivered_seq),
                      ev(30 * MS if redeliver_with_enable else 35 * MS, "command_rejected_drive",
                         seq=redelivered_seq, reason="stale_session")]
        enabled = [tr(30 * MS, "READY", "ARMING", "ENABLE_REQUEST"),
                   tr(30 * MS, "ARMING", "ENABLED", "ARMING_CONFIRMED"),
                   ev(30 * MS, "permit_issued", manager=1, session=2, generation=2, expires_ns=78 * MS),
                   ev(31 * MS, "command_sent", seq=40), ev(31 * MS, "command_applied", seq=40)]
        events += [ev(30 * MS, "enable_request"),
                   *(redelivery + enabled if redeliver_with_enable else enabled + redelivery)]
    return events


def test_fault_recovery_evidence():
    assert check("fault_reset_reenable", _recovery(), DEADLINE) == ([], [])


def test_initial_enable_does_not_count_as_recovery():
    _, missing = check("fault_reset_reenable", _recovery(enable_before_reset=True), DEADLINE)
    assert any("enable_request after the accepted reset" in m for m in missing)


def test_redelivery_of_a_command_sent_after_the_fault_is_not_stale_session_evidence():
    # Seq 40 belongs to the new session, so rejecting it does not show the pre-fault session is refused.
    _, missing = check("fault_reset_reenable", _recovery(redelivered_seq=40), DEADLINE)
    assert any("stale_session rejection" in m for m in missing)


def test_redelivery_before_the_new_session_is_enabled_is_not_stale_session_evidence():
    # Rejected before the new permit, the redelivery may only show the old session closed, not that it is refused.
    _, missing = check("fault_reset_reenable", _recovery(redeliver_with_enable=True), DEADLINE)
    assert any("stale_session rejection" in m for m in missing)
