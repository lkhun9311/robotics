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
    events = [ev(1, "enable_request"), ev(1, "permit_issued", manager=1, session=1, generation=1, expires_ns=48 * MS),
              ev(2, "command_sent", seq=1, session=1), ev(2, "command_applied", seq=1),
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


def _reenabled(t, session=2, generation=2):
    # The new session after recovery: arming, ENABLED and its permit, in the order logic_sim logs them.
    return [tr(t, "READY", "ARMING", "ENABLE_REQUEST"), tr(t, "ARMING", "ENABLED", "ARMING_CONFIRMED"),
            ev(t, "permit_issued", manager=1, session=session, generation=generation, expires_ns=t + 48 * MS)]


def _after_reset(*tail):
    return [*_recovery(enable_before_reset=True), ev(30 * MS, "enable_request"), *tail,
            ev(31 * MS, "command_sent", seq=40), ev(31 * MS, "command_applied", seq=40)]


def test_an_earlier_stale_session_rejection_does_not_answer_a_later_redelivery():
    # The first redelivery comes before the new permit.
    # The second comes after it and is rejected as expired.
    events = _after_reset(ev(30 * MS, "command_redelivered", seq=1),
                          ev(30 * MS, "command_rejected_drive", seq=1, reason="stale_session"),
                          *_reenabled(30 * MS), ev(30 * MS, "command_redelivered", seq=1),
                          ev(32 * MS, "command_rejected_drive", seq=1, reason="expired"))
    _, missing = check("fault_reset_reenable", events, DEADLINE)
    assert any("stale_session rejection" in m for m in missing)


def test_a_redelivery_after_the_new_session_closed_does_not_count():
    events = _after_reset(*_reenabled(30 * MS),
                          ev(33 * MS, "permit_revoked", manager=1, session=2, generation=2),
                          ev(35 * MS, "command_redelivered", seq=1),
                          ev(35 * MS, "command_rejected_drive", seq=1, reason="stale_session"))
    _, missing = check("fault_reset_reenable", events, DEADLINE)
    assert any("stale_session rejection" in m for m in missing)


def test_a_command_sent_at_the_fault_time_but_before_it_is_pre_fault():
    events = _after_reset(*_reenabled(30 * MS), ev(35 * MS, "command_redelivered", seq=7),
                          ev(35 * MS, "command_rejected_drive", seq=7, reason="stale_session"))
    fault = next(i for i, e in enumerate(events) if e["kind"] == "fault_injected")
    events.insert(fault, ev(10 * MS, "command_sent", seq=7))
    assert check("fault_reset_reenable", events, DEADLINE) == ([], [])


def test_a_permit_renewed_after_the_stall_began_is_a_violation():
    # The harness injects the stall before the manager step, so a renewal later in that tick means no stall.
    events = [ev(1, "permit_issued", manager=1, session=1, generation=1, expires_ns=48 * MS),
              ev(2, "command_applied", seq=1), ev(11 * MS, "fault_injected", name="manager_stall"),
              ev(11 * MS, "permit_issued", manager=1, session=1, generation=1, expires_ns=59 * MS),
              ev(49 * MS, "guard_block", seq=2, verdict="PERMIT_EXPIRED"), ev(50 * MS, "drive_local_stop")]
    violations, _ = check("manager_stall", events, DEADLINE)
    assert any("permit issued while the manager is stalled" in v for v in violations)


def test_manager_stall_stop_logged_before_the_stall_does_not_count():
    events = _stall(40 * MS)
    stop = events.pop()
    stop["t_ns"] = 30 * MS
    events.insert(2, stop)
    _, missing = check("manager_stall", events, DEADLINE)
    assert any("no drive_local_stop after the stall" in m for m in missing)


def _reenabled_then(*tail):
    return [*_recovery(enable_before_reset=True), ev(30 * MS, "enable_request"), *_reenabled(30 * MS),
            ev(31 * MS, "command_sent", seq=40), ev(31 * MS, "command_applied", seq=40), *tail]


def test_a_stale_session_rejection_after_the_new_session_closed_does_not_count():
    events = _reenabled_then(ev(35 * MS, "command_redelivered", seq=1),
                             ev(36 * MS, "permit_revoked", manager=1, session=2, generation=2),
                             ev(37 * MS, "command_rejected_drive", seq=1, reason="stale_session"))
    _, missing = check("fault_reset_reenable", events, DEADLINE)
    assert any("stale_session rejection" in m for m in missing)


def test_a_redelivery_after_the_new_permit_expired_does_not_count():
    # The new permit expires at 78 ms and is never renewed.
    events = _reenabled_then(ev(79 * MS, "command_redelivered", seq=1),
                             ev(79 * MS, "command_rejected_drive", seq=1, reason="stale_session"))
    _, missing = check("fault_reset_reenable", events, DEADLINE)
    assert any("stale_session rejection" in m for m in missing)


def test_a_renewal_of_the_new_permit_keeps_the_window_open():
    events = _reenabled_then(ev(70 * MS, "permit_issued", manager=1, session=2, generation=2, expires_ns=118 * MS),
                             ev(79 * MS, "command_redelivered", seq=1),
                             ev(79 * MS, "command_rejected_drive", seq=1, reason="stale_session"))
    assert check("fault_reset_reenable", events, DEADLINE) == ([], [])


def test_manager_stall_stop_must_follow_the_last_applied_command():
    # The drive stops at 11 ms but applies again at 12 ms and never stops after that.
    events = [ev(1, "permit_issued", manager=1, session=1, generation=1, expires_ns=48 * MS),
              ev(2 * MS, "command_applied", seq=1), ev(10 * MS, "fault_injected", name="manager_stall"),
              ev(11 * MS, "drive_local_stop"), ev(12 * MS, "command_sent", seq=2),
              ev(12 * MS, "command_applied", seq=2),
              ev(48 * MS, "guard_block", seq=3, verdict="PERMIT_EXPIRED")]
    _, missing = check("manager_stall", events, DEADLINE)
    assert any("no drive_local_stop after the last applied command" in m for m in missing)


def test_a_redelivered_command_of_an_older_session_is_not_stale_session_evidence():
    # Seq 1 belongs to session 1, which closed before the fault hit session 3.
    events = _reenabled_then(ev(35 * MS, "command_redelivered", seq=1),
                             ev(35 * MS, "command_rejected_drive", seq=1, reason="stale_session"))
    fault = next(i for i, e in enumerate(events) if e["kind"] == "fault_injected")
    events[fault:fault] = [ev(3, "permit_revoked", manager=1, session=1, generation=1),
                           ev(4, "permit_issued", manager=1, session=3, generation=3, expires_ns=50 * MS),
                           ev(5, "command_sent", seq=3, session=3), ev(5, "command_applied", seq=3)]
    _, missing = check("fault_reset_reenable", events, DEADLINE)
    assert any("stale_session rejection" in m for m in missing)


def test_a_revoke_of_another_identity_does_not_close_the_new_session():
    events = _reenabled_then(ev(33 * MS, "permit_revoked", manager=1, session=1, generation=1),
                             ev(35 * MS, "command_redelivered", seq=1),
                             ev(35 * MS, "command_rejected_drive", seq=1, reason="stale_session"))
    assert check("fault_reset_reenable", events, DEADLINE) == ([], [])


def _stale_rejection(t, seq=1):
    return [ev(t, "command_redelivered", seq=seq), ev(t, "command_rejected_drive", seq=seq, reason="stale_session")]


def test_a_session_whose_permit_expired_before_the_fault_is_not_the_faulted_session():
    # The pre-fault permit expires at 8 ms with no renewal, and the fault comes at 10 ms.
    events = _reenabled_then(*_stale_rejection(35 * MS))
    events[1]["expires_ns"] = 8 * MS
    _, missing = check("fault_reset_reenable", events, DEADLINE)
    assert any("stale_session rejection" in m for m in missing)


def test_a_renewed_pre_fault_permit_keeps_its_session_the_faulted_one():
    events = _reenabled_then(*_stale_rejection(35 * MS))
    events[1]["expires_ns"] = 8 * MS
    events.insert(2, ev(5 * MS, "permit_issued", manager=1, session=1, generation=1, expires_ns=20 * MS))
    assert check("fault_reset_reenable", events, DEADLINE) == ([], [])


def test_stale_session_evidence_in_a_later_session_counts():
    # Session 2 ends without evidence.
    # Session 3, enabled later, rejects the faulted session's command.
    events = _reenabled_then(tr(33 * MS, "ENABLED", "STOPPING", "TRAJECTORY_DONE"),
                             ev(33 * MS, "permit_revoked", manager=1, session=2, generation=2),
                             tr(34 * MS, "STOPPING", "READY", "STOP_CONFIRMED"), *_reenabled(40 * MS, 3, 3),
                             *_stale_rejection(45 * MS))
    assert check("fault_reset_reenable", events, DEADLINE) == ([], [])


def test_manager_stall_permit_expired_block_before_the_expiry_is_not_evidence():
    # The guard reports PERMIT_EXPIRED at 30 ms although the permit runs until 48 ms.
    events = [ev(1, "permit_issued", manager=1, session=1, generation=1, expires_ns=48 * MS),
              ev(10 * MS, "command_applied", seq=1), ev(30 * MS, "fault_injected", name="manager_stall"),
              ev(30 * MS, "guard_block", seq=2, verdict="PERMIT_EXPIRED"), ev(31 * MS, "drive_local_stop")]
    _, missing = check("manager_stall", events, DEADLINE)
    assert any("PERMIT_EXPIRED at or after the permit expiry" in m for m in missing)


def test_a_permit_from_another_manager_does_not_renew_the_new_session():
    # Manager 2 issues the same session and generation.
    # The window still closes at 78 ms, when manager 1's permit expires.
    events = _reenabled_then(ev(70 * MS, "permit_issued", manager=2, session=2, generation=2, expires_ns=118 * MS),
                             *_stale_rejection(79 * MS))
    _, missing = check("fault_reset_reenable", events, DEADLINE)
    assert any("stale_session rejection" in m for m in missing)


def test_a_permit_issued_after_expiry_without_re_enabling_opens_no_window():
    events = _reenabled_then(ev(80 * MS, "permit_issued", manager=2, session=2, generation=2, expires_ns=128 * MS),
                             *_stale_rejection(85 * MS))
    _, missing = check("fault_reset_reenable", events, DEADLINE)
    assert any("stale_session rejection" in m for m in missing)


def test_manager_stall_a_later_block_does_not_hide_an_early_permit_expired_verdict():
    # The first block after the stall comes at 31 ms, while the permit still runs until 48 ms.
    events = [ev(1, "permit_issued", manager=1, session=1, generation=1, expires_ns=48 * MS),
              ev(30 * MS, "command_applied", seq=1), ev(30 * MS, "fault_injected", name="manager_stall"),
              ev(31 * MS, "guard_block", seq=2, verdict="PERMIT_EXPIRED"), ev(32 * MS, "drive_local_stop"),
              ev(48 * MS, "guard_block", seq=3, verdict="PERMIT_EXPIRED")]
    _, missing = check("manager_stall", events, DEADLINE)
    assert any("PERMIT_EXPIRED at or after the permit expiry" in m for m in missing)


def test_a_generation_switch_in_the_new_session_keeps_the_window_open():
    events = _reenabled_then(ev(34 * MS, "permit_issued", manager=1, session=2, generation=3, expires_ns=82 * MS),
                             *_stale_rejection(35 * MS))
    assert check("fault_reset_reenable", events, DEADLINE) == ([], [])


def test_a_new_generation_after_the_permit_lapsed_reopens_the_window():
    # The session 2 permit lapses at 78 ms, and generation 3 of the same session follows without a new ENABLED.
    events = _reenabled_then(ev(80 * MS, "permit_issued", manager=1, session=2, generation=3, expires_ns=128 * MS),
                             *_stale_rejection(85 * MS))
    assert check("fault_reset_reenable", events, DEADLINE) == ([], [])


def test_a_permit_revoked_while_the_manager_is_stalled_is_a_violation():
    # The stop here follows the revocation, so the PERMIT_EXPIRED block would be credited to the expiry path.
    events = [ev(1, "permit_issued", manager=1, session=1, generation=1, expires_ns=48 * MS),
              ev(2 * MS, "command_applied", seq=1), ev(4 * MS, "fault_injected", name="manager_stall"),
              ev(5 * MS, "permit_revoked", manager=1, session=1, generation=1),
              ev(6 * MS, "drive_local_stop"), ev(48 * MS, "guard_block", seq=2, verdict="PERMIT_EXPIRED")]
    violations, _ = check("manager_stall", events, DEADLINE)
    assert any("permit revoked while the manager is stalled" in v for v in violations)


def test_a_second_fault_before_the_first_permit_disarms_the_session_window():
    # The fault comes after ENABLED and before any permit, so the later permit has no fresh ENABLED behind it.
    events = [*_recovery(enable_before_reset=True), ev(30 * MS, "enable_request"),
              tr(30 * MS, "READY", "ARMING", "ENABLE_REQUEST"), tr(30 * MS, "ARMING", "ENABLED", "ARMING_CONFIRMED"),
              ev(31 * MS, "fault_injected", name="injected_fault"),
              ev(32 * MS, "permit_issued", manager=1, session=2, generation=2, expires_ns=80 * MS),
              *_stale_rejection(40 * MS)]
    _, missing = check("fault_reset_reenable", events, DEADLINE)
    assert any("stale_session rejection" in m for m in missing)


def _stall_with_permit_gone(*gone, stall_t=12 * MS, stop_t=13 * MS):
    return [ev(1, "permit_issued", manager=1, session=1, generation=1, expires_ns=48 * MS),
            ev(10 * MS, "command_applied", seq=1), *gone,
            ev(stall_t, "fault_injected", name="manager_stall"),
            ev(stop_t, "drive_local_stop"), ev(48 * MS, "guard_block", seq=2, verdict="PERMIT_EXPIRED")]


def test_manager_stall_with_the_permit_revoked_before_the_stall_is_not_evidence():
    events = _stall_with_permit_gone(ev(11 * MS, "permit_revoked", manager=1, session=1, generation=1))
    _, missing = check("manager_stall", events, DEADLINE)
    assert any("no permit live at the stall" in m for m in missing)


def test_manager_stall_starting_after_the_permit_expired_is_not_evidence():
    events = _stall_with_permit_gone(stall_t=49 * MS, stop_t=50 * MS)
    events.sort(key=lambda e: e["t_ns"])
    _, missing = check("manager_stall", events, DEADLINE)
    assert any("no permit live at the stall" in m for m in missing)


def test_a_session_that_stopped_before_the_fault_is_not_the_faulted_session():
    # The session leaves ENABLED before the fault and its permit is never revoked.
    events = _recovery()
    fault = next(i for i, e in enumerate(events) if e["kind"] == "fault_injected")
    events[fault:fault] = [tr(5 * MS, "ENABLED", "STOPPING", "STOP_REQUEST"),
                           tr(6 * MS, "STOPPING", "READY", "STOP_CONFIRMED")]
    _, missing = check("fault_reset_reenable", events, DEADLINE)
    assert any("stale_session rejection" in m for m in missing)


def test_a_command_of_another_manager_with_the_same_session_number_is_not_pre_fault():
    # Manager 1 sent seq 1 in session 1, then manager 2 took over under the same session number.
    events = _recovery()
    sent = next(i for i, e in enumerate(events) if e["kind"] == "command_applied")
    events.insert(sent + 1, ev(3, "permit_issued", manager=2, session=1, generation=1, expires_ns=48 * MS))
    _, missing = check("fault_reset_reenable", events, DEADLINE)
    assert any("stale_session rejection" in m for m in missing)


def test_manager_stall_stop_before_the_permit_expiry_is_not_expiry_evidence():
    # The drive stops at 31 ms, 8 ms before the permit expires at 39 ms, so the stop cannot show the expiry.
    _, missing = check("manager_stall", _stall(31 * MS), DEADLINE)
    assert any("drive_local_stop at or after the permit expiry" in m for m in missing)


def test_manager_stall_apply_of_a_previous_session_is_not_pre_stall_evidence():
    # Session 1 applied seq 1 and its permit was revoked, so session 2 never applied a command before the stall.
    events = [ev(1, "permit_issued", manager=1, session=1, generation=1, expires_ns=48 * MS),
              ev(2 * MS, "command_sent", seq=1, session=1), ev(2 * MS, "command_applied", seq=1),
              ev(3 * MS, "permit_revoked", manager=1, session=1, generation=1),
              ev(4 * MS, "permit_issued", manager=1, session=2, generation=2, expires_ns=60 * MS),
              ev(10 * MS, "fault_injected", name="manager_stall"),
              ev(60 * MS, "guard_block", seq=2, verdict="PERMIT_EXPIRED"), ev(61 * MS, "drive_local_stop")]
    _, missing = check("manager_stall", events, DEADLINE)
    assert any("no command applied under the live permit" in m for m in missing)


def test_a_second_fault_before_the_recovery_evidence_does_not_carry_over_to_a_later_window():
    # The first recovery reaches session 2, a second fault hits before any command, and only session 3 shows evidence.
    events = [*_recovery(enable_before_reset=True), ev(30 * MS, "enable_request"), *_reenabled(30 * MS),
              ev(31 * MS, "fault_injected", name="injected_fault"),
              tr(32 * MS, "ENABLED", "FAULT_LATCHED", "FAULT"), tr(33 * MS, "FAULT_LATCHED", "RECOVERING", "RESET_REQUEST"),
              ev(34 * MS, "enable_request"), *_reenabled(34 * MS, session=3, generation=3),
              ev(35 * MS, "command_sent", seq=41), ev(35 * MS, "command_applied", seq=41),
              *_stale_rejection(36 * MS)]
    _, missing = check("fault_reset_reenable", events, DEADLINE)
    assert missing
