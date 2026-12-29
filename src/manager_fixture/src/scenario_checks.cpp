// SPDX-License-Identifier: Apache-2.0
#include "manager_fixture/scenario_checks.hpp"

namespace manager_fixture {

namespace mi = manager_ipc;
namespace rc = runtime_core;

static_assert(kHalIdentityMismatch ==
              static_cast<std::uint8_t>(hal_contract::HalVerdict::kIdentityMismatch));
static_assert(kHalSend == static_cast<std::uint8_t>(hal_contract::HalVerdict::kSend));

Refusal refusal_of(const mi::Status& s, std::uint64_t rejected_before, std::uint64_t msg_seq,
                   std::uint16_t reason) {
  if (s.rejected <= rejected_before) return Refusal::kPending;
  if (s.rejected != rejected_before + 1) return Refusal::kWrong;
  if (s.last_reject_msg_seq != msg_seq || s.last_reject != reason) return Refusal::kWrong;
  return Refusal::kExpected;
}

void StaleRefusals::replay_sent(std::uint64_t rejected, std::uint64_t msg_seq) {
  rejected_before_ = rejected;
  msg_seq_ = msg_seq;
}

void StaleRefusals::stale_sent(std::uint64_t rejected, std::uint64_t msg_seq) {
  stale_sent_ = true;
  rejected_before_ = rejected;
  msg_seq_ = msg_seq;
}

StaleRefusals::Next StaleRefusals::on_status(const mi::Status& s) {
  const std::uint16_t reason = stale_sent_ ? kRejectIdentityMismatch : kRejectReplay;
  switch (refusal_of(s, rejected_before_, msg_seq_, reason)) {
    case Refusal::kPending:
      return Next::kWait;
    case Refusal::kExpected:
      return stale_sent_ ? Next::kDone : Next::kSendStale;
    case Refusal::kWrong:
      break;
  }
  failure_ = stale_sent_ ? "stale_not_refused_for_identity" : "replay_not_refused_as_replay";
  return Next::kFailed;
}

bool shows_permit_block(const mi::Status& s, const mi::AuthorityId& armed,
                        std::uint64_t refusals_at_send) {
  return s.adopted == armed && s.hal_refusals_foreign > refusals_at_send;
}

BlockOutcome block_outcome(bool block_seen, rc::MonoTime now, rc::MonoTime run_until,
                           rc::MonoTime evidence_by) {
  if (block_seen) return now >= run_until ? BlockOutcome::kDone : BlockOutcome::kRunning;
  const rc::MonoTime deadline = run_until < evidence_by ? evidence_by : run_until;
  return now >= deadline ? BlockOutcome::kNotObserved : BlockOutcome::kRunning;
}

void PermitBlock::on_poll(std::span<const mi::Status> statuses, rc::MonoTime read_at) {
  // The controller's I/O thread keeps only the newest status between sends (kStatusPeriod), so the
  // status of an update it replaced never arrives here.
  // The counters only grow, so the next status still shows a send or refusal that one counted.
  for (const mi::Status& s : statuses) {
    if (!sent_) {
      // A status of an update that began kFinalAfter after the wait began holds the verdict on
      // every write made before the wait; the newest such status before the send is the baseline.
      // A status read once the baseline is overdue does not qualify, whenever its poll began.
      if (awaiting_ && s.controller_ns > baseline_after_ns_ && read_at < baseline_due()) {
        baseline_ = true;
        baseline_ns_ = s.controller_ns;
        sends_at_send_ = s.hal_sends_after_foreign;
        refusals_at_send_ = s.hal_refusals_foreign;
        gaps_at_send_ = s.hal_eval_gaps;
        unattributed_at_send_ = s.hal_evals_unattributed;
      }
      continue;
    }
    // Statuses arrive in the order the controller produced them; this only makes it explicit that
    // nothing older than the baseline counts.
    if (s.controller_ns <= baseline_ns_) continue;
    // The rule: once the controller relayed the foreign permit, the HAL sends nothing more, under
    // that permit or any other, until the end.
    // The controller counts a send on every write from its first foreign write on, whatever permit
    // the write carried, and the manager stops renewing its own permit when it sends the foreign
    // one, so any rise is motion during the block.
    if (s.hal_sends_after_foreign > sends_at_send_) accepted_ = true;
    // A record missed, or one of no known write, since the send hides some write's verdict.
    if (s.hal_eval_gaps > gaps_at_send_ || s.hal_evals_unattributed > unattributed_at_send_) {
      gap_ = true;
    }
    // The counts of a status from an update that began after final_after_ns_ include the verdict on
    // every write made by run_until and since the send; a send or a gap among them is caught above.
    // It counts only when read before the evidence deadline in force before this status.
    if (s.controller_ns > final_after_ns_ && s.hal_eval_ok && s.adopted == armed_ &&
        read_at < evidence_deadline()) {
      final_seen_ = true;
    }
    // Every status, not only the newest: a later one of the same poll may no longer show the armed
    // identity adopted.
    seen_ = seen_ || shows_permit_block(s, armed_, refusals_at_send_);
  }
}

void PermitBlock::await_baseline(rc::MonoTime from) {
  awaiting_ = true;
  baseline_after_ns_ = (from + kFinalAfter).ns;
}

bool PermitBlock::baseline_ready() const { return baseline_; }

rc::MonoTime PermitBlock::baseline_due() const {
  return rc::MonoTime{baseline_after_ns_} + kEndEvidence;
}

bool PermitBlock::baseline_overdue(rc::MonoTime now) const {
  return awaiting_ && !baseline_ && now >= baseline_due();
}

void PermitBlock::sent(const mi::AuthorityId& armed, rc::MonoTime at, rc::MonoTime run_until) {
  sent_ = true;
  armed_ = armed;
  final_after_ns_ = ((run_until < at ? at : run_until) + kFinalAfter).ns;
  run_until_ = run_until;
  evidence_by_ = at + kBlockEvidence;
}

rc::MonoTime PermitBlock::evidence_deadline() const {
  // The final status may still come for kEndEvidence after it is due.
  const rc::MonoTime final_by = rc::MonoTime{final_after_ns_} + kEndEvidence;
  // The block's evidence window only waits for a refusal not yet seen.
  if (seen_) return final_by;
  return evidence_by_ < final_by ? final_by : evidence_by_;
}

BlockOutcome PermitBlock::outcome(rc::MonoTime now) const {
  if (accepted_) return BlockOutcome::kAccepted;
  if (gap_) return BlockOutcome::kEvalGap;
  return block_outcome(seen_ && final_seen_, now, run_until_, evidence_deadline());
}

}  // namespace manager_fixture
