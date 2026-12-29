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
                        std::int64_t controller_ns_at_send) {
  return s.controller_ns > controller_ns_at_send && s.adopted == armed && s.hal_eval_ok &&
         s.hal_verdict == kHalIdentityMismatch;
}

BlockOutcome block_outcome(bool block_seen, rc::MonoTime now, rc::MonoTime run_until,
                           rc::MonoTime evidence_by) {
  if (block_seen) return now >= run_until ? BlockOutcome::kDone : BlockOutcome::kRunning;
  const rc::MonoTime deadline = run_until < evidence_by ? evidence_by : run_until;
  return now >= deadline ? BlockOutcome::kNotObserved : BlockOutcome::kRunning;
}

void PermitBlock::on_poll(std::span<const mi::Status> statuses) {
  if (!sent_) return;
  // Every status, not only the newest: a later one of the same poll may carry no fresh evaluation.
  // The controller's I/O thread keeps only the newest status between sends (kStatusPeriod), so the
  // status of an update it replaced never arrives here.
  // A one-update send under the foreign permit can vanish that way; Status has no sticky count of
  // HAL verdicts to show it.
  for (const mi::Status& s : statuses) {
    // Status names neither the permit nor the transaction the verdict is for, so a send counts as
    // one under the foreign permit by when its update began.
    // After the block, or from an update that began after the permit was taken, the controller
    // relays only the foreign permit (renewal stopped with it).
    const bool foreign = seen_ ? s.controller_ns > cutoff_ns_ : s.controller_ns > taken_ns_;
    if (foreign && s.hal_eval_ok && s.hal_verdict == kHalSend) accepted_ = true;
    seen_ = seen_ || shows_permit_block(s, armed_, cutoff_ns_);
    // A refusal near the end, mismatch or a latched inhibit: the HAL still evaluates and still
    // refuses.
    if (s.controller_ns > cutoff_ns_ && s.hal_eval_ok && s.hal_verdict != kHalSend &&
        s.controller_ns >= (run_until_ - kEndEvidence).ns) {
      end_seen_ = true;
    }
  }
}

void PermitBlock::sent(const mi::AuthorityId& armed, rc::MonoTime at, rc::MonoTime run_until) {
  sent_ = true;
  armed_ = armed;
  cutoff_ns_ = at.ns;
  taken_ns_ = (at + kPermitTakenWithin).ns;
  run_until_ = run_until;
  evidence_by_ = at + kBlockEvidence;
}

BlockOutcome PermitBlock::outcome(rc::MonoTime now) const {
  if (accepted_) return BlockOutcome::kAccepted;
  // A refusal from an update that began after run_until may still come for a while.
  const rc::MonoTime end_by = run_until_ + kEndEvidence;
  return block_outcome(seen_ && end_seen_, now, run_until_,
                       evidence_by_ < end_by ? end_by : evidence_by_);
}

}  // namespace manager_fixture
