// SPDX-License-Identifier: Apache-2.0
#include "manager_fixture/scenario_checks.hpp"

namespace manager_fixture {

namespace mi = manager_ipc;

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

}  // namespace manager_fixture
