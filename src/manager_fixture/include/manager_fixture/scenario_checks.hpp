// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <span>

#include "manager_fixture/manager_core.hpp"
#include "manager_ipc/messages.hpp"
#include "runtime_core/time.hpp"

// The evidence the scenarios of main.cpp take from the controller's Status before they move on.
// Pure, so the tests drive them without a socket.
namespace manager_fixture {

// trajectory_core::RejectReason values as relayed in Status.last_reject.
inline constexpr std::uint16_t kRejectReplay = 1;
inline constexpr std::uint16_t kRejectIdentityMismatch = 2;
// hal_contract::HalVerdict::kIdentityMismatch as relayed in Status.hal_verdict.
inline constexpr std::uint8_t kHalIdentityMismatch = 12;
// hal_contract::HalVerdict::kSend as relayed in Status.hal_verdict.
inline constexpr std::uint8_t kHalSend = 0;

// How the controller answered one message the scenario expects it to refuse.
enum class Refusal {
  kPending,   // no new rejection yet
  kExpected,  // exactly one new rejection, of this message, for the expected reason
  kWrong,     // a new rejection that is not that one, or more than one
};

// `rejected_before` is Status.rejected when the message was sent, and `msg_seq` its header's.
// Status carries only the last rejection, so the message must be the only one refused since.
Refusal refusal_of(const manager_ipc::Status& s, std::uint64_t rejected_before,
                   std::uint64_t msg_seq, std::uint16_t reason);

// generation_switch before g2 moves: the g1 trajectory replayed must be refused as kReplay, then a
// fresh trajectory under g1's identity as kIdentityMismatch.
// The stale trajectory goes out only after the replay's refusal was seen, so each refusal is tied
// to its own message.
class StaleRefusals {
 public:
  enum class Next { kWait, kSendStale, kDone, kFailed };

  // The replay went out under `msg_seq` while the newest Status.rejected was `rejected`.
  void replay_sent(std::uint64_t rejected, std::uint64_t msg_seq);
  // The stale trajectory went out under `msg_seq` while the newest Status.rejected was `rejected`.
  void stale_sent(std::uint64_t rejected, std::uint64_t msg_seq);
  // What the newest status allows next.
  Next on_status(const manager_ipc::Status& s);
  // Why on_status returned kFailed.
  const char* failure() const { return failure_; }

 private:
  bool stale_sent_{false};
  std::uint64_t rejected_before_{0};
  std::uint64_t msg_seq_{0};
  const char* failure_{""};
};

// The controller counted a HAL identity refusal of a foreign permit since the send
// (Status.hal_refusals_foreign above `refusals_at_send`) while the armed identity stayed adopted.
bool shows_permit_block(const manager_ipc::Status& s, const manager_ipc::AuthorityId& armed,
                        std::uint64_t refusals_at_send);

// generation_block after its foreign permit was sent.
enum class BlockOutcome { kRunning, kDone, kNotObserved, kAccepted, kEvalGap };

// Done once the block was seen and the duration has ended.
// Without the block it fails at the later of the duration's end and `evidence_by`, the time the
// block should have shown after the send.
BlockOutcome block_outcome(bool block_seen, runtime_core::MonoTime now,
                           runtime_core::MonoTime run_until, runtime_core::MonoTime evidence_by);

// generation_block: how long after the foreign permit the controller has to show the HAL's block.
inline constexpr runtime_core::Duration kBlockEvidence = runtime_core::milliseconds(1000);
// How long after it is due the final status may still come.
// Four updates, the age past which the manager takes feedback as stale (renew_feedback_age).
inline constexpr runtime_core::Duration kEndEvidence{4 * kPeriod.ns};
// A write made by run_until has its verdict read by an update that begins within one update and
// the controller I/O thread's 1 ms poll after it.
inline constexpr runtime_core::Duration kFinalAfter{kPeriod.ns + 1'000'000};

// generation_block from its first status to its end, fed every status the manager reads.
class PermitBlock {
 public:
  // The statuses one poll read, oldest first, all read by `read_at` (host CLOCK_MONOTONIC).
  void on_poll(std::span<const manager_ipc::Status> statuses, runtime_core::MonoTime read_at);
  // The scenario is ready to send the foreign permit from `from` on (host CLOCK_MONOTONIC).
  // The send waits for a status from an update that began kFinalAfter after `from`: it holds the
  // verdicts of every write before the wait, whose counts are then the baseline.
  void await_baseline(runtime_core::MonoTime from);
  bool baseline_ready() const;
  // No such status read by kEndEvidence after it was due: the scenario fails without sending.
  bool baseline_overdue(runtime_core::MonoTime now) const;
  // The foreign permit was written to the link by `at` while `armed` was the adopted identity, and
  // the scenario's duration ends at `run_until`.
  // The counters at the send are the baseline's (await_baseline()).
  void sent(const manager_ipc::AuthorityId& armed, runtime_core::MonoTime at,
            runtime_core::MonoTime run_until);
  // kAccepted once Status.hal_sends_after_foreign rose above its value at the send, whatever
  // follows.
  // kEvalGap once Status.hal_eval_gaps or hal_evals_unattributed rose above its value at the send.
  // kDone needs the block and a final status: from an update that began kFinalAfter after the later
  // of run_until and the send (Status.controller_ns, host CLOCK_MONOTONIC like both), evaluated,
  // with the armed identity adopted.
  // A final status read after kEndEvidence past its due time does not count.
  // Without both by then it ends kNotObserved; until the refusal is seen, the block's evidence
  // window extends that deadline.
  BlockOutcome outcome(runtime_core::MonoTime now) const;

 private:
  runtime_core::MonoTime baseline_due() const;
  runtime_core::MonoTime evidence_deadline() const;

  bool sent_{false};
  bool awaiting_{false};
  bool baseline_{false};
  std::int64_t baseline_after_ns_{0};
  std::int64_t baseline_ns_{0};
  bool seen_{false};
  bool accepted_{false};
  bool final_seen_{false};
  bool gap_{false};
  manager_ipc::AuthorityId armed_{};
  std::int64_t final_after_ns_{0};  // the later of run_until and the send, plus kFinalAfter
  std::uint64_t sends_at_send_{0};
  std::uint64_t refusals_at_send_{0};
  std::uint64_t gaps_at_send_{0};
  std::uint64_t unattributed_at_send_{0};
  runtime_core::MonoTime run_until_{};
  runtime_core::MonoTime evidence_by_{};
};

}  // namespace manager_fixture
