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

// The HAL refused the relayed permit for its identity while the armed identity stayed adopted.
// Only a status the controller produced after `controller_ns_at_send` counts, so a status read
// before the foreign permit was sent is never taken as its block.
bool shows_permit_block(const manager_ipc::Status& s, const manager_ipc::AuthorityId& armed,
                        std::int64_t controller_ns_at_send);

// generation_block after its foreign permit was sent.
enum class BlockOutcome { kRunning, kDone, kNotObserved, kAccepted };

// Done once the block was seen and the duration has ended.
// Without the block it fails at the later of the duration's end and `evidence_by`, the time the
// block should have shown after the send.
BlockOutcome block_outcome(bool block_seen, runtime_core::MonoTime now,
                           runtime_core::MonoTime run_until, runtime_core::MonoTime evidence_by);

// generation_block: how long after the foreign permit the controller has to show the HAL's block.
inline constexpr runtime_core::Duration kBlockEvidence = runtime_core::milliseconds(1000);
// The update that takes the foreign permit begins within one update and the I/O thread's 1 ms poll
// of the send (the T + 1 ms detection allowance of D20).
// The HAL's verdict on that update's write is read in the next update.
inline constexpr runtime_core::Duration kPermitTakenWithin{kPeriod.ns + 1'000'000};
// Success also needs a fresh refusal, of any kind, from an update that began within this of the
// duration's end.
// Four updates, the age past which the manager takes feedback as stale (renew_feedback_age).
inline constexpr runtime_core::Duration kEndEvidence{4 * kPeriod.ns};

// generation_block from its first status to its end, fed every status the manager reads.
class PermitBlock {
 public:
  // The statuses one poll read, oldest first.
  void on_poll(std::span<const manager_ipc::Status> statuses);
  // The foreign permit was written to the link by `at` while `armed` was the adopted identity, and
  // the scenario's duration ends at `run_until`.
  // `at` is host CLOCK_MONOTONIC, the clock of Status.controller_ns, so only a status from a
  // controller cycle that began after the send is taken as the block.
  void sent(const manager_ipc::AuthorityId& armed, runtime_core::MonoTime at,
            runtime_core::MonoTime run_until);
  // kAccepted from the first fresh send after the block, or from an update that began more than
  // kPermitTakenWithin after the send, whatever follows.
  // An earlier send may be the verdict on a transaction written before the controller took the
  // permit, which Status cannot tell apart from an accepted foreign permit.
  // kDone needs the block and a fresh refusal near the end (kEndEvidence); without both it ends
  // kNotObserved, so a controller gone silent after one block fails.
  BlockOutcome outcome(runtime_core::MonoTime now) const;

 private:
  bool sent_{false};
  bool seen_{false};
  bool accepted_{false};
  bool end_seen_{false};
  manager_ipc::AuthorityId armed_{};
  std::int64_t cutoff_ns_{0};
  std::int64_t taken_ns_{0};
  runtime_core::MonoTime run_until_{};
  runtime_core::MonoTime evidence_by_{};
};

}  // namespace manager_fixture
