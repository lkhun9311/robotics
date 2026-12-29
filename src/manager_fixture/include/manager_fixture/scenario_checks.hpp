// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>

#include "manager_ipc/messages.hpp"

// The evidence the scenarios of main.cpp take from the controller's Status before they move on.
// Pure, so the tests drive them without a socket.
namespace manager_fixture {

// trajectory_core::RejectReason values as relayed in Status.last_reject.
inline constexpr std::uint16_t kRejectReplay = 1;
inline constexpr std::uint16_t kRejectIdentityMismatch = 2;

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

}  // namespace manager_fixture
