// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <variant>

#include "hal_contract/records.hpp"

// Messages on the one link between the manager and the trajectory controller.
// Every datagram is a 48-byte header followed by the fixed payload of its kind, little-endian.
namespace manager_ipc {

using hal_contract::AuthorityId;

inline constexpr std::uint32_t kMagic = 0x50494D52;
// Version 2 grew the status payload from 272 to 296 bytes (the three HAL evidence counters).
// A peer of another version is refused at its first datagram (DecodeError::kVersion).
inline constexpr std::uint16_t kVersion = 2;
inline constexpr std::size_t kHeaderSize = 48;
inline constexpr std::size_t kJoints = 6;
inline constexpr std::size_t kMaxPoints = 512;

enum class Kind : std::uint16_t { kHello = 1, kArm, kPermit, kRevoke, kTrajectory, kStatus };

// Wire order: magic u32, version u16, kind u16, manager u64, link_session u64, msg_seq u64,
// payload_len u32, reserved u32 (0), sent_ns u64.
// The encoder writes magic, version and reserved itself and derives kind and payload_len from the
// message, so this struct carries only the fields a sender chooses and a receiver reads.
struct Header {
  Kind kind{Kind::kHello};
  std::uint64_t manager{0};
  std::uint64_t link_session{0};
  std::uint64_t msg_seq{0};
  std::uint32_t payload_len{0};
  // Diagnostic only: never used for a decision.
  std::uint64_t sent_ns{0};
  bool operator==(const Header&) const = default;
};

struct Hello {
  bool operator==(const Hello&) const = default;
};

struct Arm {
  AuthorityId id{};
  std::int64_t hold_until_ns{0};
  std::uint64_t request_id{0};
  bool operator==(const Arm&) const = default;
};

struct Permit {
  AuthorityId id{};
  std::int64_t expires_ns{0};
  bool operator==(const Permit&) const = default;
};

struct Revoke {
  bool operator==(const Revoke&) const = default;
};

using Point = std::array<double, kJoints>;

// Always carries all 512 points on the wire; only the first `count` are meaningful.
// `origin` is set by the manager (0 = manager-planned), echoed back and never trusted.
struct Trajectory {
  AuthorityId id{};
  std::uint64_t trajectory_id{0};
  std::uint64_t request_seq{0};
  std::uint16_t origin{0};
  // Must be 0 on the wire.
  std::uint16_t reserved{0};
  std::uint32_t count{0};
  std::int64_t accept_by_ns{0};
  std::int64_t end_limit_ns{0};
  std::int64_t period_ns{0};
  std::array<Point, kMaxPoints> points{};
  bool operator==(const Trajectory&) const = default;
};

using ManagerMessage = std::variant<Hello, Arm, Permit, Revoke, Trajectory>;

enum class OutputState : std::uint8_t {
  kIdle,
  kFollowing,
  kHolding,
  kExecuting,
  kFinalHold,
  kEndLimitExceeded,
};

// Controller to manager, in wire order.
// The HAL fields are relayed as their raw interface values (hal_contract::HalVerdict,
// hal_contract::ArmState, hal_contract::Fault bits, hal_contract::StopStatus).
struct Status {
  std::int64_t controller_ns{0};
  AuthorityId adopted{};
  std::uint64_t forwarded_request_id{0};
  std::uint64_t manager_request_id{0};
  std::uint64_t progress_seq{0};
  std::uint64_t trajectory_id{0};
  std::array<double, kJoints> measured{};
  std::array<double, kJoints> output{};
  std::uint64_t hal_armed_request_id{0};
  std::uint64_t hal_applied_seq{0};
  std::int64_t hal_sampled_ns{0};
  std::uint64_t rejected{0};
  std::uint64_t last_reject_msg_seq{0};
  std::uint64_t torn_writes{0};
  std::uint64_t status_overwrites{0};
  std::uint64_t refused_connections{0};
  std::uint64_t link_drops{0};
  std::uint64_t trace_drops{0};
  // Evaluation records accepted over a gap in their ordinals (a missed or torn record before).
  std::uint64_t hal_eval_gaps{0};
  // Verdicts the controller tied to one of its writes by seq and relayed permit.
  // hal_sends_after_foreign: kSend on a write made at or after the first write since the adoption
  // whose permit named another identity than its setpoint, whatever permit that write carried.
  // hal_refusals_foreign: kIdentityMismatch on a write whose own permit named another identity.
  // Both only grow, so a status the I/O thread replaced cannot hide one.
  std::uint64_t hal_sends_after_foreign{0};
  std::uint64_t hal_refusals_foreign{0};
  // Accepted evaluation records whose verdict is on no known write: no write since the last record
  // has its seq, two such writes carried different permits, or the ordinals restarted (a HAL
  // reactivation loses the verdicts before it).
  std::uint64_t hal_evals_unattributed{0};
  std::uint32_t point_index{0};
  std::uint32_t hal_faults{0};
  std::uint16_t origin{0};
  std::uint16_t last_reject{0};
  OutputState output_state{OutputState::kIdle};
  std::uint8_t hal_verdict{0};
  std::uint8_t hal_arm_state{0};
  bool goal_reached{false};
  std::array<std::uint8_t, kJoints> hal_stop{};
  // The last update accepted a sealed evaluation record newer than the one before (v5 D14), so
  // hal_verdict is that update's.
  bool hal_eval_ok{false};
  // One reserved byte (0) follows on the wire, so the payload is a multiple of 8 bytes.
  bool operator==(const Status&) const = default;
};

// Fixed payload sizes in bytes.
inline constexpr std::size_t kHelloPayload = 0;
inline constexpr std::size_t kArmPayload = 40;
inline constexpr std::size_t kPermitPayload = 32;
inline constexpr std::size_t kRevokePayload = 0;
inline constexpr std::size_t kTrajectoryPayload = 72 + kMaxPoints * kJoints * 8;
inline constexpr std::size_t kStatusPayload = 296;
inline constexpr std::size_t kMaxDatagram = kHeaderSize + kTrajectoryPayload;

}  // namespace manager_ipc
