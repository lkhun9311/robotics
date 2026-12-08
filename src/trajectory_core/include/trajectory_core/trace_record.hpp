// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstdint>
#include <variant>

#include "manager_ipc/messages.hpp"

// The controller trace's records (v5 D16 as E3d-1 states them), fixed-size so they pass through
// SpscRing<TraceRecord, kTraceSlots> without allocation.
// The ROS shell serialises them to JSON lines and writes `exit` itself.
namespace trajectory_core {

inline constexpr std::size_t kJoints = manager_ipc::kJoints;

// Why an Arm, Permit, Revoke, Hello or Trajectory changed nothing (D7, D11).
// 0 is no rejection (Status.last_reject before the first one).
enum class RejectReason : std::uint16_t {
  kReplay = 1,
  kIdentityMismatch,
  kNotAdopted,
  kAcceptDeadlinePassed,
  kWrongPeriod,
  kEmpty,
  kNonFinite,
  kPositionLimit,
  kDiscontinuity,
  kVelocityLimit,
  kAccelerationLimit,
  kEndLimitTooSoon,
  kBusy,
};

const char* to_string(RejectReason reason);

// One per update().
// hal_eval_ordinal, hal_eval_seq, hal_eval_ns and hal_verdict are the last evaluation record
// accepted (v5 D14); hal_eval_ok says whether this update accepted one.
struct CycleRecord {
  // Fields are ordered by size so the record, copied into a 1024-slot ring, carries no padding.
  std::int64_t t_ns{0};
  std::uint64_t ordinal{0};  // +1 per update since construction
  std::uint64_t epoch{0};    // the epoch observed when the update ran
  std::uint64_t seq{0};
  std::uint64_t manager{0};
  std::uint64_t session{0};
  std::uint64_t generation{0};
  std::uint64_t trajectory_id{0};
  std::uint64_t permit_manager{0};
  std::uint64_t permit_session{0};
  std::uint64_t permit_generation{0};
  std::int64_t permit_expires_ns{0};
  std::uint64_t forwarded_request_id{0};
  std::uint64_t hal_eval_ordinal{0};
  std::uint64_t hal_eval_seq{0};
  std::uint64_t hal_eval_ns{0};
  std::uint64_t hal_eval_gaps{0};  // as Status.hal_eval_gaps
  std::uint64_t hal_applied_seq{0};
  std::int64_t hal_sampled_ns{0};
  std::array<double, kJoints> positions{};
  std::array<std::int64_t, kJoints> measured_urad{};
  std::uint32_t point_index{0};
  bool written{false};     // false only when the core produced no transaction
  bool suppressed{false};  // the update repeated the previous transaction for spacing (D12)
  manager_ipc::OutputState output_state{manager_ipc::OutputState::kIdle};
  std::uint8_t permit_present{0};
  bool hal_eval_ok{false};
  std::uint8_t hal_verdict{0};
  std::uint8_t hal_arm_state{0};
  // A command interface write of this update failed (v5 D16).
  // The core leaves it false; the ROS shell, which writes the interfaces, sets it.
  bool torn{false};
};

enum class LinkEvent : std::uint8_t { kUp, kDown, kRefused };

// Why the link went down or a connection was refused; the shell knows, the core does not.
enum class LinkReason : std::uint8_t {
  kNone,
  kPeerClosed,
  kNoHello,
  kSeqGap,
  kRepeat,
  kForeignManager,
  kForeignLinkSession,
  kRxRingFull,
  kIoError,
  kRefuseBusy,
  kRefuseUid,
  kReplay,  // the Hello's manager instance was not above every instance seen before (D7)
};

// old_epoch is the epoch before the change, new_epoch the one LinkOwner moved to (D6).
struct LinkRecord {
  LinkEvent event{LinkEvent::kUp};
  LinkReason reason{LinkReason::kNone};
  std::uint64_t old_epoch{0};
  std::uint64_t new_epoch{0};
};

// An attempt is named by link_session and msg_seq, so a rejected replay never touches the original
// admission's record (R3-5).
// manager, session and generation are the request's own identity (R5-2).
struct AdmitRecord {
  std::uint64_t trajectory_id{0};
  std::uint64_t manager{0};
  std::uint64_t session{0};
  std::uint64_t generation{0};
  std::uint64_t link_session{0};
  std::uint64_t msg_seq{0};
};

struct RejectRecord {
  RejectReason reason{RejectReason::kReplay};
  std::uint64_t trajectory_id{0};  // 0 for a message that is not a Trajectory
  std::uint64_t manager{0};
  std::uint64_t session{0};
  std::uint64_t generation{0};
  std::uint64_t link_session{0};
  std::uint64_t msg_seq{0};
};

// The hold target frozen once the HAL reports the forwarded arm complete (D9), traced once.
struct HoldFreezeRecord {
  std::uint64_t generation{0};
  std::array<std::int64_t, kJoints> measured_urad{};
  std::int64_t hal_sampled_ns{0};
};

enum class LifecycleEvent : std::uint8_t { kActivate, kDeactivate };

struct LifecycleRecord {
  LifecycleEvent event{LifecycleEvent::kActivate};
};

using TraceRecord = std::variant<CycleRecord, LinkRecord, AdmitRecord, RejectRecord,
                                 HoldFreezeRecord, LifecycleRecord>;

// A position in micro-radians, rounded to nearest; a non-finite position reads as INT64_MIN.
std::int64_t to_urad(double position);

}  // namespace trajectory_core
