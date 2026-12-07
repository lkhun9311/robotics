// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "hal_contract/hal.hpp"
#include "hal_contract/records.hpp"
#include "runtime_core/time.hpp"

// The sealed command transaction (v5 D14) and the evaluation record's checksum.
//
// ros2_control hands the controller's command interfaces to the hardware one handle at a time,
// each behind its own try-lock, so one write() can read some halves of an update and some of the
// update before it (a torn snapshot).
// The controller therefore writes every command interface and then `seal/digest` last, computed
// over the values it intended; the hardware recomputes the digest over the values it read and
// acts on nothing unless the two agree.
//
// DIGEST LAYOUT (transaction_digest): CRC-32/ISO-HDLC over 153 bytes, every value little-endian,
// in this order:
//   arm.id.manager, arm.id.session, arm.id.generation, arm.hold_until_ns, arm.request_id,
//   permit.id.manager, permit.id.session, permit.id.generation, permit.expires_ns   (u64 each)
//   permit.present                                                                  (u8)
//   setpoint.id.manager, setpoint.id.session, setpoint.id.generation,
//   setpoint.snapshot.source_seq                                                    (u64 each)
//   setpoint.snapshot.position[0..5]                     (u64 each, the IEEE-754 bit pattern)
// setpoint.snapshot.generation is not an interface (the hardware sets it from setpoint.id) and is
// not covered.
//
// EVALUATION DIGEST (evaluation_digest): CRC-32/ISO-HDLC over ordinal, seq, ns (u64 each,
// little-endian) and verdict (u8), 25 bytes in that order.
//
// FEEDBACK DIGEST (feedback_digest): the hardware's state interfaces are written the same way, one
// handle at a time behind its own try-lock, so a write the hardware could not make leaves the
// previous sample's value, and a read the controller could not make has no value.
// The hardware therefore writes hal/feedback_digest last, over the values of one feedback sample it
// intended; the controller takes that sample only when it read every value of it and the digest
// over the values it read agrees.
// CRC-32/ISO-HDLC over 73 bytes, every value little-endian, in this order:
//   position[0..5]                                       (u64 each, the IEEE-754 bit pattern)
//   arm_state                                                                       (u8)
//   armed_request_id, applied_seq, sampled_at_ns                                    (u64 each)
namespace hal_contract {

struct ArmFields {
  AuthorityId id{};
  std::uint64_t hold_until_ns{0};
  std::uint64_t request_id{0};
};

struct PermitFields {
  AuthorityId id{};
  std::uint64_t expires_ns{0};
  std::uint8_t present{0};  // kPresent gives the permit; any other value is no permit
};

// The raw values of every command interface the controller writes in one update.
struct CommandTransaction {
  ArmFields arm{};
  PermitFields permit{};
  HalSetpoint setpoint{};
};

// permit.present must equal exactly this; any other value is no permit.
inline constexpr std::uint8_t kPresent = 1;

inline constexpr std::size_t kTransactionBytes = 153;

// CRC-32/ISO-HDLC (reflected 0x04C11DB7, init and xorout 0xFFFFFFFF): "123456789" -> 0xCBF43926.
std::uint32_t crc32(std::span<const std::uint8_t> bytes);

std::uint32_t transaction_digest(const CommandTransaction& transaction);

// Every integer interface is 0 (the positions are not looked at: a URDF may leave them NaN).
// With digest 0 this is the inert transaction of handles nobody has written yet.
bool is_inert(const CommandTransaction& transaction);

// The one path from a command transaction to the Hal (ArmSystem::write and the B-path simulator).
//   (1) digest differs from transaction_digest and the transaction is not the inert one with
//       digest 0: Hal::refuse(kTornSnapshot); no arm is posted and the permit is not read.
//   (2) a non-zero arm.request_id different from last_request_id posts the arm (never waited for)
//       and becomes last_request_id.
//   (3) permit.present == kPresent supplies the permit.
//   (4) Hal::write; without a permit the verdict reads kNoPermit unless it is kInhibited (the Hal
//       itself answers kNotArmed or kHardwareNotActive first; the operator-facing reason is the
//       missing permit).
// A 64-bit time past the int64 range is no instant of CLOCK_MONOTONIC and reads as 0 (long past).
// Does not allocate once the Hal is active.
HalVerdict apply_transaction(Hal& hal, const CommandTransaction& transaction, std::uint32_t digest,
                             std::uint64_t& last_request_id, runtime_core::MonoTime now);

std::uint32_t evaluation_digest(std::uint64_t ordinal, std::uint64_t seq, std::uint64_t ns,
                                std::uint8_t verdict);

// The values of one feedback sample as the hal state interfaces carry them.
struct FeedbackSample {
  Joints position{};
  std::uint8_t arm_state{0};  // arm_hw::ArmCode
  std::uint64_t armed_request_id{0};
  std::uint64_t applied_seq{0};
  std::uint64_t sampled_at_ns{0};
};

inline constexpr std::size_t kFeedbackBytes = 73;

std::uint32_t feedback_digest(const FeedbackSample& sample);

}  // namespace hal_contract
