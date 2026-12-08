// SPDX-License-Identifier: Apache-2.0
#include "hal_contract/transaction.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <limits>
#include <tuple>

#include "runtime_core/permit.hpp"

namespace hal_contract {

namespace rc = runtime_core;

namespace {

constexpr std::array<std::uint32_t, 256> make_table() {
  std::array<std::uint32_t, 256> table{};
  for (std::uint32_t n = 0; n < 256; ++n) {
    std::uint32_t c = n;
    for (int k = 0; k < 8; ++k) c = (c & 1U) != 0U ? 0xEDB8'8320U ^ (c >> 1U) : c >> 1U;
    table.at(n) = c;
  }
  return table;
}

constexpr std::array<std::uint32_t, 256> kTable = make_table();

// Fills a fixed buffer in the documented order.
class Packer {
 public:
  void u64(std::uint64_t v) {
    for (int k = 0; k < 8; ++k) bytes_.at(n_++) = static_cast<std::uint8_t>(v >> (8 * k));
  }
  void u8(std::uint8_t v) { bytes_.at(n_++) = v; }
  void id(const AuthorityId& a) {
    u64(a.manager.value);
    u64(a.session.value);
    u64(a.generation.value);
  }
  std::span<const std::uint8_t> bytes() const { return {bytes_.data(), n_}; }

 private:
  std::array<std::uint8_t, std::max(kTransactionBytes, kFeedbackBytes)> bytes_{};
  std::size_t n_{0};
};

rc::MonoTime to_time(std::uint64_t ns) {
  return rc::MonoTime{ns > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())
                          ? 0
                          : static_cast<std::int64_t>(ns)};
}

}  // namespace

std::uint32_t crc32(std::span<const std::uint8_t> bytes) {
  std::uint32_t c = 0xFFFF'FFFFU;
  for (const std::uint8_t b : bytes) c = kTable.at((c ^ b) & 0xFFU) ^ (c >> 8U);
  return c ^ 0xFFFF'FFFFU;
}

std::uint32_t transaction_digest(const CommandTransaction& t) {
  Packer p;
  p.id(t.arm.id);
  p.u64(t.arm.hold_until_ns);
  p.u64(t.arm.request_id);
  p.id(t.permit.id);
  p.u64(t.permit.expires_ns);
  p.u8(t.permit.present);
  p.id(t.setpoint.id);
  p.u64(t.setpoint.snapshot.source_seq);
  for (const double q : t.setpoint.snapshot.position) p.u64(std::bit_cast<std::uint64_t>(q));
  return crc32(p.bytes());
}

bool is_inert(const CommandTransaction& t) {
  const auto zero = [](const AuthorityId& a) {
    return a.manager.value == 0 && a.session.value == 0 && a.generation.value == 0;
  };
  return zero(t.arm.id) && t.arm.hold_until_ns == 0 && t.arm.request_id == 0 && zero(t.permit.id) &&
         t.permit.expires_ns == 0 && t.permit.present == 0 && zero(t.setpoint.id) &&
         t.setpoint.snapshot.source_seq == 0;
}

HalVerdict apply_transaction(Hal& hal, const CommandTransaction& t, std::uint32_t digest,
                             std::uint64_t& last_request_id, rc::MonoTime now) {
  // (1) Nothing of a torn transaction is acted on: no arm, no permit, no setpoint.
  const bool inert = digest == 0 && is_inert(t);
  if (!inert && digest != transaction_digest(t)) return hal.refuse(HalVerdict::kTornSnapshot);
  // (2) A new non-zero request id posts one arm op, never waited for.
  if (t.arm.request_id != 0 && t.arm.request_id != last_request_id) {
    last_request_id = t.arm.request_id;
    std::ignore =
        hal.arm(ArmRequest{t.arm.id, to_time(t.arm.hold_until_ns), t.arm.request_id}, now);
  }
  // (3) The permit, only when present is exactly kPresent.
  const bool has_permit = t.permit.present == kPresent;
  const rc::MotionPermit permit{t.permit.id.manager, t.permit.id.session, t.permit.id.generation,
                                to_time(t.permit.expires_ns)};
  // (4) The write; the snapshot's generation is not an interface and comes from setpoint.id.
  HalSetpoint setpoint = t.setpoint;
  setpoint.snapshot.generation = setpoint.id.generation;
  HalVerdict v = hal.write(has_permit ? &permit : nullptr, setpoint, now);
  if (!has_permit && v != HalVerdict::kInhibited) v = HalVerdict::kNoPermit;
  return v;
}

std::uint32_t evaluation_digest(std::uint64_t ordinal, std::uint64_t seq, std::uint64_t ns,
                                std::uint8_t verdict) {
  std::array<std::uint8_t, 25> bytes{};
  std::size_t n = 0;
  for (const std::uint64_t v : {ordinal, seq, ns}) {
    for (int k = 0; k < 8; ++k) bytes.at(n++) = static_cast<std::uint8_t>(v >> (8 * k));
  }
  bytes.at(n) = verdict;
  return crc32(bytes);
}

std::uint32_t feedback_digest(const FeedbackSample& f) {
  Packer p;
  for (const double q : f.position) p.u64(std::bit_cast<std::uint64_t>(q));
  p.u8(f.arm_state);
  p.u64(f.armed_request_id);
  p.u64(f.applied_seq);
  p.u64(f.sampled_at_ns);
  return crc32(p.bytes());
}

}  // namespace hal_contract
