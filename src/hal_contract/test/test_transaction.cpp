// SPDX-License-Identifier: Apache-2.0
// The sealed command transaction (v5 D14): the digest, and apply_transaction's order of checks
// against a spy backend that records every arm and submit.
#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string_view>
#include <vector>

#include "hal_contract/backend.hpp"
#include "hal_contract/hal.hpp"
#include "hal_contract/records.hpp"
#include "hal_contract/transaction.hpp"
#include "runtime_core/capability.hpp"

namespace {

namespace hc = hal_contract;
namespace rc = runtime_core;
using V = hc::HalVerdict;
using rc::milliseconds;

struct Log {
  int arm_calls{0};
  std::vector<hc::ArmRequest> arms;
  std::vector<hc::ApprovedCommand> submits;
  hc::Feedback feedback{};
  bool inhibited{false};
};

// Ops succeed when posted, so an arm completes inside Hal::arm.
class Spy final : public hc::Backend {
 public:
  explicit Spy(Log* log) : log_(log) {}
  void configure(const hc::OpTicket& t, rc::MonoTime /*now*/) override { done(t); }
  rc::DeviceCapabilities capabilities() const override { return rc::virtual_canopen_profile(); }
  void activate(const hc::OpTicket& t, rc::MonoTime /*now*/) override { done(t); }
  void arm(const hc::OpTicket& t, const hc::ArmRequest& r, rc::MonoTime /*now*/) override {
    ++log_->arm_calls;
    log_->arms.push_back(r);
    done(t);
  }
  void submit(const hc::ApprovedCommand& c, rc::MonoTime /*now*/) override {
    log_->submits.push_back(c);
  }
  hc::Feedback poll(rc::MonoTime /*now*/) override { return log_->feedback; }
  void deactivate(const hc::OpTicket& t, rc::MonoTime /*now*/) override { done(t); }
  void on_error_nonblocking() override { log_->inhibited = true; }
  hc::OpState op_state(std::uint64_t id) const override {
    return id < ops_.size() ? ops_.at(id) : hc::OpState::kUnknown;
  }
  std::optional<hc::OpResult> wait(std::uint64_t id, rc::Duration /*timeout*/) override {
    return hc::OpResult{op_state(id) == hc::OpState::kSucceeded, {}, {}};
  }
  bool inhibited() const override { return log_->inhibited; }
  bool can_apply(rc::MonoTime valid_until, rc::MonoTime now) const override {
    return valid_until > now;
  }

 private:
  void done(const hc::OpTicket& t) {
    if (t.op_id < ops_.size()) ops_.at(t.op_id) = hc::OpState::kSucceeded;
  }
  Log* log_;
  std::array<hc::OpState, 64> ops_ = [] {
    std::array<hc::OpState, 64> a{};
    a.fill(hc::OpState::kUnknown);
    return a;
  }();
};

constexpr rc::MonoTime kT0{1'000'000'000};
const hc::AuthorityId kId{rc::ManagerInstance{1}, rc::SessionId{1}, rc::Generation{1}};
constexpr std::uint64_t kArmedRequest = 7;

rc::JointLimits<hc::kJoints> limits() {
  rc::JointLimits<hc::kJoints> l{};
  l.pos_min.fill(-3.0);
  l.pos_max.fill(3.0);
  l.vel_max.fill(1.0);
  l.acc_max.fill(100.0);
  return l;
}

struct Rig {
  Log log;
  hc::Hal hal;
  rc::MonoTime now{kT0};
  std::uint64_t last_request_id{0};

  Rig()
      : hal(std::make_unique<Spy>(&log), rc::Requirements{},
            rc::GuardConfig{milliseconds(10), milliseconds(20)}, limits()) {}

  // configure, activate, one fresh read; not armed.
  void activate() {
    ASSERT_EQ(hal.op_state(hal.configure(now)), hc::OpState::kSucceeded);
    ASSERT_EQ(hal.op_state(hal.activate(now)), hc::OpState::kSucceeded);
    fresh_read();
  }
  // activate, then arm kId with request kArmedRequest through a sealed transaction.
  void bring_up() {
    activate();
    hc::CommandTransaction t = sealed_tx(0, 0.0);
    t.permit.present = 0;
    ASSERT_EQ(apply(t), V::kNoPermit);
    ASSERT_EQ(hal.arm_state(), hc::ArmState::kArmed);
    ASSERT_EQ(last_request_id, kArmedRequest);
    log.arms.clear();
    log.arm_calls = 0;
  }
  void fresh_read() {
    log.feedback.sampled_at = now;
    (void)hal.read(now);
  }
  void tick() {
    now = now + milliseconds(10);
    fresh_read();
  }
  // A transaction under kId: arm request kArmedRequest, a permit open 200 ms, setpoint seq at q.
  hc::CommandTransaction sealed_tx(std::uint64_t seq, double q) const {
    hc::CommandTransaction t{};
    t.arm.id = kId;
    t.arm.hold_until_ns = static_cast<std::uint64_t>((now + milliseconds(500)).ns);
    t.arm.request_id = kArmedRequest;
    t.permit.id = kId;
    t.permit.expires_ns = static_cast<std::uint64_t>((now + milliseconds(200)).ns);
    t.permit.present = hc::kPresent;
    t.setpoint.id = kId;
    t.setpoint.snapshot.generation = kId.generation;
    t.setpoint.snapshot.source_seq = seq;
    t.setpoint.snapshot.position.fill(q);
    return t;
  }
  V apply(const hc::CommandTransaction& t) {
    return hc::apply_transaction(hal, t, hc::transaction_digest(t), last_request_id, now);
  }
  V apply(const hc::CommandTransaction& t, std::uint32_t digest) {
    return hc::apply_transaction(hal, t, digest, last_request_id, now);
  }
};

// The documented layout, packed by hand.
std::vector<std::uint8_t> packed(const hc::CommandTransaction& t) {
  std::vector<std::uint8_t> out;
  const auto u64 = [&](std::uint64_t v) {
    for (int k = 0; k < 8; ++k) out.push_back(static_cast<std::uint8_t>(v >> (8 * k)));
  };
  const auto id = [&](const hc::AuthorityId& a) {
    u64(a.manager.value);
    u64(a.session.value);
    u64(a.generation.value);
  };
  id(t.arm.id);
  u64(t.arm.hold_until_ns);
  u64(t.arm.request_id);
  id(t.permit.id);
  u64(t.permit.expires_ns);
  out.push_back(t.permit.present);
  id(t.setpoint.id);
  u64(t.setpoint.snapshot.source_seq);
  for (const double q : t.setpoint.snapshot.position) u64(std::bit_cast<std::uint64_t>(q));
  return out;
}

}  // namespace

TEST(Transaction, Crc32CheckValue) {
  constexpr std::string_view kCheck = "123456789";
  std::array<std::uint8_t, kCheck.size()> bytes{};
  std::memcpy(bytes.data(), kCheck.data(), kCheck.size());
  EXPECT_EQ(hc::crc32(bytes), 0xCBF43926U);
  EXPECT_EQ(hc::crc32({}), 0x00000000U);
  // evaluation_digest is the same CRC over its documented 25 bytes.
  std::vector<std::uint8_t> e;
  for (const std::uint64_t v : {std::uint64_t{5}, std::uint64_t{8}, std::uint64_t{1'000'000}}) {
    for (int k = 0; k < 8; ++k) e.push_back(static_cast<std::uint8_t>(v >> (8 * k)));
  }
  e.push_back(19);
  EXPECT_EQ(hc::evaluation_digest(5, 8, 1'000'000, 19), hc::crc32(e));
}

// feedback_digest is the CRC over its documented 73 bytes, and every value of the sample changes
// it.
TEST(Transaction, FeedbackDigestLayoutAndEveryValue) {
  hc::FeedbackSample base{};
  base.position = {0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
  base.arm_state = 2;
  base.armed_request_id = 0x1'0000'0007ULL;
  base.applied_seq = 0x2'0000'0009ULL;
  base.sampled_at_ns = 0x3'FFFF'FFF0ULL;
  std::vector<std::uint8_t> bytes;
  const auto u64 = [&](std::uint64_t v) {
    for (int k = 0; k < 8; ++k) bytes.push_back(static_cast<std::uint8_t>(v >> (8 * k)));
  };
  for (const double q : base.position) u64(std::bit_cast<std::uint64_t>(q));
  bytes.push_back(base.arm_state);
  u64(base.armed_request_id);
  u64(base.applied_seq);
  u64(base.sampled_at_ns);
  ASSERT_EQ(bytes.size(), hc::kFeedbackBytes);
  EXPECT_EQ(hc::feedback_digest(base), hc::crc32(bytes)) << "the layout is not the documented one";
  using Edit = std::function<void(hc::FeedbackSample&)>;
  std::vector<std::pair<const char*, Edit>> edits{
      {"arm_state", [](hc::FeedbackSample& f) { f.arm_state ^= 1U; }},
      {"armed_request_id lo", [](hc::FeedbackSample& f) { f.armed_request_id ^= 1ULL; }},
      {"armed_request_id hi", [](hc::FeedbackSample& f) { f.armed_request_id ^= 1ULL << 63U; }},
      {"applied_seq lo", [](hc::FeedbackSample& f) { f.applied_seq ^= 1ULL; }},
      {"applied_seq hi", [](hc::FeedbackSample& f) { f.applied_seq ^= 1ULL << 32U; }},
      {"sampled_at lo", [](hc::FeedbackSample& f) { f.sampled_at_ns ^= 1ULL; }},
      {"sampled_at hi", [](hc::FeedbackSample& f) { f.sampled_at_ns ^= 1ULL << 32U; }}};
  for (std::size_t j = 0; j < hc::kJoints; ++j) {
    edits.emplace_back("position",
                       [j](hc::FeedbackSample& f) { f.position.at(j) = -f.position.at(j); });
  }
  for (const auto& [name, edit] : edits) {
    hc::FeedbackSample changed = base;
    edit(changed);
    EXPECT_NE(hc::feedback_digest(changed), hc::feedback_digest(base)) << name;
  }
}

TEST(Transaction, EveryInterfaceChangesDigest) {
  Rig r;
  const hc::CommandTransaction base = r.sealed_tx(42, 0.25);
  const std::vector<std::uint8_t> bytes = packed(base);
  ASSERT_EQ(bytes.size(), hc::kTransactionBytes);
  EXPECT_EQ(hc::transaction_digest(base), hc::crc32(bytes))
      << "the layout is not the documented one";
  // Each command interface alone, changed in its lowest bit, its highest bit, or its sign.
  using Edit = std::function<void(hc::CommandTransaction&)>;
  std::vector<std::pair<const char*, Edit>> edits{
      {"arm/manager", [](auto& t) { t.arm.id.manager.value ^= 1U; }},
      {"arm/session", [](auto& t) { t.arm.id.session.value ^= 1U; }},
      {"arm/generation", [](auto& t) { t.arm.id.generation.value ^= 1U; }},
      {"arm/hold_until_ns", [](auto& t) { t.arm.hold_until_ns ^= 1ULL << 63U; }},
      {"arm/request_id", [](auto& t) { t.arm.request_id ^= 1U; }},
      {"permit/manager", [](auto& t) { t.permit.id.manager.value ^= 1ULL << 32U; }},
      {"permit/session", [](auto& t) { t.permit.id.session.value ^= 1U; }},
      {"permit/generation", [](auto& t) { t.permit.id.generation.value ^= 1U; }},
      {"permit/expires_ns", [](auto& t) { t.permit.expires_ns ^= 1ULL << 32U; }},
      {"permit/present", [](auto& t) { t.permit.present = 0; }},
      {"setpoint/manager", [](auto& t) { t.setpoint.id.manager.value ^= 1U; }},
      {"setpoint/session", [](auto& t) { t.setpoint.id.session.value ^= 1U; }},
      {"setpoint/generation", [](auto& t) { t.setpoint.id.generation.value ^= 1U; }},
      {"setpoint/seq", [](auto& t) { t.setpoint.snapshot.source_seq ^= 1U; }},
  };
  for (std::size_t j = 0; j < hc::kJoints; ++j) {
    edits.emplace_back("joint position",
                       [j](auto& t) { t.setpoint.snapshot.position.at(j) = -0.25; });
  }
  const std::uint32_t d0 = hc::transaction_digest(base);
  for (const auto& [name, edit] : edits) {
    hc::CommandTransaction t = base;
    edit(t);
    EXPECT_NE(hc::transaction_digest(t), d0) << name;
  }
  // Positions count as bit patterns: -0.0 and 0.0 differ.
  hc::CommandTransaction zero = r.sealed_tx(42, 0.0);
  hc::CommandTransaction negative_zero = zero;
  negative_zero.setpoint.snapshot.position.at(3) = -0.0;
  EXPECT_NE(hc::transaction_digest(zero), hc::transaction_digest(negative_zero));
}

TEST(Transaction, TornRefusedBeforeSideEffects) {
  Rig r;
  r.bring_up();
  // A send at 0.9 rad/s leaves the guard a reference.
  ASSERT_EQ(r.apply(r.sealed_tx(1, 0.009)), V::kSend);
  ASSERT_EQ(r.log.submits.size(), 1U);
  r.tick();
  // A new arm request and a permit, sealed over other values.
  hc::CommandTransaction torn = r.sealed_tx(2, 0.007);
  torn.arm.request_id = 10;
  const std::uint32_t wrong = hc::transaction_digest(torn) ^ 0x1U;
  EXPECT_EQ(r.apply(torn, wrong), V::kTornSnapshot);
  EXPECT_EQ(static_cast<int>(V::kTornSnapshot), 19);
  EXPECT_EQ(r.log.arm_calls, 0) << "a torn transaction posted its arm";
  EXPECT_EQ(r.last_request_id, kArmedRequest) << "a torn arm request was remembered";
  EXPECT_EQ(r.log.submits.size(), 1U) << "a torn transaction submitted";
  EXPECT_EQ(r.hal.arm_state(), hc::ArmState::kArmed);
  // The refusal reset the guard's reference: 0.7 rad/s is measured against the feedback at rest.
  // Against the previous send (0.9 rad/s) it would be -110 rad/s^2, past the 100 rad/s^2 limit.
  EXPECT_EQ(r.apply(r.sealed_tx(2, 0.007)), V::kSend);
}

TEST(Transaction, InertAllZeroIsNoPermit) {
  Rig r;
  r.bring_up();
  const hc::CommandTransaction zero{};
  ASSERT_TRUE(hc::is_inert(zero));
  EXPECT_EQ(r.apply(zero, 0), V::kNoPermit);
  // Sealed properly it is the same transaction.
  EXPECT_EQ(r.apply(zero), V::kNoPermit);
  EXPECT_EQ(r.log.arm_calls, 0);
  EXPECT_TRUE(r.log.submits.empty());
  // Positions are not part of the inert check (a URDF may leave them NaN).
  hc::CommandTransaction nan_positions{};
  nan_positions.setpoint.snapshot.position.fill(std::numeric_limits<double>::quiet_NaN());
  EXPECT_TRUE(hc::is_inert(nan_positions));
  EXPECT_EQ(r.apply(nan_positions, 0), V::kNoPermit);
  // Any non-zero integer interface with digest 0 is torn.
  hc::CommandTransaction one{};
  one.setpoint.snapshot.source_seq = 1;
  EXPECT_FALSE(hc::is_inert(one));
  ASSERT_NE(hc::transaction_digest(one), 0U);
  EXPECT_EQ(r.apply(one, 0), V::kTornSnapshot);
  // Without an active Hal the inert transaction still reads as no permit.
  Rig idle;
  EXPECT_EQ(idle.apply(zero, 0), V::kNoPermit);
}

TEST(Transaction, SealedPostsArmThenWrites) {
  Rig r;
  r.activate();
  // One sealed transaction arms and moves: the arm must be in place before the write.
  hc::CommandTransaction t = r.sealed_tx(1, 0.005);
  t.arm.request_id = 9;
  EXPECT_EQ(r.apply(t), V::kSend);
  ASSERT_EQ(r.log.arm_calls, 1);
  EXPECT_EQ(r.log.arms.at(0).request_id, 9U);
  EXPECT_EQ(r.log.arms.at(0).id, kId);
  EXPECT_EQ(r.log.arms.at(0).hold_until.ns, static_cast<std::int64_t>(t.arm.hold_until_ns));
  EXPECT_EQ(r.last_request_id, 9U);
  ASSERT_EQ(r.log.submits.size(), 1U);
  EXPECT_EQ(r.log.submits.at(0).source_seq, 1U);
  ASSERT_TRUE(r.hal.last_valid_until().has_value());
  EXPECT_EQ(*r.hal.last_valid_until(), r.log.submits.at(0).valid_until);
  // The same request id again posts nothing; request id 0 posts nothing.
  r.tick();
  hc::CommandTransaction again = r.sealed_tx(2, 0.005);
  again.arm.request_id = 9;
  EXPECT_EQ(r.apply(again), V::kSend);
  hc::CommandTransaction none = r.sealed_tx(3, 0.005);
  none.arm.request_id = 0;
  r.tick();
  EXPECT_EQ(r.apply(none), V::kSend);
  EXPECT_EQ(r.log.arm_calls, 1);
  // present != kPresent is no permit, whatever the permit fields say.
  r.tick();
  hc::CommandTransaction absent = r.sealed_tx(4, 0.005);
  absent.arm.request_id = 9;
  absent.permit.present = 2;
  EXPECT_EQ(r.apply(absent), V::kNoPermit);
  EXPECT_EQ(r.log.submits.size(), 3U);
  // A hold_until past the int64 range is no instant: the arm is refused before the backend, and
  // the adopted identity keeps sending.
  hc::CommandTransaction far = r.sealed_tx(5, 0.005);
  far.arm.request_id = 11;
  far.arm.hold_until_ns = 0x8000'0000'0000'0000ULL;
  ASSERT_EQ(r.log.arm_calls, 1);
  EXPECT_EQ(r.apply(far), V::kSend);
  EXPECT_EQ(r.log.arm_calls, 1) << "an arm outside the hold window reached the backend";
  EXPECT_EQ(r.last_request_id, 11U);
}

TEST(Transaction, InhibitWinsOverTorn) {
  Rig r;
  r.bring_up();
  r.log.inhibited = true;
  hc::CommandTransaction torn = r.sealed_tx(1, 0.005);
  torn.arm.request_id = 12;
  EXPECT_EQ(r.apply(torn, hc::transaction_digest(torn) + 1U), V::kInhibited);
  EXPECT_EQ(r.log.arm_calls, 0);
  EXPECT_TRUE(r.log.submits.empty());
  // Hal::refuse itself answers kInhibited while inhibited, and the verdict asked for otherwise.
  EXPECT_EQ(r.hal.refuse(V::kTornSnapshot), V::kInhibited);
  r.log.inhibited = false;
  EXPECT_EQ(r.hal.refuse(V::kTornSnapshot), V::kTornSnapshot);
  EXPECT_STREQ(hc::to_string(V::kTornSnapshot), "TORN_SNAPSHOT");
}
