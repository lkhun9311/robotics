// SPDX-License-Identifier: Apache-2.0
// ControllerCore against a fake HAL view: adoption, admission, spacing, relay and the seal.
#include <gtest/gtest.h>

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "core_rig.hpp"
#include "hal_contract/transaction.hpp"

namespace trajectory_core::testing {
namespace {

const hc::AuthorityId kG1 = authority(100, 1, 1);
const hc::AuthorityId kG2 = authority(100, 2, 2);

std::uint64_t bits(std::int64_t v) { return std::bit_cast<std::uint64_t>(v); }

// A rig holding kG1 at kStart, the hold written fresh at 0 ms, a permit open to 40 ms.
// auto_eval false: the test writes the evaluation records itself.
struct Holding {
  CoreRig rig;
  Output hold;
  explicit Holding(bool auto_eval = true) {
    rig.auto_eval_ = auto_eval;
    rig.arm_and_hold(kG1, 1, at_ms(-20));
    rig.permit(kG1, at_ms(40).ns, at_ms(0));
    hold = rig.update(at_ms(0));
  }
};

// The reason of the last reject record, or 0 when there is none.
std::uint16_t last_reason(const CoreRig& rig) {
  const auto r = rig.records<RejectRecord>();
  return r.empty() ? 0 : static_cast<std::uint16_t>(r.back().reason);
}

std::uint16_t code(RejectReason r) { return static_cast<std::uint16_t>(r); }

TEST(Core, ConfigValidated) {
  EXPECT_NO_THROW(ControllerCore{test_config()});
  auto broken = [](auto edit) {
    CoreConfig c = test_config();
    edit(c);
    return c;
  };
  EXPECT_THROW(ControllerCore{CoreConfig{}}, std::invalid_argument);  // min == max == 0
  EXPECT_THROW(ControllerCore{broken([](CoreConfig& c) { c.position_min[3] = 3.0; })},
               std::invalid_argument);
  EXPECT_THROW(ControllerCore{broken([](CoreConfig& c) {
                 c.position_max[1] = std::numeric_limits<double>::infinity();
               })},
               std::invalid_argument);
  EXPECT_THROW(ControllerCore{broken([](CoreConfig& c) { c.position_min[0] = std::nan(""); })},
               std::invalid_argument);
  EXPECT_THROW(ControllerCore{broken([](CoreConfig& c) { c.v_max = std::nan(""); })},
               std::invalid_argument);
  EXPECT_THROW(ControllerCore{broken([](CoreConfig& c) { c.a_max = 0.0; })}, std::invalid_argument);
  EXPECT_THROW(ControllerCore{broken([](CoreConfig& c) { c.period = rc::Duration{0}; })},
               std::invalid_argument);
  EXPECT_THROW(ControllerCore{broken([](CoreConfig& c) { c.goal_samples = 0; })},
               std::invalid_argument);
  EXPECT_THROW(ControllerCore{broken([](CoreConfig& c) { c.continuity_tol = -1e-3; })},
               std::invalid_argument);
}

TEST(Core, IdleWritesNothing) {
  CoreRig rig;
  rig.permit(kG1, at_ms(40).ns, at_ms(0));
  for (int k = 0; k < 20; ++k) {
    const Output o = rig.update(at_ms(10 * k));
    EXPECT_FALSE(o.tx.has_value()) << "update " << k;
    EXPECT_FALSE(rig.core().cycle_record().written);
    EXPECT_EQ(rig.core().cycle_record().ordinal, static_cast<std::uint64_t>(k + 1));
    EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kIdle);
  }
}

TEST(Core, ArmAdoptsInSameUpdate) {
  CoreRig rig;
  const std::int64_t hold_until = at_ms(900).ns;
  rig.arm(kG1, 5, at_ms(0), hold_until);
  const Output o = rig.update(at_ms(0));
  const SealedTransaction& s = tx_of(o);
  EXPECT_EQ(s.tx.setpoint.id, kG1);
  EXPECT_EQ(s.tx.setpoint.snapshot.generation, kG1.generation);
  EXPECT_EQ(s.tx.arm.id, kG1);
  EXPECT_EQ(s.tx.arm.hold_until_ns, bits(hold_until));
  EXPECT_EQ(s.tx.arm.request_id, static_cast<std::uint64_t>(at_ms(0).ns));
  EXPECT_EQ(s.tx.setpoint.snapshot.position, kStart);
  EXPECT_EQ(s.tx.permit.present, 0);
  EXPECT_EQ(s.digest, hc::transaction_digest(s.tx));
  const mi::Status st = rig.core().status();
  EXPECT_EQ(st.output_state, mi::OutputState::kFollowing);
  EXPECT_EQ(st.adopted, kG1);
  EXPECT_EQ(st.manager_request_id, 5U);
  EXPECT_EQ(st.forwarded_request_id, s.tx.arm.request_id);
}

TEST(Core, ArmHoldUntilRelayedAsItsBits) {
  // R4: a negative hold_until is not the controller's to judge.
  CoreRig rig;
  rig.arm(kG1, 1, at_ms(0), -5);
  EXPECT_EQ(tx_of(rig.update(at_ms(0))).tx.arm.hold_until_ns, bits(-5));
  rig.permit(kG1, std::numeric_limits<std::int64_t>::min(), at_ms(1));
  EXPECT_EQ(tx_of(rig.update(at_ms(10))).tx.permit.expires_ns,
            bits(std::numeric_limits<std::int64_t>::min()));
}

TEST(Core, FollowingWritesMeasured) {
  CoreRig rig;
  rig.arm(kG1, 1, at_ms(0));
  rig.update(at_ms(0));
  rig.view_.measured[1] += 0.002;
  const Output o = rig.update(at_ms(10));
  EXPECT_EQ(positions(o), rig.view_.measured);
  EXPECT_FALSE(rig.core().cycle_record().suppressed);
}

TEST(Core, FirstTransactionOfAnAdoptionIsFresh) {
  // D9 over D12: 3 ms after the last fresh transaction, a new adoption is written at once with its
  // own identity and the measured position, never as a repeat of the superseded one.
  Holding h;
  CoreRig& rig = h.rig;
  rig.view_.measured[0] += 0.0005;
  rig.arm(kG2, 2, at_ms(3));
  const Output o = rig.update(at_ms(3));
  EXPECT_FALSE(rig.core().cycle_record().suppressed);
  EXPECT_EQ(tx_of(o).tx.setpoint.id, kG2);
  EXPECT_EQ(positions(o), rig.view_.measured);
  // Arming after a link drop (under the new link's instance) starts from the measured position too.
  rig.update(at_ms(20));
  rig.reconnect(2, 101, at_ms(25));
  const Output revoked = rig.update(at_ms(30));
  rig.view_.measured[1] += 0.0005;
  rig.arm(authority(101, 2, 2), 1, at_ms(32));
  const Output again = rig.update(at_ms(32));
  EXPECT_EQ(rig.core().status().adopted, authority(101, 2, 2));
  EXPECT_FALSE(rig.core().cycle_record().suppressed);
  EXPECT_GT(seq_of(again), seq_of(revoked));
  EXPECT_EQ(positions(again), rig.view_.measured);
}

TEST(Core, HoldFrozenWhenHalArmed) {
  CoreRig rig;
  rig.arm(kG1, 1, at_ms(0));
  const std::uint64_t forwarded = tx_of(rig.update(at_ms(0))).tx.arm.request_id;
  // Armed under another request: still following.
  rig.view_.arm_state = kArmed;
  rig.view_.armed_request_id = forwarded - 1;
  rig.view_.measured[0] += 0.0001;
  rig.update(at_ms(10));
  EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kFollowing);
  EXPECT_TRUE(rig.records<HoldFreezeRecord>().empty());
  // Armed under the forwarded request: the hold freezes at this update's measured position.
  rig.view_.armed_request_id = forwarded;
  rig.view_.measured[0] += 0.0001;
  const Joints frozen = rig.view_.measured;
  const Output o = rig.update(at_ms(20));
  EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kHolding);
  EXPECT_EQ(positions(o), frozen);
  ASSERT_EQ(rig.records<HoldFreezeRecord>().size(), 1U);
  const HoldFreezeRecord f = rig.records<HoldFreezeRecord>()[0];
  EXPECT_EQ(f.generation, kG1.generation.value);
  EXPECT_EQ(f.hal_sampled_ns, at_ms(20).ns);
  for (std::size_t j = 0; j < kJoints; ++j) EXPECT_EQ(f.measured_urad[j], to_urad(frozen[j]));
  // Later measurements never move the hold, and the freeze is traced once.
  for (int k = 3; k < 10; ++k) {
    rig.view_.measured[2] += 0.0003;
    EXPECT_EQ(positions(rig.update(at_ms(10 * k))), frozen);
  }
  EXPECT_EQ(rig.records<HoldFreezeRecord>().size(), 1U);
}

// An unsealed feedback sample freezes no hold, even with the arm confirmation in it.
// The next sealed sample with the confirmation freezes the hold to its positions.
TEST(Core, UnsealedSampleFreezesNoHold) {
  CoreRig rig;
  rig.arm(kG1, 1, at_ms(0));
  const std::uint64_t forwarded = tx_of(rig.update(at_ms(0))).tx.arm.request_id;
  rig.view_.feedback_sealed = false;
  rig.view_.arm_state = kArmed;
  rig.view_.armed_request_id = forwarded;
  rig.update(at_ms(10));
  EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kFollowing);
  EXPECT_TRUE(rig.records<HoldFreezeRecord>().empty());
  rig.view_.feedback_sealed = true;
  rig.view_.measured[1] += 0.0002;
  const Joints frozen = rig.view_.measured;
  EXPECT_EQ(positions(rig.update(at_ms(20))), frozen);
  EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kHolding);
  EXPECT_EQ(rig.records<HoldFreezeRecord>().size(), 1U);
}

TEST(Core, QueuedMessagesOfOldEpochDiscarded) {
  Holding h;
  CoreRig& rig = h.rig;
  // A record of an epoch not yet observed is discarded too.
  rig.arm(kG2, 50, at_ms(1), {}, rig.epoch() + 1);
  EXPECT_EQ(rig.core().discarded(), 1U);
  EXPECT_EQ(rig.core().status().adopted, kG1);
  rig.core().observe_epoch(rig.epoch() + 1);
  // Queued under the old epoch: an Arm, a Permit and a Trajectory.
  rig.arm(kG2, 51, at_ms(2));
  rig.permit(kG2, at_ms(40).ns, at_ms(2));
  rig.trajectory({kG1, 1, 1, offsets(kStart, 0, {0.0})}, at_ms(2));
  EXPECT_EQ(rig.core().discarded(), 4U);
  const Output o = rig.update(at_ms(10));
  EXPECT_EQ(rig.core().status().adopted, hc::AuthorityId{});
  EXPECT_EQ(tx_of(o).tx.permit.present, 0);
  EXPECT_EQ(tx_of(o).tx.arm.request_id, 0U);
  EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kIdle);
  EXPECT_TRUE(rig.records<AdmitRecord>().empty());
  EXPECT_TRUE(rig.records<RejectRecord>().empty());
}

TEST(Core, AdmissionStepObeysSpacing) {
  // R5-1: the hold is written at 10.0 ms; point 0 is 0.9 mrad away and admitted at 10.1 ms.
  CoreRig rig;
  rig.arm_and_hold(kG1, 1, at_ms(0));
  rig.permit(kG1, at_ms(60).ns, at_ms(10));
  const Output hold = rig.update(at_ms(10));
  ASSERT_FALSE(rig.core().cycle_record().suppressed);
  const Joints hold_at = positions(hold);
  rig.trajectory({kG1, 1, 1, offsets(hold_at, 3, {0.0009, 0.0009, 0.0009})}, at_us(10'100));
  ASSERT_TRUE(rig.records<RejectRecord>().empty()) << last_reason(rig);
  for (const std::int64_t us : {10'100, 12'000, 14'999}) {
    const Output o = rig.update(at_us(us));
    EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kExecuting);
    EXPECT_TRUE(rig.core().cycle_record().suppressed) << us;
    EXPECT_EQ(seq_of(o), seq_of(hold)) << us;
    EXPECT_EQ(positions(o), hold_at) << us;
  }
  const Output first = rig.update(at_us(15'000));
  EXPECT_FALSE(rig.core().cycle_record().suppressed);
  EXPECT_GT(seq_of(first), seq_of(hold));
  EXPECT_EQ(positions(first)[3], hold_at[3] + 0.0009);
  EXPECT_EQ(tx_of(first).point_index, 0U);
  EXPECT_EQ(tx_of(first).trajectory_id, 1U);
}

TEST(Core, AdvanceNeedsHalfPeriod) {
  Holding h;
  CoreRig& rig = h.rig;
  const Joints base = positions(h.hold);
  const auto pts = offsets(base, 1, {0.0, 0.0005, 0.0015, 0.0025, 0.003});
  rig.trajectory({kG1, 1, 1, pts}, at_ms(10));
  const std::vector<std::int64_t> times{10, 25, 28, 40};
  const std::vector<std::uint32_t> index{0, 1, 1, 2};
  std::vector<Output> out;
  for (std::size_t k = 0; k < times.size(); ++k) {
    rig.permit(kG1, at_ms(times[k] + 40).ns, at_ms(times[k]));
    out.push_back(rig.update(at_ms(times[k])));
    EXPECT_EQ(tx_of(out[k]).point_index, index[k]) << times[k] << " ms";
    EXPECT_EQ(positions(out[k]), pts[index[k]]) << times[k] << " ms";
  }
  // 28 ms repeats 25 ms exactly, with the newer permit.
  EXPECT_EQ(seq_of(out[2]), seq_of(out[1]));
  EXPECT_EQ(tx_of(out[2]).tx.permit.expires_ns, bits(at_ms(68).ns));
  EXPECT_EQ(tx_of(out[1]).tx.permit.expires_ns, bits(at_ms(65).ns));
  EXPECT_EQ(tx_of(out[2]).digest, hc::transaction_digest(tx_of(out[2]).tx));
  EXPECT_GT(seq_of(out[3]), seq_of(out[2]));
}

// A torn write of a point (v5 D16) leaves that point unconfirmed until the HAL's evaluation record
// names its seq with kSend or kDuplicate.
// Refused (kTornSnapshot), the next update writes the same transaction again, same seq; applied
// (kSend), the next point follows, and no point is written twice or skipped.
TEST(Core, WriteFailedRetriesThePoint) {
  Holding h;
  CoreRig& rig = h.rig;
  const Joints base = positions(h.hold);
  const auto pts = offsets(base, 1, {0.0, 0.0005, 0.0015, 0.0025, 0.003});
  rig.trajectory({kG1, 1, 1, pts}, at_ms(10));
  std::vector<Output> out;
  for (const std::int64_t t : {10, 20, 30}) {
    rig.permit(kG1, at_ms(t + 40).ns, at_ms(t));
    out.push_back(rig.update(at_ms(t)));
  }
  ASSERT_EQ(tx_of(out[2]).point_index, 2U) << "INCONCLUSIVE";
  // Point 2 torn, and the HAL refused it.
  rig.core().write_failed();
  rig.next_verdict_ = hc::HalVerdict::kTornSnapshot;
  EXPECT_EQ(rig.core().status().point_index, 1U);
  EXPECT_EQ(rig.core().status().progress_seq, seq_of(out[1])) << "progress names a torn write";
  for (const std::int64_t t : {40, 50, 60}) {
    rig.permit(kG1, at_ms(t + 40).ns, at_ms(t));
    out.push_back(rig.update(at_ms(t)));
    ASSERT_EQ(rig.core().cycle_record().output_state, mi::OutputState::kExecuting) << t;
    EXPECT_FALSE(rig.core().cycle_record().suppressed) << t;
  }
  EXPECT_EQ(tx_of(out[3]).point_index, 2U) << "the refused point was skipped";
  EXPECT_EQ(seq_of(out[3]), seq_of(out[2])) << "the refused point was given a new seq";
  EXPECT_EQ(positions(out[3]), pts[2]);
  EXPECT_EQ(tx_of(out[4]).point_index, 3U);
  EXPECT_GT(seq_of(out[4]), seq_of(out[3]));
  // The terminal point 4, torn, but applied by the HAL: final_hold follows.
  ASSERT_EQ(tx_of(out[5]).point_index, 4U) << "INCONCLUSIVE";
  rig.core().write_failed();
  rig.update(at_ms(70));
  EXPECT_EQ(rig.core().cycle_record().output_state, mi::OutputState::kFinalHold);
  EXPECT_EQ(rig.core().status().point_index, 4U);
  // A torn hold has no point to put back.
  rig.core().write_failed();
  const Output hold = rig.update(at_ms(80));
  EXPECT_EQ(rig.core().cycle_record().output_state, mi::OutputState::kFinalHold);
  EXPECT_EQ(tx_of(hold).point_index, 4U);
}

// A point the HAL refuses (kPermitExpired here) is written again under its own seq until an
// evaluation record confirms it; it is neither skipped nor given a new seq.
TEST(Core, RefusedPointIsNotAdvanced) {
  Holding h;
  CoreRig& rig = h.rig;
  const Joints base = positions(h.hold);
  const auto pts = offsets(base, 1, {0.0, 0.0005, 0.0015, 0.0025, 0.003});
  rig.trajectory({kG1, 1, 1, pts}, at_ms(10));
  rig.update(at_ms(10));
  const Output sent = rig.update(at_ms(20));
  ASSERT_EQ(tx_of(sent).point_index, 1U) << "INCONCLUSIVE";
  for (const std::int64_t t : {30, 40, 50}) {
    rig.next_verdict_ = hc::HalVerdict::kPermitExpired;
    rig.permit(kG1, at_ms(t + 40).ns, at_ms(t));
    const Output o = rig.update(at_ms(t));
    ASSERT_TRUE(rig.core().cycle_record().hal_eval_ok) << "INCONCLUSIVE";
    EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kExecuting) << t;
    EXPECT_EQ(seq_of(o), seq_of(sent)) << t << " ms: the refused point was not written again";
    EXPECT_EQ(positions(o), pts[1]) << t << " ms";
    EXPECT_EQ(tx_of(o).point_index, 1U) << t << " ms";
    EXPECT_EQ(tx_of(o).tx.permit.expires_ns, bits(at_ms(t + 40).ns)) << "not resealed";
    EXPECT_EQ(tx_of(o).digest, hc::transaction_digest(tx_of(o).tx));
    EXPECT_EQ(rig.core().status().point_index, 0U) << t << " ms";
  }
  // Applied at last: point 2 follows.
  const Output next = rig.update(at_ms(60));
  EXPECT_EQ(tx_of(next).point_index, 2U);
  EXPECT_GT(seq_of(next), seq_of(sent));
  EXPECT_EQ(rig.core().status().point_index, 1U);
}

// D12 spacing counts from the last write of a point, re-sends included, since the HAL may apply the
// point at any of them.
// Point 1 is written fresh at 20 ms and refused, re-sent by a late update at 28 ms and applied
// there; the 30 ms update confirms it.
// Writing point 2 at 30 ms would put two applied points 2 ms apart, so that update repeats point 1.
// With `tear` the 28 ms re-send is a torn write the HAL applied anyway: the same holds.
void expect_spacing_from_the_last_resend(bool tear) {
  Holding h;
  CoreRig& rig = h.rig;
  const Joints base = positions(h.hold);
  const auto pts = offsets(base, 1, {0.0, 0.0005, 0.0015, 0.0025, 0.003});
  rig.trajectory({kG1, 1, 1, pts}, at_ms(10));
  rig.update(at_ms(10));
  const Output sent = rig.update(at_ms(20));
  ASSERT_EQ(tx_of(sent).point_index, 1U) << "INCONCLUSIVE";
  rig.permit(kG1, at_ms(80).ns, at_ms(25));
  rig.next_verdict_ = hc::HalVerdict::kPermitExpired;
  const Output again = rig.update(at_ms(28));
  ASSERT_EQ(seq_of(again), seq_of(sent)) << "INCONCLUSIVE: point 1 was not re-sent";
  if (tear) rig.core().write_failed();
  const Output o = rig.update(at_ms(30));
  ASSERT_EQ(rig.core().status().point_index, 1U) << "INCONCLUSIVE: point 1 was not confirmed";
  EXPECT_TRUE(rig.core().cycle_record().suppressed);
  EXPECT_EQ(seq_of(o), seq_of(sent)) << "point 2 followed 2 ms after point 1 was applied";
  EXPECT_EQ(positions(o), pts[1]);
  const Output next = rig.update(at_ms(40));
  EXPECT_EQ(tx_of(next).point_index, 2U);
  EXPECT_EQ(positions(next), pts[2]);
}

TEST(Core, SpacingCountsFromTheLastResend) { expect_spacing_from_the_last_resend(false); }

TEST(Core, SpacingCountsFromATornResendTheHalApplied) { expect_spacing_from_the_last_resend(true); }

// An evaluation record that is lost (its seal broken) confirms nothing: the point is written again
// under its seq, and the HAL's kDuplicate for it on the next sealed record confirms it.
TEST(Core, LostEvalResendsTheSameSeq) {
  Holding h;
  CoreRig& rig = h.rig;
  const Joints base = positions(h.hold);
  const auto pts = offsets(base, 1, {0.0, 0.0005, 0.0015, 0.0025, 0.003});
  rig.trajectory({kG1, 1, 1, pts}, at_ms(10));
  rig.update(at_ms(10));
  const Output sent = rig.update(at_ms(20));
  ASSERT_EQ(tx_of(sent).point_index, 1U) << "INCONCLUSIVE";
  rig.tear_next_eval_ = true;
  const Output again = rig.update(at_ms(30));
  ASSERT_FALSE(rig.core().cycle_record().hal_eval_ok) << "INCONCLUSIVE";
  EXPECT_EQ(seq_of(again), seq_of(sent));
  EXPECT_EQ(positions(again), pts[1]);
  EXPECT_EQ(rig.core().status().point_index, 0U);
  const Output next = rig.update(at_ms(40));
  ASSERT_TRUE(rig.core().cycle_record().hal_eval_ok);
  EXPECT_EQ(rig.core().status().hal_verdict, static_cast<std::uint8_t>(hc::HalVerdict::kDuplicate));
  EXPECT_EQ(tx_of(next).point_index, 2U);
  EXPECT_EQ(rig.core().status().point_index, 1U);
}

// A sealed, newer evaluation record that names another seq (kDuplicate for the point before) does
// not confirm the pending point: it is written again under its own seq.
// Only a record naming the pending seq confirms it.
TEST(Core, EvalOfAnotherSeqConfirmsNothing) {
  Holding h{false};
  CoreRig& rig = h.rig;
  const auto record = [](std::uint64_t ordinal, std::uint64_t seq, hc::HalVerdict verdict) {
    const auto v = static_cast<std::uint8_t>(verdict);
    return EvalRecord{ordinal, seq, 1000 + ordinal, v,
                      hc::evaluation_digest(ordinal, seq, 1000 + ordinal, v)};
  };
  const Joints base = positions(h.hold);
  const auto pts = offsets(base, 1, {0.0, 0.0005, 0.0015, 0.0025, 0.003});
  rig.trajectory({kG1, 1, 1, pts}, at_ms(10));
  const Output p0 = rig.update(at_ms(10));
  ASSERT_EQ(tx_of(p0).point_index, 0U) << "INCONCLUSIVE";
  rig.view_.eval = record(1, seq_of(p0), hc::HalVerdict::kSend);
  const Output p1 = rig.update(at_ms(20));
  ASSERT_EQ(tx_of(p1).point_index, 1U) << "INCONCLUSIVE";
  rig.view_.eval = record(2, seq_of(p0), hc::HalVerdict::kDuplicate);
  const Output again = rig.update(at_ms(30));
  ASSERT_TRUE(rig.core().cycle_record().hal_eval_ok) << "INCONCLUSIVE";
  EXPECT_EQ(tx_of(again).point_index, 1U) << "a record of point 0 confirmed point 1";
  EXPECT_EQ(seq_of(again), seq_of(p1));
  EXPECT_EQ(rig.core().status().point_index, 0U);
  rig.view_.eval = record(3, seq_of(p1), hc::HalVerdict::kSend);
  const Output p2 = rig.update(at_ms(40));
  EXPECT_EQ(tx_of(p2).point_index, 2U);
  EXPECT_EQ(rig.core().status().point_index, 1U);
}

// Status names only transactions written without a failed interface write: torn writes, however
// many, are no progress, so a manager never renews the permit on them.
// Status.point_index is the last point the HAL confirmed.
TEST(Core, TornWritesAreNoProgress) {
  Holding h;
  CoreRig& rig = h.rig;
  const Joints base = positions(h.hold);
  // Torn holds first: the hold written at 0 ms stays the progress.
  for (const std::int64_t t : {10, 20, 30}) {
    rig.update(at_ms(t));
    rig.core().write_failed();
    EXPECT_EQ(rig.core().status().progress_seq, seq_of(h.hold)) << t << " ms";
  }
  const auto pts = offsets(base, 1, {0.0, 0.0005, 0.0015, 0.0025, 0.003});
  rig.trajectory({kG1, 1, 1, pts}, at_ms(35));
  const Output first = rig.update(at_ms(40));
  ASSERT_EQ(tx_of(first).point_index, 0U) << "INCONCLUSIVE";
  const Output second = rig.update(at_ms(50));
  ASSERT_EQ(tx_of(second).point_index, 1U) << "INCONCLUSIVE";
  // Point 2, torn three times, refused each time.
  for (const std::int64_t t : {60, 70, 80}) {
    const Output o = rig.update(at_ms(t));
    ASSERT_EQ(tx_of(o).point_index, 2U) << "INCONCLUSIVE: " << t << " ms";
    rig.core().write_failed();
    rig.next_verdict_ = hc::HalVerdict::kTornSnapshot;
    const mi::Status s = rig.core().status();
    EXPECT_EQ(s.progress_seq, seq_of(second)) << "a torn write advanced progress at " << t;
    EXPECT_EQ(s.point_index, 1U) << t << " ms";
    EXPECT_EQ(s.output, pts[1]) << t << " ms";
  }
  const Output whole = rig.update(at_ms(90));
  EXPECT_EQ(tx_of(whole).point_index, 2U);
  EXPECT_EQ(rig.core().status().progress_seq, seq_of(whole));
  EXPECT_EQ(rig.core().status().point_index, 1U) << "confirmed before its evaluation";
  rig.update(at_ms(100));
  EXPECT_EQ(rig.core().status().point_index, 2U);
}

// #43: the first write after activation failed, though the HAL may have applied it (the failed
// interface already held its value), so its arm and permit may stand in the command interfaces.
// The link then drops: the next update writes the revocation, under the identity and positions of
// that transaction, as after a write that counted.
TEST(Core, TornFirstWriteIsRevokedAfterALinkDrop) {
  CoreRig rig;
  rig.arm(kG1, 1, at_ms(0));
  rig.permit(kG1, at_ms(40).ns, at_ms(0));
  const Output first = rig.update(at_ms(0));
  ASSERT_TRUE(first.tx.has_value()) << "INCONCLUSIVE";
  ASSERT_EQ(first.tx->tx.permit.present, hc::kPresent) << "INCONCLUSIVE";
  ASSERT_NE(first.tx->tx.arm.request_id, 0U) << "INCONCLUSIVE";
  rig.core().write_failed();
  EXPECT_EQ(rig.core().status().progress_seq, 0U) << "the torn write counted as progress";
  rig.core().observe_epoch(rig.epoch() + 1);
  for (const std::int64_t t : {10, 20}) {
    const Output r = rig.update(at_ms(t));
    ASSERT_TRUE(r.tx.has_value()) << "no revocation at " << t << " ms";
    const hc::CommandTransaction& tx = r.tx->tx;
    EXPECT_EQ(tx.permit.present, 0) << t << " ms";
    EXPECT_EQ(tx.permit.id, hc::AuthorityId{}) << t << " ms";
    EXPECT_EQ(tx.permit.expires_ns, 0U) << t << " ms";
    EXPECT_EQ(tx.arm.id, hc::AuthorityId{}) << t << " ms";
    EXPECT_EQ(tx.arm.hold_until_ns, 0U) << t << " ms";
    EXPECT_EQ(tx.arm.request_id, 0U) << t << " ms";
    EXPECT_EQ(r.tx->digest, hc::transaction_digest(r.tx->tx)) << t << " ms";
    EXPECT_EQ(r.tx->tx.setpoint.id, first.tx->tx.setpoint.id) << t << " ms";
    EXPECT_EQ(positions(r), positions(first)) << t << " ms";
    EXPECT_GT(seq_of(r), seq_of(first)) << t << " ms";
    EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kIdle);
  }
}

TEST(Core, HoldsIssueFreshSeqEveryUpdate) {
  // R5-4: holding and final_hold, one update 3 ms after the previous.
  Holding h;
  CoreRig& rig = h.rig;
  std::uint64_t seq = seq_of(h.hold);
  for (const std::int64_t us : {3'000, 13'000, 16'000}) {
    const Output o = rig.update(at_us(us));
    EXPECT_FALSE(rig.core().cycle_record().suppressed) << us;
    EXPECT_GT(seq_of(o), seq) << us;
    EXPECT_EQ(positions(o), positions(h.hold));
    seq = seq_of(o);
  }
  const Joints last = positions(h.hold);
  rig.trajectory({kG1, 1, 1, offsets(last, 0, {0.0})}, at_ms(20));
  rig.update(at_ms(20));  // writes the terminal (and only) point
  for (const std::int64_t us : {30'000, 33'000, 43'000, 46'000}) {
    const Output o = rig.update(at_us(us));
    EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kFinalHold);
    EXPECT_FALSE(rig.core().cycle_record().suppressed) << us;
    EXPECT_GT(seq_of(o), seq) << us;
    EXPECT_EQ(positions(o), last);
    seq = seq_of(o);
  }
}

TEST(Core, GoalOnlyAfterTerminalApplied) {
  Holding h;
  CoreRig& rig = h.rig;
  rig.auto_sample_ = false;
  const Joints base = positions(h.hold);
  const auto pts = offsets(base, 2, {0.0, 0.0005, 0.001});
  rig.trajectory({kG1, 1, 1, pts}, at_ms(10));
  std::int64_t t = 10;
  std::int64_t sample = 0;
  std::uint64_t terminal = 0;
  for (int k = 0; k < 3; ++k, t += 10) {
    rig.view_.measured = pts.back();
    rig.view_.sampled_at = at_us(++sample);
    rig.view_.applied_seq = 1'000'000;  // even an applied seq beyond: not final_hold yet
    terminal = seq_of(rig.update(at_ms(t)));
    EXPECT_FALSE(rig.core().status().goal_reached);
  }
  // final_hold, at the goal, but the terminal transaction not yet applied.
  rig.view_.applied_seq = terminal - 1;
  for (int k = 0; k < 10; ++k, t += 10) {
    rig.view_.sampled_at = at_us(++sample);
    rig.update(at_ms(t));
    EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kFinalHold);
    EXPECT_FALSE(rig.core().status().goal_reached);
  }
  rig.view_.applied_seq = terminal;
  for (int k = 0; k < 4; ++k, t += 10) {
    rig.view_.sampled_at = at_us(++sample);
    rig.update(at_ms(t));
    EXPECT_FALSE(rig.core().status().goal_reached) << k;
  }
  // A repeated sample is not a fresh one.
  rig.update(at_ms(t));
  t += 10;
  EXPECT_FALSE(rig.core().status().goal_reached);
  // A sample off the goal by more than goal_tol starts the count again.
  rig.view_.measured[2] += 0.0101;
  rig.view_.sampled_at = at_us(++sample);
  rig.update(at_ms(t));
  t += 10;
  rig.view_.measured = pts.back();
  for (int k = 0; k < 4; ++k, t += 10) {
    rig.view_.sampled_at = at_us(++sample);
    rig.update(at_ms(t));
    EXPECT_FALSE(rig.core().status().goal_reached) << k;
  }
  rig.view_.measured[0] += 0.0099;  // within goal_tol
  rig.view_.sampled_at = at_us(++sample);
  rig.update(at_ms(t));
  EXPECT_TRUE(rig.core().status().goal_reached);
}

// An unsealed feedback sample is no goal sample, however new its sampled_at, and it does not reset
// the count either.
TEST(Core, UnsealedSampleIsNoGoalSample) {
  Holding h;
  CoreRig& rig = h.rig;
  rig.auto_sample_ = false;
  const auto pts = offsets(positions(h.hold), 2, {0.0, 0.0005, 0.001});
  rig.trajectory({kG1, 1, 1, pts}, at_ms(10));
  std::int64_t t = 10;
  std::int64_t sample = 0;
  std::uint64_t terminal = 0;
  rig.view_.measured = pts.back();
  for (int k = 0; k < 3; ++k, t += 10) {
    rig.view_.sampled_at = at_us(++sample);
    terminal = seq_of(rig.update(at_ms(t)));
  }
  rig.view_.applied_seq = terminal - 1;
  rig.view_.sampled_at = at_us(++sample);
  rig.update(at_ms(t));
  t += 10;
  ASSERT_EQ(rig.core().status().output_state, mi::OutputState::kFinalHold) << "INCONCLUSIVE";
  rig.view_.applied_seq = terminal;
  for (int k = 0; k < 4; ++k, t += 10) {
    rig.view_.sampled_at = at_us(++sample);
    rig.update(at_ms(t));
  }
  ASSERT_FALSE(rig.core().status().goal_reached) << "INCONCLUSIVE";
  // Unsealed, at the goal or off it: neither counts nor resets.
  rig.view_.feedback_sealed = false;
  for (const double off : {0.0, 0.5}) {
    rig.view_.measured[2] = pts.back()[2] + off;
    rig.view_.sampled_at = at_us(++sample);
    rig.update(at_ms(t));
    t += 10;
    EXPECT_FALSE(rig.core().status().goal_reached) << "an unsealed sample counted, off " << off;
  }
  rig.view_.feedback_sealed = true;
  rig.view_.measured = pts.back();
  rig.view_.sampled_at = at_us(++sample);
  rig.update(at_ms(t));
  EXPECT_TRUE(rig.core().status().goal_reached) << "an unsealed sample reset the count";
}

// Sends one trajectory of kG1 from a holding rig and returns the reject reason (0 = admitted).
std::uint16_t try_admit(CoreRig& rig, TrajectorySpec spec, rc::MonoTime now) {
  const std::size_t before = rig.records<RejectRecord>().size();
  const std::size_t admitted = rig.records<AdmitRecord>().size();
  rig.trajectory(spec, now);
  if (rig.records<AdmitRecord>().size() > admitted) return 0;
  EXPECT_GT(rig.records<RejectRecord>().size(), before) << "neither admitted nor rejected";
  return last_reason(rig);
}

TEST(Core, PositionLimitRejected) {
  // R5-7: every point within [position_min[j], position_max[j]], both bounds inclusive.
  // The hold sits 0.1 mrad inside the bounds, so every other check passes with margin.
  const CoreConfig config = test_config();
  Joints start = kStart;
  start[2] = config.position_max[2] - 1e-4;
  start[5] = config.position_min[5] + 1e-4;
  // An intermediate point of joint 2 at `q`, back to the hold after it.
  const auto intermediate = [&](double q) {
    std::vector<mi::Point> pts{start, start, start};
    pts[1][2] = q;
    return pts;
  };
  // A terminal point of joint 5 at `q`.
  const auto terminal = [&](double q) {
    std::vector<mi::Point> pts{start, start};
    pts[1][5] = q;
    return pts;
  };
  {
    CoreRig rig(config, start);
    rig.arm_and_hold(kG1, 1, at_ms(0));
    EXPECT_EQ(try_admit(rig, {kG1, 1, 1, intermediate(config.position_max[2] + 1e-6)}, at_ms(20)),
              code(RejectReason::kPositionLimit));
    EXPECT_EQ(try_admit(rig, {kG1, 2, 2, terminal(config.position_min[5] - 1e-6)}, at_ms(20)),
              code(RejectReason::kPositionLimit));
  }
  {
    CoreRig rig(config, start);
    rig.arm_and_hold(kG1, 1, at_ms(0));
    EXPECT_EQ(try_admit(rig, {kG1, 1, 1, intermediate(config.position_max[2])}, at_ms(20)), 0);
  }
  {
    CoreRig rig(config, start);
    rig.arm_and_hold(kG1, 1, at_ms(0));
    EXPECT_EQ(try_admit(rig, {kG1, 1, 1, terminal(config.position_min[5])}, at_ms(20)), 0);
  }
}

TEST(Core, NotAdoptedRejected) {
  CoreRig rig;
  EXPECT_EQ(try_admit(rig, {kG1, 1, 1, offsets(kStart, 0, {0.0})}, at_ms(0)),
            code(RejectReason::kNotAdopted));
}

TEST(Core, AcceptDeadlineBoundary) {
  Holding h;
  TrajectorySpec s{kG1, 1, 1, offsets(kStart, 0, {0.0})};
  s.accept_by_ns = at_ms(20).ns;
  EXPECT_EQ(try_admit(h.rig, s, at_ms(20)), code(RejectReason::kAcceptDeadlinePassed));
  s.trajectory_id = 2;
  s.request_seq = 2;
  s.accept_by_ns = at_ms(20).ns + 1;
  EXPECT_EQ(try_admit(h.rig, s, at_ms(20)), 0);
}

TEST(Core, WrongPeriodRejected) {
  Holding h;
  TrajectorySpec s{kG1, 1, 1, offsets(kStart, 0, {0.0})};
  s.period_ns = kTns + 1;
  EXPECT_EQ(try_admit(h.rig, s, at_ms(5)), code(RejectReason::kWrongPeriod));
  s.trajectory_id = s.request_seq = 2;
  s.period_ns = kTns - 1;
  EXPECT_EQ(try_admit(h.rig, s, at_ms(5)), code(RejectReason::kWrongPeriod));
  s.trajectory_id = s.request_seq = 3;
  s.period_ns = kTns;
  EXPECT_EQ(try_admit(h.rig, s, at_ms(5)), 0);
}

TEST(Core, CountOutsideOneTo512Rejected) {
  Holding h;
  TrajectorySpec s{kG1, 1, 1, offsets(kStart, 0, {0.0})};
  s.count = 0;
  EXPECT_EQ(try_admit(h.rig, s, at_ms(5)), code(RejectReason::kEmpty));
  s.trajectory_id = s.request_seq = 2;
  s.count = 513;
  EXPECT_EQ(try_admit(h.rig, s, at_ms(5)), code(RejectReason::kEmpty));
  // 512 copies of the hold are admitted.
  s.trajectory_id = s.request_seq = 3;
  s.points.assign(512, kStart);
  s.count = 512;
  EXPECT_EQ(try_admit(h.rig, s, at_ms(5)), 0);
}

TEST(Core, NonFiniteRejected) {
  for (const double bad : {std::nan(""), std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
    Holding h;
    auto pts = offsets(kStart, 0, {0.0, 0.0, 0.0});
    pts[1][4] = bad;
    EXPECT_EQ(try_admit(h.rig, {kG1, 1, 1, pts}, at_ms(5)), code(RejectReason::kNonFinite));
  }
  // A non-finite value past count is not looked at.
  Holding h;
  auto pts = offsets(kStart, 0, {0.0, 0.0});
  pts[1][0] = std::nan("");
  TrajectorySpec s{kG1, 1, 1, pts};
  s.count = 1;
  EXPECT_EQ(try_admit(h.rig, s, at_ms(5)), 0);
}

TEST(Core, DiscontinuityBoundary) {
  // Point 0 is 1.001 mrad from the hold; the steps after it slow down by at most 0.4 mrad, so the
  // grid speed and acceleration stay inside their limits and only the continuity check decides.
  Holding h;
  EXPECT_EQ(
      try_admit(h.rig, {kG1, 1, 1, offsets(kStart, 4, {1.001e-3, 1.601e-3, 1.801e-3})}, at_ms(5)),
      code(RejectReason::kDiscontinuity));
  EXPECT_EQ(
      try_admit(h.rig, {kG1, 2, 2, offsets(kStart, 4, {0.999e-3, 1.599e-3, 1.799e-3})}, at_ms(5)),
      0);
}

TEST(Core, VelocityLimitBoundary) {
  // Grid speed limit v_max / 2 = 0.5 rad/s, a 5 mrad step per 10 ms; the ramp keeps every second
  // difference at 0.9 mrad (9 rad/s^2), so only the speed decides.
  const auto ramp = [](double peak) {
    return std::vector<double>{0.0009, 0.0018, 0.0027, 0.0036, 0.0045, peak,
                               0.0045, 0.0036, 0.0027, 0.0018, 0.0009};
  };
  Holding h;
  EXPECT_EQ(try_admit(h.rig, {kG1, 1, 1, steps_from(kStart, 0, ramp(0.005001))}, at_ms(5)),
            code(RejectReason::kVelocityLimit));
  EXPECT_EQ(try_admit(h.rig, {kG1, 2, 2, steps_from(kStart, 0, ramp(0.00499))}, at_ms(5)), 0);
}

TEST(Core, AccelerationLimitBoundary) {
  // a_max T^2 = 1 mrad: only the step from rest into the first move exceeds it; the slowing
  // steps after it stay at 0.5 mrad.
  Holding h;
  EXPECT_EQ(try_admit(h.rig, {kG1, 1, 1, steps_from(kStart, 1, {0.0010001, 0.0010001, 0.0005})},
                      at_ms(5)),
            code(RejectReason::kAccelerationLimit));
  EXPECT_EQ(try_admit(h.rig, {kG1, 2, 2, steps_from(kStart, 1, {0.00099, 0.0})}, at_ms(5)), 0);
}

TEST(Core, TerminalStepChecked) {
  // The last point repeated once more (the rest sample after it) makes the final step a 2.5 mrad
  // second difference.
  Holding h;
  EXPECT_EQ(try_admit(h.rig, {kG1, 1, 1, offsets(kStart, 0, {0, .0005, .0015, .003, .005, .0075})},
                      at_ms(5)),
            code(RejectReason::kAccelerationLimit));
}

// The output is at rest before point 0, so the step into it is an acceleration from rest, checked
// even when continuity_tol exceeds a_max T^2.
TEST(Core, AccelerationFromRestIntoFirstPoint) {
  CoreConfig config = test_config();
  config.continuity_tol = 0.005;
  CoreRig rig(config);
  rig.arm_and_hold(kG1, 1, at_ms(-20));
  rig.update(at_ms(0));
  // 3 mrad from rest in one step is 30 rad/s^2; every later second difference stays within 0.5 mrad
  // and every step within 3 mrad.
  EXPECT_EQ(try_admit(rig,
                      {kG1, 1, 1,
                       offsets(kStart, 0, {0.003, 0.0055, 0.0075, 0.009, 0.010, 0.0105, 0.0105})},
                      at_ms(5)),
            code(RejectReason::kAccelerationLimit));
  // 0.99 mrad from rest is 9.9 rad/s^2: admitted.
  EXPECT_EQ(
      try_admit(rig, {kG1, 2, 2, offsets(kStart, 0, {0.00099, 0.00198, 0.0026, 0.0029, 0.003})},
                at_ms(5)),
      0);
}

TEST(Core, EndLimitTooSoonBoundary) {
  Holding h;
  TrajectorySpec s{kG1, 1, 1, offsets(kStart, 0, {0.0, 0.0, 0.0})};
  s.end_limit_ns = at_ms(5).ns + 3 * kTns - 1;
  EXPECT_EQ(try_admit(h.rig, s, at_ms(5)), code(RejectReason::kEndLimitTooSoon));
  s.trajectory_id = s.request_seq = 2;
  s.end_limit_ns = at_ms(5).ns + 3 * kTns;
  EXPECT_EQ(try_admit(h.rig, s, at_ms(5)), 0);
}

TEST(Core, BusyUnlessHolding) {
  CoreRig rig;
  rig.arm(kG1, 1, at_ms(0));
  rig.update(at_ms(0));  // following
  EXPECT_EQ(try_admit(rig, {kG1, 1, 1, offsets(kStart, 0, {0.0, 0.0})}, at_ms(1)),
            code(RejectReason::kBusy));
  Holding h;
  ASSERT_EQ(try_admit(h.rig, {kG1, 1, 1, offsets(kStart, 0, {0.0, 0.0, 0.0})}, at_ms(5)), 0);
  h.rig.update(at_ms(10));  // executing
  EXPECT_EQ(try_admit(h.rig, {kG1, 2, 2, offsets(kStart, 0, {0.0})}, at_ms(11)),
            code(RejectReason::kBusy));
}

TEST(Core, StaleAuthorityFreshRequestIsIdentityMismatch) {
  Holding h;
  CoreRig& rig = h.rig;
  rig.arm_and_hold(kG2, 2, at_ms(10));
  // Fresh request_seq and trajectory_id, the superseded generation's identity.
  EXPECT_EQ(try_admit(rig, {kG1, 5, 5, offsets(kStart, 0, {0.0})}, at_ms(30)),
            code(RejectReason::kIdentityMismatch));
  EXPECT_EQ(try_admit(rig, {authority(100, 2, 3), 6, 6, offsets(kStart, 0, {0.0})}, at_ms(30)),
            code(RejectReason::kIdentityMismatch));
  EXPECT_EQ(try_admit(rig, {authority(101, 2, 2), 7, 7, offsets(kStart, 0, {0.0})}, at_ms(30)),
            code(RejectReason::kIdentityMismatch));
  EXPECT_EQ(try_admit(rig, {kG2, 8, 8, offsets(kStart, 0, {0.0})}, at_ms(30)), 0);
}

TEST(Core, ReplayedRequestRejected) {
  Holding h;
  CoreRig& rig = h.rig;
  ASSERT_EQ(try_admit(rig, {kG1, 10, 10, offsets(kStart, 0, {0.0})}, at_ms(5)), 0);
  rig.update(at_ms(10));
  rig.update(at_ms(20));  // final_hold
  // The same request again, a fresh seq with an old id, a fresh id with an old seq.
  EXPECT_EQ(try_admit(rig, {kG1, 10, 10, offsets(kStart, 0, {0.0})}, at_ms(21)),
            code(RejectReason::kReplay));
  EXPECT_EQ(try_admit(rig, {kG1, 10, 11, offsets(kStart, 0, {0.0})}, at_ms(21)),
            code(RejectReason::kReplay));
  EXPECT_EQ(try_admit(rig, {kG1, 11, 10, offsets(kStart, 0, {0.0})}, at_ms(21)),
            code(RejectReason::kReplay));
  EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kFinalHold);
  // An Arm whose request id is not above the last one changes nothing.
  const std::uint64_t forwarded = rig.core().status().forwarded_request_id;
  rig.arm(kG2, 1, at_ms(22));
  EXPECT_EQ(last_reason(rig), code(RejectReason::kReplay));
  EXPECT_EQ(rig.core().status().adopted, kG1);
  EXPECT_EQ(rig.core().status().forwarded_request_id, forwarded);
  EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kFinalHold);
  EXPECT_EQ(rig.core().status().rejected, 4U);
  EXPECT_EQ(rig.core().status().last_reject, code(RejectReason::kReplay));
}

// The link's Hello named manager instance 100.
// An Arm under another instance's identity is not that link's to give: it is rejected, never
// adopted, and it still raises the request-id mark.
TEST(Core, ArmOfAnotherManagerInstanceRejected) {
  CoreRig rig;
  const hc::AuthorityId foreign = authority(99, 1, 1);
  rig.arm(foreign, 5, at_ms(0));
  EXPECT_EQ(last_reason(rig), code(RejectReason::kIdentityMismatch));
  const Output idle = rig.update(at_ms(0));
  EXPECT_FALSE(idle.tx.has_value()) << "a foreign Arm produced a transaction";
  EXPECT_EQ(rig.core().status().adopted, hc::AuthorityId{});
  EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kIdle);
  EXPECT_EQ(rig.core().status().forwarded_request_id, 0U);
  // Adopted, kG1 stays adopted when a foreign Arm follows, and a trajectory under the foreign
  // identity is not admitted.
  rig.arm(kG1, 5, at_ms(1));
  EXPECT_EQ(last_reason(rig), code(RejectReason::kReplay)) << "the mark did not rise";
  rig.arm_and_hold(kG1, 6, at_ms(10));
  const std::uint64_t forwarded = rig.core().status().forwarded_request_id;
  rig.arm(authority(101, 2, 2), 7, at_ms(30));
  EXPECT_EQ(last_reason(rig), code(RejectReason::kIdentityMismatch));
  EXPECT_EQ(rig.core().status().adopted, kG1);
  EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kHolding);
  EXPECT_EQ(rig.core().status().forwarded_request_id, forwarded);
  EXPECT_EQ(try_admit(rig, {authority(101, 2, 2), 1, 1, offsets(kStart, 0, {0.0})}, at_ms(31)),
            code(RejectReason::kIdentityMismatch));
  rig.arm(kG1, 7, at_ms(32));
  EXPECT_EQ(last_reason(rig), code(RejectReason::kReplay)) << "the mark did not rise";
}

TEST(Core, OlderManagerInstanceRefused) {
  Holding h;
  CoreRig& rig = h.rig;
  rig.reconnect(2, 100, at_ms(5));  // the same instance again
  EXPECT_TRUE(rig.core().link_refused());
  EXPECT_EQ(last_reason(rig), code(RejectReason::kReplay));
  rig.arm(kG2, 99, at_ms(6));
  rig.permit(kG2, at_ms(40).ns, at_ms(6));
  EXPECT_EQ(rig.core().status().rejected, 3U);
  rig.update(at_ms(10));
  EXPECT_EQ(rig.core().status().adopted, hc::AuthorityId{});
  EXPECT_EQ(tx_of(rig.last_).tx.permit.present, 0);
  rig.reconnect(3, 99, at_ms(11));  // an older instance
  EXPECT_TRUE(rig.core().link_refused());
  rig.reconnect(4, 101, at_ms(12));  // a newer one: its own request ids start over
  EXPECT_FALSE(rig.core().link_refused());
  rig.arm(authority(101, 2, 2), 1, at_ms(12));
  rig.update(at_ms(20));
  EXPECT_EQ(rig.core().status().adopted, authority(101, 2, 2));
}

TEST(Core, RejectedAttemptLeavesAdmissionIntact) {
  Holding h;
  CoreRig& rig = h.rig;
  const auto pts = offsets(kStart, 0, {0.0, 0.0005, 0.0015, 0.0025, 0.003, 0.003});
  const mi::Header admitted = rig.trajectory({kG1, 1, 1, pts}, at_ms(5));
  rig.update(at_ms(10));
  rig.update(at_ms(20));
  // A replay of the admitted request and a fresh one while executing.
  const mi::Header replay = rig.trajectory({kG1, 1, 1, pts}, at_ms(21));
  const mi::Header busy = rig.trajectory({kG1, 2, 2, offsets(kStart, 0, {0.0})}, at_ms(21));
  const auto rejects = rig.records<RejectRecord>();
  ASSERT_EQ(rejects.size(), 2U);
  EXPECT_EQ(rejects[0].reason, RejectReason::kReplay);
  EXPECT_EQ(rejects[0].msg_seq, replay.msg_seq);
  EXPECT_EQ(rejects[0].trajectory_id, 1U);
  EXPECT_EQ(rejects[1].reason, RejectReason::kBusy);
  EXPECT_EQ(rejects[1].msg_seq, busy.msg_seq);
  EXPECT_EQ(rejects[1].link_session, rig.link_session());
  EXPECT_EQ(rejects[1].manager, kG1.manager.value);
  EXPECT_EQ(rejects[1].session, kG1.session.value);
  EXPECT_EQ(rejects[1].generation, kG1.generation.value);
  const auto admits = rig.records<AdmitRecord>();
  ASSERT_EQ(admits.size(), 1U);
  EXPECT_EQ(admits[0].msg_seq, admitted.msg_seq);
  EXPECT_EQ(admits[0].trajectory_id, 1U);
  EXPECT_EQ(admits[0].generation, kG1.generation.value);
  for (std::uint32_t i = 2; i < pts.size(); ++i) {
    const Output o = rig.update(at_ms(30 + 10 * (i - 2)));
    EXPECT_EQ(tx_of(o).point_index, i);
    EXPECT_EQ(tx_of(o).trajectory_id, 1U);
    EXPECT_EQ(positions(o), pts[i]);
  }
  EXPECT_EQ(rig.core().status().trajectory_id, 1U);
}

TEST(Core, EndLimitFreezesOutput) {
  Holding h;
  CoreRig& rig = h.rig;
  const auto pts = offsets(kStart, 0, {0.0, 0.0005, 0.0015, 0.0025, 0.003, 0.003});
  TrajectorySpec s{kG1, 1, 1, pts};
  s.end_limit_ns = at_ms(5).ns + 6 * kTns;
  ASSERT_EQ(try_admit(rig, s, at_ms(5)), 0);
  rig.update(at_ms(10));
  const Output last = rig.update(at_ms(20));  // point 1
  // The next update comes at end_limit with four points still unwritten.
  rig.permit(kG1, at_ms(100).ns, at_ms(65));
  for (const std::int64_t ms : {65, 75, 85}) {
    const Output o = rig.update(at_ms(ms));
    EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kEndLimitExceeded);
    EXPECT_EQ(seq_of(o), seq_of(last));
    EXPECT_EQ(positions(o), pts[1]);
    EXPECT_EQ(tx_of(o).point_index, 1U);
    EXPECT_EQ(tx_of(o).tx.permit.expires_ns, bits(at_ms(100).ns));
    EXPECT_EQ(tx_of(o).digest, hc::transaction_digest(tx_of(o).tx));
    EXPECT_TRUE(rig.core().cycle_record().written);
    EXPECT_FALSE(rig.core().cycle_record().suppressed);
  }
  EXPECT_EQ(try_admit(rig, {kG1, 2, 2, offsets(pts[1], 0, {0.0})}, at_ms(86)),
            code(RejectReason::kBusy));
}

// R6: after end_limit the output repeats the last transaction the HAL confirmed.
// Point 2 was written whole but refused, so point 1's transaction is repeated, under its own seq.
TEST(Core, EndLimitRepeatsTheLastConfirmedTransaction) {
  Holding h;
  CoreRig& rig = h.rig;
  const auto pts = offsets(kStart, 0, {0.0, 0.0005, 0.0015, 0.0025, 0.003, 0.003});
  TrajectorySpec s{kG1, 1, 1, pts};
  s.end_limit_ns = at_ms(5).ns + 6 * kTns;
  ASSERT_EQ(try_admit(rig, s, at_ms(5)), 0);
  rig.update(at_ms(10));
  const Output confirmed = rig.update(at_ms(20));  // point 1
  const Output refused = rig.update(at_ms(30));    // point 2
  ASSERT_EQ(tx_of(refused).point_index, 2U) << "INCONCLUSIVE";
  rig.next_verdict_ = hc::HalVerdict::kPermitExpired;
  rig.permit(kG1, at_ms(100).ns, at_ms(65));
  for (const std::int64_t ms : {65, 75}) {
    const Output o = rig.update(at_ms(ms));
    EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kEndLimitExceeded);
    EXPECT_EQ(seq_of(o), seq_of(confirmed)) << ms << " ms: not the last confirmed transaction";
    EXPECT_EQ(positions(o), pts[1]) << ms << " ms";
    EXPECT_EQ(tx_of(o).point_index, 1U) << ms << " ms";
    EXPECT_EQ(tx_of(o).tx.permit.expires_ns, bits(at_ms(100).ns));
    EXPECT_EQ(tx_of(o).digest, hc::transaction_digest(tx_of(o).tx));
    // Status reports the transaction repeated, not the refused point.
    EXPECT_EQ(rig.core().status().output, positions(o)) << ms << " ms: Status.output";
    EXPECT_EQ(rig.core().status().progress_seq, seq_of(o)) << ms << " ms";
  }
  EXPECT_EQ(rig.core().status().point_index, 1U);
}

// R5-L3: the deadline is checked before a confirmation can enter final_hold.
// The terminal point is written at 60 ms, refused at 70 ms and confirmed by the update at `at`.
// Before end_limit that update enters final_hold.
// At or after end_limit it gives end_limit_exceeded, which repeats the terminal transaction: the
// HAL confirmed it, so it is the last confirmed transaction (R6).
struct LateTerminal {
  CoreRig& rig;
  std::vector<mi::Point> pts;
  Output terminal;
  Output confirming;
};
LateTerminal confirm_terminal_at(Holding& h, rc::MonoTime at) {
  CoreRig& rig = h.rig;
  LateTerminal r{rig, offsets(kStart, 0, {0.0, 0.0005, 0.0015, 0.0025, 0.003, 0.003}), {}, {}};
  TrajectorySpec s{kG1, 1, 1, r.pts};
  s.end_limit_ns = at_ms(80).ns;
  EXPECT_EQ(try_admit(rig, s, at_ms(5)), 0);
  for (const std::int64_t ms : {10, 20, 30, 40, 50}) rig.update(at_ms(ms));
  r.terminal = rig.update(at_ms(60));
  EXPECT_EQ(tx_of(r.terminal).point_index, 5U) << "INCONCLUSIVE";
  rig.next_verdict_ = hc::HalVerdict::kPermitExpired;
  const Output resent = rig.update(at_ms(70));
  EXPECT_EQ(seq_of(resent), seq_of(r.terminal)) << "INCONCLUSIVE";
  EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kExecuting) << "INCONCLUSIVE";
  // The HAL applies the re-send of 70 ms; its kSend record reaches the update at `at`.
  r.confirming = rig.update(at);
  return r;
}

TEST(Core, TerminalConfirmedJustBeforeEndLimitEntersFinalHold) {
  Holding h;
  const LateTerminal r = confirm_terminal_at(h, at_ms(80) - rc::Duration{1});
  const mi::Status s = r.rig.core().status();
  EXPECT_EQ(s.output_state, mi::OutputState::kFinalHold);
  EXPECT_GT(seq_of(r.confirming), seq_of(r.terminal)) << "final_hold writes a fresh seq";
  EXPECT_EQ(positions(r.confirming), r.pts[5]);
  EXPECT_EQ(s.point_index, 5U);
}

TEST(Core, TerminalConfirmedAtOrAfterEndLimitIsEndLimitExceeded) {
  for (const rc::MonoTime at : {at_ms(80), at_ms(80) + rc::Duration{1}, at_ms(85)}) {
    Holding h;
    const LateTerminal r = confirm_terminal_at(h, at);
    const std::int64_t ns = (at - at_ms(80)).ns;
    const mi::Status s = r.rig.core().status();
    EXPECT_EQ(s.output_state, mi::OutputState::kEndLimitExceeded) << ns << " ns past end_limit";
    EXPECT_EQ(seq_of(r.confirming), seq_of(r.terminal)) << ns << " ns: not the terminal tx";
    EXPECT_EQ(positions(r.confirming), r.pts[5]) << ns;
    EXPECT_EQ(tx_of(r.confirming).point_index, 5U) << ns;
    EXPECT_EQ(s.point_index, 5U) << ns;
    EXPECT_EQ(s.output, r.pts[5]) << ns;
    EXPECT_FALSE(s.goal_reached) << ns;
    // It stays there, repeating the terminal transaction.
    const Output next = r.rig.update(at + kT);
    EXPECT_EQ(r.rig.core().status().output_state, mi::OutputState::kEndLimitExceeded) << ns;
    EXPECT_EQ(seq_of(next), seq_of(r.terminal)) << ns;
  }
}

// After end_limit the output repeats only what counts as written: a point whose write was torn is
// never written at or after end_limit (R6, B6b).
TEST(Core, EndLimitNeverWritesATornPoint) {
  Holding h;
  CoreRig& rig = h.rig;
  const auto pts = offsets(kStart, 0, {0.0, 0.0005, 0.0015, 0.0025, 0.003, 0.003});
  TrajectorySpec s{kG1, 1, 1, pts};
  s.end_limit_ns = at_ms(5).ns + 6 * kTns;
  ASSERT_EQ(try_admit(rig, s, at_ms(5)), 0);
  rig.update(at_ms(10));
  const Output last = rig.update(at_ms(20));  // point 1, written whole
  const Output torn = rig.update(at_ms(30));  // point 2, torn, refused by the HAL
  ASSERT_EQ(tx_of(torn).point_index, 2U) << "INCONCLUSIVE";
  rig.core().write_failed();
  rig.next_verdict_ = hc::HalVerdict::kTornSnapshot;
  for (const std::int64_t ms : {65, 75}) {
    const Output o = rig.update(at_ms(ms));
    EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kEndLimitExceeded);
    EXPECT_EQ(seq_of(o), seq_of(last)) << "a torn transaction written after end_limit";
    EXPECT_EQ(positions(o), pts[1]) << ms << " ms";
    EXPECT_EQ(tx_of(o).point_index, 1U) << ms << " ms";
    EXPECT_EQ(tx_of(o).digest, hc::transaction_digest(tx_of(o).tx));
  }
}

TEST(Core, PermitRelayedNeverExtended) {
  Holding h;
  CoreRig& rig = h.rig;
  // The permit sent at 0 ms expires at 40 ms: relayed as is, before and after its expiry.
  for (int k = 1; k < 10; ++k) {
    const SealedTransaction s = tx_of(rig.update(at_ms(10 * k)));
    EXPECT_EQ(s.tx.permit.present, hc::kPresent);
    EXPECT_EQ(s.tx.permit.id, kG1);
    EXPECT_EQ(s.tx.permit.expires_ns, bits(at_ms(40).ns)) << k;
  }
  // The newest permit wins even with an earlier expiry or another generation.
  rig.permit(kG1, at_ms(30).ns, at_ms(95));
  EXPECT_EQ(tx_of(rig.update(at_ms(100))).tx.permit.expires_ns, bits(at_ms(30).ns));
  rig.permit(kG2, at_ms(140).ns, at_ms(105));
  const SealedTransaction s = tx_of(rig.update(at_ms(110)));
  EXPECT_EQ(s.tx.permit.id, kG2);
  EXPECT_EQ(s.tx.permit.expires_ns, bits(at_ms(140).ns));
  EXPECT_EQ(s.tx.setpoint.id, kG1);
}

TEST(Core, RevokeClearsPermit) {
  Holding h;
  CoreRig& rig = h.rig;
  ASSERT_EQ(tx_of(h.hold).tx.permit.present, hc::kPresent);
  rig.revoke(at_ms(5));
  for (int k = 1; k < 5; ++k) {
    const SealedTransaction s = tx_of(rig.update(at_ms(10 * k)));
    EXPECT_EQ(s.tx.permit.present, 0);
    EXPECT_EQ(s.tx.permit.id, hc::AuthorityId{});
    EXPECT_EQ(s.tx.permit.expires_ns, 0U);
    EXPECT_EQ(s.tx.setpoint.id, kG1);
  }
}

TEST(Core, ForwardedRequestIdStrictlyIncreases) {
  CoreRig rig;
  std::vector<std::uint64_t> forwarded;
  for (std::uint64_t r = 1; r <= 3; ++r) {
    rig.arm(kG1, r, at_ms(0));
    forwarded.push_back(rig.core().status().forwarded_request_id);
  }
  rig.arm(kG1, 4, at_ms(50));
  forwarded.push_back(rig.core().status().forwarded_request_id);
  const auto t0 = static_cast<std::uint64_t>(at_ms(0).ns);
  EXPECT_EQ(forwarded, (std::vector<std::uint64_t>{t0, t0 + 1, t0 + 2,
                                                   static_cast<std::uint64_t>(at_ms(50).ns)}));
  // A clock at or before 0 still gives a non-zero, increasing id.
  CoreRig early;
  early.arm(kG1, 1, rc::MonoTime{0});
  EXPECT_EQ(early.core().status().forwarded_request_id, 1U);
  early.arm(kG1, 2, rc::MonoTime{-5});
  EXPECT_EQ(early.core().status().forwarded_request_id, 2U);
}

TEST(Core, OriginEchoedNotTrusted) {
  std::vector<std::vector<Joints>> written;
  for (const std::uint16_t origin : {std::uint16_t{0}, std::uint16_t{7}}) {
    Holding h;
    TrajectorySpec s{kG1, 1, 1, offsets(kStart, 0, {0.0, 0.0005, 0.0015, 0.002, 0.002})};
    s.origin = origin;
    ASSERT_EQ(try_admit(h.rig, s, at_ms(5)), 0);
    EXPECT_EQ(h.rig.core().status().origin, origin);
    std::vector<Joints> w;
    for (int k = 1; k < 8; ++k) w.push_back(positions(h.rig.update(at_ms(10 * k))));
    written.push_back(w);
    // A rejected one changes neither the outcome nor the echo.
    TrajectorySpec bad = s;
    bad.trajectory_id = bad.request_seq = 2;
    bad.origin = 9;
    EXPECT_EQ(try_admit(h.rig, bad, at_ms(80)) != 0, true);
    EXPECT_EQ(h.rig.core().status().origin, origin);
  }
  EXPECT_EQ(written[0], written[1]);
}

TEST(Core, EvalRecordNeedsDigestAndNewerOrdinal) {
  Holding h{false};
  CoreRig& rig = h.rig;
  const auto record = [](std::uint64_t ordinal) {
    EvalRecord e{ordinal, 40 + ordinal, 1000 + ordinal, 0, 0};
    e.digest = hc::evaluation_digest(e.ordinal, e.seq, e.ns, e.verdict);
    return e;
  };
  struct Case {
    EvalRecord eval;
    bool ok;
  };
  EvalRecord torn = record(9);
  torn.digest ^= 1U;
  // The first sealed record after activation is the baseline; 10 after 8 is one past a gap, and
  // then 9 is older.
  const std::vector<Case> cases{
      {record(7), true},  {record(8), true},  {record(8), false}, {torn, false},
      {record(10), true}, {record(9), false}, {record(11), true},
  };
  std::int64_t t = 10;
  for (const Case& c : cases) {
    rig.view_.eval = c.eval;
    rig.update(at_ms(t));
    t += 10;
    const CycleRecord r = rig.core().cycle_record();
    EXPECT_EQ(r.hal_eval_ok, c.ok) << c.eval.ordinal;
    if (c.ok) {
      EXPECT_EQ(r.hal_eval_ordinal, c.eval.ordinal);
      EXPECT_EQ(r.hal_eval_seq, c.eval.seq);
      EXPECT_EQ(r.hal_eval_ns, c.eval.ns);
    }
    EXPECT_EQ(rig.core().status().hal_eval_ok, c.ok) << c.eval.ordinal;
  }
  EXPECT_EQ(rig.core().status().hal_eval_gaps, 1U);
  // After a reactivation any valid ordinal is the baseline again.
  rig.core().on_activate(kStart);
  rig.view_.eval = record(3);
  rig.update(at_ms(t));
  EXPECT_TRUE(rig.core().cycle_record().hal_eval_ok);
}

TEST(Core, StatusVerdictIsTheAcceptedRecord) {
  // Status.hal_verdict is the verdict of the last evaluation record accepted, never one whose seal
  // failed.
  Holding h{false};
  CoreRig& rig = h.rig;
  EvalRecord good{4, 40, 1000, static_cast<std::uint8_t>(hc::HalVerdict::kNoPermit), 0};
  good.digest = hc::evaluation_digest(good.ordinal, good.seq, good.ns, good.verdict);
  rig.view_.eval = good;
  rig.update(at_ms(10));
  ASSERT_TRUE(rig.core().cycle_record().hal_eval_ok);
  EXPECT_EQ(rig.core().status().hal_verdict, good.verdict);
  EvalRecord torn{5, 41, 1010, static_cast<std::uint8_t>(hc::HalVerdict::kSend), 0};
  torn.digest = hc::evaluation_digest(torn.ordinal, torn.seq, torn.ns, torn.verdict) ^ 1U;
  rig.view_.eval = torn;
  rig.update(at_ms(20));
  ASSERT_FALSE(rig.core().cycle_record().hal_eval_ok);
  EXPECT_EQ(rig.core().cycle_record().hal_verdict, good.verdict);
  EXPECT_EQ(rig.core().status().hal_verdict, good.verdict);
}

// One torn evaluation record does not freeze the verdict.
// The hardware never writes the missed ordinal again, so the next sealed record with a higher
// ordinal is the new baseline.
TEST(Core, EvalGapRebaselines) {
  Holding h{false};
  CoreRig& rig = h.rig;
  const auto record = [](std::uint64_t ordinal, hc::HalVerdict verdict) {
    const auto v = static_cast<std::uint8_t>(verdict);
    return EvalRecord{ordinal, 40 + ordinal, 1000 + ordinal, v,
                      hc::evaluation_digest(ordinal, 40 + ordinal, 1000 + ordinal, v)};
  };
  const auto send = static_cast<std::uint8_t>(hc::HalVerdict::kSend);
  const auto inhibited = static_cast<std::uint8_t>(hc::HalVerdict::kInhibited);
  rig.view_.eval = record(8, hc::HalVerdict::kSend);
  rig.update(at_ms(10));
  ASSERT_TRUE(rig.core().cycle_record().hal_eval_ok);
  ASSERT_EQ(rig.core().status().hal_verdict, send);
  EvalRecord torn = record(9, hc::HalVerdict::kInhibited);
  torn.digest ^= 1U;
  rig.view_.eval = torn;
  rig.update(at_ms(20));
  EXPECT_FALSE(rig.core().cycle_record().hal_eval_ok);
  EXPECT_FALSE(rig.core().status().hal_eval_ok);
  EXPECT_EQ(rig.core().status().hal_verdict, send) << "a torn record's verdict was taken";
  for (const std::uint64_t ordinal : {10U, 11U}) {
    rig.view_.eval = record(ordinal, hc::HalVerdict::kInhibited);
    rig.update(at_ms(20 + 10 * static_cast<std::int64_t>(ordinal - 9)));
    EXPECT_TRUE(rig.core().cycle_record().hal_eval_ok) << ordinal;
    EXPECT_EQ(rig.core().cycle_record().hal_eval_ordinal, ordinal);
    EXPECT_EQ(rig.core().status().hal_verdict, inhibited)
        << "ordinal " << ordinal << ": the verdict stayed at the record before the gap";
    EXPECT_TRUE(rig.core().status().hal_eval_ok) << ordinal;
  }
  EXPECT_EQ(rig.core().status().hal_eval_gaps, 1U) << "one gap, 8 to 10";
  EXPECT_EQ(rig.core().cycle_record().hal_eval_gaps, 1U);
}

// The HAL restarts its ordinals when the hardware is activated again, which ros2_control allows
// while this controller stays active.
// Within one activation ordinal and evaluation time rise together, so a record whose ordinal is at
// or below the last but whose time is later starts a new activation: it is the new baseline.
// A record at or below the last ordinal and not later in time stays refused.
TEST(Core, NewHalActivationRebaselines) {
  Holding h{false};
  CoreRig& rig = h.rig;
  const auto record = [](std::uint64_t ordinal, std::uint64_t ns, hc::HalVerdict verdict) {
    const auto v = static_cast<std::uint8_t>(verdict);
    return EvalRecord{ordinal, 40 + ordinal, ns, v,
                      hc::evaluation_digest(ordinal, 40 + ordinal, ns, v)};
  };
  const auto kSend = hc::HalVerdict::kSend;
  const auto kInhibited = hc::HalVerdict::kInhibited;
  std::int64_t t = 0;
  const auto step = [&](const EvalRecord& e) {
    rig.view_.eval = e;
    rig.update(at_ms(t += 10));
    return rig.core().cycle_record().hal_eval_ok;
  };
  ASSERT_TRUE(step(record(8, 1000, kSend))) << "INCONCLUSIVE";
  ASSERT_TRUE(step(record(9, 1010, kSend))) << "INCONCLUSIVE";
  // Stale records of the same activation: an older ordinal, or the same one again.
  EXPECT_FALSE(step(record(5, 1005, kInhibited)));
  EXPECT_FALSE(step(record(9, 1010, kInhibited)));
  // The activation record (ordinal 0, time 0) is not later: refused, and nothing changes.
  EXPECT_FALSE(step(record(0, 0, hc::HalVerdict::kNoPermit)));
  EXPECT_EQ(rig.core().status().hal_verdict, static_cast<std::uint8_t>(kSend));
  // The new activation's first evaluation.
  EXPECT_TRUE(step(record(1, 2000, kInhibited))) << "the new activation's record was refused";
  EXPECT_EQ(rig.core().status().hal_verdict, static_cast<std::uint8_t>(kInhibited));
  EXPECT_EQ(rig.core().cycle_record().hal_eval_ordinal, 1U);
  EXPECT_TRUE(step(record(2, 2010, kSend)));
  EXPECT_FALSE(step(record(2, 2010, kInhibited))) << "a repeated record of the new activation";
  EXPECT_FALSE(step(record(9, 1010, kInhibited))) << "a record of the old activation";
  EXPECT_EQ(rig.core().status().hal_eval_gaps, 0U) << "a new activation is not a gap";
}

// Status pairs trajectory_id with a point of that trajectory.
// After a new admission, and while its first point is still suppressed, no point of the previous
// trajectory is reported under the new id.
TEST(Core, StatusPointIndexBelongsToItsTrajectory) {
  Holding h;
  CoreRig& rig = h.rig;
  const Joints base = positions(h.hold);
  const auto first = offsets(base, 1, {0.0, 0.0005, 0.001});
  rig.trajectory({kG1, 1, 1, first}, at_ms(10));
  for (const std::int64_t t : {10, 20, 30, 40}) rig.update(at_ms(t));
  ASSERT_EQ(rig.core().status().output_state, mi::OutputState::kFinalHold);
  ASSERT_EQ(rig.core().status().trajectory_id, 1U);
  ASSERT_EQ(rig.core().status().point_index, 2U);
  rig.trajectory({kG1, 2, 2, offsets(first.back(), 1, {0.0009, 0.0009})}, at_us(40'100));
  ASSERT_TRUE(rig.records<RejectRecord>().empty()) << last_reason(rig);
  EXPECT_EQ(rig.core().status().trajectory_id, 2U);
  EXPECT_EQ(rig.core().status().point_index, 0U) << "admitted, nothing of trajectory 2 written";
  rig.update(at_ms(42));
  ASSERT_TRUE(rig.core().cycle_record().suppressed) << "INCONCLUSIVE: point 0 not suppressed";
  EXPECT_EQ(rig.core().status().trajectory_id, 2U);
  EXPECT_EQ(rig.core().status().point_index, 0U) << "suppressed, nothing of trajectory 2 written";
  // Status.point_index is the last point the HAL confirmed, one update behind the point written.
  const std::vector<std::int64_t> times{45, 55, 65};
  const std::vector<std::uint32_t> confirmed{0, 0, 1};
  for (std::size_t k = 0; k < times.size(); ++k) {
    rig.update(at_ms(times[k]));
    EXPECT_EQ(rig.core().status().trajectory_id, 2U) << times[k] << " ms";
    EXPECT_EQ(rig.core().status().point_index, confirmed[k]) << times[k] << " ms";
  }
  EXPECT_EQ(rig.core().status().output_state, mi::OutputState::kFinalHold);
}

TEST(Core, CycleRecordCarriesTransaction) {
  Holding h;
  CoreRig& rig = h.rig;
  rig.view_.applied_seq = 77;
  rig.view_.arm_state = kArmed;
  const Output o = rig.update(at_ms(10));
  const CycleRecord r = rig.core().cycle_record();
  const SealedTransaction& s = tx_of(o);
  EXPECT_EQ(r.t_ns, at_ms(10).ns);
  EXPECT_EQ(r.epoch, rig.epoch());
  EXPECT_TRUE(r.written);
  EXPECT_EQ(r.seq, s.tx.setpoint.snapshot.source_seq);
  EXPECT_EQ(r.manager, kG1.manager.value);
  EXPECT_EQ(r.session, kG1.session.value);
  EXPECT_EQ(r.generation, kG1.generation.value);
  EXPECT_EQ(r.output_state, mi::OutputState::kHolding);
  EXPECT_EQ(r.positions, s.tx.setpoint.snapshot.position);
  for (std::size_t j = 0; j < kJoints; ++j) EXPECT_EQ(r.measured_urad[j], to_urad(kStart[j]));
  EXPECT_EQ(r.permit_present, hc::kPresent);
  EXPECT_EQ(r.permit_generation, kG1.generation.value);
  EXPECT_EQ(r.permit_expires_ns, at_ms(40).ns);
  EXPECT_EQ(r.forwarded_request_id, s.tx.arm.request_id);
  EXPECT_EQ(r.hal_applied_seq, 77U);
  EXPECT_EQ(r.hal_sampled_ns, at_ms(10).ns);
  EXPECT_EQ(r.hal_arm_state, kArmed);
  EXPECT_EQ(to_urad(1.0000004), 1'000'000);
  EXPECT_EQ(to_urad(-0.0000026), -3);
  EXPECT_EQ(to_urad(std::nan("")), std::numeric_limits<std::int64_t>::min());
}

TEST(Core, StatusLeavesTransportCountersZero) {
  // R5: the shell owns these.
  Holding h;
  h.rig.view_.faults = 0x5;
  h.rig.view_.stop = {1, 2, 3, 0, 0, 1};
  h.rig.update(at_ms(10));
  const mi::Status s = h.rig.core().status();
  EXPECT_EQ(s.torn_writes, 0U);
  EXPECT_EQ(s.status_overwrites, 0U);
  EXPECT_EQ(s.refused_connections, 0U);
  EXPECT_EQ(s.link_drops, 0U);
  EXPECT_EQ(s.trace_drops, 0U);
  EXPECT_EQ(s.controller_ns, at_ms(10).ns);
  EXPECT_EQ(s.output, kStart);
  EXPECT_EQ(s.measured, kStart);
  EXPECT_EQ(s.hal_faults, 0x5U);
  EXPECT_EQ(s.hal_stop, (std::array<std::uint8_t, kJoints>{1, 2, 3, 0, 0, 1}));
  EXPECT_EQ(s.progress_seq, h.rig.core().cycle_record().seq);
}

TEST(Core, RejectReasonNames) {
  EXPECT_STREQ(to_string(RejectReason::kReplay), "replay");
  EXPECT_STREQ(to_string(RejectReason::kBusy), "busy");
  EXPECT_STREQ(to_string(RejectReason::kEndLimitTooSoon), "end_limit_too_soon");
}

// Status counts the HAL's verdicts on a transaction that relayed a permit for another identity
// than its setpoint's, each only once its evaluation record names that transaction's seq.
TEST(Core, CountsVerdictsOnAForeignPermit) {
  Holding h;
  CoreRig& rig = h.rig;
  auto counts = [&] {
    const mi::Status s = rig.core().status();
    return std::pair{s.hal_sends_after_foreign, s.hal_refusals_foreign};
  };
  using Counts = std::pair<std::uint64_t, std::uint64_t>;
  rig.next_verdict_ = hc::HalVerdict::kIdentityMismatch;
  rig.update(at_ms(10));
  rig.update(at_ms(20));
  EXPECT_EQ(counts(), Counts(0, 0)) << "verdicts on the own permit";
  rig.permit(authority(100, 1, 9), at_ms(500).ns, at_ms(25));
  rig.update(at_ms(30));
  EXPECT_EQ(counts(), Counts(0, 0)) << "the send evaluated here is of the own permit's write";
  rig.next_verdict_ = hc::HalVerdict::kIdentityMismatch;
  rig.update(at_ms(40));
  EXPECT_EQ(counts(), Counts(0, 1));
  rig.update(at_ms(50));
  EXPECT_EQ(counts(), Counts(1, 1)) << "a send of the foreign permit's write";
  rig.next_verdict_ = hc::HalVerdict::kNoPermit;
  rig.update(at_ms(60));
  EXPECT_EQ(counts(), Counts(1, 1)) << "another refusal";
  // A record of another seq than the last write is not that write's verdict.
  rig.auto_eval_ = false;
  const std::uint64_t other = seq_of(rig.last_) + 7;
  const auto send = static_cast<std::uint8_t>(hc::HalVerdict::kSend);
  const auto ns = static_cast<std::uint64_t>(at_ms(70).ns);
  rig.view_.eval = EvalRecord{100, other, ns, send, hc::evaluation_digest(100, other, ns, send)};
  rig.update(at_ms(70));
  ASSERT_TRUE(rig.core().cycle_record().hal_eval_ok) << "INCONCLUSIVE";
  EXPECT_EQ(counts(), Counts(1, 1));
}

// An accepted record that names another seq than the previous update's write is a verdict on no
// known write: Status counts it as unattributed, and its verdict as neither send nor refusal.
TEST(Core, RecordOfAnotherSeqIsUnattributed) {
  Holding h{false};
  CoreRig& rig = h.rig;
  const auto send = static_cast<std::uint8_t>(hc::HalVerdict::kSend);
  const auto record = [&](std::uint64_t ordinal, std::uint64_t seq, std::int64_t ms) {
    const auto ns = static_cast<std::uint64_t>(at_ms(ms).ns);
    return EvalRecord{ordinal, seq, ns, send, hc::evaluation_digest(ordinal, seq, ns, send)};
  };
  rig.view_.eval = record(5, seq_of(h.hold), 10);
  rig.update(at_ms(10));
  ASSERT_TRUE(rig.core().cycle_record().hal_eval_ok) << "INCONCLUSIVE";
  rig.view_.eval = record(6, seq_of(rig.last_), 20);
  rig.update(at_ms(20));
  EXPECT_EQ(rig.core().status().hal_evals_unattributed, 0U) << "the previous write's record";
  rig.view_.eval = record(7, seq_of(rig.last_) + 5, 30);
  rig.update(at_ms(30));
  ASSERT_TRUE(rig.core().cycle_record().hal_eval_ok) << "INCONCLUSIVE";
  EXPECT_EQ(rig.core().status().hal_evals_unattributed, 1U);
  EXPECT_EQ(rig.core().status().hal_eval_gaps, 0U) << "the ordinals have no gap";
}

// Ordinals that restart (the HAL activated again) lose the verdicts between the last record read
// and the restart, so the first record of the new activation counts as unattributed.
TEST(Core, RestartedOrdinalsAreUnattributed) {
  Holding h{false};
  CoreRig& rig = h.rig;
  const auto send = static_cast<std::uint8_t>(hc::HalVerdict::kSend);
  const auto record = [&](std::uint64_t ordinal, std::int64_t ms) {
    const std::uint64_t seq = seq_of(rig.last_);
    const auto ns = static_cast<std::uint64_t>(at_ms(ms).ns);
    return EvalRecord{ordinal, seq, ns, send, hc::evaluation_digest(ordinal, seq, ns, send)};
  };
  rig.view_.eval = record(40, 10);
  rig.update(at_ms(10));
  rig.view_.eval = record(41, 20);
  rig.update(at_ms(20));
  EXPECT_EQ(rig.core().status().hal_evals_unattributed, 0U);
  rig.view_.eval = record(1, 30);
  rig.update(at_ms(30));
  ASSERT_TRUE(rig.core().cycle_record().hal_eval_ok) << "INCONCLUSIVE: the restart was not taken";
  EXPECT_EQ(rig.core().status().hal_evals_unattributed, 1U);
}

// Once a write relayed a permit for another identity, a send on any later write counts, whatever
// permit that write carried: the controller going back to the own permit is motion during the
// block.
TEST(Core, SendAfterAForeignPermitCountsUnderAnyPermit) {
  Holding h;
  CoreRig& rig = h.rig;
  rig.permit(authority(100, 1, 9), at_ms(500).ns, at_ms(15));
  rig.update(at_ms(20));
  rig.permit(kG1, at_ms(500).ns, at_ms(25));
  rig.next_verdict_ = hc::HalVerdict::kIdentityMismatch;
  rig.update(at_ms(30));
  ASSERT_EQ(rig.core().status().hal_refusals_foreign, 1U) << "INCONCLUSIVE";
  EXPECT_EQ(rig.core().status().hal_sends_after_foreign, 0U);
  rig.update(at_ms(40));
  EXPECT_EQ(rig.core().status().hal_sends_after_foreign, 1U) << "a send under the own permit again";
}

// A point written again keeps its seq when the permit changes, so a record of that seq answers one
// of two writes under different permits: it is unattributed, never a send under either.
TEST(Core, RecordOfASeqWrittenUnderTwoPermitsIsUnattributed) {
  Holding h{false};
  CoreRig& rig = h.rig;
  const auto record = [](std::uint64_t ordinal, std::uint64_t seq, hc::HalVerdict verdict) {
    const auto v = static_cast<std::uint8_t>(verdict);
    return EvalRecord{ordinal, seq, 1000 + ordinal, v,
                      hc::evaluation_digest(ordinal, seq, 1000 + ordinal, v)};
  };
  const Joints base = positions(h.hold);
  const auto pts = offsets(base, 1, {0.0, 0.0005, 0.0015, 0.0025, 0.003});
  rig.trajectory({kG1, 1, 1, pts}, at_ms(10));
  rig.view_.eval = record(1, seq_of(h.hold), hc::HalVerdict::kSend);
  const Output p0 = rig.update(at_ms(10));
  rig.view_.eval = record(2, seq_of(p0), hc::HalVerdict::kSend);
  const Output p1 = rig.update(at_ms(20));
  ASSERT_EQ(tx_of(p1).point_index, 1U) << "INCONCLUSIVE";
  rig.permit(authority(100, 1, 9), at_ms(500).ns, at_ms(25));
  const Output again = rig.update(at_ms(30));
  ASSERT_FALSE(rig.core().cycle_record().hal_eval_ok) << "INCONCLUSIVE";
  ASSERT_EQ(seq_of(again), seq_of(p1)) << "INCONCLUSIVE: point 1 was not written again";
  ASSERT_EQ(tx_of(again).tx.permit.id.generation.value, 9U) << "INCONCLUSIVE";
  const std::uint64_t before = rig.core().status().hal_evals_unattributed;
  rig.view_.eval = record(3, seq_of(p1), hc::HalVerdict::kSend);
  rig.update(at_ms(40));
  ASSERT_TRUE(rig.core().cycle_record().hal_eval_ok) << "INCONCLUSIVE";
  EXPECT_EQ(rig.core().status().hal_sends_after_foreign, 0U);
  EXPECT_EQ(rig.core().status().hal_evals_unattributed, before + 1);
}

// A record of a later write skips the writes before it.
// The HAL evaluates the command interfaces once per write() and numbers each evaluation, so a
// skipped write was either overwritten before any evaluation, and never acted on, or evaluated
// under a record the controller never read, which shows as a jump in the ordinals.
// With `jump` the record comes two ordinals after the last one.
struct SkipCounts {
  std::uint64_t gaps{0};
  std::uint64_t unattributed{0};
};
SkipCounts counts_after_a_skip(bool jump) {
  Holding h{false};
  CoreRig& rig = h.rig;
  const auto record = [](std::uint64_t ordinal, std::uint64_t seq, hc::HalVerdict verdict) {
    const auto v = static_cast<std::uint8_t>(verdict);
    return EvalRecord{ordinal, seq, 1000 + ordinal, v,
                      hc::evaluation_digest(ordinal, seq, 1000 + ordinal, v)};
  };
  rig.view_.eval = record(1, seq_of(h.hold), hc::HalVerdict::kSend);
  const Output held = rig.update(at_ms(10));
  EXPECT_TRUE(held.tx.has_value()) << "INCONCLUSIVE: nothing was written at 10 ms";
  const Joints base = positions(h.hold);
  rig.trajectory({kG1, 1, 1, offsets(base, 1, {0.0, 0.0005})}, at_ms(15));
  const Output p0 = rig.update(at_ms(20));
  EXPECT_NE(seq_of(p0), seq_of(held)) << "INCONCLUSIVE: the first point was not written";
  const SkipCounts before{rig.core().status().hal_eval_gaps,
                          rig.core().status().hal_evals_unattributed};
  rig.view_.eval = record(jump ? 3 : 2, seq_of(p0), hc::HalVerdict::kSend);
  rig.update(at_ms(30));
  EXPECT_TRUE(rig.core().cycle_record().hal_eval_ok) << "INCONCLUSIVE";
  return {rig.core().status().hal_eval_gaps - before.gaps,
          rig.core().status().hal_evals_unattributed - before.unattributed};
}

// The write at 10 ms was overwritten by the first point before the HAL evaluated it.
TEST(Core, SkippedWriteWithoutAnEvaluationCountsNothing) {
  const SkipCounts c = counts_after_a_skip(false);
  EXPECT_EQ(c.gaps, 0U);
  EXPECT_EQ(c.unattributed, 0U);
}

// The write at 10 ms was evaluated under a record the controller never read: that verdict is a gap.
TEST(Core, SkippedWriteWithAnEvaluationCountsAGap) {
  const SkipCounts c = counts_after_a_skip(true);
  EXPECT_EQ(c.gaps, 1U);
  EXPECT_EQ(c.unattributed, 0U);
}

}  // namespace
}  // namespace trajectory_core::testing
