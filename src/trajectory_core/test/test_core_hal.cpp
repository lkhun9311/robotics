// SPDX-License-Identifier: Apache-2.0
// ControllerCore's transactions applied to a real hal_contract::Hal over the in-process
// DirectBackend, one fake clock, the HAL's evaluation record fed back like hal/eval_*.
#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "core_rig.hpp"
#include "direct_backend/direct_backend.hpp"
#include "hal_contract/hal.hpp"
#include "hal_contract/transaction.hpp"
#include "runtime_core/capability.hpp"
#include "runtime_core/guard.hpp"

namespace trajectory_core::testing {
namespace {

namespace db = direct_backend;

constexpr rc::Duration kW = rc::milliseconds(2);
const hc::AuthorityId kG1 = authority(100, 1, 1);

rc::JointLimits<kJoints> limits() {
  rc::JointLimits<kJoints> l{};
  for (std::size_t j = 0; j < kJoints; ++j) {
    l.pos_min[j] = test_config().position_min[j];
    l.pos_max[j] = test_config().position_max[j];
    l.vel_max[j] = 1.0;
    l.acc_max[j] = 10.0;
  }
  return l;
}

std::unique_ptr<db::DirectBackend> make_backend() {
  db::DirectConfig c{};
  c.start_position = kStart;
  c.max_feedback_age = rc::milliseconds(30);
  return std::make_unique<db::DirectBackend>(c);
}

class HalRig {
 public:
  HalRig()
      : backend_(make_backend()),
        direct_(backend_.get()),
        hal_(std::move(backend_), rc::Requirements{true, true, true, true, true},
             rc::GuardConfig{kT, rc::milliseconds(30)}, limits()) {
    advance_to(kT0 - rc::milliseconds(200));
    settle(hal_.configure(now_));
    settle(hal_.activate(now_));
  }

  struct Step {
    Output out;
    std::optional<hc::HalVerdict> verdict;
  };

  // One controller update at `t`: read the HAL, update the core, apply its transaction.
  Step cycle(rc::MonoTime t) {
    advance_to(t);
    const hc::Feedback fb = hal_.read(t);
    HalView& v = core.view_;
    v.measured = fb.position;
    v.velocity = fb.velocity;
    v.arm_state = static_cast<std::uint8_t>(hal_.arm_state());
    v.armed_request_id = hal_.armed_request_id();
    v.applied_seq = fb.group_applied_source_seq.value_or(0);
    v.sampled_at = fb.sampled_at;
    v.eval = eval_;
    core.auto_sample_ = false;
    core.auto_eval_ = false;
    Step s{core.update(t), {}};
    if (s.out.tx) {
      s.verdict = hc::apply_transaction(hal_, s.out.tx->tx, s.out.tx->digest, last_request_id_, t);
      // The shell saw a command interface write fail, though the HAL read the whole transaction
      // (the failed write targeted an interface that already held its value).
      if (tear_after_send && s.verdict == hc::HalVerdict::kSend) {
        tear_after_send = false;
        core.core().write_failed();
      }
      ++ordinal_;
      const std::uint64_t seq = s.out.tx->tx.setpoint.snapshot.source_seq;
      const auto ns = static_cast<std::uint64_t>(t.ns);
      const auto verdict = static_cast<std::uint8_t>(*s.verdict);
      eval_ =
          EvalRecord{ordinal_, seq, ns, verdict, hc::evaluation_digest(ordinal_, seq, ns, verdict)};
    }
    return s;
  }

  // Arms kG1 at `t` and cycles every T until the hold is frozen and sent under a permit.
  // Returns the time of the last cycle.
  rc::MonoTime arm_and_hold(rc::MonoTime t) {
    core.arm(kG1, 1, t);
    for (int k = 0; k < 20; ++k, t = t + kT) {
      core.permit(kG1, (t + rc::milliseconds(40)).ns, t);
      const Step s = cycle(t);
      if (core.core().status().output_state == mi::OutputState::kHolding &&
          s.verdict == hc::HalVerdict::kSend) {
        return t;
      }
    }
    ADD_FAILURE() << "never held under a permit";
    return t;
  }

  // A permit open for 40 ms, then one cycle.
  Step renewed_cycle(rc::MonoTime t) {
    core.permit(kG1, (t + rc::milliseconds(40)).ns, t);
    return cycle(t);
  }

  CoreRig core;
  bool tear_after_send{false};
  hc::Hal& hal() { return hal_; }

 private:
  void advance_to(rc::MonoTime t) {
    while (next_step_ <= t) {
      direct_->step(next_step_);
      next_step_ = next_step_ + kW;
    }
    now_ = t;
  }
  void settle(hc::OpHandle h) {
    for (int k = 0; k < 2000 && hal_.op_state(h) == hc::OpState::kPending; ++k) {
      advance_to(now_ + kW);
    }
    ASSERT_EQ(hal_.op_state(h), hc::OpState::kSucceeded) << "INCONCLUSIVE: HAL bring-up failed";
  }

  std::unique_ptr<db::DirectBackend> backend_;
  db::DirectBackend* direct_;
  hc::Hal hal_;
  rc::MonoTime now_{kT0 - rc::milliseconds(300)};
  rc::MonoTime next_step_{kT0 - rc::milliseconds(300)};
  std::uint64_t last_request_id_{0};
  std::uint64_t ordinal_{0};
  EvalRecord eval_{};
};

TEST(Core, LinkDropRevocationNoReconnect) {
  // R5-9: the link drops and nobody reconnects.
  HalRig rig;
  const rc::MonoTime held = rig.arm_and_hold(at_ms(0));
  const HalRig::Step before = rig.renewed_cycle(held + kT);
  ASSERT_EQ(before.verdict, hc::HalVerdict::kSend);
  rig.core.core().observe_epoch(rig.core.epoch() + 1);
  std::vector<SealedTransaction> revocations;
  std::optional<int> inhibited_from;
  for (int k = 0; k < 50; ++k) {
    const rc::MonoTime t = held + rc::milliseconds(20) + rc::Duration{kTns * k};
    const HalRig::Step s = rig.cycle(t);
    ASSERT_TRUE(s.out.tx.has_value()) << k;
    const SealedTransaction& r = *s.out.tx;
    if (k == 0) {
      EXPECT_EQ(rig.core.core().cycle_record().epoch, rig.core.epoch() + 1);
      EXPECT_EQ(s.verdict, hc::HalVerdict::kNoPermit);
    }
    EXPECT_EQ(r.tx.permit.present, 0) << k;
    EXPECT_EQ(r.tx.arm.request_id, 0U) << k;
    EXPECT_EQ(r.digest, hc::transaction_digest(r.tx)) << k;
    // Without approved commands the drives time out and the backend latches its inhibit (C17).
    // From then on kInhibited wins over every other verdict and never goes back to kNoPermit.
    if (s.verdict == hc::HalVerdict::kInhibited && !inhibited_from) inhibited_from = k;
    EXPECT_EQ(s.verdict, inhibited_from ? hc::HalVerdict::kInhibited : hc::HalVerdict::kNoPermit)
        << k;
    revocations.push_back(r);
  }
  RecordProperty("inhibited_from_update", inhibited_from ? *inhibited_from : -1);
  for (std::size_t k = 1; k < revocations.size(); ++k) {
    hc::CommandTransaction a = revocations[k - 1].tx;
    hc::CommandTransaction b = revocations[k].tx;
    EXPECT_LT(a.setpoint.snapshot.source_seq, b.setpoint.snapshot.source_seq) << k;
    a.setpoint.snapshot.source_seq = 0;
    b.setpoint.snapshot.source_seq = 0;
    EXPECT_EQ(hc::transaction_digest(a), hc::transaction_digest(b)) << k;
  }
  // The previous setpoint's identity and positions, repeated.
  EXPECT_EQ(revocations[0].tx.setpoint.id, before.out.tx->tx.setpoint.id);
  EXPECT_EQ(revocations[0].tx.setpoint.snapshot.position,
            before.out.tx->tx.setpoint.snapshot.position);
}

TEST(Core, EarlyUpdateKeepsGuardContinuity) {
  // Updates at 10, 25, 28 and 40 ms after the hold: the early one repeats the previous
  // transaction, which the HAL answers kDuplicate without resetting its guard reference.
  HalRig rig;
  const rc::MonoTime held = rig.arm_and_hold(at_ms(0));
  const Joints hold = rig.core.last_.tx->tx.setpoint.snapshot.position;
  rig.core.trajectory({kG1, 1, 1, offsets(hold, 0, {0.0, 0.0005, 0.0015, 0.0025, 0.003})},
                      held + rc::milliseconds(5));
  std::vector<hc::HalVerdict> verdicts;
  std::vector<std::uint32_t> index;
  for (const std::int64_t ms : {10, 25, 28, 40}) {
    const HalRig::Step s = rig.renewed_cycle(held + rc::milliseconds(ms));
    ASSERT_TRUE(s.verdict.has_value());
    verdicts.push_back(*s.verdict);
    index.push_back(s.out.tx->point_index);
  }
  EXPECT_EQ(verdicts,
            (std::vector<hc::HalVerdict>{hc::HalVerdict::kSend, hc::HalVerdict::kSend,
                                         hc::HalVerdict::kDuplicate, hc::HalVerdict::kSend}));
  EXPECT_EQ(index, (std::vector<std::uint32_t>{0, 1, 1, 2}));
}

TEST(Core, FinalHoldKeepsBackendCommandAlive) {
  // R5-4: a fresh seq every final_hold update keeps the drive's command from timing out.
  HalRig rig;
  rc::MonoTime t = rig.arm_and_hold(at_ms(0));
  const Joints hold = rig.core.last_.tx->tx.setpoint.snapshot.position;
  rig.core.trajectory({kG1, 1, 1, offsets(hold, 0, {0.0, 0.0005, 0.0015, 0.0025, 0.003})},
                      t + rc::milliseconds(5));
  for (int k = 0; k < 5; ++k) {
    t = t + kT;
    ASSERT_EQ(rig.renewed_cycle(t).verdict, hc::HalVerdict::kSend) << "point " << k;
  }
  for (int k = 0; k < 30; ++k) {
    t = t + kT;
    const HalRig::Step s = rig.renewed_cycle(t);
    EXPECT_EQ(rig.core.core().status().output_state, mi::OutputState::kFinalHold);
    EXPECT_EQ(s.verdict, hc::HalVerdict::kSend) << "final_hold update " << k;
  }
  EXPECT_FALSE(rig.hal().adopted() == std::nullopt);
}

// A torn write the HAL applied anyway (it read every field whole) keeps the trajectory.
// Its evaluation record names the point's seq with kSend, so the point counts as applied: it is not
// written again, and no repeated position reaches the HAL's acceleration guard at cruise speed.
TEST(Core, AppliedTornWriteKeepsTrajectory) {
  HalRig rig;
  rc::MonoTime t = rig.arm_and_hold(at_ms(0));
  const Joints hold = rig.core.last_.tx->tx.setpoint.snapshot.position;
  // Joint 0 at 0.4 rad/s: up in steps of 0.8 mrad per period, 30 periods at 4 mrad, down again.
  std::vector<double> steps;
  for (int k = 1; k <= 5; ++k) steps.push_back(0.0008 * k);
  for (int k = 0; k < 30; ++k) steps.push_back(0.004);
  for (int k = 4; k >= 1; --k) steps.push_back(0.0008 * k);
  const std::vector<mi::Point> pts = steps_from(hold, 0, steps);
  rig.core.trajectory({kG1, 1, 1, pts}, t + rc::milliseconds(5));
  ASSERT_TRUE(rig.core.records<RejectRecord>().empty())
      << "INCONCLUSIVE: " << to_string(rig.core.records<RejectRecord>().back().reason);
  std::vector<hc::HalVerdict> verdicts;
  std::vector<std::uint32_t> written;
  bool torn = false;
  for (int k = 0; k < 120 && !rig.core.core().status().goal_reached; ++k) {
    t = t + kT;
    // Mid-cruise.
    if (!torn && rig.core.core().status().output_state == mi::OutputState::kExecuting &&
        rig.core.core().status().point_index == 15) {
      rig.tear_after_send = true;
      torn = true;
    }
    const HalRig::Step s = rig.renewed_cycle(t);
    ASSERT_TRUE(s.verdict.has_value());
    verdicts.push_back(*s.verdict);
    if (rig.core.core().cycle_record().output_state == mi::OutputState::kExecuting) {
      written.push_back(s.out.tx->point_index);
    }
  }
  ASSERT_TRUE(torn) << "INCONCLUSIVE: the trajectory never reached point 15";
  for (std::size_t k = 0; k < verdicts.size(); ++k) {
    EXPECT_TRUE(verdicts[k] == hc::HalVerdict::kSend || verdicts[k] == hc::HalVerdict::kDuplicate)
        << "update " << k << ": " << hc::to_string(verdicts[k]);
  }
  std::vector<std::uint32_t> expected(pts.size());
  for (std::size_t k = 0; k < expected.size(); ++k) expected[k] = static_cast<std::uint32_t>(k);
  EXPECT_EQ(written, expected) << "a point was written twice or skipped";
  EXPECT_EQ(rig.core.core().status().output_state, mi::OutputState::kFinalHold);
  EXPECT_TRUE(rig.core.core().status().goal_reached);
}

}  // namespace
}  // namespace trajectory_core::testing
