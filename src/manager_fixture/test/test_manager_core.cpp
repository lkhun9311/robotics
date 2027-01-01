// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <cstdint>
#include <functional>
#include <set>
#include <string>
#include <vector>

#include "manager_fixture/manager_core.hpp"
#include "support.hpp"

namespace mf = manager_fixture;
namespace mi = manager_ipc;
namespace rc = runtime_core;
using mf::test::count;
using mf::test::find;
using mf::test::has;

namespace {

constexpr std::uint64_t kInstance = 4242;
constexpr std::uint64_t kForwarded = 777;

struct Rig {
  explicit Rig(bool renew = true) : Rig(config(renew)) {}
  explicit Rig(const mf::ManagerConfig& c) : core(c, trace) {
    EXPECT_TRUE(core.begin("unit", now));
    const auto hello = core.start(now);
    EXPECT_EQ(count<mi::Hello>(hello), 1U);
    sent.insert(sent.end(), hello.begin(), hello.end());
  }

  static mf::ManagerConfig config(bool renew) {
    mf::ManagerConfig c;
    c.manager = rc::ManagerInstance{kInstance};
    c.renew = renew;
    return c;
  }

  void step(rc::Duration d = rc::milliseconds(5)) { now = now + d; }

  std::vector<mf::Outgoing> keep(std::vector<mf::Outgoing> out) {
    sent.insert(sent.end(), out.begin(), out.end());
    return out;
  }

  // What the controller reports before any arming: idle, fresh feedback.
  mi::Status idle() const {
    mi::Status s;
    s.controller_ns = now.ns;
    s.output_state = mi::OutputState::kIdle;
    s.hal_sampled_ns = now.ns - 1'000'000;
    s.measured = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
    s.output = s.measured;
    return s;
  }

  // A status that satisfies every ARMING condition for the last Arm sent.
  mi::Status confirming(std::uint64_t progress) const {
    mi::Status s = idle();
    s.adopted = arm_msg.id;
    s.manager_request_id = arm_msg.request_id;
    s.forwarded_request_id = kForwarded;
    s.hal_armed_request_id = kForwarded;
    s.hal_arm_state = mf::kHalArmed;
    s.output_state = mi::OutputState::kHolding;
    s.progress_seq = progress;
    return s;
  }

  // ARMING with one Arm sent.
  void to_arming() {
    keep(core.on_status(idle(), now));
    step();
    const auto out = keep(core.arm(now));
    const auto* a = find<mi::Arm>(out);
    ASSERT_NE(a, nullptr);
    arm_msg = *a;
    ASSERT_EQ(core.state(), rc::RobotState::kArming);
  }

  // ENABLED with the first permit issued at progress 10.
  void to_enabled() {
    to_arming();
    step();
    const auto out = keep(core.on_status(confirming(10), now));
    ASSERT_NE(find<mi::Permit>(out), nullptr);
    ASSERT_EQ(core.state(), rc::RobotState::kEnabled);
  }

  // The status of a finished trajectory: final_hold with goal_reached.
  mi::Status goal(std::uint64_t progress) const {
    mi::Status s = confirming(progress);
    s.output_state = mi::OutputState::kFinalHold;
    s.goal_reached = true;
    return s;
  }

  mf::test::MemorySink sink;
  mf::JsonTrace trace{sink};
  rc::MonoTime now{5'000'000'000};
  mf::ManagerCore core;
  mi::Arm arm_msg{};
  std::vector<mf::Outgoing> sent;
};

}  // namespace

TEST(ManagerCore, HelloStartsTheLinkAtSeqZero) {
  Rig rig;
  ASSERT_EQ(rig.sent.size(), 1U);
  EXPECT_EQ(rig.sent[0].header.msg_seq, 0U);
  EXPECT_EQ(rig.sent[0].header.manager, kInstance);
  EXPECT_NE(rig.sent[0].header.link_session, 0U);
  EXPECT_EQ(rig.sink.of_kind("link_up").size(), 1U);
  EXPECT_TRUE(has(rig.sink.lines.front(), "\"kind\":\"scenario_begin\""));
  EXPECT_EQ(rig.core.state(), rc::RobotState::kReady);
}

TEST(ManagerCore, PermitOnlyAfterConfirmedArming) {
  // Each ARMING condition missing alone: no permit, still ARMING.
  const std::vector<std::pair<const char*, std::function<void(mi::Status&)>>> missing = {
      {"adopted generation", [](mi::Status& s) { s.adopted.generation.value += 1; }},
      {"adopted session", [](mi::Status& s) { s.adopted.session.value += 1; }},
      {"adopted manager", [](mi::Status& s) { s.adopted.manager.value += 1; }},
      {"manager_request_id", [](mi::Status& s) { s.manager_request_id += 1; }},
      {"hal_arm_state", [](mi::Status& s) { s.hal_arm_state = 1; }},
      {"hal_armed_request_id", [](mi::Status& s) { s.hal_armed_request_id = kForwarded - 1; }},
      {"forwarded_request_id",
       [](mi::Status& s) {
         s.forwarded_request_id = 0;
         s.hal_armed_request_id = 0;
       }},
      {"holding", [](mi::Status& s) { s.output_state = mi::OutputState::kFollowing; }},
      {"output near measured", [](mi::Status& s) { s.output[4] = s.measured[4] + 1.5e-3; }},
  };
  for (const auto& [name, spoil] : missing) {
    Rig rig;
    rig.to_arming();
    rig.step();
    mi::Status s = rig.confirming(10);
    spoil(s);
    const auto out = rig.core.on_status(s, rig.now);
    EXPECT_EQ(count<mi::Permit>(out), 0U) << name;
    EXPECT_EQ(rig.core.state(), rc::RobotState::kArming) << name;
    EXPECT_TRUE(rig.sink.of_kind("permit_issued").empty()) << name;
    EXPECT_FALSE(rig.core.failed()) << name;
  }
  // All conditions met: the permit, after arm_confirmed, for the armed identity and one lease.
  Rig rig;
  rig.to_arming();
  rig.step();
  mi::Status s = rig.confirming(10);
  s.output[4] = s.measured[4] + 0.9e-3;
  const auto out = rig.core.on_status(s, rig.now);
  const auto* p = find<mi::Permit>(out);
  ASSERT_NE(p, nullptr);
  EXPECT_EQ(p->id, rig.arm_msg.id);
  EXPECT_EQ(p->expires_ns, rig.now.ns + 48'000'000);
  EXPECT_EQ(rig.core.state(), rc::RobotState::kEnabled);
  ASSERT_EQ(rig.sink.of_kind("arm_confirmed").size(), 1U);
  ASSERT_EQ(rig.sink.of_kind("permit_issued").size(), 1U);
}

TEST(ManagerCore, DelayedConfirmingStatusIssuesNoPermit) {
  Rig rig;
  rig.to_arming();
  rig.step();
  // Sampled now, processed 100 ms later: every arming condition holds but the feedback is stale.
  const mi::Status s = rig.confirming(10);
  rig.step(rc::milliseconds(100));
  const auto out = rig.core.on_status(s, rig.now);
  EXPECT_EQ(count<mi::Permit>(out), 0U);
  EXPECT_EQ(rig.core.state(), rc::RobotState::kArming);
  EXPECT_TRUE(rig.sink.of_kind("arm_confirmed").empty());
  EXPECT_TRUE(rig.sink.of_kind("permit_issued").empty());
  EXPECT_FALSE(rig.core.failed());
}

TEST(ManagerCore, ArmingConfirmationFeedbackAgeBoundary) {
  // One nanosecond past the renewal age: not confirmed, as fresh_feedback compares.
  {
    Rig rig;
    rig.to_arming();
    rig.step();
    mi::Status s = rig.confirming(10);
    s.hal_sampled_ns = rig.now.ns - 40'000'000 - 1;
    EXPECT_EQ(count<mi::Permit>(rig.core.on_status(s, rig.now)), 0U);
    EXPECT_EQ(rig.core.state(), rc::RobotState::kArming);
    EXPECT_TRUE(rig.sink.of_kind("arm_confirmed").empty());
  }
  // Exactly the renewal age: still fresh, so confirmed with one permit.
  Rig rig;
  rig.to_arming();
  rig.step();
  mi::Status s = rig.confirming(10);
  s.hal_sampled_ns = rig.now.ns - 40'000'000;
  EXPECT_EQ(count<mi::Permit>(rig.core.on_status(s, rig.now)), 1U);
  EXPECT_EQ(rig.core.state(), rc::RobotState::kEnabled);
  EXPECT_EQ(rig.sink.of_kind("arm_confirmed").size(), 1U);
}

TEST(ManagerCore, FreshConfirmationAfterAStaleOneIssuesOnePermit) {
  Rig rig;
  rig.to_arming();
  rig.step();
  mi::Status stale = rig.confirming(10);
  stale.hal_sampled_ns = rig.now.ns - 40'000'000 - 1;
  EXPECT_EQ(count<mi::Permit>(rig.core.on_status(stale, rig.now)), 0U);
  ASSERT_EQ(rig.core.state(), rc::RobotState::kArming);
  rig.step();
  const auto out = rig.core.on_status(rig.confirming(11), rig.now);
  ASSERT_EQ(count<mi::Permit>(out), 1U);
  EXPECT_EQ(find<mi::Permit>(out)->id, rig.arm_msg.id);
  EXPECT_EQ(find<mi::Permit>(out)->expires_ns, rig.now.ns + 48'000'000);
  EXPECT_EQ(rig.core.state(), rc::RobotState::kEnabled);
  EXPECT_EQ(rig.sink.of_kind("arm_confirmed").size(), 1U);
  EXPECT_EQ(rig.sink.of_kind("permit_issued").size(), 1U);
}

// #51: ARMING ends at the Arm's hold_until, after which the hold it asked for is over.
// A status that would confirm but whose feedback is stale (here sampled in the future) keeps arming
// pending up to then, and at hold_until the scenario fails naming the stale feedback.
TEST(ManagerCore, ArmingWithStaleFeedbackFailsAtHoldUntilNamingIt) {
  Rig rig;
  rig.to_arming();
  const rc::MonoTime hold_until{rig.arm_msg.hold_until_ns};
  ASSERT_EQ(hold_until, rig.now + rc::milliseconds(1000)) << "INCONCLUSIVE";
  const auto stale = [&] {
    mi::Status s = rig.confirming(10);
    s.hal_sampled_ns = rig.now.ns + 1'000'000;
    return s;
  };
  while (rig.now + rc::milliseconds(10) < hold_until) {
    rig.step(rc::milliseconds(10));
    EXPECT_EQ(count<mi::Permit>(rig.core.on_status(stale(), rig.now)), 0U);
    ASSERT_FALSE(rig.core.failed()) << "failed " << (hold_until - rig.now).ns << " ns early";
  }
  rig.now = hold_until - rc::Duration{1};
  EXPECT_TRUE(rig.core.on_status(stale(), rig.now).empty());
  ASSERT_FALSE(rig.core.failed()) << "failed 1 ns before hold_until";
  rig.now = hold_until;
  EXPECT_TRUE(rig.core.on_status(stale(), rig.now).empty());
  EXPECT_TRUE(rig.core.failed()) << "still arming at hold_until";
  const auto failed = rig.sink.of_kind("scenario_failed");
  ASSERT_EQ(failed.size(), 1U);
  EXPECT_TRUE(has(failed[0], "\"reason\":\"arming_timeout:stale_feedback\"")) << failed[0];
  EXPECT_TRUE(rig.sink.of_kind("permit_issued").empty());
  EXPECT_TRUE(rig.sink.of_kind("arm_confirmed").empty());
}

// #51: a controller that never reports the arming at all fails at hold_until as not confirmed.
TEST(ManagerCore, ArmingNeverConfirmedFailsAtHoldUntil) {
  Rig rig;
  rig.to_arming();
  rig.now = rc::MonoTime{rig.arm_msg.hold_until_ns};
  mi::Status s = rig.confirming(10);
  s.output_state = mi::OutputState::kFollowing;
  EXPECT_TRUE(rig.core.on_status(s, rig.now).empty());
  EXPECT_TRUE(rig.core.failed());
  const auto failed = rig.sink.of_kind("scenario_failed");
  ASSERT_EQ(failed.size(), 1U);
  EXPECT_TRUE(has(failed[0], "\"reason\":\"arming_timeout:not_confirmed\"")) << failed[0];
}

// #51: with no status after the Arm, the periodic check fails at hold_until and not before.
TEST(ManagerCore, SilentControllerFailsArmingAtHoldUntil) {
  Rig rig;
  rig.to_arming();
  const rc::MonoTime hold_until{rig.arm_msg.hold_until_ns};
  EXPECT_FALSE(rig.core.check_arming_deadline(hold_until - rc::Duration{1}));
  EXPECT_FALSE(rig.core.failed());
  EXPECT_TRUE(rig.core.check_arming_deadline(hold_until));
  EXPECT_TRUE(rig.core.failed());
  EXPECT_FALSE(rig.core.check_arming_deadline(hold_until + rc::milliseconds(5)))
      << "failed the scenario twice";
  const auto failed = rig.sink.of_kind("scenario_failed");
  ASSERT_EQ(failed.size(), 1U);
  EXPECT_TRUE(has(failed[0], "\"reason\":\"arming_timeout:not_confirmed\"")) << failed[0];
}

// #51: outside ARMING the periodic check does nothing.
TEST(ManagerCore, ArmingDeadlineCheckOnlyInArming) {
  Rig rig;
  EXPECT_FALSE(rig.core.check_arming_deadline(rig.now + rc::milliseconds(5000)));
  rig.to_enabled();
  EXPECT_FALSE(rig.core.check_arming_deadline(rc::MonoTime{rig.arm_msg.hold_until_ns}));
  EXPECT_FALSE(rig.core.failed());
}

// #51: a fresh confirming status 1 ns before hold_until still confirms the arming.
TEST(ManagerCore, ArmingConfirmedJustBeforeHoldUntil) {
  Rig rig;
  rig.to_arming();
  rig.now = rc::MonoTime{rig.arm_msg.hold_until_ns} - rc::Duration{1};
  EXPECT_EQ(count<mi::Permit>(rig.core.on_status(rig.confirming(10), rig.now)), 1U);
  EXPECT_EQ(rig.core.state(), rc::RobotState::kEnabled);
  EXPECT_FALSE(rig.core.failed());
}

TEST(ManagerCore, RenewsOnlyOnProgress) {
  Rig rig;
  rig.to_enabled();
  rig.step();
  // The same progress as at issue: refused, nothing sent.
  auto out = rig.core.on_status(rig.confirming(10), rig.now);
  EXPECT_EQ(count<mi::Permit>(out), 0U);
  ASSERT_EQ(rig.sink.of_kind("renewal_refused").size(), 1U);
  EXPECT_TRUE(has(rig.sink.of_kind("renewal_refused")[0], "CONTROLLER_STALLED"));
  // Progress: one renewal from now.
  rig.step();
  out = rig.core.on_status(rig.confirming(11), rig.now);
  ASSERT_EQ(count<mi::Permit>(out), 1U);
  EXPECT_EQ(find<mi::Permit>(out)->expires_ns, rig.now.ns + 48'000'000);
  // A second status at the same progress: refused again.
  rig.step();
  out = rig.core.on_status(rig.confirming(11), rig.now);
  EXPECT_EQ(count<mi::Permit>(out), 0U);
  EXPECT_EQ(rig.sink.of_kind("renewal_refused").size(), 2U);
  // Once per status: progress jumping by many still renews once.
  rig.step();
  out = rig.core.on_status(rig.confirming(50), rig.now);
  EXPECT_EQ(count<mi::Permit>(out), 1U);
}

TEST(ManagerCore, LongerRenewalNeverSendsALongerPermit) {
  // A status 200 ms after the permit: past the lease, so only a longer renewal time renews.
  for (const bool longer : {false, true}) {
    auto config = Rig::config(true);
    if (longer) config.renew_for = rc::milliseconds(60'000);
    Rig rig(config);
    rig.to_enabled();
    const auto* first = find<mi::Permit>(rig.sent);
    ASSERT_NE(first, nullptr);
    EXPECT_EQ(first->expires_ns, rig.now.ns + 48'000'000);
    rig.step(rc::milliseconds(200));
    const auto out = rig.core.on_status(rig.confirming(11), rig.now);
    const auto* next = find<mi::Permit>(out);
    ASSERT_EQ(next != nullptr, longer);
    if (longer) {
      EXPECT_EQ(next->expires_ns, rig.now.ns + 48'000'000);
      // The trace declares the longer time, so the oracle refuses it.
      EXPECT_TRUE(has(rig.sink.lines.front(), "\"lease_ns\":60000000000"));
    }
  }
}

TEST(ManagerCore, StaleFeedbackRefusesRenewal) {
  Rig rig;
  rig.to_enabled();
  rig.step();
  mi::Status s = rig.confirming(11);
  s.hal_sampled_ns = rig.now.ns - 40'000'000 - 1;
  auto out = rig.core.on_status(s, rig.now);
  EXPECT_EQ(count<mi::Permit>(out), 0U);
  ASSERT_EQ(rig.sink.of_kind("renewal_refused").size(), 1U);
  EXPECT_TRUE(has(rig.sink.of_kind("renewal_refused")[0], "FEEDBACK_STALE"));
  // Exactly 40 ms old is still fresh.
  s.progress_seq = 12;
  s.hal_sampled_ns = rig.now.ns - 40'000'000;
  out = rig.core.on_status(s, rig.now);
  EXPECT_EQ(count<mi::Permit>(out), 1U);
}

TEST(ManagerCore, NewSessionAndGenerationPerArming) {
  Rig rig;
  rig.to_enabled();
  const mi::Arm first = rig.arm_msg;
  rig.step();
  rig.keep(rig.core.on_status(rig.goal(20), rig.now));
  rig.step();
  const auto out = rig.keep(rig.core.arm(rig.now));
  const auto* second = find<mi::Arm>(out);
  ASSERT_NE(second, nullptr);
  EXPECT_EQ(second->id.manager, first.id.manager);
  EXPECT_GT(second->id.session, first.id.session);
  EXPECT_GT(second->id.generation, first.id.generation);
  EXPECT_GT(second->request_id, first.request_id);
  EXPECT_EQ(second->hold_until_ns, rig.now.ns + 1'000'000'000);
  EXPECT_EQ(rig.core.state(), rc::RobotState::kArming);
  // The old permit is no longer renewed or remembered.
  EXPECT_FALSE(rig.core.permit().has_value());
}

TEST(ManagerCore, RequestCountersStrictlyIncrease) {
  Rig rig;
  rig.to_enabled();
  rig.step();
  rig.keep(rig.core.on_status(rig.confirming(11), rig.now));
  rig.step();
  const auto t1 = rig.keep(rig.core.send_trajectory({0.2, 0.2, 0.3, 0.4, 0.5, 0.6}, rig.now));
  ASSERT_NE(find<mi::Trajectory>(t1), nullptr);
  const mi::Trajectory first = *find<mi::Trajectory>(t1);
  rig.step();
  rig.keep(rig.core.on_status(rig.goal(30), rig.now));
  rig.step();
  rig.keep(rig.core.arm(rig.now));
  for (const auto& o : rig.sent) {
    if (const auto* a = std::get_if<mi::Arm>(&o.message)) rig.arm_msg = *a;
  }
  rig.step();
  rig.keep(rig.core.on_status(rig.confirming(31), rig.now));
  ASSERT_EQ(rig.core.state(), rc::RobotState::kEnabled);
  rig.step();
  const auto replay = rig.keep(rig.core.resend_trajectory(first.trajectory_id, rig.now));
  ASSERT_NE(find<mi::Trajectory>(replay), nullptr);
  // A replay is the original message, unchanged.
  EXPECT_EQ(*find<mi::Trajectory>(replay), first);
  rig.keep(rig.core.stale_authority_trajectory(rig.now));
  rig.keep(rig.core.send_trajectory({0.1, 0.2, 0.3, 0.4, 0.5, 0.7}, rig.now));

  // msg_seq: Hello 0, then +1 for every message.
  for (std::size_t k = 0; k < rig.sent.size(); ++k) {
    EXPECT_EQ(rig.sent[k].header.msg_seq, k) << k;
    EXPECT_EQ(rig.sent[k].header.manager, kInstance);
    EXPECT_EQ(rig.sent[k].header.link_session, rig.sent[0].header.link_session);
  }
  // Arm request ids, and request_seq and trajectory_id of every new trajectory, strictly increase.
  std::uint64_t last_request = 0;
  std::uint64_t last_seq = 0;
  std::uint64_t last_id = 0;
  std::size_t trajectories = 0;
  bool replay_seen = false;
  for (const auto& o : rig.sent) {
    if (const auto* a = std::get_if<mi::Arm>(&o.message)) {
      EXPECT_GT(a->request_id, last_request);
      last_request = a->request_id;
    }
    if (const auto* t = std::get_if<mi::Trajectory>(&o.message)) {
      ++trajectories;
      if (t->trajectory_id == first.trajectory_id && trajectories > 1 && !replay_seen) {
        replay_seen = true;
        continue;
      }
      EXPECT_GT(t->request_seq, last_seq);
      EXPECT_GT(t->trajectory_id, last_id);
      last_seq = t->request_seq;
      last_id = t->trajectory_id;
    }
  }
  EXPECT_EQ(trajectories, 4U);
  EXPECT_TRUE(replay_seen);
  // One trajectory_sent record per attempt, the replay included.
  EXPECT_EQ(rig.sink.of_kind("trajectory_sent").size(), 4U);
}

TEST(ManagerCore, StaleAuthorityUsesThePreviousArming) {
  Rig rig;
  rig.to_enabled();
  const mi::AuthorityId g1 = rig.arm_msg.id;
  rig.step();
  rig.keep(rig.core.on_status(rig.goal(20), rig.now));
  rig.step();
  rig.arm_msg = *find<mi::Arm>(rig.keep(rig.core.arm(rig.now)));
  rig.step();
  rig.keep(rig.core.on_status(rig.confirming(21), rig.now));
  rig.step();
  const auto out = rig.core.stale_authority_trajectory(rig.now);
  const auto* t = find<mi::Trajectory>(out);
  ASSERT_NE(t, nullptr);
  EXPECT_EQ(t->id, g1);
  EXPECT_NE(t->id, rig.core.authority());
  EXPECT_EQ(t->count, 1U);
  EXPECT_EQ(t->points[0], rig.confirming(21).output);
}

TEST(ManagerCore, TrajectoryStartsAtTheOutputUnderTheArmedIdentity) {
  Rig rig;
  rig.to_enabled();
  rig.step();
  const mf::Joints target{0.3, 0.2, 0.3, 0.4, 0.5, 0.6};
  const auto out = rig.core.send_trajectory(target, rig.now);
  const auto* t = find<mi::Trajectory>(out);
  ASSERT_NE(t, nullptr);
  EXPECT_EQ(t->id, rig.core.authority());
  EXPECT_EQ(t->points[0], rig.confirming(10).output);
  EXPECT_EQ(t->points[t->count - 1], target);
  EXPECT_EQ(t->period_ns, 10'000'000);
  EXPECT_EQ(t->origin, 0U);
  EXPECT_EQ(t->accept_by_ns, rig.now.ns + 100'000'000);
  EXPECT_EQ(t->end_limit_ns, t->accept_by_ns + std::int64_t{t->count} * 10'000'000 + 500'000'000);
  const auto rec = rig.sink.of_kind("trajectory_sent");
  ASSERT_EQ(rec.size(), 1U);
  EXPECT_TRUE(has(rec[0], "\"msg_seq\":" + std::to_string(rig.sent.size())));
}

// R5-L5: a target too far for one trajectory fails the scenario as plan_too_long, and nothing is
// allocated for it or sent.
TEST(ManagerCore, TargetTooFarFailsBeforeAllocating) {
  Rig rig;
  rig.to_enabled();
  rig.step();
  EXPECT_TRUE(rig.core.send_trajectory({1e12, 0.2, 0.3, 0.4, 0.5, 0.6}, rig.now).empty());
  EXPECT_TRUE(rig.core.failed());
  const auto failed = rig.sink.of_kind("scenario_failed");
  ASSERT_EQ(failed.size(), 1U);
  EXPECT_TRUE(has(failed[0], "\"reason\":\"plan_too_long\"")) << failed[0];
}

TEST(ManagerCore, ForeignPermitUsesUnarmedGeneration) {
  Rig rig;
  rig.to_enabled();
  const mi::AuthorityId armed = rig.arm_msg.id;
  rig.step();
  const auto out = rig.core.foreign_permit(rig.now);
  const auto* p = find<mi::Permit>(out);
  ASSERT_NE(p, nullptr);
  EXPECT_EQ(p->id.manager, armed.manager);
  EXPECT_EQ(p->id.session, armed.session);
  EXPECT_NE(p->id.generation, armed.generation);
  EXPECT_NE(p->id.generation, rig.core.authority().generation);
  EXPECT_EQ(p->expires_ns, rig.now.ns + 48'000'000);
  EXPECT_EQ(rig.sink.of_kind("permit_issued").size(), 2U);
  // Renewal stops: progress no longer brings a permit.
  for (std::uint64_t progress = 11; progress < 15; ++progress) {
    rig.step();
    EXPECT_EQ(count<mi::Permit>(rig.core.on_status(rig.confirming(progress), rig.now)), 0U);
  }
  // A later arming never reuses the foreign generation.
  rig.step();
  rig.keep(rig.core.on_status(rig.goal(20), rig.now));
  rig.step();
  const auto rearm = rig.core.arm(rig.now);
  const auto* a = find<mi::Arm>(rearm);
  ASSERT_NE(a, nullptr);
  EXPECT_NE(a->id.generation, p->id.generation);
}

TEST(ManagerCore, NoRenewSendsNoRenewal) {
  Rig rig(false);
  rig.to_enabled();
  EXPECT_EQ(count<mi::Permit>(rig.sent), 1U);
  for (std::uint64_t progress = 11; progress < 20; ++progress) {
    rig.step();
    EXPECT_EQ(count<mi::Permit>(rig.core.on_status(rig.confirming(progress), rig.now)), 0U);
  }
  EXPECT_EQ(rig.sink.of_kind("permit_issued").size(), 1U);
}

TEST(ManagerCore, RearmPolicyPathAccepted) {
  Rig rig;
  rig.to_enabled();
  rig.step();
  rig.keep(rig.core.on_status(rig.goal(20), rig.now));
  const std::size_t before = rig.sink.lines.size();
  rig.step();
  const auto out = rig.core.arm(rig.now);
  ASSERT_EQ(count<mi::Arm>(out), 1U);
  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(rig.core.state(), rc::RobotState::kArming);
  // In one step: STOPPING, READY, ARMING, each accepted and traced, then arm_requested.
  std::vector<std::string> added(rig.sink.lines.begin() + static_cast<std::ptrdiff_t>(before),
                                 rig.sink.lines.end());
  ASSERT_EQ(added.size(), 4U);
  EXPECT_TRUE(
      has(added[0], "\"event\":\"TRAJECTORY_DONE\",\"accepted\":true,\"state\":\"STOPPING\""));
  EXPECT_TRUE(has(added[1], "\"event\":\"STOP_CONFIRMED\",\"accepted\":true,\"state\":\"READY\""));
  EXPECT_TRUE(has(added[2], "\"event\":\"ENABLE_REQUEST\",\"accepted\":true,\"state\":\"ARMING\""));
  EXPECT_TRUE(has(added[3], "\"kind\":\"arm_requested\""));
}

TEST(ManagerCore, RearmWithoutGoalFailsTheScenario) {
  Rig rig;
  rig.to_enabled();
  rig.step();
  rig.keep(rig.core.on_status(rig.confirming(20), rig.now));
  rig.step();
  EXPECT_TRUE(rig.core.arm(rig.now).empty());
  EXPECT_TRUE(rig.core.failed());
  EXPECT_EQ(rig.sink.of_kind("scenario_failed").size(), 1U);
  // A failed core sends nothing more.
  rig.step();
  EXPECT_TRUE(rig.core.on_status(rig.confirming(21), rig.now).empty());
  EXPECT_TRUE(rig.core.revoke(rig.now).empty());
}

TEST(ManagerCore, FirstArmNeedsFreshFeedback) {
  Rig rig;
  mi::Status s = rig.idle();
  s.hal_sampled_ns = rig.now.ns - 40'000'000 - 1;
  rig.core.on_status(s, rig.now);
  EXPECT_TRUE(rig.core.arm(rig.now).empty());
  EXPECT_TRUE(rig.core.failed());
  const auto policy = rig.sink.of_kind("policy");
  ASSERT_FALSE(policy.empty());
  EXPECT_TRUE(has(policy.back(), "\"event\":\"ENABLE_REQUEST\",\"accepted\":false"));
}

TEST(ManagerCore, RevokeStopsRenewal) {
  Rig rig;
  rig.to_enabled();
  rig.step();
  const auto out = rig.core.revoke(rig.now);
  ASSERT_EQ(count<mi::Revoke>(out), 1U);
  ASSERT_EQ(rig.sink.of_kind("permit_revoked").size(), 1U);
  EXPECT_EQ(rig.core.state(), rc::RobotState::kStopping);
  rig.step();
  EXPECT_EQ(count<mi::Permit>(rig.core.on_status(rig.confirming(30), rig.now)), 0U);
}
