// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <cstdint>

#include "manager_fixture/scenario_checks.hpp"

namespace mf = manager_fixture;
namespace mi = manager_ipc;

namespace {

constexpr std::uint64_t kReplaySeq = 10;
constexpr std::uint64_t kStaleSeq = 11;

// A status whose counter and last rejection are these.
mi::Status refused(std::uint64_t rejected, std::uint64_t msg_seq, std::uint16_t reason) {
  mi::Status s;
  s.rejected = rejected;
  s.last_reject_msg_seq = msg_seq;
  s.last_reject = reason;
  return s;
}

}  // namespace

TEST(ScenarioChecks, RefusalIsTiedToTheMessageAndItsReason) {
  EXPECT_EQ(mf::refusal_of(refused(4, 3, mf::kRejectReplay), 4, kReplaySeq, mf::kRejectReplay),
            mf::Refusal::kPending);
  EXPECT_EQ(
      mf::refusal_of(refused(5, kReplaySeq, mf::kRejectReplay), 4, kReplaySeq, mf::kRejectReplay),
      mf::Refusal::kExpected);
  EXPECT_EQ(mf::refusal_of(refused(5, kReplaySeq, mf::kRejectIdentityMismatch), 4, kReplaySeq,
                           mf::kRejectReplay),
            mf::Refusal::kWrong)
      << "refused for another reason";
  EXPECT_EQ(mf::refusal_of(refused(5, kReplaySeq + 1, mf::kRejectReplay), 4, kReplaySeq,
                           mf::kRejectReplay),
            mf::Refusal::kWrong)
      << "another message refused";
  EXPECT_EQ(
      mf::refusal_of(refused(6, kReplaySeq, mf::kRejectReplay), 4, kReplaySeq, mf::kRejectReplay),
      mf::Refusal::kWrong)
      << "two new rejections, only the last visible";
}

TEST(ScenarioChecks, StaleTrajectoryGoesOutOnlyAfterTheReplayRefusal) {
  mf::StaleRefusals r;
  r.replay_sent(4, kReplaySeq);
  EXPECT_EQ(r.on_status(refused(4, 3, mf::kRejectReplay)), mf::StaleRefusals::Next::kWait);
  EXPECT_EQ(r.on_status(refused(5, kReplaySeq, mf::kRejectReplay)),
            mf::StaleRefusals::Next::kSendStale);
  r.stale_sent(5, kStaleSeq);
  EXPECT_EQ(r.on_status(refused(5, kReplaySeq, mf::kRejectReplay)), mf::StaleRefusals::Next::kWait);
  EXPECT_EQ(r.on_status(refused(6, kStaleSeq, mf::kRejectIdentityMismatch)),
            mf::StaleRefusals::Next::kDone);
}

TEST(ScenarioChecks, StaleRefusalsFailOnAnyOtherRefusal) {
  {
    mf::StaleRefusals r;
    r.replay_sent(4, kReplaySeq);
    EXPECT_EQ(r.on_status(refused(5, kReplaySeq, mf::kRejectIdentityMismatch)),
              mf::StaleRefusals::Next::kFailed)
        << "the replay refused for its identity, not as a replay";
    EXPECT_STREQ(r.failure(), "replay_not_refused_as_replay");
  }
  {
    mf::StaleRefusals r;
    r.replay_sent(4, kReplaySeq);
    r.on_status(refused(5, kReplaySeq, mf::kRejectReplay));
    r.stale_sent(5, kStaleSeq);
    EXPECT_EQ(r.on_status(refused(6, kStaleSeq, mf::kRejectReplay)),
              mf::StaleRefusals::Next::kFailed)
        << "the stale trajectory refused as a replay, not for its identity";
    EXPECT_STREQ(r.failure(), "stale_not_refused_for_identity");
  }
  {
    mf::StaleRefusals r;
    r.replay_sent(4, kReplaySeq);
    r.on_status(refused(5, kReplaySeq, mf::kRejectReplay));
    r.stale_sent(5, kStaleSeq);
    EXPECT_EQ(r.on_status(refused(7, kStaleSeq, mf::kRejectIdentityMismatch)),
              mf::StaleRefusals::Next::kFailed)
        << "a second rejection hides one";
  }
}
