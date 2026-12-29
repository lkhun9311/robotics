// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <cstdint>
#include <initializer_list>
#include <vector>

#include "manager_fixture/scenario_checks.hpp"

namespace mf = manager_fixture;
namespace mi = manager_ipc;
namespace rc = runtime_core;

namespace {

const mi::AuthorityId kArmed{rc::ManagerInstance{7}, rc::SessionId{3}, rc::Generation{5}};
constexpr std::int64_t kSentAt = 1'000'000;

// A status after the foreign permit that shows the HAL refusing it.
mi::Status blocked() {
  mi::Status s;
  s.controller_ns = kSentAt + 10'000'000;
  s.adopted = kArmed;
  s.hal_eval_ok = true;
  s.hal_verdict = mf::kHalIdentityMismatch;
  return s;
}

}  // namespace

TEST(ScenarioChecks, PermitBlockNeedsTheHalIdentityRefusal) {
  EXPECT_TRUE(mf::shows_permit_block(blocked(), kArmed, kSentAt));
  mi::Status sent = blocked();
  sent.hal_verdict = 0;
  EXPECT_FALSE(mf::shows_permit_block(sent, kArmed, kSentAt)) << "the HAL still sends";
  mi::Status other = blocked();
  other.hal_verdict = mf::kHalIdentityMismatch - 1;
  EXPECT_FALSE(mf::shows_permit_block(other, kArmed, kSentAt)) << "another verdict";
  mi::Status unevaluated = blocked();
  unevaluated.hal_eval_ok = false;
  EXPECT_FALSE(mf::shows_permit_block(unevaluated, kArmed, kSentAt)) << "no fresh evaluation";
}

TEST(ScenarioChecks, PermitBlockNeedsTheArmedIdentityAndANewerStatus) {
  mi::Status adopted_foreign = blocked();
  adopted_foreign.adopted.generation = rc::Generation{6};
  EXPECT_FALSE(mf::shows_permit_block(adopted_foreign, kArmed, kSentAt))
      << "the foreign generation was adopted";
  mi::Status before = blocked();
  before.controller_ns = kSentAt;
  EXPECT_FALSE(mf::shows_permit_block(before, kArmed, kSentAt))
      << "the status read when the permit was sent";
}

// A short duration ends right after the foreign permit; without the block that is no success.
TEST(ScenarioChecks, BlockOutcomeFailsWithoutTheBlock) {
  const rc::MonoTime run_until{100};
  const rc::MonoTime evidence_by{500};
  EXPECT_EQ(mf::block_outcome(false, rc::MonoTime{200}, run_until, evidence_by),
            mf::BlockOutcome::kRunning)
      << "the block may still show";
  EXPECT_EQ(mf::block_outcome(false, evidence_by, run_until, evidence_by),
            mf::BlockOutcome::kNotObserved);
  EXPECT_EQ(mf::block_outcome(false, rc::MonoTime{900}, rc::MonoTime{900}, evidence_by),
            mf::BlockOutcome::kNotObserved)
      << "a long duration that ended without the block";
  EXPECT_EQ(mf::block_outcome(true, rc::MonoTime{200}, run_until, evidence_by),
            mf::BlockOutcome::kDone);
  EXPECT_EQ(mf::block_outcome(true, rc::MonoTime{50}, run_until, evidence_by),
            mf::BlockOutcome::kRunning)
      << "the duration has not ended";
}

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

namespace {

const rc::MonoTime kRunUntil{kSentAt + 500'000'000};
// After the duration's end and the block's evidence window, whichever is later.
const rc::MonoTime kEnded = rc::MonoTime{kSentAt} + mf::kBlockEvidence;
constexpr auto kHalInhibited = static_cast<std::uint8_t>(hal_contract::HalVerdict::kInhibited);

// A status the controller produced at `controller_ns` with this verdict.
mi::Status evaluated(std::int64_t controller_ns, std::uint8_t verdict, bool fresh = true) {
  mi::Status s = blocked();
  s.controller_ns = controller_ns;
  s.hal_verdict = verdict;
  s.hal_eval_ok = fresh;
  return s;
}

void poll(mf::PermitBlock& b, std::initializer_list<mi::Status> statuses) {
  const std::vector<mi::Status> v(statuses);
  b.on_poll(v);
}

}  // namespace

// A status produced before the foreign permit went out but read after it is not its block.
TEST(ScenarioChecks, PermitBlockCountsOnlyStatusesProducedAfterTheSend) {
  mf::PermitBlock b;
  poll(b, {evaluated(kSentAt - 2'000'000, 0)});
  b.sent(kArmed, rc::MonoTime{kSentAt}, kRunUntil);
  poll(b, {evaluated(kSentAt - 1'000'000, mf::kHalIdentityMismatch)});
  EXPECT_EQ(b.outcome(rc::MonoTime{kSentAt} + mf::kBlockEvidence), mf::BlockOutcome::kNotObserved);
}

// A refusal followed in the same poll by a status without a fresh evaluation still counts.
TEST(ScenarioChecks, PermitBlockReadsEveryStatusOfAPoll) {
  mf::PermitBlock b;
  b.sent(kArmed, rc::MonoTime{kSentAt}, kRunUntil);
  poll(b, {evaluated(kSentAt + 1'000'000, mf::kHalIdentityMismatch),
           evaluated(kSentAt + 2'000'000, mf::kHalIdentityMismatch, false)});
  // The end needs a fresh refusal, here one that is not the block.
  poll(b, {evaluated(kRunUntil.ns, kHalInhibited)});
  EXPECT_EQ(b.outcome(kRunUntil), mf::BlockOutcome::kDone);
}

// One refusal is no success when the HAL sends again under the foreign permit afterwards.
TEST(ScenarioChecks, PermitBlockFailsWhenTheHalSendsAfterTheBlock) {
  mf::PermitBlock b;
  b.sent(kArmed, rc::MonoTime{kSentAt}, kRunUntil);
  poll(b, {evaluated(kSentAt + 1'000'000, mf::kHalIdentityMismatch)});
  poll(b, {evaluated(kSentAt + 2'000'000, mf::kHalSend),
           evaluated(kSentAt + 3'000'000, mf::kHalIdentityMismatch)});
  EXPECT_EQ(b.outcome(rc::MonoTime{kSentAt + 4'000'000}), mf::BlockOutcome::kAccepted);
  EXPECT_EQ(b.outcome(kRunUntil), mf::BlockOutcome::kAccepted) << "it stays failed";
}

// A send from a cycle that began more than one update after the send evaluates a transaction that
// carried the foreign permit, so it fails even before the first block.
TEST(ScenarioChecks, PermitBlockFailsOnASendFromALaterCycleBeforeTheBlock) {
  mf::PermitBlock b;
  b.sent(kArmed, rc::MonoTime{kSentAt}, kRunUntil);
  const std::int64_t taken = kSentAt + mf::kPermitTakenWithin.ns;
  poll(b, {evaluated(taken + 1, mf::kHalSend),
           evaluated(taken + 2'000'000, mf::kHalIdentityMismatch)});
  poll(b, {evaluated(kRunUntil.ns, mf::kHalIdentityMismatch)});
  EXPECT_EQ(b.outcome(kRunUntil), mf::BlockOutcome::kAccepted);
}

// Within one update of the send, a send may evaluate a transaction written before the controller
// took the permit, so it does not fail the scenario.
TEST(ScenarioChecks, PermitBlockToleratesASendWithinOneUpdateOfTheSend) {
  mf::PermitBlock b;
  b.sent(kArmed, rc::MonoTime{kSentAt}, kRunUntil);
  const std::int64_t taken = kSentAt + mf::kPermitTakenWithin.ns;
  poll(b, {evaluated(kSentAt + 1'000'000, mf::kHalSend), evaluated(taken, mf::kHalSend),
           evaluated(taken + 2'000'000, mf::kHalIdentityMismatch)});
  poll(b, {evaluated(kRunUntil.ns, mf::kHalIdentityMismatch)});
  EXPECT_EQ(b.outcome(kRunUntil), mf::BlockOutcome::kDone);
}

// One early block is no success when the controller goes silent before the duration ends.
TEST(ScenarioChecks, PermitBlockNeedsAFreshRefusalNearTheEnd) {
  const std::int64_t near_end = kRunUntil.ns - mf::kEndEvidence.ns;
  {
    mf::PermitBlock b;
    b.sent(kArmed, rc::MonoTime{kSentAt}, kRunUntil);
    poll(b, {evaluated(kSentAt + 1'000'000, mf::kHalIdentityMismatch)});
    poll(b, {evaluated(near_end + 1'000'000, mf::kHalIdentityMismatch, false)});
    EXPECT_EQ(b.outcome(kRunUntil), mf::BlockOutcome::kRunning) << "a late status may still come";
    EXPECT_EQ(b.outcome(kEnded), mf::BlockOutcome::kNotObserved)
        << "no fresh evaluation near the end";
  }
  {
    mf::PermitBlock b;
    b.sent(kArmed, rc::MonoTime{kSentAt}, kRunUntil);
    poll(b, {evaluated(kSentAt + 1'000'000, mf::kHalIdentityMismatch)});
    poll(b, {evaluated(near_end - 1, mf::kHalIdentityMismatch)});
    EXPECT_EQ(b.outcome(kEnded), mf::BlockOutcome::kNotObserved)
        << "the last refusal came too early";
  }
  {
    mf::PermitBlock b;
    b.sent(kArmed, rc::MonoTime{kSentAt}, kRunUntil);
    poll(b, {evaluated(kSentAt + 1'000'000, mf::kHalIdentityMismatch)});
    poll(b, {evaluated(near_end, mf::kHalIdentityMismatch)});
    EXPECT_EQ(b.outcome(kRunUntil), mf::BlockOutcome::kDone);
  }
}
