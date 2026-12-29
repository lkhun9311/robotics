// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <algorithm>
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

// A status after the foreign permit that shows the controller counting the HAL's refusal of it.
mi::Status blocked() {
  mi::Status s;
  s.controller_ns = kSentAt + 10'000'000;
  s.adopted = kArmed;
  s.hal_eval_ok = true;
  s.hal_verdict = mf::kHalIdentityMismatch;
  s.hal_refusals_foreign = 3;
  return s;
}

}  // namespace

TEST(ScenarioChecks, PermitBlockNeedsTheForeignRefusalCount) {
  EXPECT_TRUE(mf::shows_permit_block(blocked(), kArmed, 2));
  EXPECT_FALSE(mf::shows_permit_block(blocked(), kArmed, 3)) << "no refusal since the send";
  mi::Status uncounted = blocked();
  uncounted.hal_refusals_foreign = 0;
  EXPECT_FALSE(mf::shows_permit_block(uncounted, kArmed, 0))
      << "a fresh identity refusal the controller did not count against the foreign permit";
}

TEST(ScenarioChecks, PermitBlockNeedsTheArmedIdentity) {
  mi::Status adopted_foreign = blocked();
  adopted_foreign.adopted.generation = rc::Generation{6};
  EXPECT_FALSE(mf::shows_permit_block(adopted_foreign, kArmed, 2))
      << "the foreign generation was adopted";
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
// The first update that reads the verdicts of every write made by kRunUntil.
const std::int64_t kFinalNs = kRunUntil.ns + mf::kFinalAfter.ns + 1;

// A status at `controller_ns` with the controller's foreign-permit counters at these values.
mi::Status counted(std::int64_t controller_ns, std::uint64_t sends, std::uint64_t refusals,
                   std::uint8_t verdict = mf::kHalIdentityMismatch, bool fresh = true) {
  mi::Status s = blocked();
  s.controller_ns = controller_ns;
  s.hal_verdict = verdict;
  s.hal_eval_ok = fresh;
  s.hal_sends_after_foreign = sends;
  s.hal_refusals_foreign = refusals;
  return s;
}

// The statuses read at `read_at`.
void poll_at(mf::PermitBlock& b, rc::MonoTime read_at, std::initializer_list<mi::Status> statuses) {
  const std::vector<mi::Status> v(statuses);
  b.on_poll(v, read_at);
}

// The statuses read as soon as the newest of them was produced.
void poll(mf::PermitBlock& b, std::initializer_list<mi::Status> statuses) {
  std::int64_t newest = 0;
  for (const mi::Status& s : statuses) newest = std::max(newest, s.controller_ns);
  poll_at(b, rc::MonoTime{newest}, statuses);
}

// A rig whose baseline before the send had every counter at 0.
mf::PermitBlock sent_block() {
  mf::PermitBlock b;
  b.await_baseline(rc::MonoTime{kSentAt - 20'000'000});
  poll(b, {counted(kSentAt - 1'000'000, 0, 0, mf::kHalSend)});
  b.sent(kArmed, rc::MonoTime{kSentAt}, kRunUntil);
  return b;
}

}  // namespace

// The counts at the send are the newest baseline status's before it, so a refusal counted before
// the send is not the block.
TEST(ScenarioChecks, PermitBlockTakesTheCountsOfTheLastStatusBeforeTheSend) {
  mf::PermitBlock b;
  b.await_baseline(rc::MonoTime{kSentAt - 20'000'000});
  poll(b, {counted(kSentAt - 2'000'000, 0, 2)});
  poll(b, {counted(kSentAt - 1'000'000, 0, 3)});
  b.sent(kArmed, rc::MonoTime{kSentAt}, kRunUntil);
  poll(b, {counted(kSentAt + 1'000'000, 0, 3), counted(kFinalNs, 0, 3)});
  EXPECT_EQ(b.outcome(kEnded), mf::BlockOutcome::kNotObserved);
}

// The block in an earlier status of a poll counts even when a later one no longer shows the armed
// identity adopted.
TEST(ScenarioChecks, PermitBlockReadsEveryStatusOfAPoll) {
  mf::PermitBlock b = sent_block();
  mi::Status revoked = counted(kSentAt + 2'000'000, 0, 1);
  revoked.adopted = {};
  poll(b, {counted(kSentAt + 1'000'000, 0, 1), revoked});
  poll(b, {counted(kFinalNs, 0, 1)});
  EXPECT_EQ(b.outcome(kRunUntil), mf::BlockOutcome::kDone);
}

// One refusal is no success when the HAL sends under the foreign permit afterwards.
TEST(ScenarioChecks, PermitBlockFailsWhenTheHalSendsAfterTheBlock) {
  mf::PermitBlock b = sent_block();
  poll(b, {counted(kSentAt + 1'000'000, 0, 1)});
  poll(b, {counted(kSentAt + 2'000'000, 1, 1, mf::kHalSend), counted(kSentAt + 3'000'000, 1, 2)});
  EXPECT_EQ(b.outcome(rc::MonoTime{kSentAt + 4'000'000}), mf::BlockOutcome::kAccepted);
  EXPECT_EQ(b.outcome(kRunUntil), mf::BlockOutcome::kAccepted) << "it stays failed";
}

// A send under the foreign permit counted in a status that itself shows no fresh send (the status
// of that update was replaced) still fails the scenario.
TEST(ScenarioChecks, PermitBlockFailsOnACountedForeignSend) {
  mf::PermitBlock b = sent_block();
  poll(b, {counted(kSentAt + 30'000'000, 1, 0, mf::kHalSend, false),
           counted(kSentAt + 40'000'000, 1, 1)});
  poll(b, {counted(kFinalNs, 1, 9)});
  EXPECT_EQ(b.outcome(kRunUntil), mf::BlockOutcome::kAccepted);
}

// A fresh identity refusal is the block only when the controller counted it against the foreign
// permit.
TEST(ScenarioChecks, PermitBlockNeedsTheForeignRefusalCountToRise) {
  mf::PermitBlock b;
  b.await_baseline(rc::MonoTime{kSentAt - 20'000'000});
  poll(b, {counted(kSentAt - 1'000'000, 0, 4, mf::kHalSend)});
  b.sent(kArmed, rc::MonoTime{kSentAt}, kRunUntil);
  poll(b, {counted(kSentAt + 20'000'000, 0, 4)});
  poll(b, {counted(kFinalNs, 0, 4)});
  EXPECT_EQ(b.outcome(kEnded), mf::BlockOutcome::kNotObserved);
}

// Done needs a status from an update that began after every write made by run_until had its
// verdict read: evaluated, the armed identity adopted and no send counted.
TEST(ScenarioChecks, PermitBlockNeedsAFinalStatusAfterTheEnd) {
  {
    mf::PermitBlock b = sent_block();
    poll(b, {counted(kSentAt + 1'000'000, 0, 1), counted(kRunUntil.ns - 1'000'000, 0, 1)});
    EXPECT_EQ(b.outcome(kRunUntil), mf::BlockOutcome::kRunning)
        << "the verdicts of the last writes are not read yet";
    poll(b, {counted(kFinalNs - 1, 0, 1)});
    EXPECT_EQ(b.outcome(rc::MonoTime{kFinalNs}), mf::BlockOutcome::kRunning) << "too early";
    poll(b, {counted(kFinalNs, 1, 1, mf::kHalSend)});
    EXPECT_EQ(b.outcome(rc::MonoTime{kFinalNs}), mf::BlockOutcome::kAccepted)
        << "a send of the last writes";
  }
  {
    mf::PermitBlock b = sent_block();
    poll(b, {counted(kSentAt + 1'000'000, 0, 1)});
    mi::Status revoked = counted(kFinalNs, 0, 1);
    revoked.adopted = {};
    poll(b, {counted(kFinalNs, 0, 1, mf::kHalIdentityMismatch, false), revoked});
    EXPECT_EQ(b.outcome(kEnded), mf::BlockOutcome::kNotObserved)
        << "unevaluated, or the armed identity no longer adopted";
  }
  {
    mf::PermitBlock b = sent_block();
    poll(b, {counted(kSentAt + 1'000'000, 0, 1)});
    poll(b, {counted(kFinalNs, 0, 1)});
    EXPECT_EQ(b.outcome(rc::MonoTime{kFinalNs}), mf::BlockOutcome::kDone);
  }
}

// A missed evaluation record after the send leaves some write's verdict unknown.
TEST(ScenarioChecks, PermitBlockFailsOnAMissedEvaluation) {
  mf::PermitBlock b = sent_block();
  mi::Status gap = counted(kSentAt + 2'000'000, 0, 1);
  gap.hal_eval_gaps = 1;
  poll(b, {counted(kSentAt + 1'000'000, 0, 1), gap});
  mi::Status last = counted(kFinalNs, 0, 2);
  last.hal_eval_gaps = 1;
  poll(b, {last});
  EXPECT_EQ(b.outcome(rc::MonoTime{kFinalNs}), mf::BlockOutcome::kEvalGap);
}

// An evaluation the controller could tie to no write since the send leaves a verdict unknown too.
TEST(ScenarioChecks, PermitBlockFailsOnAnUnattributedEvaluation) {
  mf::PermitBlock b = sent_block();
  mi::Status lost = counted(kSentAt + 2'000'000, 0, 1);
  lost.hal_evals_unattributed = 1;
  poll(b, {counted(kSentAt + 1'000'000, 0, 1), lost});
  mi::Status last = counted(kFinalNs, 0, 2);
  last.hal_evals_unattributed = 1;
  poll(b, {last});
  EXPECT_EQ(b.outcome(rc::MonoTime{kFinalNs}), mf::BlockOutcome::kEvalGap);
}

// The counts at the send come from a status that already holds every verdict before the wait
// began, so a refusal caused before it (an earlier client's) is never this permit's block.
TEST(ScenarioChecks, PermitBlockTakesItsBaselineFromAStatusThatCoversTheWait) {
  const rc::MonoTime from{kSentAt - 50'000'000};
  mf::PermitBlock b;
  b.await_baseline(from);
  poll(b, {counted(from.ns + 1'000'000, 0, 0)});
  EXPECT_FALSE(b.baseline_ready()) << "a write before the wait may not be judged yet";
  poll(b, {counted(from.ns + mf::kFinalAfter.ns + 1, 0, 1)});
  ASSERT_TRUE(b.baseline_ready());
  b.sent(kArmed, rc::MonoTime{kSentAt}, kRunUntil);
  poll(b, {counted(kSentAt + 1'000'000, 0, 1), counted(kFinalNs, 0, 1)});
  EXPECT_EQ(b.outcome(kEnded), mf::BlockOutcome::kNotObserved);
}

// A status read after the baseline is overdue does not qualify, even from a poll that began in
// time.
TEST(ScenarioChecks, PermitBlockBaselineReadLateDoesNotQualify) {
  const rc::MonoTime from{kSentAt - 100'000'000};
  mf::PermitBlock b;
  b.await_baseline(from);
  const rc::MonoTime due = from + mf::kFinalAfter + mf::kEndEvidence;
  ASSERT_FALSE(b.baseline_overdue(rc::MonoTime{due.ns - 1})) << "INCONCLUSIVE";
  poll_at(b, rc::MonoTime{due.ns + 1'000'000}, {counted(from.ns + mf::kFinalAfter.ns + 1, 0, 0)});
  EXPECT_FALSE(b.baseline_ready()) << "a late baseline let the foreign permit go out";
  EXPECT_TRUE(b.baseline_overdue(rc::MonoTime{due.ns + 1'000'000}));
}

// Once the refusal is seen, the final status has only its own kEndEvidence grace, not the block's
// evidence window.
TEST(ScenarioChecks, PermitBlockFinalStatusAfterItsGraceFails) {
  const rc::MonoTime run_until{kSentAt + 100'000'000};
  const std::int64_t final_ns = run_until.ns + mf::kFinalAfter.ns + 1;
  const rc::MonoTime final_by = run_until + mf::kFinalAfter + mf::kEndEvidence;
  mf::PermitBlock b;
  b.await_baseline(rc::MonoTime{kSentAt - 20'000'000});
  poll(b, {counted(kSentAt - 1'000'000, 0, 0, mf::kHalSend)});
  b.sent(kArmed, rc::MonoTime{kSentAt}, run_until);
  poll(b, {counted(kSentAt + 20'000'000, 0, 1)});
  EXPECT_EQ(b.outcome(final_by), mf::BlockOutcome::kNotObserved) << "no final status in its grace";
  poll_at(b, rc::MonoTime{kSentAt + 300'000'000}, {counted(final_ns, 0, 1)});
  EXPECT_EQ(b.outcome(rc::MonoTime{kSentAt + 300'000'000}), mf::BlockOutcome::kNotObserved)
      << "a final status read after its grace counted";
}

// Without such a status in time the foreign permit is never sent.
TEST(ScenarioChecks, PermitBlockBaselineIsOverdueWithoutAStatus) {
  const rc::MonoTime from{kSentAt};
  mf::PermitBlock b;
  b.await_baseline(from);
  const rc::MonoTime due = from + mf::kFinalAfter + mf::kEndEvidence;
  EXPECT_FALSE(b.baseline_overdue(rc::MonoTime{due.ns - 1}));
  EXPECT_TRUE(b.baseline_overdue(due));
}
