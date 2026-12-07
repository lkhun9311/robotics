// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <cstdint>

#include "link_fixture.hpp"
#include "manager_ipc/link.hpp"
#include "manager_ipc/owner.hpp"

namespace mi = manager_ipc;

namespace {

mi::Header h(mi::Kind kind, std::uint64_t seq, std::uint64_t manager = 10,
             std::uint64_t session = 20) {
  return mi::Header{kind, manager, session, seq, 0, 0};
}

// A sequencer that has seen Hello and messages 1..n.
mi::LinkSequencer greeted(std::uint64_t n) {
  mi::LinkSequencer s;
  EXPECT_EQ(s.accept(h(mi::Kind::kHello, 0)), std::nullopt);
  for (std::uint64_t i = 1; i <= n; ++i) {
    EXPECT_EQ(s.accept(h(mi::Kind::kPermit, i)), std::nullopt) << i;
  }
  return s;
}

}  // namespace

TEST_F(Link, InOrderMessagesAccepted) {
  auto s = greeted(5);
  EXPECT_TRUE(s.greeted());
  EXPECT_EQ(s.manager(), 10u);
  EXPECT_EQ(s.link_session(), 20u);
}

TEST_F(Link, SeqGapDropsLink) {
  auto s = greeted(2);
  EXPECT_EQ(s.accept(h(mi::Kind::kPermit, 4)), mi::LinkFault::kSeqGap);
  // Latched: the in-order message that would have come next is refused too.
  EXPECT_EQ(s.accept(h(mi::Kind::kPermit, 3)), mi::LinkFault::kSeqGap);

  mi::LinkSequencer first;
  ASSERT_EQ(first.accept(h(mi::Kind::kHello, 0)), std::nullopt);
  EXPECT_EQ(first.accept(h(mi::Kind::kArm, 2)), mi::LinkFault::kSeqGap);

  mi::LinkSequencer hello_seq;
  EXPECT_EQ(hello_seq.accept(h(mi::Kind::kHello, 1)), mi::LinkFault::kSeqGap);
}

TEST_F(Link, RepeatDropsLink) {
  auto s = greeted(3);
  EXPECT_EQ(s.accept(h(mi::Kind::kPermit, 3)), mi::LinkFault::kRepeat);
  auto older = greeted(3);
  EXPECT_EQ(older.accept(h(mi::Kind::kPermit, 1)), mi::LinkFault::kRepeat);
  auto zero = greeted(0);
  EXPECT_EQ(zero.accept(h(mi::Kind::kPermit, 0)), mi::LinkFault::kRepeat);
  // A second Hello is a repeat whatever its msg_seq.
  auto again = greeted(2);
  EXPECT_EQ(again.accept(h(mi::Kind::kHello, 3)), mi::LinkFault::kRepeat);
  auto again0 = greeted(2);
  EXPECT_EQ(again0.accept(h(mi::Kind::kHello, 0)), mi::LinkFault::kRepeat);
}

TEST_F(Link, MessageBeforeHelloDropsLink) {
  for (auto kind : {mi::Kind::kArm, mi::Kind::kPermit, mi::Kind::kRevoke, mi::Kind::kTrajectory}) {
    mi::LinkSequencer s;
    EXPECT_EQ(s.accept(h(kind, 1)), mi::LinkFault::kNoHello);
    EXPECT_FALSE(s.greeted());
    // A Hello after the fault does not reopen the link.
    EXPECT_EQ(s.accept(h(mi::Kind::kHello, 0)), mi::LinkFault::kNoHello);
  }
}

TEST_F(Link, ForeignManagerOrSessionDropsLink) {
  auto m = greeted(1);
  EXPECT_EQ(m.accept(h(mi::Kind::kPermit, 2, 11, 20)), mi::LinkFault::kForeignManager);
  auto s = greeted(1);
  EXPECT_EQ(s.accept(h(mi::Kind::kPermit, 2, 10, 21)), mi::LinkFault::kForeignLinkSession);
}

TEST_F(Link, StatusHeadersUseTheLinkAndTheirOwnSequence) {
  mi::LinkSequencer s;
  EXPECT_FALSE(s.next_status_header(1).has_value());
  ASSERT_EQ(s.accept(h(mi::Kind::kHello, 0, 7, 8)), std::nullopt);
  ASSERT_EQ(s.accept(h(mi::Kind::kArm, 1, 7, 8)), std::nullopt);
  ASSERT_EQ(s.accept(h(mi::Kind::kPermit, 2, 7, 8)), std::nullopt);
  const auto a = s.next_status_header(100);
  const auto b = s.next_status_header(200);
  ASSERT_TRUE(a && b);
  EXPECT_EQ(a->kind, mi::Kind::kStatus);
  EXPECT_EQ(a->manager, 7u);
  EXPECT_EQ(a->link_session, 8u);
  EXPECT_EQ(a->msg_seq, 1u);
  EXPECT_EQ(a->sent_ns, 100u);
  EXPECT_EQ(b->msg_seq, 2u);
  // A fault drops the link: no Status is sent on it any more.
  ASSERT_EQ(s.accept(h(mi::Kind::kPermit, 5, 7, 8)), mi::LinkFault::kSeqGap);
  EXPECT_FALSE(s.next_status_header(300).has_value());
}

TEST(LinkOwner, FirstAcceptOwnsAndBumpsEpoch) {
  mi::LinkOwner owner(1000);
  EXPECT_EQ(owner.epoch(), 0u);
  EXPECT_FALSE(owner.owned());
  EXPECT_EQ(owner.on_accept(1000), mi::AcceptResult::kOwn);
  EXPECT_TRUE(owner.owned());
  EXPECT_EQ(owner.epoch(), 1u);
}

TEST(LinkOwner, RefusalKeepsOwnerEpoch) {
  mi::LinkOwner owner(1000);
  ASSERT_EQ(owner.on_accept(1000), mi::AcceptResult::kOwn);
  EXPECT_EQ(owner.on_accept(1000), mi::AcceptResult::kRefuseBusy);
  EXPECT_EQ(owner.on_accept(1001), mi::AcceptResult::kRefuseUid);
  EXPECT_EQ(owner.on_accept(0), mi::AcceptResult::kRefuseUid);
  EXPECT_TRUE(owner.owned());
  EXPECT_EQ(owner.epoch(), 1u);

  // A foreign uid never owns a free link either.
  mi::LinkOwner free_link(1000);
  EXPECT_EQ(free_link.on_accept(0), mi::AcceptResult::kRefuseUid);
  EXPECT_FALSE(free_link.owned());
  EXPECT_EQ(free_link.epoch(), 0u);
}

TEST(LinkOwner, CloseBumpsEpoch) {
  mi::LinkOwner owner(1000);
  ASSERT_EQ(owner.on_accept(1000), mi::AcceptResult::kOwn);
  owner.on_close();
  EXPECT_FALSE(owner.owned());
  EXPECT_EQ(owner.epoch(), 2u);
  // Closing a link nobody owns changes nothing.
  owner.on_close();
  EXPECT_EQ(owner.epoch(), 2u);
  // The next owner gets a newer epoch than any before.
  EXPECT_EQ(owner.on_accept(1000), mi::AcceptResult::kOwn);
  EXPECT_EQ(owner.epoch(), 3u);
}
