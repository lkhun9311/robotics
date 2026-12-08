// SPDX-License-Identifier: Apache-2.0
// The RT hand-off channels: SpscRing and LatestSlot, alone and under two threads.
#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>

#include "trajectory_core/channels.hpp"

namespace trajectory_core {
namespace {

TEST(SpscRing, FullRefusesPush) {
  SpscRing<int, 4> ring;
  for (int i = 0; i < 4; ++i) EXPECT_TRUE(ring.push(i));
  EXPECT_FALSE(ring.push(99));
  EXPECT_FALSE(ring.push(100));
  EXPECT_EQ(ring.dropped(), 2U);
  // The refused pushes overwrote nothing.
  int v = -1;
  for (int i = 0; i < 4; ++i) {
    ASSERT_TRUE(ring.pop(v));
    EXPECT_EQ(v, i);
  }
  EXPECT_FALSE(ring.pop(v));
  EXPECT_EQ(ring.front(), nullptr);
  EXPECT_TRUE(ring.push(5));
  EXPECT_EQ(ring.dropped(), 2U);
}

TEST(SpscRing, OrderKept) {
  SpscRing<int, 3> ring;
  int next = 0;
  int expect = 0;
  // Interleave pushes and pops so the indices wrap many times.
  for (int round = 0; round < 100; ++round) {
    while (ring.push(next)) ++next;
    for (int k = 0; k < 2; ++k) {
      const int* front = ring.front();
      ASSERT_NE(front, nullptr);
      ASSERT_EQ(*front, expect++);
      ring.pop();
    }
  }
  int v = 0;
  while (ring.pop(v)) ASSERT_EQ(v, expect++);
  EXPECT_EQ(expect, next);
  ring.pop();  // popping an empty ring does nothing
  EXPECT_EQ(ring.front(), nullptr);
}

TEST(SpscRing, RxRecordsReadInPlace) {
  auto ring = std::make_unique<SpscRing<RxRecord, kRxSlots>>();
  RxRecord r{};
  r.epoch = 3;
  r.header.msg_seq = 9;
  r.message = manager_ipc::Revoke{};
  EXPECT_TRUE(ring->push(r));
  const RxRecord* f = ring->front();
  ASSERT_NE(f, nullptr);
  EXPECT_EQ(f->epoch, 3U);
  EXPECT_EQ(f->header.msg_seq, 9U);
  EXPECT_TRUE(std::holds_alternative<manager_ipc::Revoke>(f->message));
  ring->pop();
  EXPECT_EQ(ring->front(), nullptr);
}

TEST(SpscRing, TwoThreadStress) {
  constexpr std::uint64_t kCount = 500'000;
  auto ring = std::make_unique<SpscRing<std::uint64_t, 16>>();
  std::uint64_t refused = 0;
  std::thread producer([&] {
    for (std::uint64_t i = 1; i <= kCount; ++i) {
      while (!ring->push(i)) ++refused;
    }
  });
  std::uint64_t expect = 1;
  bool in_order = true;
  while (expect <= kCount) {
    std::uint64_t v = 0;
    if (!ring->pop(v)) continue;
    if (v != expect) in_order = false;
    ++expect;
  }
  producer.join();
  EXPECT_TRUE(in_order);
  EXPECT_EQ(ring->dropped(), refused);
}

struct Wide {
  std::array<std::uint64_t, 40> words{};
};

TEST(LatestSlot, OverwritesCounted) {
  LatestSlot<Wide> slot;
  Wide out{};
  EXPECT_FALSE(slot.read(out));
  Wide w{};
  w.words.fill(1);
  slot.write(w);
  EXPECT_EQ(slot.overwrites(), 0U);
  w.words.fill(2);
  slot.write(w);
  w.words.fill(3);
  slot.write(w);
  EXPECT_EQ(slot.overwrites(), 2U);
  ASSERT_TRUE(slot.read(out));
  EXPECT_EQ(out.words[0], 3U);
  EXPECT_EQ(out.words[39], 3U);
  EXPECT_FALSE(slot.read(out));  // nothing new since
  w.words.fill(4);
  slot.write(w);
  EXPECT_EQ(slot.overwrites(), 2U);  // the reader had taken the previous one
  ASSERT_TRUE(slot.read(out));
  EXPECT_EQ(out.words[17], 4U);
}

TEST(LatestSlot, CarriesStatus) {
  LatestSlot<manager_ipc::Status> slot;
  manager_ipc::Status s{};
  s.controller_ns = -7;
  s.output[5] = 0.25;
  s.goal_reached = true;
  s.hal_stop[2] = 3;
  slot.write(s);
  manager_ipc::Status out{};
  ASSERT_TRUE(slot.read(out));
  EXPECT_EQ(out, s);
}

TEST(LatestSlot, TwoThreadStress) {
  // Every value is k in every word: a torn read would mix two values.
  constexpr std::uint64_t kWrites = 300'000;
  auto slot = std::make_unique<LatestSlot<Wide>>();
  std::atomic<bool> done{false};
  std::uint64_t reads = 0;
  bool torn = false;
  bool backwards = false;
  std::thread reader([&] {
    std::uint64_t last = 0;
    Wide out{};
    for (;;) {
      const bool finished = done.load(std::memory_order_acquire);
      if (slot->read(out)) {
        ++reads;
        for (const std::uint64_t x : out.words) torn = torn || x != out.words[0];
        backwards = backwards || out.words[0] < last;
        last = out.words[0];
      } else if (finished) {
        break;
      }
    }
  });
  Wide w{};
  for (std::uint64_t k = 1; k <= kWrites; ++k) {
    w.words.fill(k);
    slot->write(w);
  }
  done.store(true, std::memory_order_release);
  reader.join();
  EXPECT_FALSE(torn);
  EXPECT_FALSE(backwards);
  // Every write was either read or overwritten; the reader drained the last one.
  EXPECT_EQ(reads + slot->overwrites(), kWrites);
}

// R5-L4, deterministic: the seam runs a write inside a read, or a read inside a write.
struct Seam;
using SeamSlot = LatestSlot<Wide, Seam>;
struct Seam {
  static inline SeamSlot* slot = nullptr;
  static inline std::uint64_t write_in_load = 0;  // the value written once after the token load
  static inline std::uint64_t write_in_read = 0;  // the value written once after the reader's copy
  static inline bool read_in_write = false;       // read once after the writer's words
  static inline std::optional<std::uint64_t> read_during_write{};
  static void read_loaded() {
    if (write_in_load == 0) return;
    Wide w{};
    w.words.fill(write_in_load);
    write_in_load = 0;
    slot->write(w);
  }
  static void read_copied() {
    if (write_in_read == 0) return;
    Wide w{};
    w.words.fill(write_in_read);
    write_in_read = 0;
    slot->write(w);
  }
  static void write_begun() {}
  static void write_stored() {
    if (!read_in_write) return;
    read_in_write = false;
    Wide out{};
    read_during_write = slot->read(out) ? std::optional<std::uint64_t>{out.words[0]} : std::nullopt;
  }
};

Wide filled(std::uint64_t k) {
  Wide w{};
  w.words.fill(k);
  return w;
}

// A publishes; the reader copies A whole; B publishes before the reader takes A.
// The reader returns B, once, and A is the overwrite.
TEST(LatestSlot, WriteBetweenCopyAndTakeGivesTheNewerOnce) {
  auto slot = std::make_unique<SeamSlot>();
  Seam::slot = slot.get();
  slot->write(filled(1));
  Seam::write_in_read = 2;
  Wide out{};
  ASSERT_TRUE(slot->read(out));
  EXPECT_EQ(Seam::write_in_read, 0U) << "INCONCLUSIVE: the seam did not run";
  EXPECT_EQ(out.words[0], 2U) << "the replaced publication was returned";
  EXPECT_EQ(out.words[39], 2U);
  EXPECT_FALSE(slot->read(out)) << "the newer publication was read twice";
  EXPECT_EQ(slot->overwrites(), 1U);
  Seam::slot = nullptr;
}

// A publishes; the reader loads A's token; B publishes whole before the reader copies.
// The reader copies B, finds B published since, and returns B once.
TEST(LatestSlot, WriteBetweenTokenAndCopyGivesTheNewerOnce) {
  auto slot = std::make_unique<SeamSlot>();
  Seam::slot = slot.get();
  slot->write(filled(1));
  Seam::write_in_load = 2;
  Wide out{};
  ASSERT_TRUE(slot->read(out)) << "a whole publication was not read";
  EXPECT_EQ(Seam::write_in_load, 0U) << "INCONCLUSIVE: the seam did not run";
  EXPECT_EQ(out.words[0], 2U);
  EXPECT_FALSE(slot->read(out)) << "the newer publication was read twice";
  EXPECT_EQ(slot->overwrites(), 1U);
  Seam::slot = nullptr;
}

// A publishes; while B is being published (its words stored, not yet published) a read comes.
// It takes nothing, and B is then read once; A, never read, is the overwrite.
TEST(LatestSlot, ReadDuringAPublicationTakesNothingYet) {
  auto slot = std::make_unique<SeamSlot>();
  Seam::slot = slot.get();
  slot->write(filled(1));
  Seam::read_in_write = true;
  Seam::read_during_write.reset();
  slot->write(filled(2));
  EXPECT_FALSE(Seam::read_in_write) << "INCONCLUSIVE: the seam did not run";
  EXPECT_FALSE(Seam::read_during_write.has_value())
      << "read " << Seam::read_during_write.value_or(0) << " before it was published";
  EXPECT_EQ(slot->overwrites(), 1U);
  Wide out{};
  ASSERT_TRUE(slot->read(out));
  EXPECT_EQ(out.words[0], 2U);
  EXPECT_FALSE(slot->read(out)) << "the publication was read twice";
  Seam::slot = nullptr;
}

// #44: a writer stopped right after it marked the slot as being written (an odd sequence).
// The reader runs on its own thread meanwhile and must return within a second, taking nothing.
// The I/O thread reads the status this way, so a reader that waits for the writer stalls the
// link's disconnect and shutdown handling until the controller's update resumes.
struct OddSeam;
using OddSlot = LatestSlot<Wide, OddSeam>;
struct OddSeam {
  static inline OddSlot* slot = nullptr;
  static inline bool read_while_odd = false;
  static inline std::thread reader{};
  // -1 while the read has not returned, else what it returned (0 false, 1 true).
  static inline std::atomic<int> result{-1};
  static inline bool returned_in_time = false;
  static void read_loaded() {}
  static void read_copied() {}
  static void write_stored() {}
  static void write_begun() {
    if (!read_while_odd) return;
    read_while_odd = false;
    reader = std::thread([] {
      Wide out{};
      result.store(slot->read(out) ? 1 : 0);
    });
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (result.load() < 0 && std::chrono::steady_clock::now() < end) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    returned_in_time = result.load() >= 0;
    // The writer goes on either way, so a reader still waiting for it finishes and is joined.
  }
};

TEST(LatestSlot, ReadDuringAnOddSequenceReturnsAtOnce) {
  auto slot = std::make_unique<OddSlot>();
  OddSeam::slot = slot.get();
  OddSeam::result.store(-1);
  OddSeam::returned_in_time = false;
  slot->write(filled(1));
  OddSeam::read_while_odd = true;
  slot->write(filled(2));
  OddSeam::reader.join();
  EXPECT_FALSE(OddSeam::read_while_odd) << "INCONCLUSIVE: the seam did not run";
  EXPECT_TRUE(OddSeam::returned_in_time) << "the read waited for the writer";
  EXPECT_EQ(OddSeam::result.load(), 0) << "a read during the write took a publication";
  // The publication being written is read once afterwards; the one it replaced is the overwrite.
  Wide out{};
  ASSERT_TRUE(slot->read(out));
  EXPECT_EQ(out.words[0], 2U);
  EXPECT_EQ(out.words[39], 2U);
  EXPECT_FALSE(slot->read(out));
  EXPECT_EQ(slot->overwrites(), 1U);
  OddSeam::slot = nullptr;
}

// R5-L4: a publication is read at most once, and every publication not read is an overwrite.
// The value is large, so a write often lands while the reader copies; a reader that took the
// freshness of one publication and then copied the next one returns that next one twice.
struct Large {
  std::array<std::uint64_t, 1024> words{};
};

TEST(LatestSlot, EachPublicationReadAtMostOnce) {
  constexpr std::uint64_t kWrites = 100'000;
  auto slot = std::make_unique<LatestSlot<Large>>();
  std::atomic<bool> done{false};
  std::uint64_t reads = 0;
  std::uint64_t repeats = 0;
  bool torn = false;
  std::thread reader([&] {
    std::uint64_t last = 0;
    auto out = std::make_unique<Large>();
    for (;;) {
      const bool finished = done.load(std::memory_order_acquire);
      if (slot->read(*out)) {
        ++reads;
        for (const std::uint64_t x : out->words) torn = torn || x != out->words[0];
        if (out->words[0] <= last) ++repeats;
        last = out->words[0];
      } else if (finished) {
        break;
      }
    }
  });
  auto w = std::make_unique<Large>();
  for (std::uint64_t k = 1; k <= kWrites; ++k) {
    w->words.fill(k);
    slot->write(*w);
  }
  done.store(true, std::memory_order_release);
  reader.join();
  EXPECT_FALSE(torn);
  EXPECT_EQ(repeats, 0U) << "a publication was read twice (or out of order) in " << reads;
  EXPECT_EQ(reads + slot->overwrites(), kWrites);
}

}  // namespace
}  // namespace trajectory_core
