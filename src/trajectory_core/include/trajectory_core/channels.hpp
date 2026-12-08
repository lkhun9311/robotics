// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "manager_ipc/messages.hpp"

// The three hand-offs between the controller's I/O thread and its real-time update() (v5 D8).
// None of them blocks, allocates or locks once constructed.
// They are large (the RX ring holds 16 trajectories of about 24.6 kB each), so the owner keeps them
// on the heap.
namespace trajectory_core {

// Single producer, single consumer, fixed capacity N.
// A push onto a full ring is refused and counted; the ring never overwrites.
// The producer calls push() and dropped(); the consumer calls front(), pop() and pop(T&).
template <class T, std::size_t N>
class SpscRing {
  static_assert(N > 0, "a ring needs at least one slot");

 public:
  // False, and one more drop counted, when the ring is full.
  bool push(const T& value) {
    const std::uint64_t tail = tail_.load(std::memory_order_relaxed);
    const std::uint64_t head = head_.load(std::memory_order_acquire);
    if (tail - head >= N) {
      dropped_.store(dropped_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
      return false;
    }
    slots_[static_cast<std::size_t>(tail % N)] = value;
    tail_.store(tail + 1, std::memory_order_release);
    return true;
  }

  // The oldest record, read in place; nullptr when the ring is empty.
  // It stays valid until pop().
  const T* front() const {
    const std::uint64_t head = head_.load(std::memory_order_relaxed);
    if (tail_.load(std::memory_order_acquire) == head) return nullptr;
    return &slots_[static_cast<std::size_t>(head % N)];
  }

  // Releases the record front() returned; does nothing on an empty ring.
  void pop() {
    const std::uint64_t head = head_.load(std::memory_order_relaxed);
    if (tail_.load(std::memory_order_acquire) == head) return;
    head_.store(head + 1, std::memory_order_release);
  }

  // Copies the oldest record into `out` and releases it; false when the ring is empty.
  bool pop(T& out) {
    const T* oldest = front();
    if (oldest == nullptr) return false;
    out = *oldest;
    pop();
    return true;
  }

  // Pushes refused because the ring was full, since construction.
  std::uint64_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

  static constexpr std::size_t capacity() { return N; }

 private:
  std::array<T, N> slots_{};
  alignas(64) std::atomic<std::uint64_t> head_{0};
  alignas(64) std::atomic<std::uint64_t> tail_{0};
  std::atomic<std::uint64_t> dropped_{0};
};

// What a test runs at four points of LatestSlot: after the reader loads the publication's token,
// after its whole copy and before it takes the publication, after the writer marks the slot as
// being written (an odd sequence), and after the writer's words and before it publishes them.
struct NoSlotSeam {
  static void read_loaded() {}
  static void read_copied() {}
  static void write_begun() {}
  static void write_stored() {}
};

// The newest value from one writer to one reader (a seqlock).
// Neither side waits for the other.
// Each publication is either read once or, replaced before the reader took it, counted once as an
// overwrite: never both, never neither.
// The value is kept in atomic 64-bit words, so a read racing a write takes nothing or is retried,
// never torn, and no access is a data race.
// A read retries only after the writer has moved on, never while a write stands half done.
// The words are release stores and acquire loads (Boehm's fence-free seqlock), so ThreadSanitizer
// models every ordering the slot relies on.
template <class T, class Seam = NoSlotSeam>
class LatestSlot {
  static_assert(std::is_trivially_copyable_v<T>, "a seqlock copies the value byte by byte");

 public:
  void write(const T& value) {
    std::array<std::uint64_t, kWords> words{};
    std::memcpy(words.data(), &value, sizeof(T));
    const std::uint64_t seq = seq_.load(std::memory_order_relaxed);
    seq_.store(seq + 1, std::memory_order_relaxed);
    Seam::write_begun();
    // Each word is a release store, so a reader whose acquire load sees it also sees the odd
    // sequence stored above (no fence: TSan models release and acquire, not fences).
    for (std::size_t i = 0; i < kWords; ++i) words_[i].store(words[i], std::memory_order_release);
    seq_.store(seq + 2, std::memory_order_release);
    Seam::write_stored();
    // The publication is numbered (seq + 2) / 2 and not yet taken.
    // The previous one, if the reader never took it, is replaced unread.
    const std::uint64_t previous =
        token_.exchange(((seq + 2) / 2) << 1U, std::memory_order_acq_rel);
    if (previous != 0 && (previous & kTaken) == 0) {
      overwrites_.store(overwrites_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
    }
  }

  // Copies the newest value into `out` when one was published since the last successful read.
  // False also while the newest publication is still being written; a later read takes it.
  // The reader takes a publication only after copying it whole, and only if it is still the newest:
  // one the writer replaced meanwhile is the writer's overwrite, and the newer one is read.
  bool read(T& out) {
    std::array<std::uint64_t, kWords> words{};
    for (;;) {
      const std::uint64_t token = token_.load(std::memory_order_acquire);
      if (token == 0 || (token & kTaken) != 0) return false;
      Seam::read_loaded();
      const std::uint64_t before = seq_.load(std::memory_order_acquire);
      // A write is in progress: the reader never waits for the writer, which may be preempted
      // here for any time.
      if ((before & 1U) != 0U) return false;
      // Acquire loads: a word of a later write makes the sequence read below at least that write's
      // odd value, so the copy is kept only when no word came from a write after `before`.
      // `before` was read with acquire, so no word is older than the publication it names.
      for (std::size_t i = 0; i < kWords; ++i) words[i] = words_[i].load(std::memory_order_acquire);
      if (seq_.load(std::memory_order_relaxed) != before) continue;
      // A copy the token does not name is of a newer publication.
      // If the writer has published it since, the read starts again.
      // Otherwise it is still being published: nothing is taken now, the next read takes it, and
      // the one the token names is the writer's overwrite.
      if (before / 2 != token >> 1U) {
        if (token_.load(std::memory_order_acquire) != token) continue;
        return false;
      }
      Seam::read_copied();
      std::uint64_t expected = token;
      if (token_.compare_exchange_strong(expected, token | kTaken, std::memory_order_acq_rel,
                                         std::memory_order_acquire)) {
        break;
      }
    }
    std::memcpy(static_cast<void*>(&out), words.data(), sizeof(T));
    return true;
  }

  // Publications replaced before the reader took them, since construction.
  std::uint64_t overwrites() const { return overwrites_.load(std::memory_order_relaxed); }

 private:
  static constexpr std::size_t kWords = (sizeof(T) + 7) / 8;
  static constexpr std::uint64_t kTaken = 1;

  std::array<std::atomic<std::uint64_t>, kWords> words_{};
  alignas(64) std::atomic<std::uint64_t> seq_{0};
  // The newest publication's number shifted left by one, with kTaken once the reader took it; 0
  // before the first publication.
  std::atomic<std::uint64_t> token_{0};
  std::atomic<std::uint64_t> overwrites_{0};
};

// One received message, tagged with the link epoch it arrived under (D6).
struct RxRecord {
  std::uint64_t epoch{0};
  manager_ipc::Header header{};
  manager_ipc::ManagerMessage message{};
};

inline constexpr std::size_t kRxSlots = 16;
inline constexpr std::size_t kTraceSlots = 1024;

}  // namespace trajectory_core
