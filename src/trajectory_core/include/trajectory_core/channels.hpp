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

// The newest value from one writer to one reader (a seqlock).
// The writer never waits.
// A write that replaces a value the reader has not taken yet is counted as an overwrite.
// The value is kept in atomic 64-bit words, so a read racing a write is retried, never torn, and
// no access is a data race.
template <class T>
class LatestSlot {
  static_assert(std::is_trivially_copyable_v<T>, "a seqlock copies the value byte by byte");

 public:
  void write(const T& value) {
    std::array<std::uint64_t, kWords> words{};
    std::memcpy(words.data(), &value, sizeof(T));
    const std::uint64_t seq = seq_.load(std::memory_order_relaxed);
    seq_.store(seq + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    for (std::size_t i = 0; i < kWords; ++i) words_[i].store(words[i], std::memory_order_relaxed);
    seq_.store(seq + 2, std::memory_order_release);
    if (fresh_.exchange(true, std::memory_order_acq_rel)) {
      overwrites_.store(overwrites_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
    }
  }

  // Copies the newest value into `out` when one was written since the last successful read.
  bool read(T& out) {
    if (!fresh_.exchange(false, std::memory_order_acq_rel)) return false;
    std::array<std::uint64_t, kWords> words{};
    for (;;) {
      const std::uint64_t before = seq_.load(std::memory_order_acquire);
      if ((before & 1U) != 0U) continue;
      for (std::size_t i = 0; i < kWords; ++i) words[i] = words_[i].load(std::memory_order_relaxed);
      std::atomic_thread_fence(std::memory_order_acquire);
      if (seq_.load(std::memory_order_relaxed) == before) break;
    }
    std::memcpy(static_cast<void*>(&out), words.data(), sizeof(T));
    return true;
  }

  // Writes that replaced a value nobody had read, since construction.
  std::uint64_t overwrites() const { return overwrites_.load(std::memory_order_relaxed); }

 private:
  static constexpr std::size_t kWords = (sizeof(T) + 7) / 8;

  std::array<std::atomic<std::uint64_t>, kWords> words_{};
  alignas(64) std::atomic<std::uint64_t> seq_{0};
  std::atomic<bool> fresh_{false};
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
