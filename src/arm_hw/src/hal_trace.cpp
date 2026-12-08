// SPDX-License-Identifier: Apache-2.0
#include "arm_hw/hal_trace.hpp"

#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <exception>
#include <mutex>
#include <string>
#include <utility>

namespace arm_hw {

namespace rc = runtime_core;

namespace {
std::atomic<testing::TraceLineHook> g_line_hook{nullptr};
constexpr std::chrono::milliseconds kWriterPeriod{2};
constexpr rc::Duration kDestructorJoin{1'000'000'000};

// Blocks SIGPIPE in the calling thread (the trace writer): a write to a FIFO whose reader has gone
// then fails with EPIPE, counted like any failed write, instead of ending the process.
void block_sigpipe() {
  sigset_t set;
  sigemptyset(&set);
  sigaddset(&set, SIGPIPE);
  pthread_sigmask(SIG_BLOCK, &set, nullptr);
}

// Takes the SIGPIPE a failed write left pending on the calling thread, so it is never delivered.
void consume_sigpipe() {
  sigset_t set;
  sigemptyset(&set);
  sigaddset(&set, SIGPIPE);
  const timespec now{0, 0};
  while (sigtimedwait(&set, nullptr, &now) == SIGPIPE) {
  }
}
// Opens `path` for writing (created or truncated, as fopen "w") without waiting for a reader.
// A FIFO that nobody reads fails at once with ENXIO, where fopen would block the lifecycle thread
// until a reader came.
// The descriptor is made blocking again, so a slow reader slows only the writer thread, as before.
std::FILE* open_for_writing(const std::string& path) {
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_NONBLOCK | O_CLOEXEC, 0666);
  if (fd < 0) return nullptr;
  const int flags = ::fcntl(fd, F_GETFL);
  std::FILE* file = nullptr;
  if (flags >= 0 && ::fcntl(fd, F_SETFL, flags & ~O_NONBLOCK) == 0) file = ::fdopen(fd, "w");
  if (file == nullptr) {
    const int error = errno;
    ::close(fd);
    errno = error;
  }
  return file;
}

// Why the trace could not be opened, from errno.
std::string open_error() {
  std::string why = std::strerror(errno);
  if (errno == ENXIO) why += ", a FIFO that nobody reads";
  return why;
}

}  // namespace

void testing::set_trace_line_hook(testing::TraceLineHook hook) { g_line_hook.store(hook); }

struct HalTrace::State {
  enum class Kind : std::uint8_t { kEval, kDispatch, kActivate };
  struct Record {
    Kind kind{Kind::kEval};
    std::uint64_t ordinal{0};     // eval
    std::uint64_t seq{0};         // eval: setpoint seq; dispatch: source_seq
    std::int64_t ns{0};           // eval: evaluated at; dispatch: at_ns
    std::int64_t valid_until{0};  // eval
    std::uint8_t verdict{0};      // eval
    std::uint64_t wire_seq{0};    // dispatch
    bool approved{false};         // dispatch
  };

  // ---- the ring: head_ moved by the producer, tail_ by the writer thread ----
  std::array<Record, kCapacity> ring{};
  std::atomic<std::size_t> head{0};
  std::atomic<std::size_t> tail{0};

  // ---- producer side (read by the writer thread only after `stop`) ----
  bool closing{false};  // finish() was called: later records are not produced at all
  std::atomic<std::uint64_t> evals{0};
  std::atomic<std::uint64_t> dispatches{0};
  std::atomic<std::uint64_t> activations{0};
  std::atomic<std::uint64_t> dropped{0};

  // ---- writer thread ----
  // Lines whose write failed, and failed flushes and closes (records lost after the ring).
  std::atomic<std::uint64_t> write_failures{0};
  std::FILE* file{nullptr};
  std::int64_t start_ns{0};

  // ---- control ----
  std::mutex mu;
  std::condition_variable cv;
  bool stop{false};         // guarded by mu
  std::int64_t exit_ns{0};  // guarded by mu
  bool exited{false};       // guarded by mu
  std::atomic<bool> done{false};

  ~State() {
    if (file != nullptr) std::fclose(file);
  }

  void push(const Record& r) {
    const std::size_t h = head.load(std::memory_order_relaxed);
    if (h - tail.load(std::memory_order_acquire) >= kCapacity) {
      dropped.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    ring.at(h % kCapacity) = r;
    head.store(h + 1, std::memory_order_release);
  }

  void line(const char* text) {
    if (const testing::TraceLineHook hook = g_line_hook.load()) hook();
    if (std::fputs(text, file) == EOF) fail();
  }

  void fail() {
    write_failures.fetch_add(1, std::memory_order_relaxed);
    consume_sigpipe();
  }

  void flush() {
    if (std::fflush(file) != 0) fail();
  }

  // Writes every queued record; true if it wrote any.
  bool drain() {
    bool wrote = false;
    std::array<char, 256> buf{};
    for (;;) {
      const std::size_t t = tail.load(std::memory_order_relaxed);
      if (t == head.load(std::memory_order_acquire)) break;
      const Record r = ring.at(t % kCapacity);
      tail.store(t + 1, std::memory_order_release);
      if (r.kind == Kind::kEval) {
        std::snprintf(buf.data(), buf.size(),
                      "{\"kind\":\"eval\",\"ordinal\":%llu,\"seq\":%llu,\"ns\":%lld,"
                      "\"verdict\":%u,\"valid_until_ns\":%lld}\n",
                      static_cast<unsigned long long>(r.ordinal),
                      static_cast<unsigned long long>(r.seq), static_cast<long long>(r.ns),
                      static_cast<unsigned>(r.verdict), static_cast<long long>(r.valid_until));
      } else if (r.kind == Kind::kActivate) {
        std::snprintf(buf.data(), buf.size(), "{\"kind\":\"activate\",\"t_ns\":%lld}\n",
                      static_cast<long long>(r.ns));
      } else {
        std::snprintf(
            buf.data(), buf.size(),
            "{\"kind\":\"dispatch\",\"wire_seq\":%llu,\"approved\":%s,\"source_seq\":%llu,"
            "\"at_ns\":%lld}\n",
            static_cast<unsigned long long>(r.wire_seq), r.approved ? "true" : "false",
            static_cast<unsigned long long>(r.seq), static_cast<long long>(r.ns));
      }
      line(buf.data());
      wrote = true;
    }
    return wrote;
  }

  void run() {
    block_sigpipe();
    std::array<char, 128> buf{};
    std::snprintf(buf.data(), buf.size(), "{\"kind\":\"start\",\"t_ns\":%lld}\n",
                  static_cast<long long>(start_ns));
    line(buf.data());
    flush();
    std::int64_t end_ns = 0;
    for (;;) {
      bool stopping = false;
      {
        std::unique_lock<std::mutex> lock(mu);
        cv.wait_for(lock, kWriterPeriod, [&] { return stop; });
        stopping = stop;
        end_ns = exit_ns;
      }
      // After `stop` the producer adds nothing: this drain is the last.
      if (drain()) flush();
      if (stopping) break;
    }
    std::array<char, 256> exit_line{};
    std::snprintf(exit_line.data(), exit_line.size(),
                  "{\"kind\":\"exit\",\"t_ns\":%lld,\"trace_overflow\":%llu,\"evals\":%llu,"
                  "\"dispatches\":%llu,\"activations\":%llu}\n",
                  static_cast<long long>(end_ns),
                  static_cast<unsigned long long>(dropped.load(std::memory_order_relaxed)),
                  static_cast<unsigned long long>(evals.load(std::memory_order_relaxed)),
                  static_cast<unsigned long long>(dispatches.load(std::memory_order_relaxed)),
                  static_cast<unsigned long long>(activations.load(std::memory_order_relaxed)));
    line(exit_line.data());
    if (std::fclose(file) != 0) fail();
    file = nullptr;
    {
      std::lock_guard<std::mutex> lock(mu);
      exited = true;
    }
    done.store(true, std::memory_order_release);
    cv.notify_all();
  }
};

std::unique_ptr<HalTrace> HalTrace::open(const std::string& path, rc::MonoTime t,
                                         std::string* error) {
  auto state = std::make_shared<State>();
  state->file = open_for_writing(path);
  if (state->file == nullptr) {
    *error = "cannot open hal_trace_path '" + path + "': " + open_error();
    return nullptr;
  }
  state->start_ns = t.ns;
  std::unique_ptr<HalTrace> trace(new HalTrace());
  trace->state_ = state;
  try {
    trace->thread_ = std::thread([state] { state->run(); });
  } catch (const std::exception& e) {
    *error = std::string("cannot start the hal trace writer: ") + e.what();
    return nullptr;
  }
  return trace;
}

HalTrace::~HalTrace() {
  if (!thread_.joinable()) return;
  bool closing = false;
  {
    std::lock_guard<std::mutex> lock(state_->mu);
    closing = state_->closing;
  }
  // A finish() that already gave the thread its time is not repeated.
  const rc::Duration wait = closing ? rc::Duration{} : kDestructorJoin;
  // A false finish() after a write error has joined the thread already.
  if (!finish(rc::SystemMonotonicClock{}.now(), wait) && thread_.joinable()) thread_.detach();
}

void HalTrace::eval(std::uint64_t ordinal, std::uint64_t seq, std::int64_t ns, std::uint8_t verdict,
                    std::int64_t valid_until_ns) {
  if (state_->closing) return;
  state_->evals.fetch_add(1, std::memory_order_relaxed);
  State::Record r{};
  r.kind = State::Kind::kEval;
  r.ordinal = ordinal;
  r.seq = seq;
  r.ns = ns;
  r.verdict = verdict;
  r.valid_until = valid_until_ns;
  state_->push(r);
}

void HalTrace::dispatch(std::uint64_t wire_seq, bool approved, std::uint64_t source_seq,
                        std::int64_t at_ns) {
  if (state_->closing) return;
  state_->dispatches.fetch_add(1, std::memory_order_relaxed);
  State::Record r{};
  r.kind = State::Kind::kDispatch;
  r.wire_seq = wire_seq;
  r.approved = approved;
  r.seq = source_seq;
  r.ns = at_ns;
  state_->push(r);
}

void HalTrace::activate(std::int64_t t_ns) {
  if (state_->closing) return;
  state_->activations.fetch_add(1, std::memory_order_relaxed);
  State::Record r{};
  r.kind = State::Kind::kActivate;
  r.ns = t_ns;
  state_->push(r);
}

bool HalTrace::finish(rc::MonoTime t, rc::Duration timeout) {
  if (!thread_.joinable()) return write_failures() == 0;
  State& s = *state_;
  {
    std::unique_lock<std::mutex> lock(s.mu);
    if (!s.closing) {
      s.closing = true;
      s.exit_ns = t.ns;
      s.stop = true;
    }
    s.cv.notify_all();
    if (!s.cv.wait_for(lock, std::chrono::nanoseconds(timeout.ns), [&] { return s.exited; })) {
      return false;
    }
  }
  thread_.join();
  return write_failures() == 0;
}

std::uint64_t HalTrace::write_failures() const {
  return state_->write_failures.load(std::memory_order_relaxed);
}

bool HalTrace::running() const {
  return thread_.joinable() && !state_->done.load(std::memory_order_acquire);
}

}  // namespace arm_hw
