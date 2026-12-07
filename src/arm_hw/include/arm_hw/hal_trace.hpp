// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <thread>

#include "runtime_core/time.hpp"

// The HAL trace (v5 D14, R5-6): what the hardware evaluated and what the device side dispatched,
// as JSON lines, one object per line with its record kind in "kind" (stream `hal` of
// tools/oracle/oracle/bpath_schema.py).
//
//   start    {t_ns}                                          first, written by the writer thread
//   activate {t_ns}                                          each activation, before its evals
//   eval     {ordinal, seq, ns, verdict, valid_until_ns}     one per ArmSystem::write while active
//   dispatch {wire_seq, approved, source_seq, at_ns}         one per dispatch the backend reports
//   exit     {t_ns, trace_overflow, evals, dispatches, activations}   last, after the drain
//
// eval ordinals restart at 1 after each activate record.
// evals, dispatches and activations count the records produced, written or dropped;
// trace_overflow counts those the full ring dropped.
// dispatch.at_ns is the worker's wake time, which can precede the approval it carries: consumers
// join records by ordinal, seq, source_seq and wire_seq, never by timestamp order (R5-3).
//
// THREADS: the producer (eval(), dispatch(): the caller of read() and write(), serialized like
// every hardware call) only pushes into a fixed SPSC ring of kCapacity records and counts; it
// never blocks, allocates or touches the file.
// The writer thread owns the file.
// It blocks SIGPIPE: a FIFO whose reader has gone fails the writes (write_failures()), and never
// ends the process.
// Its state lives in one shared_ptr the thread also holds (as canopen_backend::Worker, C13):
// finish() requests the drain and the exit record and joins within a timeout, false (retryable)
// while the thread still runs; the destructor does the same with 1 s and otherwise detaches the
// thread, which keeps the state alive until it exits.
// The code the detached thread runs is in the plugin library: the owner pins it (running()).
// A DirectBackend has no wire: its dispatch records carry wire_seq = source_seq.
namespace arm_hw {

class HalTrace {
 public:
  static constexpr std::size_t kCapacity = 1024;

  // Opens (truncates) `path` and starts the writer thread, whose first line is start {t_ns}.
  // The open never waits: a FIFO that nobody reads fails at once.
  // nullptr with `error` set when the file cannot be opened or the thread cannot start.
  static std::unique_ptr<HalTrace> open(const std::string& path, runtime_core::MonoTime t,
                                        std::string* error);

  HalTrace(const HalTrace&) = delete;
  HalTrace& operator=(const HalTrace&) = delete;
  ~HalTrace();

  // ---- producer ----
  void eval(std::uint64_t ordinal, std::uint64_t seq, std::int64_t ns, std::uint8_t verdict,
            std::int64_t valid_until_ns);
  void dispatch(std::uint64_t wire_seq, bool approved, std::uint64_t source_seq,
                std::int64_t at_ns);
  void activate(std::int64_t t_ns);

  // Drains the ring, writes exit {t_ns = t, ...}, closes the file and joins within `timeout`.
  // True once the thread has ended with every line written; records produced after the first call
  // are dropped.
  // False while the thread still runs (running(), retryable), or once it has ended after a write,
  // flush or close of the file failed (write_failures() > 0, the trace has lost lines).
  bool finish(runtime_core::MonoTime t, runtime_core::Duration timeout);
  bool running() const;
  // Failed line writes, flushes and closes so far.
  std::uint64_t write_failures() const;

  struct State;

 private:
  HalTrace() = default;
  std::shared_ptr<State> state_;
  std::thread thread_;
};

}  // namespace arm_hw

// ---- test seam ----
namespace arm_hw::testing {
// Called by the writer thread before it writes each record line (a test stalls the writer here).
// nullptr (the default) removes it.
using TraceLineHook = void (*)();
void set_trace_line_hook(TraceLineHook hook);
}  // namespace arm_hw::testing
