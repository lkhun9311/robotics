// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <sys/types.h>

#include <cstdint>
#include <memory>
#include <string>
#include <thread>

#include "manager_ipc/messages.hpp"
#include "runtime_core/time.hpp"
#include "trajectory_core/channels.hpp"
#include "trajectory_core/trace_record.hpp"

// The controller's one I/O thread (v5 D2, D6, D8, D16, D21), without ROS.
//
// It owns the manager link and the controller trace file:
//   - listens on ipc_path; LinkOwner decides each connection (kOwn, kRefuseBusy, kRefuseUid), and
//     a refused socket is closed at once without touching the owner;
//   - receives, decodes and sequences the owner's datagrams and pushes each one into the RX ring
//     with the epoch it arrived under;
//     a decode error, a sequencing fault, a peer close or a full RX ring drops the link: the epoch
//     advances (LinkOwner::on_close) before the socket closes;
//   - sends the newest Status from the latest-value slot, at most every kStatusPeriod;
//   - formats the trace ring as JSON lines (trace_writer.hpp), with its own link records, and hands
//     them in order to a second thread, the trace writer, which alone writes the file and writes
//     exit last;
//     an owned link is dropped (link down, reason shutdown) before exit.
//     A trace write that blocks holds up only the writer: the link, and so a revocation, never
//     waits for the file.
//     Lines that find the writer's queue full are dropped and counted in exit's trace_overflow.
//     The writer blocks SIGPIPE: a FIFO whose reader has gone fails the writes, which are counted
//     there too, and never ends the process.
//
// The control thread (update()) is the only consumer of the RX ring, the only producer of the
// trace ring and the only writer of the status slot; none of them blocks, locks or allocates.
//
// LIFETIME (as canopen_backend::Worker and arm_hw::HalTrace): everything the thread touches lives
// in one shared_ptr<State> that the thread also holds.
// finish() asks the thread to drain the trace, end the writer (which writes exit) and end, and
// joins within a timeout; false (retryable) while it still runs, a writer blocked on the file
// included.
// The destructor gives a thread that was never asked to finish 1 s, then detaches it; the thread
// then keeps its state alive until it ends.
// Its code is in the plugin library, so an owner that lets it detach must pin the library.
namespace permit_trajectory_controller {

using Clock = runtime_core::MonoTime (*)();
using RxRing = trajectory_core::SpscRing<trajectory_core::RxRecord, trajectory_core::kRxSlots>;
using TraceRing =
    trajectory_core::SpscRing<trajectory_core::TraceRecord, trajectory_core::kTraceSlots>;
// A status with the link epoch of the update that produced it.
// The I/O thread sends it only while that epoch is still the owner's, so a status of a dropped
// owner never reaches the next one.
struct EpochStatus {
  std::uint64_t epoch{0};
  manager_ipc::Status status{};
};
using StatusSlot = trajectory_core::LatestSlot<EpochStatus>;

// The least time between two Status datagrams (v5 D5).
inline constexpr runtime_core::Duration kStatusPeriod = runtime_core::milliseconds(5);

struct IoConfig {
  std::string ipc_path;
  std::string trace_path;
  // The one uid allowed to own the link (R3: the controller passes geteuid()).
  uid_t allowed_uid{0};
  // The controller's clock, read by the thread for its link and exit records and status pacing.
  Clock clock{nullptr};
};

class IoThread {
 public:
  // Binds the listener (a live listener at the path fails), opens (truncates) the trace file and
  // starts the thread.
  // The open never waits: a trace FIFO that nobody reads fails at once.
  // nullptr with `error` set on any failure; nothing is left behind then.
  static std::unique_ptr<IoThread> start(const IoConfig& config, std::string* error);

  IoThread(const IoThread&) = delete;
  IoThread& operator=(const IoThread&) = delete;
  ~IoThread();

  // ---- control thread ----
  RxRing& rx();
  TraceRing& trace();
  StatusSlot& status();
  // LinkOwner's epoch (release/acquire).
  std::uint64_t epoch() const;
  // Drops the link if `epoch` is still the current one (the core refused its Hello, D7).
  void refuse_link(std::uint64_t epoch);
  std::uint64_t link_drops() const;
  std::uint64_t refused_connections() const;
  // Datagrams pushed into the RX ring since start (for tests).
  std::uint64_t received() const;
  // Status datagrams sent, and those a full socket buffer refused (v5 D5).
  std::uint64_t statuses_sent() const;
  std::uint64_t statuses_dropped() const;

  // ---- lifetime ----
  // Drains the trace ring, writes exit {t_ns, trace_overflow}, closes the file and the sockets
  // and joins within `timeout`.
  // True once the thread has ended.
  bool finish(runtime_core::Duration timeout);
  bool running() const;
  // finish() was called: the thread is ending or has ended, and takes no more records.
  bool stopping() const;
  // Running and not asked to finish.
  bool serving() const;
  // Trace lines that could not be formatted, queued for the writer or written, and failed flushes;
  // exit's trace_overflow counts them with the ring's drops.
  std::uint64_t write_failures() const;

  struct State;

 private:
  IoThread() = default;
  std::shared_ptr<State> state_;
  std::thread thread_;
};

}  // namespace permit_trajectory_controller

// ---- test seam ----
namespace permit_trajectory_controller::testing {
// Called by the I/O thread at the top of every loop turn (a test stalls the thread here).
// nullptr (the default) removes it.
using IoHook = void (*)();
void set_io_hook(IoHook hook);
// Called by the I/O thread when it drops a link, after the link line and before the epoch advances.
void set_drop_hook(IoHook hook);
// I/O thread states alive in this process (a detached thread keeps its own until it ends).
int io_states_alive();
}  // namespace permit_trajectory_controller::testing
