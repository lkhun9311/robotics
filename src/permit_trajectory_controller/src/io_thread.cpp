// SPDX-License-Identifier: Apache-2.0
#include "permit_trajectory_controller/io_thread.hpp"

#include <fcntl.h>
#include <poll.h>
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
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "manager_ipc/codec.hpp"
#include "manager_ipc/link.hpp"
#include "manager_ipc/owner.hpp"
#include "permit_trajectory_controller/trace_writer.hpp"

namespace permit_trajectory_controller {

namespace rc = runtime_core;
namespace mi = manager_ipc;
namespace tc = trajectory_core;

namespace {
std::atomic<testing::IoHook> g_io_hook{nullptr};
std::atomic<testing::IoHook> g_drop_hook{nullptr};
std::atomic<int> g_states_alive{0};
constexpr int kPollMs = 1;
constexpr rc::Duration kDestructorJoin{1'000'000'000};
// Formatted lines waiting for the writer thread: about 512 kB, a few seconds of updates.
constexpr std::size_t kLineSlots = 256;

// One formatted trace line, newline included.
struct Line {
  std::array<char, kLineBytes> text{};
  std::size_t size{0};
};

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

void testing::set_io_hook(testing::IoHook hook) { g_io_hook.store(hook); }
void testing::set_drop_hook(testing::IoHook hook) { g_drop_hook.store(hook); }
int testing::io_states_alive() { return g_states_alive.load(); }

struct IoThread::State {
  explicit State(mi::Listener l) : listener(std::move(l)) { g_states_alive.fetch_add(1); }
  State(const State&) = delete;
  State& operator=(const State&) = delete;
  ~State() {
    if (file != nullptr) std::fclose(file);
    g_states_alive.fetch_sub(1);
  }

  // ---- the hand-offs (control thread on the other side) ----
  RxRing rx;
  TraceRing trace;
  StatusSlot status;
  mi::LinkOwner* owner{nullptr};                 // points at owner_storage once constructed
  std::atomic<std::uint64_t> refuse_request{0};  // epoch + 1, 0 for none
  std::atomic<std::uint64_t> link_drops{0};
  std::atomic<std::uint64_t> refused{0};
  std::atomic<std::uint64_t> received{0};
  std::atomic<std::uint64_t> sent{0};
  std::atomic<std::uint64_t> send_drops{0};
  // Lines that could not be formatted, queued for the writer or written, and failed flushes
  // (counted in trace_overflow).
  std::atomic<std::uint64_t> write_failures{0};
  // I/O thread to writer thread: the I/O thread formats every trace line and the writer thread
  // writes them, so a write that blocks (a full disk, a FIFO nobody reads) never holds up the link,
  // and a drop still advances the epoch at once.
  // The lines keep the order the I/O thread gives them.
  trajectory_core::SpscRing<Line, kLineSlots> lines;
  std::atomic<bool> writer_stop{false};

  // ---- the I/O thread's own ----
  std::optional<mi::LinkOwner> owner_storage;
  mi::Listener listener;
  std::optional<mi::Connection> conn;
  mi::LinkSequencer sequencer;
  Clock clock{nullptr};
  std::array<std::uint8_t, mi::kMaxDatagram> buffer{};
  Line line{};
  mi::DecodeResult decoded{};
  tc::RxRecord record{};
  std::optional<mi::Status> pending_status;
  std::optional<rc::MonoTime> last_status_at;

  // ---- the writer thread's own ----
  std::FILE* file{nullptr};
  std::thread writer;  // started and joined by start() or the I/O thread

  // ---- control ----
  std::mutex mu;
  std::condition_variable cv;
  bool exited{false};  // guarded by mu
  std::atomic<bool> stopping{false};
  std::atomic<bool> done{false};

  rc::MonoTime now() const { return clock(); }

  void fail() { write_failures.fetch_add(1, std::memory_order_relaxed); }
  // A failed write, flush or close of the writer thread.
  void file_failed() {
    fail();
    consume_sigpipe();
  }

  // Hands the line formatted into `line` (n bytes, 0 if it did not fit) to the writer thread.
  void write_line(std::size_t n) {
    line.size = n;
    if (n == 0 || !lines.push(line)) fail();
  }

  void drain_trace() {
    while (const tc::TraceRecord* r = trace.front()) {
      write_line(format_record(*r, line.text.data(), line.text.size()));
      trace.pop();
    }
  }

  // The writer thread: writes the queued lines in order, flushes after each batch, and after
  // writer_stop the last of them and exit.
  void write_file() {
    block_sigpipe();
    for (;;) {
      // Read before the drain: every line queued before the stop is written by this turn.
      const bool stop = writer_stop.load(std::memory_order_acquire);
      bool wrote = false;
      while (const Line* l = lines.front()) {
        if (std::fwrite(l->text.data(), 1, l->size, file) == l->size) {
          wrote = true;
        } else {
          file_failed();
        }
        lines.pop();
      }
      if (wrote && std::fflush(file) != 0) file_failed();
      if (stop) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(kPollMs));
    }
    std::array<char, kLineBytes> exit_line{};
    const std::uint64_t lost = trace.dropped() + write_failures.load(std::memory_order_relaxed);
    const std::size_t n = format_exit(now().ns, lost, exit_line.data(), exit_line.size());
    if (n == 0 || std::fwrite(exit_line.data(), 1, n, file) != n) file_failed();
    if (std::fclose(file) != 0) file_failed();
    file = nullptr;
  }

  // Ends the writer thread after the lines queued so far (exit last) and joins it.
  void end_writer() {
    writer_stop.store(true, std::memory_order_release);
    if (writer.joinable()) writer.join();
  }

  void link_record(tc::LinkEvent event, const char* reason, std::uint64_t old_epoch,
                   std::uint64_t new_epoch) {
    // Every record queued before the change is written before it.
    drain_trace();
    write_line(format_link(now().ns, event, reason, old_epoch, new_epoch, line.text.data(),
                           line.text.size()));
  }

  // D6: the epoch advances before the socket closes, so nothing received under this owner can be
  // taken for the next one.
  // The link line is written first, so it precedes every cycle of the new epoch (the revocation
  // cycle among them); LinkOwner::on_close advances an owned link's epoch by exactly one.
  void drop(tc::LinkEvent event, const char* reason) {
    const std::uint64_t old_epoch = owner->epoch();
    link_record(event, reason, old_epoch, old_epoch + 1);
    if (const testing::IoHook hook = g_drop_hook.load()) hook();
    owner->on_close();
    conn.reset();
    sequencer = mi::LinkSequencer{};
    pending_status.reset();
    last_status_at.reset();
    link_drops.fetch_add(1, std::memory_order_relaxed);
  }

  void accept_all() {
    while (std::optional<mi::Connection> c = listener.accept()) {
      const std::optional<uid_t> uid = c->peer_uid();
      const std::uint64_t old_epoch = owner->epoch();
      // A peer whose uid cannot be read is never the allowed one.
      const mi::AcceptResult result = owner->on_accept(uid.value_or(static_cast<uid_t>(-1)));
      if (result == mi::AcceptResult::kOwn) {
        conn = std::move(c);
        sequencer = mi::LinkSequencer{};
        link_record(tc::LinkEvent::kUp, "none", old_epoch, owner->epoch());
      } else {
        // The refused socket closes here; the owner, its epoch and its link are untouched.
        refused.fetch_add(1, std::memory_order_relaxed);
        link_record(tc::LinkEvent::kRefused,
                    result == mi::AcceptResult::kRefuseUid ? "refuse_uid" : "refuse_busy",
                    old_epoch, old_epoch);
      }
    }
  }

  void receive() {
    std::array<char, 40> reason{};
    while (conn) {
      const mi::RecvResult r = conn->recv(buffer);
      if (r.status == mi::IoStatus::kWouldBlock) return;
      if (r.status == mi::IoStatus::kClosed) return drop(tc::LinkEvent::kDown, "peer_closed");
      if (r.status == mi::IoStatus::kTruncated) return drop(tc::LinkEvent::kDown, "truncated");
      if (r.status != mi::IoStatus::kOk) return drop(tc::LinkEvent::kDown, "io_error");
      decoded = mi::decode(std::span<const std::uint8_t>(buffer.data(), r.size));
      if (!decoded.ok()) {
        std::snprintf(reason.data(), reason.size(), "decode_%s", mi::to_string(decoded.error));
        return drop(tc::LinkEvent::kDown, reason.data());
      }
      if (const std::optional<mi::LinkFault> fault = sequencer.accept(decoded.header)) {
        return drop(tc::LinkEvent::kDown, mi::to_string(*fault));
      }
      record.epoch = owner->epoch();
      record.header = decoded.header;
      record.message = decoded.message;
      if (!rx.push(record)) return drop(tc::LinkEvent::kDown, "rx_ring_full");
      received.fetch_add(1, std::memory_order_relaxed);
    }
  }

  void handle_refusal() {
    const std::uint64_t request = refuse_request.exchange(0);
    if (request == 0 || !conn || request - 1 != owner->epoch()) return;
    drop(tc::LinkEvent::kRefused, "replay");
  }

  void send_status() {
    EpochStatus s{};
    // A status produced under an older epoch is a dropped owner's: it is never sent.
    if (status.read(s)) {
      if (s.epoch == owner->epoch()) {
        pending_status = s.status;
      } else {
        pending_status.reset();
      }
    }
    if (!conn || !pending_status) return;
    const rc::MonoTime t = now();
    if (last_status_at && (t - *last_status_at) < kStatusPeriod) return;
    const std::optional<mi::Header> h =
        sequencer.next_status_header(static_cast<std::uint64_t>(t.ns));
    if (!h) return;  // nothing before Hello
    const std::vector<std::uint8_t> datagram = mi::encode(*h, *pending_status);
    const mi::IoStatus sent_status = conn->send(datagram);
    if (sent_status == mi::IoStatus::kOk) {
      sent.fetch_add(1, std::memory_order_relaxed);
    } else if (sent_status == mi::IoStatus::kWouldBlock) {
      send_drops.fetch_add(1, std::memory_order_relaxed);
    } else if (sent_status == mi::IoStatus::kClosed) {
      // The peer closed after this turn's receive: the same drop receive() would have made.
      return drop(tc::LinkEvent::kDown, "peer_closed");
    } else {
      return drop(tc::LinkEvent::kDown, "io_error");
    }
    pending_status.reset();
    last_status_at = t;
  }

  void run() {
    std::array<pollfd, 2> fds{};
    while (!stopping.load(std::memory_order_acquire)) {
      if (const testing::IoHook hook = g_io_hook.load()) hook();
      fds[0] = pollfd{listener.fd(), POLLIN, 0};
      nfds_t n = 1;
      if (conn) {
        fds[1] = pollfd{conn->fd(), POLLIN, 0};
        n = 2;
      }
      ::poll(fds.data(), n, kPollMs);
      accept_all();
      receive();
      handle_refusal();
      send_status();
      drain_trace();
    }
    // An owned link ends like any other drop: the epoch advances and the line is traced.
    if (conn) drop(tc::LinkEvent::kDown, "shutdown");
    // After `stopping` the control thread pushes nothing (it refuses and counts): this drain is
    // the last.
    drain_trace();
    conn.reset();
    // The writer writes exit after the last line; a writer blocked on the file keeps this thread
    // here, and finish() then reports it still running.
    end_writer();
    {
      std::lock_guard<std::mutex> lock(mu);
      exited = true;
    }
    done.store(true, std::memory_order_release);
    cv.notify_all();
  }
};

std::unique_ptr<IoThread> IoThread::start(const IoConfig& config, std::string* error) {
  if (config.clock == nullptr) {
    *error = "no clock";
    return nullptr;
  }
  mi::ListenResult listened = mi::Listener::open(config.ipc_path);
  if (!listened.listener) {
    *error =
        "cannot listen on ipc_path '" + config.ipc_path + "': " + mi::to_string(listened.error);
    if (listened.sys_errno != 0)
      *error += std::string(" (") + std::strerror(listened.sys_errno) + ")";
    return nullptr;
  }
  auto state = std::make_shared<State>(std::move(*listened.listener));
  state->owner = &state->owner_storage.emplace(config.allowed_uid);
  state->clock = config.clock;
  state->file = open_for_writing(config.trace_path);
  if (state->file == nullptr) {
    *error = "cannot open trace_path '" + config.trace_path + "': " + open_error();
    return nullptr;
  }
  std::unique_ptr<IoThread> io(new IoThread());
  io->state_ = state;
  try {
    state->writer = std::thread([state] { state->write_file(); });
  } catch (const std::exception& e) {
    *error = std::string("cannot start the trace writer thread: ") + e.what();
    return nullptr;
  }
  try {
    io->thread_ = std::thread([state] { state->run(); });
  } catch (const std::exception& e) {
    state->end_writer();
    *error = std::string("cannot start the I/O thread: ") + e.what();
    return nullptr;
  }
  return io;
}

IoThread::~IoThread() {
  if (!thread_.joinable()) return;
  // A finish() that already gave the thread its time is not repeated.
  const bool asked = state_->stopping.load();
  if (!finish(asked ? rc::Duration{} : kDestructorJoin)) thread_.detach();
}

RxRing& IoThread::rx() { return state_->rx; }
TraceRing& IoThread::trace() { return state_->trace; }
StatusSlot& IoThread::status() { return state_->status; }
std::uint64_t IoThread::epoch() const { return state_->owner->epoch(); }

void IoThread::refuse_link(std::uint64_t epoch) {
  state_->refuse_request.store(epoch + 1, std::memory_order_relaxed);
}

std::uint64_t IoThread::link_drops() const {
  return state_->link_drops.load(std::memory_order_relaxed);
}
std::uint64_t IoThread::refused_connections() const {
  return state_->refused.load(std::memory_order_relaxed);
}
std::uint64_t IoThread::received() const {
  return state_->received.load(std::memory_order_relaxed);
}
std::uint64_t IoThread::statuses_sent() const {
  return state_->sent.load(std::memory_order_relaxed);
}
std::uint64_t IoThread::statuses_dropped() const {
  return state_->send_drops.load(std::memory_order_relaxed);
}

bool IoThread::finish(rc::Duration timeout) {
  if (!thread_.joinable()) return true;
  State& s = *state_;
  {
    std::unique_lock<std::mutex> lock(s.mu);
    s.stopping.store(true, std::memory_order_release);
    if (!s.cv.wait_for(lock, std::chrono::nanoseconds(timeout.ns), [&] { return s.exited; })) {
      return false;
    }
  }
  thread_.join();
  return true;
}

bool IoThread::stopping() const { return state_->stopping.load(std::memory_order_acquire); }

bool IoThread::serving() const { return running() && !stopping(); }

std::uint64_t IoThread::write_failures() const {
  return state_->write_failures.load(std::memory_order_relaxed);
}

bool IoThread::running() const {
  return thread_.joinable() && !state_->done.load(std::memory_order_acquire);
}

}  // namespace permit_trajectory_controller
