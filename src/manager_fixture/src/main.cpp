// SPDX-License-Identifier: Apache-2.0
// manager_fixture: connects to the permit trajectory controller as its manager and runs one
// scenario (v5 D17, E3d-1 Task 5).
// Exit 0 when the scenario completed, 1 on scenario_failed, 2 on bad arguments.
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fstream>
#include <limits>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "manager_fixture/json_trace.hpp"
#include "manager_fixture/manager_core.hpp"
#include "manager_fixture/scenario_checks.hpp"
#include "manager_ipc/codec.hpp"
#include "manager_ipc/link.hpp"

namespace mf = manager_fixture;
namespace mi = manager_ipc;
namespace rc = runtime_core;

namespace {

constexpr int kExitDone = 0;
constexpr int kExitFailed = 1;
constexpr int kExitUsage = 2;
// The position bounds of bpath_controllers.yaml, which a target must respect.
constexpr double kBound = 6.28319;

struct Args {
  std::string ipc;
  std::string scenario;
  std::string trace;
  std::optional<std::uint64_t> manager;
  std::optional<mf::Joints> target;
  std::optional<mf::Joints> target2;
  std::optional<std::int64_t> duration_ms;
  bool no_renew{false};
  std::string copy_from;
  bool self_test{false};
};

void usage() {
  std::fprintf(stderr,
               "usage: manager_fixture --ipc PATH --scenario "
               "normal|stream|generation_switch|generation_block|bypass --trace PATH "
               "[--manager N] [--target LIST] [--target2 LIST] [--duration-ms MS] [--no-renew] "
               "[--copy-permit-from TRACE] [--self-test]\n");
}

std::optional<std::uint64_t> parse_u64(const std::string& s) {
  if (s.empty() || s[0] == '-') return std::nullopt;
  char* end = nullptr;
  errno = 0;
  const unsigned long long v = std::strtoull(s.c_str(), &end, 10);
  if (errno != 0 || end == s.c_str() || *end != '\0') return std::nullopt;
  return static_cast<std::uint64_t>(v);
}

// Six comma-separated finite joint values inside the controller's position bounds.
std::optional<mf::Joints> parse_joints(const std::string& s) {
  mf::Joints out{};
  std::size_t at = 0;
  for (std::size_t j = 0; j < out.size(); ++j) {
    const std::size_t comma = s.find(',', at);
    const bool last = j + 1 == out.size();
    if (last != (comma == std::string::npos)) return std::nullopt;
    const std::string part = s.substr(at, last ? std::string::npos : comma - at);
    char* end = nullptr;
    errno = 0;
    const double v = std::strtod(part.c_str(), &end);
    if (part.empty() || errno != 0 || *end != '\0' || !std::isfinite(v) || v < -kBound ||
        v > kBound) {
      return std::nullopt;
    }
    out[j] = v;
    at = comma + 1;
  }
  return out;
}

std::optional<Args> parse_args(int argc, char** argv) {
  Args a;
  for (int i = 1; i < argc; ++i) {
    const std::string_view flag = argv[i];
    auto value = [&]() -> std::optional<std::string> {
      if (i + 1 >= argc) return std::nullopt;
      return std::string(argv[++i]);
    };
    if (flag == "--no-renew") {
      a.no_renew = true;
    } else if (flag == "--self-test") {
      a.self_test = true;
    } else if (flag == "--ipc" || flag == "--scenario" || flag == "--trace" ||
               flag == "--manager" || flag == "--target" || flag == "--target2" ||
               flag == "--duration-ms" || flag == "--copy-permit-from") {
      const auto v = value();
      if (!v) return std::nullopt;
      if (flag == "--ipc") {
        a.ipc = *v;
      } else if (flag == "--scenario") {
        a.scenario = *v;
      } else if (flag == "--trace") {
        a.trace = *v;
      } else if (flag == "--manager") {
        a.manager = parse_u64(*v);
        if (!a.manager || *a.manager == 0) return std::nullopt;
      } else if (flag == "--target") {
        a.target = parse_joints(*v);
        if (!a.target) return std::nullopt;
      } else if (flag == "--target2") {
        a.target2 = parse_joints(*v);
        if (!a.target2) return std::nullopt;
      } else if (flag == "--duration-ms") {
        const auto d = parse_u64(*v);
        if (!d || *d == 0 || *d > 3'600'000) return std::nullopt;
        a.duration_ms = static_cast<std::int64_t>(*d);
      } else {
        a.copy_from = *v;
      }
    } else {
      return std::nullopt;
    }
  }
  if (a.trace.empty()) return std::nullopt;
  if (a.self_test) return a;
  if (a.ipc.empty()) return std::nullopt;
  const bool needs_target = a.scenario == "normal" || a.scenario == "stream" ||
                            a.scenario == "generation_switch" || a.scenario == "generation_block";
  if (!needs_target && a.scenario != "bypass") return std::nullopt;
  if (needs_target && !a.target) return std::nullopt;
  if (a.scenario == "generation_switch" && !a.target2) return std::nullopt;
  if (a.scenario == "bypass" && a.copy_from.empty()) return std::nullopt;
  return a;
}

// The kill-point seam of test_fixture_kill_points.py: MANAGER_FIXTURE_KILL_AT=<point>:<n> sends
// SIGKILL to this process at the n-th permit, before its permit_issued record is written
// (before_write), after the record and before the send (after_write), or after the send
// (after_send).
struct KillHook {
  enum class Point { kNone, kBeforeWrite, kAfterWrite, kAfterSend };
  Point point{Point::kNone};
  std::uint64_t n{0};
  std::uint64_t records{0};
  std::uint64_t sends{0};

  static std::optional<KillHook> from_env() {
    KillHook h;
    const char* env = std::getenv("MANAGER_FIXTURE_KILL_AT");
    if (env == nullptr || *env == '\0') return h;
    const std::string s = env;
    const auto colon = s.find(':');
    if (colon == std::string::npos) return std::nullopt;
    const std::string where = s.substr(0, colon);
    const auto n = parse_u64(s.substr(colon + 1));
    if (!n || *n == 0) return std::nullopt;
    if (where == "before_write") {
      h.point = Point::kBeforeWrite;
    } else if (where == "after_write") {
      h.point = Point::kAfterWrite;
    } else if (where == "after_send") {
      h.point = Point::kAfterSend;
    } else {
      return std::nullopt;
    }
    h.n = *n;
    return h;
  }

  void at(Point p, std::uint64_t count) const {
    if (p == point && count == n) std::raise(SIGKILL);
  }
};

rc::MonoTime now() { return rc::SystemMonotonicClock{}.now(); }

// The identity of the newest permit_issued record of a manager trace; a last line without its
// newline is ignored.
std::optional<mi::AuthorityId> copied_identity(const std::string& path) {
  std::ifstream in(path);
  if (!in) return std::nullopt;
  std::stringstream all;
  all << in.rdbuf();
  const std::string text = all.str();
  std::optional<mi::AuthorityId> found;
  std::size_t at = 0;
  while (true) {
    const std::size_t nl = text.find('\n', at);
    if (nl == std::string::npos) break;
    const std::string line = text.substr(at, nl - at);
    at = nl + 1;
    if (line.find("\"kind\":\"permit_issued\"") == std::string::npos) continue;
    auto field = [&](const char* name) -> std::optional<std::uint64_t> {
      const std::string key = std::string("\"") + name + "\":";
      const auto p = line.find(key);
      if (p == std::string::npos) return std::nullopt;
      const auto end = line.find_first_of(",}", p + key.size());
      return parse_u64(line.substr(p + key.size(), end - p - key.size()));
    };
    const auto m = field("manager");
    const auto s = field("session");
    const auto g = field("generation");
    if (!m || !s || !g) return std::nullopt;
    found = mi::AuthorityId{rc::ManagerInstance{*m}, rc::SessionId{*s}, rc::Generation{*g}};
  }
  return found;
}

// One connection to the controller and the core that talks over it.
class Link {
 public:
  Link(mi::Connection conn, mf::ManagerCore& core, KillHook& hook)
      : conn_(std::move(conn)), core_(core), hook_(hook) {}

  // Sends each message in order; false (link down, scenario failed) when one cannot be sent.
  bool send(const std::vector<mf::Outgoing>& out) {
    for (const auto& o : out) {
      const bool permit = std::holds_alternative<mi::Permit>(o.message);
      if (permit) hook_.at(KillHook::Point::kAfterWrite, ++hook_.sends);
      const auto bytes = mi::encode(o.header, o.message);
      if (!send_bytes(bytes)) {
        core_.link_down("send_failed", now());
        return false;
      }
      if (permit) hook_.at(KillHook::Point::kAfterSend, hook_.sends);
    }
    return true;
  }

  // Waits up to `wait_ms` for statuses and hands each to the core.
  // Returns the number of statuses read, or nothing when the link closed or broke.
  std::optional<int> receive(int wait_ms) {
    drained_.clear();
    pollfd p{conn_.fd(), POLLIN, 0};
    const int r = ::poll(&p, 1, wait_ms);
    if (r < 0 && errno != EINTR) return fail_link("poll_failed");
    if (r <= 0) return 0;
    int got = 0;
    while (true) {
      const auto rr = conn_.recv(buffer_);
      if (rr.status == mi::IoStatus::kWouldBlock) return got;
      if (rr.status == mi::IoStatus::kClosed) return fail_link("peer_closed");
      if (rr.status != mi::IoStatus::kOk) return fail_link(mi::to_string(rr.status));
      const auto d = mi::decode_status(std::span<const std::uint8_t>(buffer_.data(), rr.size));
      if (!d.ok()) return fail_link(std::string("bad_status:") + mi::to_string(d.error));
      if (d.header.manager != core_.authority().manager.value ||
          d.header.link_session != core_.link_session() || d.header.msg_seq <= last_status_seq_) {
        return fail_link("status_header");
      }
      last_status_seq_ = d.header.msg_seq;
      ++got;
      drained_.push_back(d.status);
      if (!send(core_.on_status(d.status, now()))) return std::nullopt;
      if (core_.failed()) return std::nullopt;
    }
  }

  // The statuses the last receive read, oldest first.
  const std::vector<mi::Status>& drained() const { return drained_; }

 private:
  bool send_bytes(const std::vector<std::uint8_t>& bytes) {
    const rc::MonoTime give_up = now() + rc::milliseconds(1000);
    while (true) {
      const auto s = conn_.send(bytes);
      if (s == mi::IoStatus::kOk) return true;
      if (s != mi::IoStatus::kWouldBlock || now() >= give_up) return false;
      pollfd p{conn_.fd(), POLLOUT, 0};
      (void)::poll(&p, 1, 10);
    }
  }

  std::optional<int> fail_link(const std::string& reason) {
    core_.link_down(reason, now());
    return std::nullopt;
  }

  mi::Connection conn_;
  mf::ManagerCore& core_;
  KillHook& hook_;
  std::uint64_t last_status_seq_{0};
  std::vector<mi::Status> drained_;
  std::array<std::uint8_t, mi::kMaxDatagram> buffer_{};
};

std::optional<mi::Connection> connect_within(const std::string& path, rc::Duration limit) {
  const rc::MonoTime give_up = now() + limit;
  while (true) {
    auto c = mi::connect_client(path);
    if (c) return c;
    if (now() >= give_up) return std::nullopt;
    ::usleep(10'000);
  }
}

// The scenarios of v5 Task 5, driven by the newest status.
class Scenario {
 public:
  enum class Result { kRunning, kDone, kFailed };

  // parse_args guarantees the targets each scenario needs; a missing one is all zeros.
  Scenario(const Args& a, mf::ManagerCore& core, Link& link, rc::MonoTime started)
      : a_(a),
        target_(a.target.value_or(mf::Joints{})),
        target2_(a.target2.value_or(mf::Joints{})),
        core_(core),
        link_(link),
        started_(started) {
    const bool timed = a.scenario == "stream" || a.scenario == "generation_block";
    run_for_ = rc::milliseconds(a.duration_ms.value_or(timed ? 10'000 : 60'000));
    // A timed scenario may finish its last trajectory after the duration.
    give_up_ = started + run_for_ + (timed ? rc::milliseconds(30'000) : rc::Duration{});
  }

  // Every status a poll read, before the step that follows it.
  // Called right after the poll that read `statuses`, so now() is no earlier than any read.
  void observe(const std::vector<mi::Status>& statuses) { block_.on_poll(statuses, now()); }

  Result step(rc::MonoTime t) {
    if (core_.failed()) return Result::kFailed;
    // Every step, statuses or not: a controller silent after the Arm still fails at hold_until.
    if (core_.check_arming_deadline(t)) return Result::kFailed;
    if (t >= give_up_) return fail("timeout", t);
    const auto& s = core_.last_status();
    if (!s) return Result::kRunning;
    switch (phase_) {
      case Phase::kFirstStatus:
        return send(core_.arm(t), Phase::kArming);
      case Phase::kArming:
        if (core_.state() != rc::RobotState::kEnabled) return Result::kRunning;
        if (a_.scenario == "generation_switch" && rearmed_) {
          // g2 is adopted: the g1 trajectory replayed first.
          // The fresh one under g1's identity follows once the replay's refusal is seen.
          const auto out = core_.resend_trajectory(g1_trajectory_, t);
          if (!out.empty()) stale_.replay_sent(s->rejected, out.front().header.msg_seq);
          return send(out, Phase::kStale);
        }
        return go(target_, t);
      case Phase::kStale:
        // Each refused by the controller for its own reason (kReplay, kIdentityMismatch) before g2
        // moves.
        switch (stale_.on_status(*s)) {
          case mf::StaleRefusals::Next::kWait:
            return Result::kRunning;
          case mf::StaleRefusals::Next::kSendStale: {
            const auto out = core_.stale_authority_trajectory(t);
            if (!out.empty()) stale_.stale_sent(s->rejected, out.front().header.msg_seq);
            return send(out, Phase::kStale);
          }
          case mf::StaleRefusals::Next::kDone:
            return go(target2_, t);
          case mf::StaleRefusals::Next::kFailed:
            return fail(stale_.failure(), t);
        }
        return Result::kRunning;
      case Phase::kMoving:
        return moving(*s, t);
      case Phase::kAwaitBaseline: {
        if (!block_.baseline_ready()) {
          return block_.baseline_overdue(t) ? fail("block_not_observed", t) : Result::kRunning;
        }
        phase_ = Phase::kBlocked;
        const auto out = core_.foreign_permit(t);
        if (out.empty() || !link_.send(out)) return fail("send_failed", t);
        // Read after the send, so the final status is never one of a cycle that began before the
        // permit was written.
        block_.sent(core_.authority(), now(), started_ + run_for_);
        return Result::kRunning;
      }
      case Phase::kBlocked:
        // Exit 0 only with a counted refusal of the foreign permit, no counted send or missed
        // evaluation, and a final status after the duration (D20).
        switch (block_.outcome(t)) {
          case mf::BlockOutcome::kRunning:
            return Result::kRunning;
          case mf::BlockOutcome::kDone:
            return Result::kDone;
          case mf::BlockOutcome::kNotObserved:
            return fail("block_not_observed", t);
          case mf::BlockOutcome::kAccepted:
            return fail("foreign_permit_accepted", t);
          case mf::BlockOutcome::kEvalGap:
            return fail("hal_evaluation_missed", t);
        }
        return Result::kRunning;
    }
    return Result::kRunning;
  }

 private:
  enum class Phase { kFirstStatus, kArming, kStale, kMoving, kAwaitBaseline, kBlocked };

  Result fail(const char* reason, rc::MonoTime t) {
    core_.fail(reason, t);
    return Result::kFailed;
  }

  Result send(const std::vector<mf::Outgoing>& out, Phase next) {
    if (out.empty() || !link_.send(out) || core_.failed()) {
      if (!core_.failed()) core_.fail("send_failed", now());
      return Result::kFailed;
    }
    phase_ = next;
    return Result::kRunning;
  }

  Result go(const mf::Joints& target, rc::MonoTime t) {
    const auto& s = core_.last_status();
    rejected_before_ = s ? s->rejected : 0;
    const Result r = send(core_.send_trajectory(target, t), Phase::kMoving);
    moving_to_ = core_.last_trajectory_id();
    to_target_ = &target == &target_;
    return r;
  }

  Result moving(const mi::Status& s, rc::MonoTime t) {
    if (s.rejected > rejected_before_) return fail("trajectory_rejected", t);
    const bool here = s.trajectory_id == moving_to_;
    if (here && s.output_state == mi::OutputState::kEndLimitExceeded) {
      return fail("end_limit_exceeded", t);
    }
    if (a_.scenario == "generation_block" && here) {
      const std::uint64_t now_past = points_past_ + s.point_index;
      if (now_past >= 30) {
        // The foreign permit goes out once a status holds every verdict before this point.
        phase_ = Phase::kAwaitBaseline;
        block_.await_baseline(now());
        return Result::kRunning;
      }
    }
    if (!(here && s.output_state == mi::OutputState::kFinalHold && s.goal_reached)) {
      return Result::kRunning;
    }
    points_past_ += s.point_index + 1;
    if (a_.scenario == "normal" || (a_.scenario == "generation_switch" && rearmed_)) {
      return finish(t);
    }
    if (a_.scenario == "generation_switch") {
      g1_trajectory_ = moving_to_;
      rearmed_ = true;
      return send(core_.arm(t), Phase::kArming);
    }
    // stream and generation_block: back and forth between the target and zero.
    if (a_.scenario == "stream" && t >= started_ + run_for_) return finish(t);
    return go(to_target_ ? kZero : target_, t);
  }

  Result finish(rc::MonoTime t) {
    const auto out = core_.revoke(t);
    if (out.empty() || !link_.send(out)) return fail("send_failed", t);
    return Result::kDone;
  }

  static constexpr mf::Joints kZero{};
  const Args& a_;
  mf::Joints target_;
  mf::Joints target2_;
  mf::ManagerCore& core_;
  Link& link_;
  rc::MonoTime started_;
  rc::Duration run_for_{};
  rc::MonoTime give_up_{};
  Phase phase_{Phase::kFirstStatus};
  std::uint64_t moving_to_{0};
  bool to_target_{false};
  bool rearmed_{false};
  std::uint64_t g1_trajectory_{0};
  std::uint64_t rejected_before_{0};
  std::uint64_t points_past_{0};
  mf::StaleRefusals stale_;
  mf::PermitBlock block_;
};

int run_scenario(const Args& a, mf::JsonTrace& trace, KillHook& hook) {
  const rc::MonoTime started = now();
  mf::ManagerConfig config;
  // A restarted fixture has a larger instance than any before it (v5 D7).
  config.manager = rc::ManagerInstance{a.manager.value_or(static_cast<std::uint64_t>(started.ns))};
  config.renew = !a.no_renew;
  std::optional<mi::AuthorityId> copied;
  if (a.scenario == "bypass") {
    copied = copied_identity(a.copy_from);
    // The copy is sent under the copied manager's own name.
    if (copied) config.manager = copied->manager;
  }
  mf::ManagerCore core(config, trace);
  if (!core.begin(a.scenario, started)) return kExitFailed;
  if (a.scenario == "bypass" && !copied.has_value()) {
    core.fail("copy_permit_unreadable", now());
    return kExitFailed;
  }
  auto conn = connect_within(a.ipc, rc::milliseconds(2000));
  if (!conn) {
    core.fail("connect_failed", now());
    return kExitFailed;
  }
  Link link(std::move(*conn), core, hook);
  const auto hello = core.start(now());
  if (core.failed()) return kExitFailed;
  if (a.scenario == "bypass") {
    // The copy goes out once after the Hello.
    // The controller is expected to refuse this second connection, so a send that fails on the
    // closed socket ends the scenario normally; link_down records it.
    if (copied.has_value() && link.send(hello)) {
      (void)link.send(core.copied_permit(copied.value(), now()));
    }
    if (core.failed()) return kExitFailed;
    return core.end(now()) ? kExitDone : kExitFailed;
  }
  if (!link.send(hello)) {
    core.fail("send_failed", now());
    return kExitFailed;
  }
  Scenario scenario(a, core, link, started);
  while (true) {
    const auto got = link.receive(5);
    if (!got) {
      if (!core.failed()) core.fail("link_down", now());
      return kExitFailed;
    }
    scenario.observe(link.drained());
    const auto r = scenario.step(now());
    if (r == Scenario::Result::kFailed) return kExitFailed;
    if (r == Scenario::Result::kDone) return core.end(now()) ? kExitDone : kExitFailed;
  }
}

// --self-test: a whole manager conversation without a socket, with fixed values chosen to be hard
// to print (extremes, subnormals, non-terminating binary fractions).
// The trace goes to --trace; stdout gets every double the trace should hold, as C99 hex floats,
// and the integer extremes, for test_fixture_trace_roundtrip.py to compare bit for bit.
int self_test(mf::JsonTrace& trace) {
  mf::ManagerConfig config;
  config.manager = rc::ManagerInstance{std::numeric_limits<std::uint64_t>::max()};
  mf::ManagerCore core(config, trace);
  rc::MonoTime t{1'000'000'000};
  auto tick = [&]() { t = t + rc::milliseconds(5); };
  if (!core.begin("self_test", t)) return kExitFailed;
  core.start(t);

  mi::Status idle{};
  idle.controller_ns = std::numeric_limits<std::int64_t>::min();
  idle.output_state = mi::OutputState::kIdle;
  idle.measured = {0.1,     1.0 / 3.0, -0.0, 1e-300, std::numeric_limits<double>::denorm_min(),
                   -6.28319};
  idle.output = {std::numeric_limits<double>::max(),
                 std::numeric_limits<double>::lowest(),
                 1e22,
                 0.30000000000000004,
                 2.0,
                 -1.0};
  idle.rejected = std::numeric_limits<std::uint64_t>::max();
  idle.hal_stop = {0, 1, 2, 3, 4, 255};
  tick();
  idle.hal_sampled_ns = t.ns;
  core.on_status(idle, t);
  tick();
  const auto arm = core.arm(t);
  const auto* a = arm.empty() ? nullptr : std::get_if<mi::Arm>(&arm[0].message);
  if (a == nullptr) return kExitFailed;
  mi::Status hold{};
  hold.adopted = a->id;
  hold.manager_request_id = a->request_id;
  hold.forwarded_request_id = 99;
  hold.hal_armed_request_id = 99;
  hold.hal_arm_state = mf::kHalArmed;
  hold.output_state = mi::OutputState::kHolding;
  hold.progress_seq = 7;
  hold.measured = {0.1, 0.2, 0.3, -0.4, 0.5, 0.6};
  hold.output = hold.measured;
  tick();
  hold.controller_ns = t.ns;
  hold.hal_sampled_ns = t.ns;
  core.on_status(hold, t);
  tick();
  const mf::Joints target{0.35, 0.2, 0.25, -0.4, 0.5, 0.6};
  const auto sent = core.send_trajectory(target, t);
  const auto* traj = sent.empty() ? nullptr : std::get_if<mi::Trajectory>(&sent[0].message);
  if (traj == nullptr) return kExitFailed;
  tick();
  core.revoke(t);
  tick();
  if (core.failed() || !core.end(t)) return kExitFailed;

  auto hex = [](double v) {
    std::array<char, 64> buf{};
    std::snprintf(buf.data(), buf.size(), "\"%a\"", v);
    return std::string(buf.data());
  };
  auto hex_list = [&](std::span<const double> v) {
    std::string s = "[";
    for (std::size_t k = 0; k < v.size(); ++k) s += (k > 0 ? "," : "") + hex(v[k]);
    return s + "]";
  };
  std::string points = "[";
  for (std::uint32_t k = 0; k < traj->count; ++k) {
    points += (k > 0 ? "," : "") + hex_list(traj->points[k]);
  }
  points += "]";
  std::printf(
      "{\"manager\":%llu,\"controller_ns\":%lld,\"rejected\":%llu,\"idle_measured\":%s,"
      "\"idle_output\":%s,\"hold_measured\":%s,\"points\":%s}\n",
      static_cast<unsigned long long>(config.manager.value),
      static_cast<long long>(idle.controller_ns), static_cast<unsigned long long>(idle.rejected),
      hex_list(idle.measured).c_str(), hex_list(idle.output).c_str(),
      hex_list(hold.measured).c_str(), points.c_str());
  return std::fflush(stdout) == 0 ? kExitDone : kExitFailed;
}

}  // namespace

int main(int argc, char** argv) try {
  const auto args = parse_args(argc, argv);
  if (!args) {
    usage();
    return kExitUsage;
  }
  auto hook = KillHook::from_env();
  if (!hook) {
    std::fprintf(stderr, "manager_fixture: bad MANAGER_FIXTURE_KILL_AT\n");
    return kExitUsage;
  }
  const int fd = ::open(args->trace.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (fd < 0) {
    std::fprintf(stderr, "manager_fixture: cannot open the trace %s: %s\n", args->trace.c_str(),
                 std::strerror(errno));
    return kExitUsage;
  }
  mf::FdSink sink(fd);
  mf::JsonTrace trace(sink);
  if (hook->point == KillHook::Point::kBeforeWrite) {
    trace.set_before_write([&h = *hook](std::string_view kind) {
      if (kind == "permit_issued") h.at(KillHook::Point::kBeforeWrite, ++h.records);
    });
  }
  // A closed peer must show as a failed send, not end the process.
  std::signal(SIGPIPE, SIG_IGN);
  return args->self_test ? self_test(trace) : run_scenario(*args, trace, *hook);
} catch (const std::exception& e) {
  // Nothing should throw here; if something does, the scenario did not complete.
  std::fprintf(stderr, "manager_fixture: %s\n", e.what());
  return kExitFailed;
} catch (...) {
  return kExitFailed;
}
