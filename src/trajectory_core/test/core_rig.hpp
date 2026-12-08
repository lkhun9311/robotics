// SPDX-License-Identifier: Apache-2.0
// A logic-time driver for ControllerCore: one link (manager 100), a fake HAL view, and every trace
// record the core emits.
#pragma once

#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <variant>
#include <vector>

#include "hal_contract/records.hpp"
#include "hal_contract/transaction.hpp"
#include "manager_ipc/messages.hpp"
#include "runtime_core/time.hpp"
#include "trajectory_core/core.hpp"
#include "trajectory_core/trace_record.hpp"

namespace trajectory_core::testing {

namespace rc = runtime_core;
namespace hc = hal_contract;
namespace mi = manager_ipc;

inline constexpr rc::Duration kT = rc::milliseconds(10);
inline constexpr std::int64_t kTns = 10'000'000;
inline constexpr rc::MonoTime kT0{1'000'000'000};
inline constexpr std::uint8_t kArmed = static_cast<std::uint8_t>(hc::ArmState::kArmed);

inline rc::MonoTime at_us(std::int64_t us) { return kT0 + rc::microseconds(us); }
inline rc::MonoTime at_ms(std::int64_t ms) { return kT0 + rc::milliseconds(ms); }

inline hc::AuthorityId authority(std::uint64_t manager, std::uint64_t session,
                                 std::uint64_t generation) {
  return hc::AuthorityId{rc::ManagerInstance{manager}, rc::SessionId{session},
                         rc::Generation{generation}};
}

inline const Joints kStart{0.1, -0.2, 0.3, -0.4, 0.5, -0.6};

inline CoreConfig test_config() {
  CoreConfig c{};
  c.position_min = {-3.0, -2.5, -2.0, -3.0, -2.5, -2.0};
  c.position_max = {3.0, 2.5, 2.0, 3.0, 2.5, 2.0};
  return c;
}

// `base` with joint `joint` moved by each offset in turn.
inline std::vector<mi::Point> offsets(const Joints& base, std::size_t joint,
                                      const std::vector<double>& by) {
  std::vector<mi::Point> out;
  for (const double d : by) {
    mi::Point p = base;
    p[joint] = base[joint] + d;
    out.push_back(p);
  }
  return out;
}

// `base` with joint `joint` moved by the running sum of `steps`, starting with `base` itself.
inline std::vector<mi::Point> steps_from(const Joints& base, std::size_t joint,
                                         const std::vector<double>& steps) {
  std::vector<double> by{0.0};
  double sum = 0.0;
  for (const double s : steps) {
    sum += s;
    by.push_back(sum);
  }
  return offsets(base, joint, by);
}

struct TrajectorySpec {
  hc::AuthorityId id{};
  std::uint64_t trajectory_id{0};
  std::uint64_t request_seq{0};
  std::vector<mi::Point> points{};
  std::optional<std::int64_t> accept_by_ns{};  // default now + 100 ms
  std::optional<std::int64_t> end_limit_ns{};  // default now + count T + 500 ms
  std::int64_t period_ns{kTns};
  std::uint16_t origin{0};
  std::optional<std::uint32_t> count{};  // default points.size()
};

class CoreRig {
 public:
  explicit CoreRig(CoreConfig config = test_config(), Joints start = kStart,
                   std::uint64_t manager = 100)
      : core_(std::make_unique<ControllerCore>(config)),
        msg_(std::make_unique<mi::ManagerMessage>()),
        manager_(manager) {
    core_->set_trace_sink(&CoreRig::collect, this);
    view_.measured = start;
    core_->observe_epoch(epoch_);
    core_->on_activate(start);
    hello(kT0);
  }

  ControllerCore& core() { return *core_; }

  mi::Header header(mi::Kind kind) {
    mi::Header h{};
    h.kind = kind;
    h.manager = manager_;
    h.link_session = link_session_;
    h.msg_seq = next_msg_seq_++;
    return h;
  }

  // Sends the message held in msg_ under the current epoch, or `epoch` when given.
  mi::Header send(mi::Kind kind, rc::MonoTime now, std::optional<std::uint64_t> epoch = {}) {
    const mi::Header h = header(kind);
    core_->accept(epoch.value_or(epoch_), h, *msg_, now);
    return h;
  }

  void hello(rc::MonoTime now) {
    next_msg_seq_ = 0;
    *msg_ = mi::Hello{};
    send(mi::Kind::kHello, now);
  }

  // A new link: the epoch moves, a new link session greets with `manager`.
  void reconnect(std::uint64_t epoch, std::uint64_t manager, rc::MonoTime now) {
    epoch_ = epoch;
    manager_ = manager;
    ++link_session_;
    core_->observe_epoch(epoch_);
    hello(now);
  }

  mi::Header arm(const hc::AuthorityId& id, std::uint64_t request_id, rc::MonoTime now,
                 std::optional<std::int64_t> hold_until_ns = {},
                 std::optional<std::uint64_t> epoch = {}) {
    *msg_ = mi::Arm{id, hold_until_ns.value_or((now + rc::milliseconds(900)).ns), request_id};
    return send(mi::Kind::kArm, now, epoch);
  }

  mi::Header permit(const hc::AuthorityId& id, std::int64_t expires_ns, rc::MonoTime now,
                    std::optional<std::uint64_t> epoch = {}) {
    *msg_ = mi::Permit{id, expires_ns};
    return send(mi::Kind::kPermit, now, epoch);
  }

  mi::Header revoke(rc::MonoTime now) {
    *msg_ = mi::Revoke{};
    return send(mi::Kind::kRevoke, now);
  }

  mi::Header trajectory(const TrajectorySpec& s, rc::MonoTime now) {
    msg_->emplace<mi::Trajectory>();
    auto& t = std::get<mi::Trajectory>(*msg_);
    t.id = s.id;
    t.trajectory_id = s.trajectory_id;
    t.request_seq = s.request_seq;
    t.origin = s.origin;
    t.count = s.count.value_or(static_cast<std::uint32_t>(s.points.size()));
    t.accept_by_ns = s.accept_by_ns.value_or((now + rc::milliseconds(100)).ns);
    t.end_limit_ns = s.end_limit_ns.value_or(
        now.ns + static_cast<std::int64_t>(s.points.size()) * kTns + 500'000'000);
    t.period_ns = s.period_ns;
    for (std::size_t i = 0; i < s.points.size() && i < mi::kMaxPoints; ++i)
      t.points[i] = s.points[i];
    return send(mi::Kind::kTrajectory, now);
  }

  // One update with view_; sampled_at follows now unless auto_sample_ is off.
  // Unless auto_eval_ is off, view_.eval first becomes the fake HAL's evaluation record of the
  // previous output, as hal/eval_* publishes it after write(): kSend for a new seq, kDuplicate for
  // the seq last sent, or next_verdict_ once; tear_next_eval_ breaks that record's seal once.
  Output update(rc::MonoTime now) {
    if (auto_sample_) view_.sampled_at = now;
    if (auto_eval_ && last_.tx) evaluate(*last_.tx, now);
    last_ = core_->update(view_, now);
    return last_;
  }

  // Arms `id` at `now` (following), then reports the forwarded arm complete at now + T, which
  // freezes the hold (holding) at view_.measured.
  Output arm_and_hold(const hc::AuthorityId& id, std::uint64_t request_id, rc::MonoTime now) {
    arm(id, request_id, now);
    const Output following = update(now);
    EXPECT_TRUE(following.tx.has_value());
    if (!following.tx) return following;
    view_.arm_state = kArmed;
    view_.armed_request_id = following.tx->tx.arm.request_id;
    const Output held = update(now + kT);
    EXPECT_EQ(core_->status().output_state, mi::OutputState::kHolding);
    return held;
  }

  template <class R>
  std::vector<R> records() const {
    std::vector<R> out;
    for (const TraceRecord& r : records_) {
      if (const R* x = std::get_if<R>(&r)) out.push_back(*x);
    }
    return out;
  }

  std::uint64_t epoch() const { return epoch_; }
  std::uint64_t link_session() const { return link_session_; }

  HalView view_{.feedback_sealed = true};
  bool auto_sample_{true};
  bool auto_eval_{true};
  std::optional<hc::HalVerdict> next_verdict_{};
  bool tear_next_eval_{false};
  Output last_{};
  std::vector<TraceRecord> records_;

 private:
  static void collect(void* self, const TraceRecord& r) {
    static_cast<CoreRig*>(self)->records_.push_back(r);
  }

  void evaluate(const SealedTransaction& s, rc::MonoTime now) {
    const std::uint64_t seq = s.tx.setpoint.snapshot.source_seq;
    const hc::HalVerdict v = next_verdict_.value_or(seq == sent_seq_ ? hc::HalVerdict::kDuplicate
                                                                     : hc::HalVerdict::kSend);
    next_verdict_.reset();
    if (v == hc::HalVerdict::kSend) sent_seq_ = seq;
    const auto code = static_cast<std::uint8_t>(v);
    const auto ns = static_cast<std::uint64_t>(now.ns);
    ++eval_ordinal_;
    view_.eval = EvalRecord{eval_ordinal_, seq, ns, code,
                            hc::evaluation_digest(eval_ordinal_, seq, ns, code)};
    if (tear_next_eval_) view_.eval.digest ^= 1U;
    tear_next_eval_ = false;
  }

  std::unique_ptr<ControllerCore> core_;
  std::unique_ptr<mi::ManagerMessage> msg_;
  std::uint64_t manager_;
  std::uint64_t epoch_{1};
  std::uint64_t link_session_{7};
  std::uint64_t next_msg_seq_{0};
  std::uint64_t sent_seq_{0};
  std::uint64_t eval_ordinal_{0};
};

inline const SealedTransaction& tx_of(const Output& o) {
  EXPECT_TRUE(o.tx.has_value());
  static const SealedTransaction kNone{};
  return o.tx ? *o.tx : kNone;
}

inline Joints positions(const Output& o) { return tx_of(o).tx.setpoint.snapshot.position; }
inline std::uint64_t seq_of(const Output& o) { return tx_of(o).tx.setpoint.snapshot.source_seq; }

}  // namespace trajectory_core::testing
