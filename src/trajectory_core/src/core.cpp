// SPDX-License-Identifier: Apache-2.0
#include "trajectory_core/core.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <variant>

namespace trajectory_core {

namespace rc = runtime_core;
namespace hc = hal_contract;
namespace mi = manager_ipc;

namespace {

bool finite(const Joints& q) {
  for (const double x : q) {
    if (!std::isfinite(x)) return false;
  }
  return true;
}

std::uint64_t as_bits(std::int64_t v) { return std::bit_cast<std::uint64_t>(v); }
std::int64_t from_bits(std::uint64_t v) { return std::bit_cast<std::int64_t>(v); }

}  // namespace

const char* to_string(RejectReason reason) {
  switch (reason) {
    case RejectReason::kReplay:
      return "replay";
    case RejectReason::kIdentityMismatch:
      return "identity_mismatch";
    case RejectReason::kNotAdopted:
      return "not_adopted";
    case RejectReason::kAcceptDeadlinePassed:
      return "accept_deadline_passed";
    case RejectReason::kWrongPeriod:
      return "wrong_period";
    case RejectReason::kEmpty:
      return "empty";
    case RejectReason::kNonFinite:
      return "non_finite";
    case RejectReason::kPositionLimit:
      return "position_limit";
    case RejectReason::kDiscontinuity:
      return "discontinuity";
    case RejectReason::kVelocityLimit:
      return "velocity_limit";
    case RejectReason::kAccelerationLimit:
      return "acceleration_limit";
    case RejectReason::kEndLimitTooSoon:
      return "end_limit_too_soon";
    case RejectReason::kBusy:
      return "busy";
  }
  return "unknown";
}

std::int64_t to_urad(double position) {
  const double urad = position * 1e6;
  // Beyond 2^62 micro-radians no joint position is meaningful, and llround could overflow.
  if (!std::isfinite(urad) || std::abs(urad) > 4.6e18) {
    return std::numeric_limits<std::int64_t>::min();
  }
  return static_cast<std::int64_t>(std::llround(urad));
}

ControllerCore::ControllerCore(CoreConfig config) : config_(config) {
  const auto positive = [](double x) { return std::isfinite(x) && x > 0.0; };
  if (config_.period.ns <= 0) throw std::invalid_argument("period must be positive");
  if (!positive(config_.v_max)) throw std::invalid_argument("v_max must be finite and positive");
  if (!positive(config_.a_max)) throw std::invalid_argument("a_max must be finite and positive");
  if (!std::isfinite(config_.continuity_tol) || config_.continuity_tol < 0.0) {
    throw std::invalid_argument("continuity_tol must be finite and not negative");
  }
  if (!std::isfinite(config_.goal_tol) || config_.goal_tol < 0.0) {
    throw std::invalid_argument("goal_tol must be finite and not negative");
  }
  if (config_.goal_samples < 1) throw std::invalid_argument("goal_samples must be at least 1");
  if (!finite(config_.position_min) || !finite(config_.position_max)) {
    throw std::invalid_argument("position bounds must be finite");
  }
  for (std::size_t j = 0; j < kJoints; ++j) {
    if (config_.position_min[j] >= config_.position_max[j]) {
      throw std::invalid_argument("position_min must be below position_max for every joint");
    }
  }
}

void ControllerCore::set_trace_sink(TraceSink sink, void* context) {
  sink_ = sink;
  sink_context_ = context;
}

void ControllerCore::emit(const TraceRecord& record) {
  if (sink_ != nullptr) sink_(sink_context_, record);
}

void ControllerCore::clear_authority() {
  adopted_.reset();
  arm_ = {};
  manager_request_id_ = 0;
  adoption_unwritten_ = false;
  permit_ = {};
  state_ = State::kIdle;
  count_ = 0;
  trajectory_id_ = 0;
  origin_ = 0;
  next_index_ = 0;
  has_pending_ = false;
  pending_ = {};
  confirmed_ = {};
  terminal_seq_ = 0;
  goal_reached_ = false;
  goal_count_ = 0;
  foreign_relayed_ = false;
}

void ControllerCore::on_activate(const Joints& measured) {
  clear_authority();
  written_since_activation_ = false;
  torn_since_activation_ = false;
  torn_ = {};
  last_ = {};
  output_ = measured;
  last_fresh_at_ = {};
  eval_baseline_ = false;
  eval_ok_ = false;
  last_eval_ = {};
  last_goal_sample_ = {};
  note_count_ = 0;
}

void ControllerCore::observe_epoch(std::uint64_t epoch) {
  if (epoch == epoch_) return;
  epoch_ = epoch;
  // D6: nothing of the old link survives; the next update writes the revocation.
  clear_authority();
  link_manager_.reset();
  link_refused_ = false;
}

void ControllerCore::reject(RejectReason reason, const mi::Header& header,
                            const hc::AuthorityId& id, std::uint64_t trajectory_id) {
  ++rejected_;
  last_reject_ = reason;
  last_reject_msg_seq_ = header.msg_seq;
  emit(RejectRecord{reason, trajectory_id, id.manager.value, id.session.value, id.generation.value,
                    header.link_session, header.msg_seq});
}

void ControllerCore::accept(std::uint64_t epoch, const mi::Header& header,
                            const mi::ManagerMessage& message, rc::MonoTime now) {
  if (epoch != epoch_) {
    ++discarded_;
    return;
  }
  if (std::holds_alternative<mi::Hello>(message)) {
    on_hello(header);
    return;
  }
  // D7: every message of a link whose Hello was refused (or never seen) is a replay.
  const bool link_ok = link_manager_.has_value() && *link_manager_ == header.manager;
  if (const auto* arm = std::get_if<mi::Arm>(&message)) {
    if (!link_ok) {
      reject(RejectReason::kReplay, header, arm->id, 0);
      return;
    }
    on_arm(header, *arm, now);
  } else if (const auto* permit = std::get_if<mi::Permit>(&message)) {
    if (!link_ok) {
      reject(RejectReason::kReplay, header, permit->id, 0);
      return;
    }
    // D13, R4: relayed unchanged, whatever its identity or expiry.
    permit_ = hc::PermitFields{permit->id, as_bits(permit->expires_ns), hc::kPresent};
  } else if (std::holds_alternative<mi::Revoke>(message)) {
    if (!link_ok) {
      reject(RejectReason::kReplay, header, hc::AuthorityId{}, 0);
      return;
    }
    permit_ = {};
  } else if (const auto* t = std::get_if<mi::Trajectory>(&message)) {
    if (!link_ok) {
      reject(RejectReason::kReplay, header, t->id, t->trajectory_id);
      return;
    }
    on_trajectory(header, *t, now);
  }
}

std::optional<std::uint64_t> ControllerCore::highest_instance() const {
  if (!seen_instance_) return std::nullopt;
  return highest_instance_;
}

void ControllerCore::raise_instance_floor(std::uint64_t instance) {
  if (seen_instance_ && instance <= highest_instance_) return;
  seen_instance_ = true;
  highest_instance_ = instance;
}

void ControllerCore::on_hello(const mi::Header& header) {
  if (seen_instance_ && header.manager <= highest_instance_) {
    link_manager_.reset();
    link_refused_ = true;
    hc::AuthorityId id{};
    id.manager = rc::ManagerInstance{header.manager};
    reject(RejectReason::kReplay, header, id, 0);
    return;
  }
  seen_instance_ = true;
  highest_instance_ = header.manager;
  highest_request_id_ = 0;
  highest_request_seq_ = 0;
  highest_trajectory_id_ = 0;
  link_manager_ = header.manager;
  link_refused_ = false;
}

void ControllerCore::on_arm(const mi::Header& header, const mi::Arm& arm, rc::MonoTime now) {
  if (arm.request_id <= highest_request_id_) {
    reject(RejectReason::kReplay, header, arm.id, 0);
    return;
  }
  highest_request_id_ = arm.request_id;
  // The link's Hello named its manager instance; an identity of another instance is not this link's
  // to adopt.
  if (link_manager_ != arm.id.manager.value) {
    reject(RejectReason::kIdentityMismatch, header, arm.id, 0);
    return;
  }
  // D10.
  const std::uint64_t clock = now.ns > 0 ? static_cast<std::uint64_t>(now.ns) : 0;
  const std::uint64_t forwarded = clock > last_forwarded_ ? clock : last_forwarded_ + 1;
  last_forwarded_ = forwarded;
  // D9: adopted now; any trajectory is discarded; the hold waits for the HAL's arm.
  // The relayed permit is not the arm's to clear (D13).
  const hc::PermitFields permit = permit_;
  clear_authority();
  permit_ = permit;
  adopted_ = arm.id;
  arm_ = hc::ArmFields{arm.id, as_bits(arm.hold_until_ns), forwarded};
  manager_request_id_ = arm.request_id;
  adoption_unwritten_ = true;
  state_ = State::kFollowing;
}

std::optional<RejectReason> ControllerCore::check(const mi::Trajectory& t, rc::MonoTime now) const {
  if (!adopted_) return RejectReason::kNotAdopted;
  if (!(t.id == *adopted_)) return RejectReason::kIdentityMismatch;
  if (!(now.ns < t.accept_by_ns)) return RejectReason::kAcceptDeadlinePassed;
  if (t.period_ns != config_.period.ns) return RejectReason::kWrongPeriod;
  if (t.count < 1 || t.count > mi::kMaxPoints) return RejectReason::kEmpty;
  const std::size_t n = t.count;
  for (std::size_t i = 0; i < n; ++i) {
    if (!finite(t.points[i])) return RejectReason::kNonFinite;
  }
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = 0; j < kJoints; ++j) {
      const double q = t.points[i][j];
      if (q < config_.position_min[j] || q > config_.position_max[j]) {
        return RejectReason::kPositionLimit;
      }
    }
  }
  for (std::size_t j = 0; j < kJoints; ++j) {
    if (std::abs(t.points[0][j] - output_[j]) > config_.continuity_tol) {
      return RejectReason::kDiscontinuity;
    }
  }
  // The grid extended by the current output twice before point 0 and the last point repeated after
  // it.
  // Admission needs holding or final_hold, whose output stands still, so the step into point 0 is
  // an acceleration from rest, checked here and not left to continuity_tol.
  const double dt = static_cast<double>(config_.period.ns) * 1e-9;
  const auto at = [&](std::size_t k, std::size_t j) {
    if (k < 2) return output_[j];
    return t.points[k - 2 < n ? k - 2 : n - 1][j];
  };
  const std::size_t extended = n + 3;
  for (std::size_t k = 1; k < extended; ++k) {
    for (std::size_t j = 0; j < kJoints; ++j) {
      if (std::abs(at(k, j) - at(k - 1, j)) / dt > config_.v_max / 2.0) {
        return RejectReason::kVelocityLimit;
      }
    }
  }
  for (std::size_t k = 2; k < extended; ++k) {
    for (std::size_t j = 0; j < kJoints; ++j) {
      const double second = at(k, j) - 2.0 * at(k - 1, j) + at(k - 2, j);
      if (std::abs(second) / (dt * dt) > config_.a_max) return RejectReason::kAccelerationLimit;
    }
  }
  std::int64_t span = 0;
  std::int64_t done = 0;
  if (__builtin_mul_overflow(static_cast<std::int64_t>(n), config_.period.ns, &span) ||
      __builtin_add_overflow(now.ns, span, &done) || done > t.end_limit_ns) {
    return RejectReason::kEndLimitTooSoon;
  }
  if (state_ != State::kHolding && state_ != State::kFinalHold) return RejectReason::kBusy;
  return std::nullopt;
}

void ControllerCore::on_trajectory(const mi::Header& header, const mi::Trajectory& t,
                                   rc::MonoTime now) {
  if (t.request_seq <= highest_request_seq_ || t.trajectory_id <= highest_trajectory_id_) {
    reject(RejectReason::kReplay, header, t.id, t.trajectory_id);
    return;
  }
  highest_request_seq_ = t.request_seq;
  highest_trajectory_id_ = t.trajectory_id;
  if (const std::optional<RejectReason> why = check(t, now)) {
    reject(*why, header, t.id, t.trajectory_id);
    return;
  }
  for (std::size_t i = 0; i < t.count; ++i) points_[i] = t.points[i];
  count_ = t.count;
  trajectory_id_ = t.trajectory_id;
  origin_ = t.origin;
  end_limit_ = rc::MonoTime{t.end_limit_ns};
  next_index_ = 0;
  has_pending_ = false;
  pending_ = {};
  // Before a point is confirmed, R6 repeats the hold last written.
  confirmed_ = last_;
  terminal_seq_ = 0;
  goal_reached_ = false;
  goal_count_ = 0;
  state_ = State::kExecuting;
  emit(AdmitRecord{t.trajectory_id, t.id.manager.value, t.id.session.value, t.id.generation.value,
                   header.link_session, header.msg_seq});
}

void ControllerCore::fill_fields(hc::CommandTransaction& tx) const {
  // D6: no adoption (a revocation) writes present 0 and no arm, whatever was received.
  if (adopted_) {
    tx.arm = arm_;
    tx.permit = permit_;
  } else {
    tx.arm = {};
    tx.permit = {};
  }
}

void ControllerCore::seal(SealedTransaction& s) const {
  fill_fields(s.tx);
  s.digest = hc::transaction_digest(s.tx);
}

void ControllerCore::evaluate_goal(const HalView& view) {
  if (state_ != State::kFinalHold || goal_reached_) return;
  if (!view.feedback_sealed) return;
  if (view.applied_seq < terminal_seq_) return;
  if (!(view.sampled_at > last_goal_sample_)) return;
  last_goal_sample_ = view.sampled_at;
  const mi::Point& goal = points_[count_ - 1];
  bool within = true;
  for (std::size_t j = 0; j < kJoints; ++j) {
    within = within && std::abs(view.measured[j] - goal[j]) <= config_.goal_tol;
  }
  goal_count_ = within ? goal_count_ + 1 : 0;
  goal_reached_ = goal_count_ >= config_.goal_samples;
}

void ControllerCore::confirm(bool eval_ok, rc::MonoTime now) {
  if (state_ != State::kExecuting || !has_pending_ || !eval_ok) return;
  const auto verdict = static_cast<hc::HalVerdict>(last_eval_.verdict);
  if (last_eval_.seq != pending_.tx.setpoint.snapshot.source_seq ||
      (verdict != hc::HalVerdict::kSend && verdict != hc::HalVerdict::kDuplicate)) {
    return;
  }
  // The HAL applied it, so it counts as written even if its write was torn.
  has_pending_ = false;
  confirmed_ = pending_;
  last_ = pending_;
  output_ = pending_.tx.setpoint.snapshot.position;
  if (next_index_ + 1 != count_) {
    ++next_index_;
    return;
  }
  // The deadline comes first.
  // The terminal point confirmed at or after end_limit stays executing, so this update gives
  // end_limit_exceeded, which repeats the terminal transaction just confirmed.
  if (now >= end_limit_) return;
  terminal_seq_ = pending_.tx.setpoint.snapshot.source_seq;
  state_ = State::kFinalHold;
}

Output ControllerCore::update(const HalView& view, rc::MonoTime now) {
  ++ordinal_;
  sent_point_ = false;
  last_update_ = now;
  last_view_ = view;

  // v5 D14: the evaluation record must be sealed and newer than the last one accepted.
  // The hardware never writes a missed ordinal again, so a sealed record past a gap (a torn or
  // unread record before it) is the new baseline, and the gap is counted.
  // The hardware restarts its ordinals when it is activated again, which ros2_control allows while
  // this controller stays active.
  // Within one activation ordinal and evaluation time rise together, so a record at or below the
  // last ordinal but evaluated later is the first one taken from a new activation: the new
  // baseline.
  // A record that is not later than the last one accepted is never taken.
  const EvalRecord& e = view.eval;
  const bool sealed = e.digest == hc::evaluation_digest(e.ordinal, e.seq, e.ns, e.verdict);
  const bool newer = e.ordinal > last_eval_.ordinal;
  const bool restarted = !newer && e.ns > last_eval_.ns;
  const bool eval_ok = sealed && (!eval_baseline_ || (newer && e.ns >= last_eval_.ns) || restarted);
  if (eval_ok) {
    if (eval_baseline_ && newer && e.ordinal - last_eval_.ordinal > 1) ++eval_gaps_;
    // The record answers a write since the last accepted one that has its seq.
    // A point written again keeps its seq under a new permit, so two such writes that disagree on
    // what a verdict means leave it unattributed, as does no such write.
    std::size_t last_match = 0;
    std::optional<WriteNote> match;
    bool ambiguous = false;
    for (std::size_t i = 0; i < note_count_; ++i) {
      const WriteNote& n = notes_[i];
      if (n.seq != e.seq) continue;
      if (match && (n.permit.present != match->permit.present || n.permit.id != match->permit.id ||
                    n.foreign != match->foreign || n.after_foreign != match->after_foreign)) {
        ambiguous = true;
      }
      if (!match) match = n;
      last_match = i;
    }
    const bool attributed = match.has_value() && !ambiguous;
    // Past the baseline, a record of no known write leaves some verdict unknown, as does a restart,
    // which loses the verdicts before it.
    if (eval_baseline_ && (restarted || !attributed)) ++unattributed_;
    eval_baseline_ = true;
    last_eval_ = e;
    if (attributed) {
      const auto v = static_cast<hc::HalVerdict>(e.verdict);
      if (v == hc::HalVerdict::kSend && match->after_foreign) ++sends_after_foreign_;
      if (v == hc::HalVerdict::kIdentityMismatch && match->foreign) ++refusals_foreign_;
    }
    // The writes before the answered one are dropped without a verdict of their own, and need none.
    // The HAL evaluates the command interfaces once per write() and numbers each evaluation, so a
    // skipped write was either overwritten before any evaluation and never acted on, or evaluated
    // under a record this controller never read.
    // The second shows as an ordinal jump, counted in eval_gaps_ above, or as a restart, counted as
    // unattributed, so no skipped write can hide a send.
    // Counting every skip as well would fail runs in which the HAL's write() simply missed a write.
    // The later writes wait for their verdicts.
    const std::size_t done = match ? last_match + 1 : note_count_;
    for (std::size_t i = done; i < note_count_; ++i) notes_[i - done] = notes_[i];
    note_count_ -= done;
  }
  eval_ok_ = eval_ok;
  confirm(eval_ok, now);
  before_ = Written{last_, output_, last_fresh_at_, adoption_unwritten_, written_since_activation_};

  // The positions this update wants, the pending point again, the last confirmed transaction (R6),
  // or no output at all.
  enum class Want : std::uint8_t { kNothing, kPositions, kPending, kRepeat };
  Want want = Want::kNothing;
  Joints target{};
  switch (state_) {
    case State::kIdle:
      // Before any adoption since activation nothing is written; after a link drop the previous
      // positions are repeated as a revocation.
      // A torn write since activation counts too, since the HAL may have applied it (#43).
      if (written_since_activation_) {
        want = Want::kPositions;
        target = last_.tx.setpoint.snapshot.position;
      } else if (torn_since_activation_) {
        want = Want::kPositions;
        target = torn_.tx.setpoint.snapshot.position;
      }
      break;
    case State::kFollowing:
      target = view.measured;
      want = Want::kPositions;
      if (view.feedback_sealed &&
          view.arm_state == static_cast<std::uint8_t>(hc::ArmState::kArmed) &&
          view.armed_request_id == arm_.request_id) {
        // D9: frozen once, to this update's measured position.
        hold_ = view.measured;
        state_ = State::kHolding;
        HoldFreezeRecord f{};
        f.generation = arm_.id.generation.value;
        for (std::size_t j = 0; j < kJoints; ++j) f.measured_urad[j] = to_urad(view.measured[j]);
        f.hal_sampled_ns = view.sampled_at.ns;
        emit(f);
      }
      break;
    case State::kHolding:
      target = hold_;
      want = Want::kPositions;
      break;
    case State::kExecuting:
      if (now >= end_limit_) {
        state_ = State::kEndLimitExceeded;
        want = Want::kRepeat;
      } else if (has_pending_) {
        want = Want::kPending;
      } else {
        target = points_[next_index_];
        want = Want::kPositions;
      }
      break;
    case State::kFinalHold:
      target = points_[count_ - 1];
      want = Want::kPositions;
      break;
    case State::kEndLimitExceeded:
      want = Want::kRepeat;
      break;
  }

  Output out{};
  bool suppressed = false;
  if (want == Want::kRepeat) {
    // R6: the last confirmed transaction exactly, with the current arm and permit fields.
    // The output is its positions too, so Status never reports a refused point that is no longer
    // written; write_failed() still puts both back.
    seal(confirmed_);
    last_ = confirmed_;
    output_ = confirmed_.tx.setpoint.snapshot.position;
    out.tx = last_;
  } else if (want == Want::kPending) {
    // D12: unconfirmed, so the same seq and positions again, with the current arm and permit
    // fields.
    // The HAL may apply the point at this write, so the T/2 spacing of the next point counts from
    // here.
    seal(pending_);
    last_ = pending_;
    last_fresh_at_ = now;
    sent_point_ = true;
    out.tx = last_;
  } else if (want == Want::kPositions) {
    // Without an adoption (a revocation), the identity of the last transaction that may have
    // reached the HAL.
    const hc::AuthorityId id = adopted_                    ? *adopted_
                               : written_since_activation_ ? last_.tx.setpoint.id
                                                           : torn_.tx.setpoint.id;
    // D12: a different position within period/2 of the last fresh transaction repeats it.
    // The first transaction of an adoption is always written fresh, so no setpoint carries a
    // superseded identity or positions from before the adoption.
    const bool can_repeat =
        written_since_activation_ && !adoption_unwritten_ && last_.tx.setpoint.id == id;
    const bool moved = target != output_;
    const bool early = (now - last_fresh_at_).ns * 2 < config_.period.ns;
    if (can_repeat && moved && early) {
      suppressed = true;
      seal(last_);
      out.tx = last_;
    } else {
      SealedTransaction s{};
      s.tx.setpoint.id = id;
      s.tx.setpoint.snapshot.generation = id.generation;
      s.tx.setpoint.snapshot.source_seq = ++seq_;
      s.tx.setpoint.snapshot.position = target;
      if (state_ == State::kExecuting || state_ == State::kFinalHold) {
        s.trajectory_id = trajectory_id_;
        s.point_index = state_ == State::kExecuting ? next_index_ : count_ - 1;
      }
      seal(s);
      if (state_ == State::kExecuting) {
        has_pending_ = true;
        pending_ = s;
        sent_point_ = true;
      }
      last_ = s;
      adoption_unwritten_ = false;
      output_ = target;
      last_fresh_at_ = now;
      written_since_activation_ = true;
      out.tx = s;
    }
  }

  // A torn write counts too: the HAL may have taken it whole (write_failed()).
  if (out.tx) {
    const hc::CommandTransaction& tx = out.tx->tx;
    WriteNote n{};
    n.seq = tx.setpoint.snapshot.source_seq;
    n.permit = tx.permit;
    n.foreign = tx.permit.present == hc::kPresent && tx.permit.id != tx.setpoint.id;
    foreign_relayed_ = foreign_relayed_ || n.foreign;
    n.after_foreign = foreign_relayed_;
    // Full, the oldest write goes: a record of it later is unattributed.
    if (note_count_ == kWriteNotes) {
      for (std::size_t i = 1; i < kWriteNotes; ++i) notes_[i - 1] = notes_[i];
      --note_count_;
    }
    notes_[note_count_++] = n;
  }

  evaluate_goal(view);
  fill_cycle(view, now, out, suppressed, eval_ok);
  return out;
}

void ControllerCore::write_failed() {
  // The HAL may have applied the torn transaction, arm and permit included.
  // When nothing since activation counts as written, it is kept, so a link drop still revokes it
  // (#43).
  if (!before_.since_activation) {
    torn_ = last_;
    torn_since_activation_ = true;
  }
  // Status does not count the torn transaction, whether the HAL refused or applied it (core.hpp).
  last_ = before_.last;
  output_ = before_.output;
  // A trajectory point waits for its evaluation record instead (D12).
  if (sent_point_) {
    sent_point_ = false;
    return;
  }
  last_fresh_at_ = before_.fresh_at;
  adoption_unwritten_ = before_.adoption_unwritten;
  written_since_activation_ = before_.since_activation;
}

void ControllerCore::fill_cycle(const HalView& view, rc::MonoTime now, const Output& out,
                                bool suppressed, bool eval_ok) {
  CycleRecord& c = cycle_;
  c = CycleRecord{};
  c.t_ns = now.ns;
  c.ordinal = ordinal_;
  c.epoch = epoch_;
  c.output_state = state_;
  for (std::size_t j = 0; j < kJoints; ++j) c.measured_urad[j] = to_urad(view.measured[j]);
  if (out.tx) {
    const hc::CommandTransaction& tx = out.tx->tx;
    c.written = true;
    c.suppressed = suppressed;
    c.seq = tx.setpoint.snapshot.source_seq;
    c.manager = tx.setpoint.id.manager.value;
    c.session = tx.setpoint.id.session.value;
    c.generation = tx.setpoint.id.generation.value;
    c.trajectory_id = out.tx->trajectory_id;
    c.point_index = out.tx->point_index;
    c.positions = tx.setpoint.snapshot.position;
    c.permit_present = tx.permit.present;
    c.permit_manager = tx.permit.id.manager.value;
    c.permit_session = tx.permit.id.session.value;
    c.permit_generation = tx.permit.id.generation.value;
    c.permit_expires_ns = from_bits(tx.permit.expires_ns);
    c.forwarded_request_id = tx.arm.request_id;
  }
  c.hal_eval_ok = eval_ok;
  c.hal_eval_ordinal = last_eval_.ordinal;
  c.hal_eval_seq = last_eval_.seq;
  c.hal_eval_ns = last_eval_.ns;
  c.hal_eval_gaps = eval_gaps_;
  c.hal_verdict = last_eval_.verdict;
  c.hal_applied_seq = view.applied_seq;
  c.hal_sampled_ns = view.sampled_at.ns;
  c.hal_arm_state = view.arm_state;
}

mi::Status ControllerCore::status() const {
  mi::Status s{};
  s.controller_ns = last_update_.ns;
  if (adopted_) s.adopted = *adopted_;
  s.forwarded_request_id = last_forwarded_;
  s.manager_request_id = manager_request_id_;
  s.progress_seq = last_.tx.setpoint.snapshot.source_seq;
  s.output_state = state_;
  s.trajectory_id = trajectory_id_;
  // The last point of trajectory_id the HAL confirmed; 0 until its first point is confirmed
  // (trajectory ids only grow, so confirmed_ belongs to it exactly when the ids match).
  s.point_index = confirmed_.trajectory_id == trajectory_id_ ? confirmed_.point_index : 0;
  s.origin = origin_;
  s.measured = last_view_.measured;
  s.output = output_;
  // The verdict of the last evaluation record accepted, never one whose seal failed (v5 D14).
  s.hal_verdict = last_eval_.verdict;
  s.hal_eval_ok = eval_ok_;
  s.hal_eval_gaps = eval_gaps_;
  s.hal_sends_after_foreign = sends_after_foreign_;
  s.hal_refusals_foreign = refusals_foreign_;
  s.hal_evals_unattributed = unattributed_;
  s.hal_arm_state = last_view_.arm_state;
  s.hal_armed_request_id = last_view_.armed_request_id;
  s.hal_applied_seq = last_view_.applied_seq;
  s.hal_faults = last_view_.faults;
  s.hal_sampled_ns = last_view_.sampled_at.ns;
  s.hal_stop = last_view_.stop;
  s.goal_reached = goal_reached_;
  s.rejected = rejected_;
  s.last_reject = static_cast<std::uint16_t>(last_reject_);
  s.last_reject_msg_seq = last_reject_msg_seq_;
  return s;
}

}  // namespace trajectory_core
