// SPDX-License-Identifier: Apache-2.0
#include "manager_fixture/manager_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

namespace manager_fixture {

namespace rc = runtime_core;
namespace mi = manager_ipc;
using Out = std::vector<Outgoing>;

namespace {

const char* output_state_name(mi::OutputState s) {
  switch (s) {
    case mi::OutputState::kIdle:
      return "idle";
    case mi::OutputState::kFollowing:
      return "following";
    case mi::OutputState::kHolding:
      return "holding";
    case mi::OutputState::kExecuting:
      return "executing";
    case mi::OutputState::kFinalHold:
      return "final_hold";
    case mi::OutputState::kEndLimitExceeded:
      return "end_limit_exceeded";
  }
  return "unknown";
}

JsonRecord& identity(JsonRecord& r, const mi::AuthorityId& id) {
  return r.u64("manager", id.manager.value)
      .u64("session", id.session.value)
      .u64("generation", id.generation.value);
}

JsonRecord status_record(const mi::Status& s, rc::MonoTime now) {
  JsonRecord r("status", now);
  r.i64("controller_ns", s.controller_ns)
      .u64("adopted_manager", s.adopted.manager.value)
      .u64("adopted_session", s.adopted.session.value)
      .u64("adopted_generation", s.adopted.generation.value)
      .u64("forwarded_request_id", s.forwarded_request_id)
      .u64("manager_request_id", s.manager_request_id)
      .u64("progress_seq", s.progress_seq)
      .str("output_state", output_state_name(s.output_state))
      .u64("trajectory_id", s.trajectory_id)
      .u64("point_index", s.point_index)
      .u64("origin", s.origin)
      .f64_array("measured", s.measured)
      .f64_array("output", s.output)
      .u64("hal_verdict", s.hal_verdict)
      .u64("hal_arm_state", s.hal_arm_state)
      .u64("hal_armed_request_id", s.hal_armed_request_id)
      .u64("hal_applied_seq", s.hal_applied_seq)
      .u64("hal_faults", s.hal_faults)
      .i64("hal_sampled_ns", s.hal_sampled_ns);
  std::array<std::int64_t, mi::kJoints> stop{};
  std::copy(s.hal_stop.begin(), s.hal_stop.end(), stop.begin());
  r.i64_array("hal_stop", stop)
      .boolean("goal_reached", s.goal_reached)
      .u64("rejected", s.rejected)
      .u64("last_reject", s.last_reject)
      .u64("last_reject_msg_seq", s.last_reject_msg_seq)
      .u64("torn_writes", s.torn_writes)
      .u64("status_overwrites", s.status_overwrites)
      .u64("refused_connections", s.refused_connections)
      .u64("link_drops", s.link_drops)
      .u64("trace_drops", s.trace_drops)
      .boolean("hal_eval_ok", s.hal_eval_ok)
      .u64("hal_eval_gaps", s.hal_eval_gaps);
  return r;
}

// The controller holds still: nothing adopted yet, a hold, or a finished trajectory.
bool stopped(const mi::Status& s) {
  return s.output_state == mi::OutputState::kIdle || s.output_state == mi::OutputState::kHolding ||
         (s.output_state == mi::OutputState::kFinalHold && s.goal_reached);
}

}  // namespace

ManagerCore::ManagerCore(ManagerConfig config, JsonTrace& trace)
    : config_(config),
      trace_(trace),
      issuer_(config.manager, config.renew_for.value_or(config.lease), config.renew_feedback_age),
      renew_(config.renew) {}

bool ManagerCore::write(const JsonRecord& record) {
  if (trace_.write(record)) return true;
  // The record that should have preceded a send is missing, so nothing is sent from here on.
  failed_ = true;
  (void)trace_.write(JsonRecord("scenario_failed", last_write_time_).str("reason", "trace_write"));
  return false;
}

bool ManagerCore::begin(std::string_view scenario, rc::MonoTime now) {
  last_write_time_ = now;
  return write(JsonRecord("scenario_begin", now)
                   .str("scenario", scenario)
                   .u64("harness_version", kHarnessVersion)
                   .u64("manager", config_.manager.value)
                   .i64("lease_ns", config_.renew_for.value_or(config_.lease).ns));
}

bool ManagerCore::end(rc::MonoTime now) {
  last_write_time_ = now;
  return write(JsonRecord("scenario_end", now));
}

void ManagerCore::fail(std::string_view reason, rc::MonoTime now) {
  if (failed_) return;
  failed_ = true;
  last_write_time_ = now;
  (void)trace_.write(JsonRecord("scenario_failed", now).str("reason", reason));
}

mi::AuthorityId ManagerCore::authority() const {
  return mi::AuthorityId{config_.manager, session_, generation_};
}

mi::Header ManagerCore::next_header(rc::MonoTime now) {
  mi::Header h;
  h.manager = config_.manager.value;
  h.link_session = link_session_;
  h.msg_seq = next_msg_seq_;
  h.sent_ns = static_cast<std::uint64_t>(now.ns);
  return h;
}

bool ManagerCore::policy(rc::PolicyEvent event, const rc::PolicyPreconditions& pre,
                         rc::MonoTime now) {
  const rc::PolicyResult r = policy_.handle(event, pre);
  last_write_time_ = now;
  if (!write(JsonRecord("policy", now)
                 .str("event", rc::to_string(event))
                 .boolean("accepted", r.accepted)
                 .str("state", rc::to_string(r.state)))) {
    return false;
  }
  if (!r.accepted) fail(std::string("policy_refused:") + rc::to_string(event), now);
  return r.accepted;
}

Out ManagerCore::start(rc::MonoTime now) {
  if (failed_ || linked_) return {};
  last_write_time_ = now;
  ++link_session_;
  next_msg_seq_ = 0;
  if (!write(JsonRecord("link_up", now).u64("link_session", link_session_))) return {};
  linked_ = true;
  if (policy_.state() == rc::RobotState::kBoot) {
    if (!policy(rc::PolicyEvent::kBootOk, {}, now)) return {};
    if (!policy(rc::PolicyEvent::kInitReady, {}, now)) return {};
  }
  Out out{Outgoing{next_header(now), mi::Hello{}}};
  ++next_msg_seq_;
  return out;
}

void ManagerCore::link_down(std::string_view reason, rc::MonoTime now) {
  if (!linked_) return;
  linked_ = false;
  last_write_time_ = now;
  (void)write(
      JsonRecord("link_down", now).u64("link_session", link_session_).str("reason", reason));
}

bool ManagerCore::fresh_feedback(const mi::Status& s, rc::MonoTime now) const {
  const rc::Duration age = now - rc::MonoTime{s.hal_sampled_ns};
  return age.ns >= 0 && age <= config_.renew_feedback_age;
}

bool ManagerCore::confirms_arming(const mi::Status& s) const {
  if (s.adopted != authority()) return false;
  if (s.manager_request_id != arm_request_id_) return false;
  if (s.hal_arm_state != kHalArmed) return false;
  if (s.forwarded_request_id == 0 || s.hal_armed_request_id != s.forwarded_request_id) {
    return false;
  }
  if (s.output_state != mi::OutputState::kHolding) return false;
  for (std::size_t j = 0; j < mi::kJoints; ++j) {
    // NaN fails this comparison too.
    if (!(std::abs(s.output[j] - s.measured[j]) <= kHoldTolerance)) return false;
  }
  return true;
}

Out ManagerCore::send_permit(const rc::MotionPermit& p, rc::MonoTime now) {
  const mi::Header h = next_header(now);
  // Every permit leaves here, so none can outlast one lease on the link, whatever renew_for is.
  const rc::MonoTime expires = std::min(p.expires_at, now + config_.lease);
  const mi::Permit msg{mi::AuthorityId{p.manager, p.session, p.generation}, expires.ns};
  JsonRecord r("permit_issued", now);
  identity(r, msg.id)
      .i64("expires_ns", msg.expires_ns)
      .u64("link_session", h.link_session)
      .u64("msg_seq", h.msg_seq);
  if (!write(r)) return {};
  ++next_msg_seq_;
  return {Outgoing{h, msg}};
}

bool ManagerCore::check_arming_deadline(rc::MonoTime now) {
  if (failed_ || policy_.state() != rc::RobotState::kArming || now < arming_deadline_) {
    return false;
  }
  // The reason names the newest status, judged at `now`.
  const bool confirms = last_status_ && confirms_arming(*last_status_);
  const bool fresh = last_status_ && fresh_feedback(*last_status_, now);
  fail(!confirms ? "arming_timeout:not_confirmed"
       : !fresh  ? "arming_timeout:stale_feedback"
                 : "arming_timeout:confirmed_at_hold_until",
       now);
  return true;
}

Out ManagerCore::on_status(const mi::Status& s, rc::MonoTime now) {
  if (!usable()) return {};
  last_write_time_ = now;
  if (!write(status_record(s, now))) return {};
  last_status_ = s;
  if (policy_.state() == rc::RobotState::kArming) {
    // The first permit needs fresh feedback, as a renewal does.
    // A stale confirming status leaves arming pending for a later fresh one, up to the Arm's
    // hold_until: the hold it asked for ends there, so the scenario fails, naming why (#51).
    if (check_arming_deadline(now)) return {};
    if (!confirms_arming(s) || !fresh_feedback(s, now)) return {};
    if (!policy(rc::PolicyEvent::kArmingConfirmed, {}, now)) return {};
    JsonRecord confirmed("arm_confirmed", now);
    identity(confirmed, authority())
        .u64("request_id", arm_request_id_)
        .u64("forwarded_request_id", s.forwarded_request_id)
        .u64("progress_seq", s.progress_seq);
    if (!write(confirmed)) return {};
    permit_ = issuer_.issue(session_, generation_, s.progress_seq, now);
    return send_permit(*permit_, now);
  }
  if (policy_.state() != rc::RobotState::kEnabled || !renew_ || !permit_) return {};
  rc::RenewalInputs in;
  in.state = policy_.state();
  // Only the controller's adoption of exactly this identity counts.
  const mi::AuthorityId mine = authority();
  if (s.adopted.manager == mine.manager && s.adopted.session == mine.session) {
    in.controller_adopted = s.adopted.generation;
  }
  in.controller_progress_seq = s.progress_seq;
  in.feedback_sampled_at = rc::MonoTime{s.hal_sampled_ns};
  const rc::RenewalResult r = issuer_.renew(*permit_, in, now);
  if (!r.permit) {
    (void)write(JsonRecord("renewal_refused", now).str("reason", rc::to_string(r.refusal)));
    return {};
  }
  permit_ = r.permit;
  return send_permit(*permit_, now);
}

Out ManagerCore::enable_and_arm(rc::MonoTime now) {
  rc::PolicyPreconditions pre;
  pre.fresh_feedback = last_status_ && fresh_feedback(*last_status_, now);
  pre.stop_confirmed = last_status_ && stopped(*last_status_);
  if (!policy(rc::PolicyEvent::kEnableRequest, pre, now)) return {};
  // A new session and generation for every arming; the previous one is kept for the stale test.
  if (generation_.value != 0) previous_ = authority();
  session_ = ids_.next_session();
  generation_ = ids_.next_generation();
  permit_.reset();
  arm_request_id_ = ++request_counter_;
  const mi::Header h = next_header(now);
  const mi::Arm msg{authority(), (now + config_.hold).ns, arm_request_id_};
  arming_deadline_ = rc::MonoTime{msg.hold_until_ns};
  JsonRecord r("arm_requested", now);
  identity(r, msg.id)
      .u64("request_id", msg.request_id)
      .i64("hold_until_ns", msg.hold_until_ns)
      .u64("link_session", h.link_session)
      .u64("msg_seq", h.msg_seq);
  if (!write(r)) return {};
  ++next_msg_seq_;
  return {Outgoing{h, msg}};
}

Out ManagerCore::arm(rc::MonoTime now) {
  if (!usable()) return {};
  last_write_time_ = now;
  if (policy_.state() == rc::RobotState::kEnabled) {
    // The one-step re-arm (R4-9): no I/O between these transitions.
    // The newest status must show the finished trajectory, which is the stop confirmation.
    if (!policy(rc::PolicyEvent::kTrajectoryDone, {}, now)) return {};
    if (!last_status_ || last_status_->output_state != mi::OutputState::kFinalHold ||
        !last_status_->goal_reached) {
      fail("stop_not_confirmed", now);
      return {};
    }
    if (!policy(rc::PolicyEvent::kStopConfirmed, {}, now)) return {};
  }
  return enable_and_arm(now);
}

Out ManagerCore::send_trajectory_message(const mi::Trajectory& t, rc::MonoTime now) {
  const mi::Header h = next_header(now);
  JsonRecord r("trajectory_sent", now);
  r.u64("trajectory_id", t.trajectory_id);
  identity(r, t.id)
      .u64("request_seq", t.request_seq)
      .u64("origin", t.origin)
      .i64("accept_by_ns", t.accept_by_ns)
      .i64("end_limit_ns", t.end_limit_ns)
      .i64("period_ns", t.period_ns)
      .f64_rows("points", std::span<const mi::Point>(t.points.data(), t.count))
      .u64("link_session", h.link_session)
      .u64("msg_seq", h.msg_seq);
  if (!write(r)) return {};
  ++next_msg_seq_;
  return {Outgoing{h, t}};
}

namespace {

mi::Trajectory make_trajectory(const mi::AuthorityId& id, std::uint64_t trajectory_id,
                               std::uint64_t request_seq, const std::vector<Joints>& points,
                               rc::MonoTime now, const ManagerConfig& config) {
  mi::Trajectory t{};
  t.id = id;
  t.trajectory_id = trajectory_id;
  t.request_seq = request_seq;
  t.origin = 0;
  t.count = static_cast<std::uint32_t>(points.size());
  const rc::MonoTime accept_by = now + config.accept_window;
  t.accept_by_ns = accept_by.ns;
  const rc::Duration run{rc::detail::checked_mul(kPeriod.ns, std::int64_t{t.count})};
  t.end_limit_ns = (accept_by + run + config.end_margin).ns;
  t.period_ns = kPeriod.ns;
  std::copy(points.begin(), points.end(), t.points.begin());
  return t;
}

}  // namespace

Out ManagerCore::send_trajectory(const Joints& target, rc::MonoTime now) {
  if (!usable()) return {};
  last_write_time_ = now;
  if (policy_.state() != rc::RobotState::kEnabled || !last_status_) {
    fail("trajectory_not_enabled", now);
    return {};
  }
  std::vector<Joints> points;
  try {
    points = plan_rest_to_rest(last_status_->output, target, kPlanVPeak, kPlanAccel, kPeriod,
                               mi::kMaxPoints);
  } catch (const std::length_error&) {
    fail("plan_too_long", now);
    return {};
  } catch (const std::invalid_argument&) {
    fail("plan_invalid", now);
    return {};
  }
  const mi::Trajectory t = make_trajectory(authority(), ++trajectory_counter_,
                                           ++request_seq_counter_, points, now, config_);
  sent_[t.trajectory_id] = t;
  return send_trajectory_message(t, now);
}

Out ManagerCore::resend_trajectory(std::uint64_t trajectory_id, rc::MonoTime now) {
  if (!usable()) return {};
  last_write_time_ = now;
  const auto it = sent_.find(trajectory_id);
  if (it == sent_.end()) {
    fail("resend_unknown_trajectory", now);
    return {};
  }
  return send_trajectory_message(it->second, now);
}

Out ManagerCore::stale_authority_trajectory(rc::MonoTime now) {
  if (!usable()) return {};
  last_write_time_ = now;
  if (!previous_ || !last_status_) {
    fail("no_previous_authority", now);
    return {};
  }
  const mi::Trajectory t =
      make_trajectory(*previous_, ++trajectory_counter_, ++request_seq_counter_,
                      {last_status_->output}, now, config_);
  return send_trajectory_message(t, now);
}

Out ManagerCore::revoke(rc::MonoTime now) {
  if (!usable()) return {};
  last_write_time_ = now;
  permit_.reset();
  renew_ = false;
  if (policy_.state() == rc::RobotState::kEnabled &&
      !policy(rc::PolicyEvent::kDisableRequest, {}, now)) {
    return {};
  }
  const mi::Header h = next_header(now);
  JsonRecord r("permit_revoked", now);
  identity(r, authority()).u64("link_session", h.link_session).u64("msg_seq", h.msg_seq);
  if (!write(r)) return {};
  ++next_msg_seq_;
  return {Outgoing{h, mi::Revoke{}}};
}

Out ManagerCore::foreign_permit(rc::MonoTime now) {
  if (!usable()) return {};
  last_write_time_ = now;
  renew_ = false;
  // Taken from the allocator, so no arming before or after this ever has it.
  const rc::Generation foreign = ids_.next_generation();
  return send_permit(rc::MotionPermit{config_.manager, session_, foreign, now + config_.lease},
                     now);
}

Out ManagerCore::copied_permit(const mi::AuthorityId& id, rc::MonoTime now) {
  if (!usable()) return {};
  last_write_time_ = now;
  renew_ = false;
  return send_permit(rc::MotionPermit{id.manager, id.session, id.generation, now + config_.lease},
                     now);
}

}  // namespace manager_fixture
