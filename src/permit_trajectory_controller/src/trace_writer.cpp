// SPDX-License-Identifier: Apache-2.0
#include "permit_trajectory_controller/trace_writer.hpp"

#include <array>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <variant>

namespace permit_trajectory_controller {

namespace tc = trajectory_core;
namespace mi = manager_ipc;

namespace {

// Appends formatted text to a fixed buffer; once anything does not fit, the line is void.
class Line {
 public:
  Line(char* out, std::size_t size) : out_(out), size_(size) {}

  // Formats with at least one argument (a literal format, checked by the compiler's -Wformat).
  template <class... Args>
  void put(const char* format, Args... args) {
    static_assert(sizeof...(Args) > 0, "use text() for a fixed string");
    if (failed_) return;
    const int n = std::snprintf(out_ + used_, size_ - used_, format, args...);
    if (n < 0 || static_cast<std::size_t>(n) >= size_ - used_) {
      failed_ = true;
      return;
    }
    used_ += static_cast<std::size_t>(n);
  }

  void text(const char* fixed) { put("%s", fixed); }

  void u64(const char* key, std::uint64_t v) {
    put(",\"%s\":%llu", key, static_cast<unsigned long long>(v));
  }
  void i64(const char* key, std::int64_t v) { put(",\"%s\":%lld", key, static_cast<long long>(v)); }
  void boolean(const char* key, bool v) { put(",\"%s\":%s", key, v ? "true" : "false"); }
  void str(const char* key, const char* v) { put(",\"%s\":\"%s\"", key, v); }

  void number(double v) {
    if (!std::isfinite(v)) {
      text("null");
      return;
    }
    std::array<char, 40> text{};
    std::snprintf(text.data(), text.size(), "%.17g", v);
    // A float in JSON: "1" would read back as an integer.
    const bool has_point = std::strpbrk(text.data(), ".e") != nullptr;
    put("%s%s", text.data(), has_point ? "" : ".0");
  }

  void positions(const char* key, const std::array<double, tc::kJoints>& v) {
    put(",\"%s\":[", key);
    for (std::size_t j = 0; j < v.size(); ++j) {
      if (j > 0) text(",");
      number(v[j]);
    }
    text("]");
  }

  void urads(const char* key, const std::array<std::int64_t, tc::kJoints>& v) {
    put(",\"%s\":[", key);
    for (std::size_t j = 0; j < v.size(); ++j) {
      put("%s%lld", j > 0 ? "," : "", static_cast<long long>(v[j]));
    }
    text("]");
  }

  std::size_t end() {
    text("}\n");
    return failed_ ? 0 : used_;
  }

 private:
  char* out_;
  std::size_t size_;
  std::size_t used_{0};
  bool failed_{false};
};

const char* reason_name(tc::LinkReason reason) {
  switch (reason) {
    case tc::LinkReason::kNone:
      return "none";
    case tc::LinkReason::kPeerClosed:
      return "peer_closed";
    case tc::LinkReason::kNoHello:
      return "no_hello";
    case tc::LinkReason::kSeqGap:
      return "seq_gap";
    case tc::LinkReason::kRepeat:
      return "repeat";
    case tc::LinkReason::kForeignManager:
      return "foreign_manager";
    case tc::LinkReason::kForeignLinkSession:
      return "foreign_link_session";
    case tc::LinkReason::kRxRingFull:
      return "rx_ring_full";
    case tc::LinkReason::kIoError:
      return "io_error";
    case tc::LinkReason::kRefuseBusy:
      return "refuse_busy";
    case tc::LinkReason::kRefuseUid:
      return "refuse_uid";
    case tc::LinkReason::kReplay:
      return "replay";
  }
  return "unknown";
}

void cycle(Line& l, const tc::CycleRecord& c) {
  l.text("{\"kind\":\"cycle\"");
  l.i64("t_ns", c.t_ns);
  l.u64("ordinal", c.ordinal);
  l.u64("epoch", c.epoch);
  l.boolean("written", c.written);
  l.boolean("suppressed", c.suppressed);
  l.u64("seq", c.seq);
  l.u64("manager", c.manager);
  l.u64("session", c.session);
  l.u64("generation", c.generation);
  l.str("output_state", to_string(c.output_state));
  l.u64("trajectory_id", c.trajectory_id);
  l.u64("point_index", c.point_index);
  l.positions("positions", c.positions);
  l.urads("measured_urad", c.measured_urad);
  l.u64("permit_present", c.permit_present);
  l.u64("permit_manager", c.permit_manager);
  l.u64("permit_session", c.permit_session);
  l.u64("permit_generation", c.permit_generation);
  l.i64("permit_expires_ns", c.permit_expires_ns);
  l.u64("forwarded_request_id", c.forwarded_request_id);
  l.boolean("hal_eval_ok", c.hal_eval_ok);
  l.u64("hal_eval_ordinal", c.hal_eval_ordinal);
  l.u64("hal_eval_seq", c.hal_eval_seq);
  l.i64("hal_eval_ns", std::bit_cast<std::int64_t>(c.hal_eval_ns));
  l.u64("hal_eval_gaps", c.hal_eval_gaps);
  l.u64("hal_verdict", c.hal_verdict);
  l.u64("hal_applied_seq", c.hal_applied_seq);
  l.i64("hal_sampled_ns", c.hal_sampled_ns);
  l.u64("hal_arm_state", c.hal_arm_state);
  l.boolean("torn", c.torn);
}

}  // namespace

const char* to_string(tc::LinkEvent event) {
  switch (event) {
    case tc::LinkEvent::kUp:
      return "up";
    case tc::LinkEvent::kDown:
      return "down";
    case tc::LinkEvent::kRefused:
      return "refused";
  }
  return "unknown";
}

const char* to_string(mi::OutputState state) {
  switch (state) {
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

std::size_t format_record(const tc::TraceRecord& record, char* out, std::size_t size) {
  Line l(out, size);
  if (const auto* c = std::get_if<tc::CycleRecord>(&record)) {
    cycle(l, *c);
  } else if (const auto* k = std::get_if<tc::LinkRecord>(&record)) {
    // The I/O thread writes its link records with format_link; a queued one has no time.
    return format_link(0, k->event, reason_name(k->reason), k->old_epoch, k->new_epoch, out, size);
  } else if (const auto* a = std::get_if<tc::AdmitRecord>(&record)) {
    l.text("{\"kind\":\"admit\"");
    l.u64("trajectory_id", a->trajectory_id);
    l.u64("manager", a->manager);
    l.u64("session", a->session);
    l.u64("generation", a->generation);
    l.u64("link_session", a->link_session);
    l.u64("msg_seq", a->msg_seq);
  } else if (const auto* r = std::get_if<tc::RejectRecord>(&record)) {
    l.text("{\"kind\":\"reject\"");
    l.str("reason", tc::to_string(r->reason));
    l.u64("trajectory_id", r->trajectory_id);
    l.u64("manager", r->manager);
    l.u64("session", r->session);
    l.u64("generation", r->generation);
    l.u64("link_session", r->link_session);
    l.u64("msg_seq", r->msg_seq);
  } else if (const auto* f = std::get_if<tc::HoldFreezeRecord>(&record)) {
    l.text("{\"kind\":\"hold_freeze\"");
    l.u64("generation", f->generation);
    l.urads("measured_urad", f->measured_urad);
    l.i64("hal_sampled_ns", f->hal_sampled_ns);
  } else if (const auto* e = std::get_if<tc::LifecycleRecord>(&record)) {
    l.text("{\"kind\":\"lifecycle\"");
    l.str("event", e->event == tc::LifecycleEvent::kActivate ? "activate" : "deactivate");
  }
  return l.end();
}

std::size_t format_link(std::int64_t t_ns, tc::LinkEvent event, const char* reason,
                        std::uint64_t old_epoch, std::uint64_t new_epoch, char* out,
                        std::size_t size) {
  Line l(out, size);
  l.text("{\"kind\":\"link\"");
  l.i64("t_ns", t_ns);
  l.str("event", to_string(event));
  l.str("reason", reason);
  l.u64("old_epoch", old_epoch);
  l.u64("new_epoch", new_epoch);
  return l.end();
}

std::size_t format_exit(std::int64_t t_ns, std::uint64_t trace_overflow, char* out,
                        std::size_t size) {
  Line l(out, size);
  l.text("{\"kind\":\"exit\"");
  l.i64("t_ns", t_ns);
  l.u64("trace_overflow", trace_overflow);
  return l.end();
}

}  // namespace permit_trajectory_controller
