// SPDX-License-Identifier: Apache-2.0
#include "manager_ipc/codec.hpp"

#include <bit>
#include <type_traits>

namespace manager_ipc {

namespace {

// Little-endian writer over a buffer sized in advance.
class Writer {
 public:
  explicit Writer(std::size_t size) : bytes_(size, 0) {}

  template <typename T>
  void put(T value) {
    static_assert(std::is_integral_v<T> && std::is_unsigned_v<T>);
    for (std::size_t i = 0; i < sizeof(T); ++i) {
      bytes_[at_++] = static_cast<std::uint8_t>(value >> (8 * i));
    }
  }
  void put_i64(std::int64_t value) { put(static_cast<std::uint64_t>(value)); }
  void put_f64(double value) { put(std::bit_cast<std::uint64_t>(value)); }
  void put_id(const AuthorityId& id) {
    put(id.manager.value);
    put(id.session.value);
    put(id.generation.value);
  }

  std::vector<std::uint8_t> take() { return std::move(bytes_); }

 private:
  std::vector<std::uint8_t> bytes_;
  std::size_t at_{0};
};

// Little-endian reader; the caller has checked the size first.
class Reader {
 public:
  explicit Reader(std::span<const std::uint8_t> bytes) : bytes_(bytes) {}

  template <typename T>
  T get() {
    static_assert(std::is_integral_v<T> && std::is_unsigned_v<T>);
    T value = 0;
    for (std::size_t i = 0; i < sizeof(T); ++i) {
      value = static_cast<T>(value | static_cast<T>(static_cast<T>(bytes_[at_++]) << (8 * i)));
    }
    return value;
  }
  std::int64_t get_i64() { return static_cast<std::int64_t>(get<std::uint64_t>()); }
  double get_f64() { return std::bit_cast<double>(get<std::uint64_t>()); }
  AuthorityId get_id() {
    AuthorityId id;
    id.manager.value = get<std::uint64_t>();
    id.session.value = get<std::uint64_t>();
    id.generation.value = get<std::uint64_t>();
    return id;
  }

 private:
  std::span<const std::uint8_t> bytes_;
  std::size_t at_{0};
};

Kind kind_of(const ManagerMessage& message) { return static_cast<Kind>(message.index() + 1); }

Writer start(const Header& header, Kind kind) {
  // Every kind an encoder passes has a payload size.
  const std::size_t payload = payload_size(kind).value_or(0);
  Writer w(kHeaderSize + payload);
  w.put(kMagic);
  w.put(kVersion);
  w.put(static_cast<std::uint16_t>(kind));
  w.put(header.manager);
  w.put(header.link_session);
  w.put(header.msg_seq);
  w.put(static_cast<std::uint32_t>(payload));
  w.put(std::uint32_t{0});
  w.put(header.sent_ns);
  return w;
}

// Checks every header field and the datagram size against `kind`'s payload.
// `wanted` tells whether this decoder takes the kind at all.
template <typename Wanted>
DecodeError read_header(std::span<const std::uint8_t> datagram, Header& header, Wanted wanted) {
  if (datagram.size() < kHeaderSize) return DecodeError::kSize;
  Reader r(datagram);
  const auto magic = r.get<std::uint32_t>();
  const auto version = r.get<std::uint16_t>();
  const auto kind = r.get<std::uint16_t>();
  header.kind = static_cast<Kind>(kind);
  header.manager = r.get<std::uint64_t>();
  header.link_session = r.get<std::uint64_t>();
  header.msg_seq = r.get<std::uint64_t>();
  header.payload_len = r.get<std::uint32_t>();
  const auto reserved = r.get<std::uint32_t>();
  header.sent_ns = r.get<std::uint64_t>();
  if (magic != kMagic) return DecodeError::kMagic;
  if (version != kVersion) return DecodeError::kVersion;
  if (reserved != 0) return DecodeError::kReserved;
  const auto size = payload_size(header.kind);
  if (!size || !wanted(header.kind)) return DecodeError::kKind;
  if (header.payload_len != *size) return DecodeError::kPayloadLen;
  if (datagram.size() != kHeaderSize + *size) return DecodeError::kSize;
  return DecodeError::kNone;
}

}  // namespace

const char* to_string(DecodeError error) {
  switch (error) {
    case DecodeError::kNone:
      return "none";
    case DecodeError::kSize:
      return "size";
    case DecodeError::kMagic:
      return "magic";
    case DecodeError::kVersion:
      return "version";
    case DecodeError::kKind:
      return "kind";
    case DecodeError::kReserved:
      return "reserved";
    case DecodeError::kCount:
      return "count";
    case DecodeError::kPayloadLen:
      return "payload_len";
    case DecodeError::kValue:
      return "value";
  }
  return "unknown";
}

std::optional<std::size_t> payload_size(Kind kind) {
  switch (kind) {
    case Kind::kHello:
      return kHelloPayload;
    case Kind::kArm:
      return kArmPayload;
    case Kind::kPermit:
      return kPermitPayload;
    case Kind::kRevoke:
      return kRevokePayload;
    case Kind::kTrajectory:
      return kTrajectoryPayload;
    case Kind::kStatus:
      return kStatusPayload;
  }
  return std::nullopt;
}

std::vector<std::uint8_t> encode(const Header& header, const ManagerMessage& message) {
  Writer w = start(header, kind_of(message));
  if (const auto* arm = std::get_if<Arm>(&message)) {
    w.put_id(arm->id);
    w.put_i64(arm->hold_until_ns);
    w.put(arm->request_id);
  } else if (const auto* permit = std::get_if<Permit>(&message)) {
    w.put_id(permit->id);
    w.put_i64(permit->expires_ns);
  } else if (const auto* t = std::get_if<Trajectory>(&message)) {
    w.put_id(t->id);
    w.put(t->trajectory_id);
    w.put(t->request_seq);
    w.put(t->origin);
    w.put(t->reserved);
    w.put(t->count);
    w.put_i64(t->accept_by_ns);
    w.put_i64(t->end_limit_ns);
    w.put_i64(t->period_ns);
    for (const auto& point : t->points) {
      for (const double q : point) w.put_f64(q);
    }
  }
  return w.take();
}

std::vector<std::uint8_t> encode(const Header& header, const Status& s) {
  Writer w = start(header, Kind::kStatus);
  w.put_i64(s.controller_ns);
  w.put_id(s.adopted);
  w.put(s.forwarded_request_id);
  w.put(s.manager_request_id);
  w.put(s.progress_seq);
  w.put(s.trajectory_id);
  for (const double q : s.measured) w.put_f64(q);
  for (const double q : s.output) w.put_f64(q);
  w.put(s.hal_armed_request_id);
  w.put(s.hal_applied_seq);
  w.put_i64(s.hal_sampled_ns);
  w.put(s.rejected);
  w.put(s.last_reject_msg_seq);
  w.put(s.torn_writes);
  w.put(s.status_overwrites);
  w.put(s.refused_connections);
  w.put(s.link_drops);
  w.put(s.trace_drops);
  w.put(s.hal_eval_gaps);
  w.put(s.hal_sends_after_foreign);
  w.put(s.hal_refusals_foreign);
  w.put(s.hal_evals_unattributed);
  w.put(s.point_index);
  w.put(s.hal_faults);
  w.put(s.origin);
  w.put(s.last_reject);
  w.put(static_cast<std::uint8_t>(s.output_state));
  w.put(s.hal_verdict);
  w.put(s.hal_arm_state);
  w.put(static_cast<std::uint8_t>(s.goal_reached ? 1 : 0));
  for (const std::uint8_t stop : s.hal_stop) w.put(stop);
  w.put(static_cast<std::uint8_t>(s.hal_eval_ok ? 1 : 0));
  w.put(std::uint8_t{0});
  return w.take();
}

DecodeResult decode(std::span<const std::uint8_t> datagram) {
  DecodeResult out;
  out.error = read_header(datagram, out.header, [](Kind k) { return k != Kind::kStatus; });
  if (out.error != DecodeError::kNone) return out;
  Reader r(datagram.subspan(kHeaderSize));
  switch (out.header.kind) {
    case Kind::kHello:
      out.message = Hello{};
      break;
    case Kind::kArm: {
      Arm arm;
      arm.id = r.get_id();
      arm.hold_until_ns = r.get_i64();
      arm.request_id = r.get<std::uint64_t>();
      out.message = arm;
      break;
    }
    case Kind::kPermit: {
      Permit permit;
      permit.id = r.get_id();
      permit.expires_ns = r.get_i64();
      out.message = permit;
      break;
    }
    case Kind::kRevoke:
      out.message = Revoke{};
      break;
    case Kind::kTrajectory: {
      // Built in place: a Trajectory is 24 kB.
      auto& t = out.message.emplace<Trajectory>();
      t.id = r.get_id();
      t.trajectory_id = r.get<std::uint64_t>();
      t.request_seq = r.get<std::uint64_t>();
      t.origin = r.get<std::uint16_t>();
      t.reserved = r.get<std::uint16_t>();
      t.count = r.get<std::uint32_t>();
      t.accept_by_ns = r.get_i64();
      t.end_limit_ns = r.get_i64();
      t.period_ns = r.get_i64();
      for (auto& point : t.points) {
        for (double& q : point) q = r.get_f64();
      }
      if (t.reserved != 0) {
        out.error = DecodeError::kReserved;
      } else if (t.count > kMaxPoints) {
        out.error = DecodeError::kCount;
      }
      break;
    }
    case Kind::kStatus:
      break;
  }
  return out;
}

StatusDecodeResult decode_status(std::span<const std::uint8_t> datagram) {
  StatusDecodeResult out;
  out.error = read_header(datagram, out.header, [](Kind k) { return k == Kind::kStatus; });
  if (out.error != DecodeError::kNone) return out;
  Reader r(datagram.subspan(kHeaderSize));
  Status& s = out.status;
  s.controller_ns = r.get_i64();
  s.adopted = r.get_id();
  s.forwarded_request_id = r.get<std::uint64_t>();
  s.manager_request_id = r.get<std::uint64_t>();
  s.progress_seq = r.get<std::uint64_t>();
  s.trajectory_id = r.get<std::uint64_t>();
  for (double& q : s.measured) q = r.get_f64();
  for (double& q : s.output) q = r.get_f64();
  s.hal_armed_request_id = r.get<std::uint64_t>();
  s.hal_applied_seq = r.get<std::uint64_t>();
  s.hal_sampled_ns = r.get_i64();
  s.rejected = r.get<std::uint64_t>();
  s.last_reject_msg_seq = r.get<std::uint64_t>();
  s.torn_writes = r.get<std::uint64_t>();
  s.status_overwrites = r.get<std::uint64_t>();
  s.refused_connections = r.get<std::uint64_t>();
  s.link_drops = r.get<std::uint64_t>();
  s.trace_drops = r.get<std::uint64_t>();
  s.hal_eval_gaps = r.get<std::uint64_t>();
  s.hal_sends_after_foreign = r.get<std::uint64_t>();
  s.hal_refusals_foreign = r.get<std::uint64_t>();
  s.hal_evals_unattributed = r.get<std::uint64_t>();
  s.point_index = r.get<std::uint32_t>();
  s.hal_faults = r.get<std::uint32_t>();
  s.origin = r.get<std::uint16_t>();
  s.last_reject = r.get<std::uint16_t>();
  const auto state = r.get<std::uint8_t>();
  s.hal_verdict = r.get<std::uint8_t>();
  s.hal_arm_state = r.get<std::uint8_t>();
  const auto goal = r.get<std::uint8_t>();
  for (std::uint8_t& stop : s.hal_stop) stop = r.get<std::uint8_t>();
  const auto eval_ok = r.get<std::uint8_t>();
  const auto reserved = r.get<std::uint8_t>();
  if (reserved != 0) {
    out.error = DecodeError::kReserved;
  } else if (state > static_cast<std::uint8_t>(OutputState::kEndLimitExceeded) || goal > 1 ||
             eval_ok > 1) {
    out.error = DecodeError::kValue;
  } else {
    s.output_state = static_cast<OutputState>(state);
    s.goal_reached = goal == 1;
    s.hal_eval_ok = eval_ok == 1;
  }
  return out;
}

}  // namespace manager_ipc
