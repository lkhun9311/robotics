// SPDX-License-Identifier: Apache-2.0
// What the controller tests share: one fake clock, a temporary directory, a manager on the IPC
// link, and readers for the URDF and the JSON-lines traces.
#pragma once

#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <stdlib.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <optional>
#include <shared_mutex>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <tuple>
#include <vector>

#include "hal_contract/records.hpp"
#include "hardware_interface/handle.hpp"
#include "manager_ipc/codec.hpp"
#include "manager_ipc/link.hpp"
#include "manager_ipc/messages.hpp"
#include "runtime_core/time.hpp"

namespace ptc_test {

namespace rc = runtime_core;
namespace hc = hal_contract;
namespace mi = manager_ipc;
using Ms = std::chrono::milliseconds;

inline constexpr rc::Duration kT = rc::milliseconds(10);
inline constexpr std::array<const char*, 6> kJointNames{"shoulder_pan_joint", "shoulder_lift_joint",
                                                        "elbow_joint",        "wrist_1_joint",
                                                        "wrist_2_joint",      "wrist_3_joint"};
// The URDF's command min/max of every joint (robot_bringup/config/arm_hw.urdf.xacro).
inline constexpr double kPositionLimit = 6.28319;

inline hc::AuthorityId authority(std::uint64_t manager, std::uint64_t session,
                                 std::uint64_t generation) {
  return hc::AuthorityId{rc::ManagerInstance{manager}, rc::SessionId{session},
                         rc::Generation{generation}};
}

// Holds a handle's lock from another thread while alive.
// The controller cannot read the handle then, and the hardware cannot write it.
class BusyHandle {
 public:
  explicit BusyHandle(const hardware_interface::StateInterface::ConstSharedPtr& handle)
      : thread_([this, handle] {
          std::unique_lock<std::shared_mutex> lock(handle->get_mutex());
          locked_.store(true);
          while (!release_.load()) std::this_thread::sleep_for(Ms(1));
        }) {
    while (!locked_.load()) std::this_thread::sleep_for(Ms(1));
  }
  ~BusyHandle() {
    release_.store(true);
    thread_.join();
  }
  BusyHandle(const BusyHandle&) = delete;
  BusyHandle& operator=(const BusyHandle&) = delete;

 private:
  std::atomic<bool> locked_{false};
  std::atomic<bool> release_{false};
  std::thread thread_;
};

// Whether this process holds `path` open for writing and, if so, whether every such descriptor
// blocks (no O_NONBLOCK), from /proc/self/fd and /proc/self/fdinfo.
inline std::optional<bool> write_ends_block(const std::string& path) {
  const std::filesystem::path want = std::filesystem::weakly_canonical(path);
  std::optional<bool> blocking;
  for (const auto& e : std::filesystem::directory_iterator("/proc/self/fd")) {
    std::error_code ec;
    const std::filesystem::path target = std::filesystem::read_symlink(e.path(), ec);
    if (ec || target != want) continue;
    std::ifstream info("/proc/self/fdinfo/" + e.path().filename().string());
    for (std::string line; std::getline(info, line);) {
      if (line.rfind("flags:", 0) != 0) continue;
      const long flags = std::stol(line.substr(6), nullptr, 8);
      if ((flags & O_ACCMODE) == O_WRONLY) {
        blocking = blocking.value_or(true) && (flags & O_NONBLOCK) == 0;
      }
    }
  }
  return blocking;
}

// ---- one fake clock (the controller's, and the hardware's when a test passes it there) ----
inline std::atomic<std::int64_t> g_now{0};
inline rc::MonoTime fake_now() { return rc::MonoTime{g_now.load()}; }
inline void advance(rc::Duration d) { g_now.fetch_add(d.ns); }

// Polls `done` every millisecond (real time) for at most `limit`.
inline bool eventually(const std::function<bool()>& done, Ms limit = Ms(3000)) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(Ms(1));
  }
  return done();
}

// A fresh directory, removed with everything in it at scope exit.
class TempDir {
 public:
  TempDir() {
    std::string pattern = (std::filesystem::temp_directory_path() / "ptc-XXXXXX").string();
    if (::mkdtemp(pattern.data()) == nullptr) throw std::runtime_error("mkdtemp failed");
    path_ = pattern;
  }
  ~TempDir() {
    std::error_code ignored;
    std::filesystem::remove_all(path_, ignored);
  }
  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;
  std::string file(const std::string& name) const { return (path_ / name).string(); }

 private:
  std::filesystem::path path_;
};

inline std::string read_text(const std::string& path) {
  std::ifstream in(path);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}

inline std::vector<std::string> read_lines(const std::string& path) {
  std::vector<std::string> out;
  std::ifstream in(path);
  for (std::string line; std::getline(in, line);) out.push_back(line);
  return out;
}

// test/arm_direct.urdf with `hal_trace_path` as the HAL trace path.
// An empty path drops the param, as the bringup xacro does: ros2_control prints an error for an
// empty <param>.
inline std::string urdf(const std::string& hal_trace_path) {
  std::string text = read_text(PTC_TEST_URDF);
  if (hal_trace_path.empty()) {
    const std::string param = "<param name=\"hal_trace_path\">@HAL_TRACE_PATH@</param>";
    const std::size_t at = text.find(param);
    if (at == std::string::npos) throw std::runtime_error("no hal_trace_path param in the URDF");
    text.erase(at, param.size());
    return text;
  }
  const std::string mark = "@HAL_TRACE_PATH@";
  for (std::size_t at = text.find(mark); at != std::string::npos; at = text.find(mark, at)) {
    text.replace(at, mark.size(), hal_trace_path);
    at += hal_trace_path.size();
  }
  return text;
}

// The text of `"key":<value>` in one JSON line, up to the next ',' or '}' (no nesting).
inline std::optional<std::string> field(const std::string& line, const std::string& key) {
  const std::string tag = "\"" + key + "\":";
  const std::size_t at = line.find(tag);
  if (at == std::string::npos) return std::nullopt;
  const std::size_t from = at + tag.size();
  const std::size_t to = line.find_first_of(",}", from);
  return line.substr(from, to - from);
}
inline std::string kind(const std::string& line) { return field(line, "kind").value_or(""); }
inline std::int64_t num(const std::string& line, const std::string& key) {
  return std::stoll(field(line, key).value_or("0"));
}
inline std::uint64_t unum(const std::string& line, const std::string& key) {
  return std::stoull(field(line, key).value_or("0"));
}

// The manager's end of the link.
class Manager {
 public:
  explicit Manager(const std::string& path, std::uint64_t manager = 100,
                   std::uint64_t link_session = 7)
      : manager_(manager), link_session_(link_session) {
    for (int k = 0; k < 200 && !conn_; ++k) {
      conn_ = mi::connect_client(path);
      if (!conn_) std::this_thread::sleep_for(Ms(5));
    }
  }
  bool connected() const { return conn_.has_value(); }
  // The manager instance its Hello names.
  std::uint64_t instance() const { return manager_; }
  void close() { conn_.reset(); }

  // Sends one datagram and returns the link's answer; a missing connection reads as closed.
  mi::IoStatus try_send(const mi::ManagerMessage& message) {
    mi::Header h{};
    h.manager = manager_;
    h.link_session = link_session_;
    h.msg_seq = next_seq_++;
    const std::vector<std::uint8_t> datagram = mi::encode(h, message);
    if (!conn_) return mi::IoStatus::kClosed;
    return conn_->send(datagram);
  }
  void send(const mi::ManagerMessage& message) {
    ASSERT_TRUE(conn_.has_value());
    ASSERT_EQ(try_send(message), mi::IoStatus::kOk);
  }
  void hello() {
    next_seq_ = 0;
    send(mi::Hello{});
  }
  void arm(const hc::AuthorityId& id, std::uint64_t request_id, std::int64_t hold_until_ns) {
    send(mi::Arm{id, hold_until_ns, request_id});
  }
  void permit(const hc::AuthorityId& id, std::int64_t expires_ns) {
    send(mi::Permit{id, expires_ns});
  }
  void revoke() { send(mi::Revoke{}); }
  // `t` must outlive the call only; it is sent as one datagram.
  void trajectory(const mi::Trajectory& t) { send(t); }

  struct Received {
    mi::Header header;
    mi::Status status;
  };
  // Every Status datagram waiting now; `closed` turns true once the controller closed the link.
  std::vector<Received> statuses() {
    std::vector<Received> out;
    while (conn_) {
      const mi::RecvResult r = conn_->recv(buffer_);
      if (r.status == mi::IoStatus::kClosed) {
        closed_ = true;
        break;
      }
      if (r.status != mi::IoStatus::kOk) break;
      const mi::StatusDecodeResult d =
          mi::decode_status(std::span<const std::uint8_t>(buffer_.data(), r.size));
      EXPECT_TRUE(d.ok()) << mi::to_string(d.error);
      if (d.ok()) out.push_back(Received{d.header, d.status});
    }
    return out;
  }
  bool closed() {
    std::ignore = statuses();
    return closed_;
  }

 private:
  std::optional<mi::Connection> conn_;
  std::uint64_t manager_;
  std::uint64_t link_session_;
  std::uint64_t next_seq_{0};
  bool closed_{false};
  std::array<std::uint8_t, mi::kMaxDatagram> buffer_{};
};

// A rest-to-rest move of `joint` from `start` by `distance`, on the grid T, with peak speed
// `v_peak` and acceleration `a` (both within the controller's grid limits), ending exactly at the
// target.
inline std::vector<mi::Point> plan_move(const mi::Point& start, std::size_t joint, double distance,
                                        double v_peak, double a) {
  const double dt = 1e-2;
  std::vector<mi::Point> out;
  double s = 0.0;
  double v = 0.0;
  const double total = std::abs(distance);
  const double sign = distance < 0 ? -1.0 : 1.0;
  out.push_back(start);
  while (s < total) {
    // One step of margin, so the last step is never cut short from speed.
    const double brake = v * v / (2.0 * a) + v * dt;
    if (total - s <= brake + 1e-12) {
      v = std::max(v - a * dt, a * dt);
    } else {
      v = std::min(v + a * dt, v_peak);
    }
    s = std::min(s + v * dt, total);
    mi::Point p = start;
    p[joint] = start[joint] + sign * s;
    out.push_back(p);
  }
  return out;
}

}  // namespace ptc_test
