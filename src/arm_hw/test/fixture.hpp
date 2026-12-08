// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <fcntl.h>

#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "arm_hw/interfaces.hpp"
#include "hal_contract/transaction.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_component_params.hpp"

// The test URDF of both plugins (the same interfaces as robot_bringup/config/arm_hw.urdf.xacro),
// the controller's seal over the command handles, and a watchdog for calls that must not block.
namespace arm_hw::test {

inline constexpr std::array<std::string_view, 6> kJointNames{
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};

struct UrdfOptions {
  std::string plugin{"arm_hw/DirectArmHw"};
  std::map<std::string, std::string> params{
      {"bus_period_ms", "10"},           {"lease_ms", "48"},         {"max_feedback_age_ms", "30"},
      {"required_capabilities", "none"}, {"can_interface", "test0"}, {"node_ids", "1,2,3,4,5,6"}};
  // Leave out the initial_value of arm/request_id_lo (a URDF the plugin must refuse, C12).
  bool omit_request_initial{false};
};

inline std::string gpio_wide(std::string_view field, bool command, bool initial = true) {
  const char* tag = command ? "command_interface" : "state_interface";
  std::string out;
  for (const char* half : {"_lo", "_hi"}) {
    out += std::string("      <") + tag + " name=\"" + std::string(field) + half +
           "\" data_type=\"uint32\">";
    if (initial) out += "<param name=\"initial_value\">0</param>";
    out += std::string("</") + tag + ">\n";
  }
  return out;
}

inline std::string urdf(const UrdfOptions& o = {}) {
  std::string s = "<?xml version=\"1.0\"?>\n<robot name=\"arm\">\n  <link name=\"base\"/>\n";
  std::string parent = "base";
  for (std::size_t i = 0; i < kJointNames.size(); ++i) {
    const std::string child = "link" + std::to_string(i + 1);
    s += "  <link name=\"" + child + "\"/>\n";
    s += "  <joint name=\"" + std::string(kJointNames.at(i)) +
         "\" type=\"revolute\"><parent link=\"" + parent + "\"/><child link=\"" + child +
         "\"/><axis xyz=\"0 0 1\"/><limit lower=\"-6.28\" upper=\"6.28\" effort=\"10\" "
         "velocity=\"1\"/></joint>\n";
    parent = child;
  }
  s += "  <ros2_control name=\"arm\" type=\"system\">\n    <hardware>\n      <plugin>" + o.plugin +
       "</plugin>\n";
  for (const auto& [k, v] : o.params) s += "      <param name=\"" + k + "\">" + v + "</param>\n";
  s += "    </hardware>\n";
  for (const std::string_view j : kJointNames) {
    s += "    <joint name=\"" + std::string(j) +
         "\">\n      <command_interface name=\"position\"><param name=\"min\">-6.28</param>"
         "<param name=\"max\">6.28</param></command_interface>\n"
         "      <state_interface name=\"position\"/>\n      <state_interface "
         "name=\"velocity\"/>\n    </joint>\n";
  }
  s += "    <gpio name=\"arm\">\n";
  for (const char* f : {"manager", "session", "generation", "hold_until_ns"}) {
    s += gpio_wide(f, true);
  }
  if (o.omit_request_initial) {
    s += "      <command_interface name=\"request_id_lo\" data_type=\"uint32\"/>\n"
         "      <command_interface name=\"request_id_hi\" data_type=\"uint32\">"
         "<param name=\"initial_value\">0</param></command_interface>\n";
  } else {
    s += gpio_wide("request_id", true);
  }
  s += "    </gpio>\n    <gpio name=\"permit\">\n";
  for (const char* f : {"manager", "session", "generation", "expires_ns"}) s += gpio_wide(f, true);
  s += "      <command_interface name=\"present\" data_type=\"uint8\"><param "
       "name=\"initial_value\">0</param></command_interface>\n    </gpio>\n"
       "    <gpio name=\"setpoint\">\n";
  for (const char* f : {"manager", "session", "generation", "seq"}) s += gpio_wide(f, true);
  s += "    </gpio>\n    <gpio name=\"seal\">\n"
       "      <command_interface name=\"digest\" data_type=\"uint32\"><param "
       "name=\"initial_value\">0</param></command_interface>\n"
       "    </gpio>\n    <gpio name=\"hal\">\n"
       "      <state_interface name=\"verdict\" data_type=\"uint8\"><param "
       "name=\"initial_value\">0</param></state_interface>\n"
       "      <state_interface name=\"arm_state\" data_type=\"uint8\"><param "
       "name=\"initial_value\">0</param></state_interface>\n";
  s += gpio_wide("armed_request_id", false);
  s += gpio_wide("applied_seq", false);
  s += "      <state_interface name=\"faults\" data_type=\"uint32\"><param "
       "name=\"initial_value\">0</param></state_interface>\n";
  for (int i = 1; i <= 6; ++i) {
    s += "      <state_interface name=\"stop_status_" + std::to_string(i) +
         "\" data_type=\"uint8\"><param name=\"initial_value\">0</param></state_interface>\n";
  }
  for (const char* f : {"sampled_at_ns", "eval_ordinal", "evaluated_seq", "evaluated_ns"}) {
    s += gpio_wide(f, false);
  }
  s += "      <state_interface name=\"eval_digest\" data_type=\"uint32\"><param "
       "name=\"initial_value\">0</param></state_interface>\n";
  s += "      <state_interface name=\"feedback_digest\" data_type=\"uint32\"><param "
       "name=\"initial_value\">0</param></state_interface>\n";
  s += "    </gpio>\n  </ros2_control>\n</robot>\n";
  return s;
}

inline hardware_interface::HardwareInfo hardware_info(const UrdfOptions& o = {}) {
  return hardware_interface::parse_control_resources_from_urdf(urdf(o)).at(0);
}

inline hardware_interface::HardwareComponentParams component_params(const UrdfOptions& o = {}) {
  hardware_interface::HardwareComponentParams p;
  p.hardware_info = hardware_info(o);
  p.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  p.logger = rclcpp::get_logger("arm_hw_test");
  return p;
}

using Commands = std::map<std::string, hardware_interface::CommandInterface::SharedPtr>;

// The command transaction the handles hold now, as the hardware reads it.
inline hal_contract::CommandTransaction transaction(const Commands& c) {
  const auto wide = [&](std::string_view gpio, std::string_view field) {
    Halves h;
    std::ignore = c.at(std::string(gpio) + "/" + std::string(field) + "_lo")->get_value(h.lo, true);
    std::ignore = c.at(std::string(gpio) + "/" + std::string(field) + "_hi")->get_value(h.hi, true);
    return join(h);
  };
  const auto id = [&](std::string_view gpio) {
    return hal_contract::AuthorityId{runtime_core::ManagerInstance{wide(gpio, "manager")},
                                     runtime_core::SessionId{wide(gpio, "session")},
                                     runtime_core::Generation{wide(gpio, "generation")}};
  };
  hal_contract::CommandTransaction t{};
  t.arm.id = id("arm");
  t.arm.hold_until_ns = wide("arm", "hold_until_ns");
  t.arm.request_id = wide("arm", "request_id");
  t.permit.id = id("permit");
  t.permit.expires_ns = wide("permit", "expires_ns");
  std::ignore = c.at("permit/present")->get_value(t.permit.present, true);
  t.setpoint.id = id("setpoint");
  t.setpoint.snapshot.generation = t.setpoint.id.generation;
  t.setpoint.snapshot.source_seq = wide("setpoint", "seq");
  for (std::size_t i = 0; i < kJointNames.size(); ++i) {
    std::ignore = c.at(std::string(kJointNames.at(i)) + "/position")
                      ->get_value(t.setpoint.snapshot.position.at(i), true);
  }
  return t;
}

// What a controller does last in its update: seal/digest over the values it wrote.
inline void seal(const Commands& c) {
  std::ignore =
      c.at("seal/digest")->set_value(hal_contract::transaction_digest(transaction(c)), true);
}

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

// Runs `f` on its own thread; true when it returned within `limit`.
// A call still blocked when the watchdog fires is a failure the caller reports; the process then
// ends (the thread cannot be joined), so a blocking call can never pass by hanging the suite.
template <class F>
bool returns_within(std::chrono::milliseconds limit, F f) {
  auto task = std::make_shared<std::packaged_task<void()>>(std::move(f));
  std::future<void> done = task->get_future();
  std::thread([task] { (*task)(); }).detach();
  if (done.wait_for(limit) == std::future_status::ready) {
    done.get();
    return true;
  }
  return false;
}

}  // namespace arm_hw::test
