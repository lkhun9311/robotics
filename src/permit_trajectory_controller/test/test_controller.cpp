// SPDX-License-Identifier: Apache-2.0
// The controller over loaned handles built from the arm's URDF, with a real manager link on a
// temporary socket, one fake clock, and (for the seal) a real hal_contract::Hal over the
// in-process DirectBackend reading the same handles the hardware would.
#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <shared_mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <typeinfo>
#include <utility>
#include <vector>

#include "direct_backend/direct_backend.hpp"
#include "hal_contract/hal.hpp"
#include "hal_contract/transaction.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "permit_trajectory_controller/controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "test_support.hpp"

namespace {

using namespace ptc_test;  // NOLINT(google-build-using-namespace)
namespace ptc = permit_trajectory_controller;
namespace hi = hardware_interface;
namespace tc = trajectory_core;
using CallbackReturn = controller_interface::CallbackReturn;
using LState = lifecycle_msgs::msg::State;

const hc::AuthorityId kG1 = authority(100, 1, 1);
const hc::Joints kStart{0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
constexpr std::uint8_t kArmed = static_cast<std::uint8_t>(hc::ArmState::kArmed);

std::vector<rclcpp::Parameter> default_parameters(const TempDir& dir) {
  return {
      rclcpp::Parameter("joints", std::vector<std::string>(kJointNames.begin(), kJointNames.end())),
      rclcpp::Parameter("ipc_path", dir.file("ipc.sock")),
      rclcpp::Parameter("trace_path", dir.file("controller.jsonl")),
      rclcpp::Parameter("v_max", 1.0),
      rclcpp::Parameter("a_max", 10.0),
      rclcpp::Parameter("continuity_tol", 1e-3),
      rclcpp::Parameter("goal_tol", 0.01),
      rclcpp::Parameter("position_min", std::vector<double>(6, -kPositionLimit)),
      rclcpp::Parameter("position_max", std::vector<double>(6, kPositionLimit))};
}

// The controller test clock, restored at scope exit.
struct ClockScope {
  ClockScope() {
    g_now.store(5'000'000'000);
    ptc::testing::set_clock(&fake_now);
  }
  ~ClockScope() {
    ptc::testing::set_clock(nullptr);
    ptc::testing::fail_next_set("");
  }
  ClockScope(const ClockScope&) = delete;
  ClockScope& operator=(const ClockScope&) = delete;
};

// The arm's interfaces (test/arm_direct.urdf) as handles a test reads and writes directly.
class Handles {
 public:
  Handles() {
    const hi::HardwareInfo info = hi::parse_control_resources_from_urdf(urdf("")).at(0);
    const auto add = [&](const std::string& prefix, const std::vector<hi::InterfaceInfo>& cmd,
                         const std::vector<hi::InterfaceInfo>& state) {
      for (const hi::InterfaceInfo& i : cmd) {
        auto h = std::make_shared<hi::CommandInterface>(hi::InterfaceDescription(prefix, i));
        command[h->get_name()] = h;
      }
      for (const hi::InterfaceInfo& i : state) {
        auto h = std::make_shared<hi::StateInterface>(hi::InterfaceDescription(prefix, i));
        this->state[h->get_name()] = h;
      }
    };
    for (const hi::ComponentInfo& j : info.joints) {
      add(j.name, j.command_interfaces, j.state_interfaces);
    }
    for (const hi::ComponentInfo& g : info.gpios) {
      add(g.name, g.command_interfaces, g.state_interfaces);
    }
    set_measured(kStart);
  }

  template <class T>
  T cmd(const std::string& name) const {
    return command.at(name)->get_optional<T>().value();
  }
  std::uint64_t cmd64(const std::string& gpio, const std::string& field) const {
    return (static_cast<std::uint64_t>(cmd<std::uint32_t>(gpio + "/" + field + "_hi")) << 32U) |
           cmd<std::uint32_t>(gpio + "/" + field + "_lo");
  }
  hc::AuthorityId cmd_id(const std::string& gpio) const {
    return authority(cmd64(gpio, "manager"), cmd64(gpio, "session"), cmd64(gpio, "generation"));
  }
  // The command transaction the handles hold, as the hardware reads it.
  hc::CommandTransaction transaction() const {
    hc::CommandTransaction t{};
    t.arm.id = cmd_id("arm");
    t.arm.hold_until_ns = cmd64("arm", "hold_until_ns");
    t.arm.request_id = cmd64("arm", "request_id");
    t.permit.id = cmd_id("permit");
    t.permit.expires_ns = cmd64("permit", "expires_ns");
    t.permit.present = cmd<std::uint8_t>("permit/present");
    t.setpoint.id = cmd_id("setpoint");
    t.setpoint.snapshot.generation = t.setpoint.id.generation;
    t.setpoint.snapshot.source_seq = cmd64("setpoint", "seq");
    for (std::size_t j = 0; j < 6; ++j) {
      t.setpoint.snapshot.position[j] = cmd<double>(std::string(kJointNames[j]) + "/position");
    }
    return t;
  }
  std::uint32_t digest() const { return cmd<std::uint32_t>("seal/digest"); }

  // Writes one state interface.
  // A value of the feedback sample also goes into `sample`, and hal/feedback_digest is written
  // again over it, as the hardware writes it last.
  template <class T>
  void set_state(const std::string& name, T value) {
    ASSERT_TRUE(state.at(name)->set_value(value)) << name;
    if (note(name, value)) {
      ASSERT_TRUE(seal()) << "hal/feedback_digest";
    }
  }
  void set_state64(const std::string& name, std::uint64_t value) {
    set_state(name + "_lo", static_cast<std::uint32_t>(value & 0xFFFF'FFFFULL));
    set_state(name + "_hi", static_cast<std::uint32_t>(value >> 32U));
  }
  void set_measured(const hc::Joints& q) {
    for (std::size_t j = 0; j < 6; ++j) {
      set_state(std::string(kJointNames[j]) + "/position", q[j]);
      set_state(std::string(kJointNames[j]) + "/velocity", 0.0);
    }
  }
  // One feedback sample as ArmSystem::publish writes it: no write waits for a lock, a failed write
  // is ignored, and hal/feedback_digest over the values intended comes last.
  void publish(const hc::Joints& q, std::uint64_t applied_seq, std::uint64_t sampled_at_ns) {
    const auto put = [&](const std::string& name, auto value) {
      std::ignore = note(name, value);
      std::ignore = state.at(name)->set_value(value, false);
    };
    for (std::size_t j = 0; j < 6; ++j) put(std::string(kJointNames[j]) + "/position", q[j]);
    for (const auto& [name, value] :
         {std::pair<std::string, std::uint64_t>{"hal/applied_seq", applied_seq},
          std::pair<std::string, std::uint64_t>{"hal/sampled_at_ns", sampled_at_ns}}) {
      put(name + "_lo", static_cast<std::uint32_t>(value & 0xFFFF'FFFFULL));
      put(name + "_hi", static_cast<std::uint32_t>(value >> 32U));
    }
    std::ignore = seal();
  }
  // The HAL's evaluation record, eval_digest last.
  void set_eval(std::uint64_t ordinal, std::uint64_t seq, std::uint64_t ns, std::uint8_t verdict) {
    set_state64("hal/eval_ordinal", ordinal);
    set_state64("hal/evaluated_seq", seq);
    set_state64("hal/evaluated_ns", ns);
    set_state("hal/verdict", verdict);
    set_state("hal/eval_digest", hc::evaluation_digest(ordinal, seq, ns, verdict));
  }

  std::map<std::string, hi::CommandInterface::SharedPtr> command;
  std::map<std::string, hi::StateInterface::SharedPtr> state;
  // The feedback sample last written, as the hardware means it.
  hc::FeedbackSample sample{};

 private:
  // Notes a value of the feedback sample; false for any other interface.
  template <class T>
  bool note(const std::string& name, T value) {
    const auto half = [&](std::uint64_t& field, const std::string& prefix) {
      if constexpr (std::is_same_v<T, std::uint32_t>) {
        if (name == prefix + "_lo") field = (field & ~0xFFFF'FFFFULL) | value;
        if (name == prefix + "_hi") {
          field = (field & 0xFFFF'FFFFULL) | (static_cast<std::uint64_t>(value) << 32U);
        }
      }
      return name == prefix + "_lo" || name == prefix + "_hi";
    };
    if constexpr (std::is_same_v<T, double>) {
      for (std::size_t j = 0; j < 6; ++j) {
        if (name == std::string(kJointNames[j]) + "/position") {
          sample.position[j] = value;
          return true;
        }
      }
      return false;
    } else if constexpr (std::is_same_v<T, std::uint8_t>) {
      if (name != "hal/arm_state") return false;
      sample.arm_state = value;
      return true;
    } else {
      return half(sample.armed_request_id, "hal/armed_request_id") ||
             half(sample.applied_seq, "hal/applied_seq") ||
             half(sample.sampled_at_ns, "hal/sampled_at_ns");
    }
  }
  bool seal() {
    return state.at("hal/feedback_digest")->set_value(hc::feedback_digest(sample), false);
  }
};

class Rig {
 public:
  explicit Rig(const std::function<void(std::vector<rclcpp::Parameter>&)>& edit = {},
               unsigned int update_rate = 100)
      : controller_(std::make_shared<ptc::PermitTrajectoryController>()) {
    std::vector<rclcpp::Parameter> p = default_parameters(dir_);
    if (edit) edit(p);
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "ptc" + std::to_string(counter_++);
    params.update_rate = update_rate;
    params.controller_manager_update_rate = update_rate;
    params.node_options = rclcpp::NodeOptions().parameter_overrides(p);
    if (controller_->init(params) != controller_interface::return_type::OK) {
      throw std::runtime_error("controller init failed");
    }
  }
  ~Rig() {
    if (controller_->get_lifecycle_state().id() == LState::PRIMARY_STATE_ACTIVE) deactivate();
    if (controller_->get_lifecycle_state().id() == LState::PRIMARY_STATE_INACTIVE) {
      std::ignore = controller_->get_node()->cleanup();
    }
  }
  Rig(const Rig&) = delete;
  Rig& operator=(const Rig&) = delete;

  ptc::PermitTrajectoryController& c() { return *controller_; }
  std::string ipc() const { return dir_.file("ipc.sock"); }
  std::string trace_path() const { return dir_.file("controller.jsonl"); }

  bool configure() { return controller_->configure().id() == LState::PRIMARY_STATE_INACTIVE; }
  // Claims the configured interfaces from the handles, in the order the controller asks.
  void claim() {
    std::vector<hi::LoanedCommandInterface> cmd;
    std::vector<hi::LoanedStateInterface> st;
    for (const std::string& n : controller_->command_interface_configuration().names) {
      cmd.emplace_back(h.command.at(n), nullptr);
    }
    for (const std::string& n : controller_->state_interface_configuration().names) {
      st.emplace_back(h.state.at(n), nullptr);
    }
    controller_->assign_interfaces(std::move(cmd), std::move(st));
  }
  bool activate() {
    return controller_->get_node()->activate().id() == LState::PRIMARY_STATE_ACTIVE;
  }
  void deactivate() {
    std::ignore = controller_->get_node()->deactivate();
    controller_->release_interfaces();
  }
  void start() {
    ASSERT_TRUE(configure()) << controller_->last_error();
    claim();
    ASSERT_TRUE(activate()) << controller_->last_error();
  }
  // Cleans up (the I/O thread writes exit and ends) and returns the trace lines.
  std::vector<std::string> finish() {
    if (controller_->get_lifecycle_state().id() == LState::PRIMARY_STATE_ACTIVE) deactivate();
    EXPECT_EQ(controller_->get_node()->cleanup().id(), LState::PRIMARY_STATE_UNCONFIGURED);
    return read_lines(trace_path());
  }

  // One update `step` after the previous one.
  // Then, unless hal_evals is off, the hardware's write as the HAL makes it: it evaluates the
  // transaction the handles hold and publishes its evaluation record for the next update.
  void update(rc::Duration step = kT) {
    advance(step);
    ASSERT_EQ(controller_->update(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 0)),
              controller_interface::return_type::OK);
    if (hal_evals) evaluate();
  }
  // The verdict the next evaluation gives instead of the fake HAL's own, once.
  std::optional<hc::HalVerdict> next_verdict{};
  bool hal_evals{true};
  // Waits until the I/O thread has queued `n` datagrams in all.
  void wait_received(std::uint64_t n) {
    ASSERT_TRUE(eventually([&] { return controller_->received() >= n; }))
        << "the I/O thread queued " << controller_->received() << " of " << n;
  }
  // Hello, Arm (request 1) and a permit for 48 ms, then one update: following, present 1.
  // The identity is kG1's session and generation under m's own instance (kG1 for instance 100).
  void adopt(Manager& m, std::uint64_t base = 0) {
    const hc::AuthorityId id = authority(m.instance(), 1, 1);
    m.hello();
    m.arm(id, 1, (fake_now() + rc::milliseconds(1000)).ns);
    m.permit(id, (fake_now() + rc::milliseconds(48)).ns);
    wait_received(base + 3);
    update();
    ASSERT_EQ(h.cmd<std::uint8_t>("permit/present"), 1) << "INCONCLUSIVE: no permit relayed";
  }

  Handles h;

 private:
  // A torn transaction is kTornSnapshot; a sealed one is kSend, or kDuplicate when its seq is the
  // one last sent.
  void evaluate() {
    const hc::CommandTransaction t = h.transaction();
    const std::uint64_t seq = t.setpoint.snapshot.source_seq;
    hc::HalVerdict v = hc::HalVerdict::kTornSnapshot;
    if (h.digest() == hc::transaction_digest(t)) {
      v = seq == sent_seq_ ? hc::HalVerdict::kDuplicate : hc::HalVerdict::kSend;
    }
    v = next_verdict.value_or(v);
    next_verdict.reset();
    if (v == hc::HalVerdict::kSend) sent_seq_ = seq;
    h.set_eval(++eval_ordinal_, seq, static_cast<std::uint64_t>(fake_now().ns),
               static_cast<std::uint8_t>(v));
  }

  inline static int counter_ = 0;
  TempDir dir_;
  std::shared_ptr<ptc::PermitTrajectoryController> controller_;
  std::uint64_t sent_seq_{0};
  std::uint64_t eval_ordinal_{0};
};

// A test hook that holds the I/O thread at the top of its loop until released.
std::atomic<bool> g_hold{false};
std::atomic<int> g_held{0};
void hold_hook() {
  while (g_hold.load()) {
    g_held.store(1);
    std::this_thread::sleep_for(Ms(1));
  }
}
struct HookScope {
  HookScope() {
    g_held.store(0);
    g_hold.store(true);
    ptc::testing::set_io_hook(&hold_hook);
  }
  ~HookScope() { release(); }
  HookScope(const HookScope&) = delete;
  HookScope& operator=(const HookScope&) = delete;
  void release() {
    g_hold.store(false);
    ptc::testing::set_io_hook(nullptr);
  }
};

}  // namespace

// #49: the test URDF without a HAL trace path, as Handles parses it.
// ros2_control 4.48.1 does not throw on an empty <param>; it prints an error and stores "".
// So the check is on what the parser printed and on the parameters it stored.
TEST(PermitTrajectoryController, TestUrdfWithoutTracePathHasNoParserError) {
  ::testing::internal::CaptureStderr();
  std::vector<hi::HardwareInfo> info;
  try {
    info = hi::parse_control_resources_from_urdf(urdf(""));
  } catch (const std::exception& e) {
    ADD_FAILURE() << "parser threw: " << e.what();
  }
  const std::string printed = ::testing::internal::GetCapturedStderr();
  ASSERT_EQ(info.size(), 1U);
  EXPECT_EQ(info[0].hardware_parameters.count("hal_trace_path"), 0U);
  EXPECT_EQ(printed.find("text not specified"), std::string::npos) << printed;
  // A path, when given, still arrives.
  const std::vector<hi::HardwareInfo> traced =
      hi::parse_control_resources_from_urdf(urdf("/var/tmp/hal.jsonl"));
  ASSERT_EQ(traced.size(), 1U);
  ASSERT_EQ(traced[0].hardware_parameters.count("hal_trace_path"), 1U);
  EXPECT_EQ(traced[0].hardware_parameters.at("hal_trace_path"), "/var/tmp/hal.jsonl");
}

TEST(PermitTrajectoryController, ClaimsExactlyTheArmInterfaces) {
  ClockScope clock;
  Rig rig;
  ASSERT_TRUE(rig.configure()) << rig.c().last_error();
  const auto cmd = rig.c().command_interface_configuration();
  const auto st = rig.c().state_interface_configuration();
  EXPECT_EQ(cmd.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  EXPECT_EQ(st.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  std::vector<std::string> expected;
  for (const char* j : kJointNames) expected.push_back(std::string(j) + "/position");
  for (const char* f : {"manager", "session", "generation", "hold_until_ns", "request_id"}) {
    expected.push_back(std::string("arm/") + f + "_lo");
    expected.push_back(std::string("arm/") + f + "_hi");
  }
  for (const char* f : {"manager", "session", "generation", "expires_ns"}) {
    expected.push_back(std::string("permit/") + f + "_lo");
    expected.push_back(std::string("permit/") + f + "_hi");
  }
  expected.emplace_back("permit/present");
  for (const char* f : {"manager", "session", "generation", "seq"}) {
    expected.push_back(std::string("setpoint/") + f + "_lo");
    expected.push_back(std::string("setpoint/") + f + "_hi");
  }
  expected.emplace_back("seal/digest");
  EXPECT_EQ(cmd.names, expected);
  // Exactly the URDF's command interfaces: nothing more is claimed, and nothing is left out.
  std::set<std::string> all;
  for (const auto& [name, handle] : rig.h.command) all.insert(name);
  EXPECT_EQ(std::set<std::string>(cmd.names.begin(), cmd.names.end()), all);
  EXPECT_EQ(cmd.names.back(), "seal/digest") << "the seal must be written last";
  // Reads: every joint position and velocity and every hal/* state, nothing else.
  std::set<std::string> states;
  for (const auto& [name, handle] : rig.h.state) states.insert(name);
  EXPECT_EQ(std::set<std::string>(st.names.begin(), st.names.end()), states);
  EXPECT_EQ(st.names.size(), states.size());
}

TEST(PermitTrajectoryController, RefusesWrongUpdateRate) {
  ClockScope clock;
  for (const unsigned int rate : {50U, 500U}) {
    Rig rig({}, rate);
    EXPECT_FALSE(rig.configure()) << rate;
    EXPECT_NE(rig.c().last_error().find("update_rate"), std::string::npos) << rig.c().last_error();
  }
  Rig ok({}, 100);
  EXPECT_TRUE(ok.configure()) << ok.c().last_error();
}

TEST(PermitTrajectoryController, RefusesMissingPositionBounds) {
  ClockScope clock;
  const auto without = [](const std::string& name) {
    return [name](std::vector<rclcpp::Parameter>& p) {
      std::erase_if(p, [&](const rclcpp::Parameter& x) { return x.get_name() == name; });
    };
  };
  for (const char* name : {"position_min", "position_max"}) {
    Rig rig(without(name));
    EXPECT_FALSE(rig.configure()) << name;
    EXPECT_NE(rig.c().last_error().find("position_min and position_max"), std::string::npos)
        << rig.c().last_error();
  }
  const auto replace = [](const std::string& name, rclcpp::ParameterValue v) {
    return [name, v](std::vector<rclcpp::Parameter>& p) {
      for (rclcpp::Parameter& x : p) {
        if (x.get_name() == name) x = rclcpp::Parameter(name, v);
      }
    };
  };
  // Five values, a minimum not below its maximum, a non-finite bound.
  std::vector<double> crossed(6, -kPositionLimit);
  crossed[3] = kPositionLimit;
  std::vector<double> nan(6, kPositionLimit);
  nan[1] = std::nan("");
  for (const auto& edit :
       {replace("position_min", rclcpp::ParameterValue(std::vector<double>(5, -1.0))),
        replace("position_min", rclcpp::ParameterValue(crossed)),
        replace("position_max", rclcpp::ParameterValue(nan))}) {
    Rig rig(edit);
    EXPECT_FALSE(rig.configure());
    EXPECT_FALSE(rig.c().last_error().empty());
  }
  // The other required parameters too.
  for (const char* name : {"joints", "ipc_path", "trace_path", "v_max", "goal_tol"}) {
    Rig rig(without(name));
    EXPECT_FALSE(rig.configure()) << name;
  }
}

TEST(PermitTrajectoryController, OpensNoRosInput) {
  ClockScope clock;
  Rig rig;
  rig.start();
  std::vector<std::string> subscriptions;
  std::vector<std::string> waitables;
  std::size_t timers = 0;
  std::vector<std::string> services;
  rig.c().get_node()->get_node_base_interface()->for_each_callback_group(
      [&](const rclcpp::CallbackGroup::SharedPtr& group) {
        group->collect_all_ptrs(
            [&](const rclcpp::SubscriptionBase::SharedPtr& s) {
              subscriptions.emplace_back(s->get_topic_name());
            },
            [&](const rclcpp::ServiceBase::SharedPtr& s) {
              services.emplace_back(s->get_service_name());
            },
            [&](const rclcpp::ClientBase::SharedPtr&) {},
            [&](const rclcpp::TimerBase::SharedPtr&) { ++timers; },
            [&](const rclcpp::Waitable::SharedPtr& w) {
              // A publisher's QoS event handler is no input.
              if (dynamic_cast<rclcpp::EventHandlerBase*>(w.get()) == nullptr) {
                waitables.emplace_back(typeid(*w).name());
              }
            });
      });
  // rclcpp's TimeSource watches /parameter_events for use_sim_time; nothing else.
  for (const std::string& topic : subscriptions) {
    EXPECT_EQ(topic, "/parameter_events") << "a subscription of its own";
  }
  EXPECT_LE(subscriptions.size(), 1U);
  EXPECT_TRUE(waitables.empty()) << "an action server or another waitable input: "
                                 << (waitables.empty() ? "" : waitables.front());
  EXPECT_EQ(timers, 0U);
  // Only the node's own parameter and logger services, which every rclcpp node has.
  const std::set<std::string> standard{
      "describe_parameters",  "get_parameter_types", "get_parameters",
      "list_parameters",      "set_parameters",      "set_parameters_atomically",
      "get_type_description", "get_logger_levels",   "set_logger_levels"};
  for (const std::string& s : services) {
    const std::string leaf = s.substr(s.rfind('/') + 1);
    EXPECT_TRUE(standard.contains(leaf)) << "a service of its own: " << s;
  }
}

TEST(PermitTrajectoryController, FailedWriteIsRefusedDownstream) {
  ClockScope clock;
  // A real Hal on the in-process DirectBackend, brought up before the controller's first update.
  direct_backend::DirectConfig dc{};
  dc.start_position = kStart;
  dc.max_feedback_age = rc::milliseconds(30);
  auto backend = std::make_unique<direct_backend::DirectBackend>(dc);
  direct_backend::DirectBackend* direct = backend.get();
  rc::JointLimits<6> limits{};
  for (std::size_t j = 0; j < 6; ++j) {
    limits.pos_min[j] = -kPositionLimit;
    limits.pos_max[j] = kPositionLimit;
    limits.vel_max[j] = 1.0;
    limits.acc_max[j] = 10.0;
  }
  hc::Hal hal(std::move(backend), rc::Requirements{}, rc::GuardConfig{kT, rc::milliseconds(30)},
              limits);
  rc::MonoTime next_step = fake_now();
  const auto step_to = [&](rc::MonoTime t) {
    while (next_step <= t) {
      direct->step(next_step);
      next_step = next_step + rc::milliseconds(2);
    }
  };
  const auto settle = [&](hc::OpHandle op) {
    for (int k = 0; k < 2000 && hal.op_state(op) == hc::OpState::kPending; ++k) {
      advance(rc::milliseconds(2));
      step_to(fake_now());
    }
    ASSERT_EQ(hal.op_state(op), hc::OpState::kSucceeded) << "INCONCLUSIVE: HAL bring-up failed";
  };
  settle(hal.configure(fake_now()));
  settle(hal.activate(fake_now()));

  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  ASSERT_TRUE(m.connected());
  m.hello();
  m.arm(kG1, 1, (fake_now() + rc::milliseconds(1000)).ns);
  m.permit(kG1, (fake_now() + rc::milliseconds(48)).ns);
  rig.wait_received(3);
  std::uint64_t last_request_id = 0;
  ptc::testing::fail_next_set("permit/expires_ns_lo");
  rig.update();
  step_to(fake_now());
  const hc::CommandTransaction torn = rig.h.transaction();
  ASSERT_NE(torn.arm.request_id, 0U) << "INCONCLUSIVE: no arm request in the transaction";
  const hc::HalVerdict v =
      hc::apply_transaction(hal, torn, rig.h.digest(), last_request_id, fake_now());
  EXPECT_EQ(static_cast<int>(v), 19) << hc::to_string(v);
  EXPECT_EQ(v, hc::HalVerdict::kTornSnapshot);
  EXPECT_EQ(last_request_id, 0U) << "an arm was posted from a torn transaction";
  EXPECT_EQ(hal.arm_state(), hc::ArmState::kIdle) << "an arm was posted from a torn transaction";
  EXPECT_TRUE(rig.c().last_cycle().torn);
  // The next update writes everything again; the same transaction then arms.
  rig.update();
  step_to(fake_now());
  EXPECT_FALSE(rig.c().last_cycle().torn);
  const hc::CommandTransaction whole = rig.h.transaction();
  EXPECT_EQ(rig.h.digest(), hc::transaction_digest(whole));
  EXPECT_NE(hc::apply_transaction(hal, whole, rig.h.digest(), last_request_id, fake_now()),
            hc::HalVerdict::kTornSnapshot);
  EXPECT_EQ(last_request_id, whole.arm.request_id) << "the sealed arm was not posted";
  const std::vector<std::string> lines = rig.finish();
  std::size_t torn_cycles = 0;
  for (const std::string& l : lines) {
    if (kind(l) == "\"cycle\"" && field(l, "torn") == "true") ++torn_cycles;
  }
  EXPECT_EQ(torn_cycles, 1U);
}

// A command interface write that fails tears the transaction.
// The point it carried counts as applied only once the HAL's evaluation record names its seq with
// kSend or kDuplicate.
// Refused (the failed write left a field the seal does not match), the same transaction is written
// again, same seq; applied (the field already held its value), the next point follows.
TEST(PermitTrajectoryController, TornWriteRetriesTheSamePoint) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  rig.adopt(m);
  rig.h.set_state("hal/arm_state", kArmed);
  rig.h.set_state64("hal/armed_request_id", rig.h.cmd64("arm", "request_id"));
  rig.update();
  ASSERT_EQ(rig.c().last_cycle().output_state, mi::OutputState::kHolding) << "INCONCLUSIVE";
  auto t = std::make_unique<mi::Trajectory>();
  const std::vector<mi::Point> points = plan_move(kStart, 0, 0.02, 0.4, 2.0);
  t->id = kG1;
  t->trajectory_id = 1;
  t->request_seq = 1;
  t->count = static_cast<std::uint32_t>(points.size());
  t->accept_by_ns = (fake_now() + rc::milliseconds(100)).ns;
  t->end_limit_ns = (fake_now() + rc::milliseconds(5000)).ns;
  t->period_ns = kT.ns;
  std::copy(points.begin(), points.end(), t->points.begin());
  m.trajectory(*t);
  std::uint64_t received = 4;
  rig.wait_received(received);
  struct Written {
    std::uint32_t point;
    std::uint64_t seq;
    bool torn;
  };
  std::vector<Written> executing;
  const std::size_t refused_at = 3;
  const std::size_t applied_at = 7;
  for (std::size_t k = 0; k < points.size() + 4; ++k) {
    m.permit(kG1, (fake_now() + rc::milliseconds(48)).ns);
    rig.wait_received(++received);
    if (executing.size() == refused_at) ptc::testing::fail_next_set("setpoint/seq_lo");
    if (executing.size() == applied_at) ptc::testing::fail_next_set("arm/manager_lo");
    rig.update();
    const tc::CycleRecord& c = rig.c().last_cycle();
    if (c.output_state == mi::OutputState::kExecuting) {
      executing.push_back(Written{c.point_index, c.seq, c.torn});
    }
  }
  ASSERT_GT(executing.size(), applied_at + 1) << "INCONCLUSIVE: the trajectory did not execute";
  ASSERT_TRUE(executing[refused_at].torn) << "INCONCLUSIVE: no torn write";
  ASSERT_TRUE(executing[applied_at].torn) << "INCONCLUSIVE: no torn write";
  const Written& refused = executing[refused_at];
  const Written& retry = executing[refused_at + 1];
  EXPECT_EQ(retry.point, refused.point) << "the refused point was skipped";
  EXPECT_EQ(retry.seq, refused.seq) << "the refused point was written under a new seq";
  EXPECT_FALSE(retry.torn);
  const Written& applied = executing[applied_at];
  const Written& next = executing[applied_at + 1];
  EXPECT_EQ(next.point, applied.point + 1) << "the applied point was written again";
  EXPECT_GT(next.seq, applied.seq);
  // Every point reaches the hardware, in order, none skipped, each under one seq.
  std::vector<std::uint32_t> points_seen;
  std::map<std::uint32_t, std::set<std::uint64_t>> seqs;
  for (const Written& w : executing) {
    if (points_seen.empty() || points_seen.back() != w.point) points_seen.push_back(w.point);
    seqs[w.point].insert(w.seq);
  }
  std::vector<std::uint32_t> expected(points.size());
  for (std::size_t k = 0; k < expected.size(); ++k) expected[k] = static_cast<std::uint32_t>(k);
  EXPECT_EQ(points_seen, expected);
  for (const auto& [point, s] : seqs) EXPECT_EQ(s.size(), 1U) << "point " << point;
  EXPECT_EQ(rig.c().last_cycle().output_state, mi::OutputState::kFinalHold);
}

namespace {

// The read end of a FIFO that nobody reads until drain(), then everything until the writer closes
// it.
// Declared before the controller's Rig, so the reading goes on while the Rig cleans up.
class FifoReader {
 public:
  explicit FifoReader(const std::string& path)
      : fd_(::open(path.c_str(), O_RDONLY | O_NONBLOCK)), thread_([this] { run(); }) {}
  ~FifoReader() {
    drain();
    thread_.join();
    if (fd_ >= 0) ::close(fd_);
  }
  FifoReader(const FifoReader&) = delete;
  FifoReader& operator=(const FifoReader&) = delete;
  int fd() const { return fd_; }
  void drain() { go_.store(true); }

 private:
  void run() {
    while (!go_.load()) std::this_thread::sleep_for(Ms(1));
    std::array<char, 4096> buf{};
    while (fd_ >= 0) {
      const ssize_t n = ::read(fd_, buf.data(), buf.size());
      if (n == 0) return;
      if (n < 0 && errno != EAGAIN && errno != EINTR) return;
      if (n < 0) std::this_thread::sleep_for(Ms(1));
    }
  }
  int fd_;
  std::atomic<bool> go_{false};
  std::thread thread_;
};

// Starts the reader when the test body ends, however it ends, before the Rig cleans up.
struct DrainAtExit {
  FifoReader& reader;
  ~DrainAtExit() { reader.drain(); }
};

}  // namespace

// The trace file is a FIFO whose reader stopped reading: writes to it block.
// Revocation still reaches the transaction: closing the manager link clears the permit.
TEST(PermitTrajectoryController, StalledTraceDoesNotDelayRevocation) {
  ClockScope clock;
  TempDir fifo_dir;
  const std::string fifo = fifo_dir.file("trace.fifo");
  ASSERT_EQ(::mkfifo(fifo.c_str(), 0600), 0) << std::strerror(errno);
  // Open before the controller, so its open of the FIFO for writing does not wait.
  FifoReader reader(fifo);
  ASSERT_GE(reader.fd(), 0) << std::strerror(errno);
  Rig rig([&](std::vector<rclcpp::Parameter>& p) {
    for (rclcpp::Parameter& x : p) {
      if (x.get_name() == "trace_path") x = rclcpp::Parameter("trace_path", fifo);
    }
  });
  DrainAtExit drain_at_exit{reader};
  rig.start();
  Manager m(rig.ipc());
  rig.adopt(m);
  // Each update writes a cycle line of about 1 kB, and nothing reads them: 1000 updates fill the
  // pipe and then the lines waiting for the file.
  const int capacity = ::fcntl(reader.fd(), F_GETPIPE_SZ);
  ASSERT_GT(capacity, 0);
  for (int k = 0; k < 1000; ++k) rig.update();
  int queued = 0;
  ASSERT_TRUE(eventually([&] {
    return ::ioctl(reader.fd(), FIONREAD, &queued) == 0 && queued >= capacity / 2;
  })) << "INCONCLUSIVE: the trace pipe holds "
      << queued << " of " << capacity << " bytes";
  // Lines that found no room are dropped and counted, never waited for.
  EXPECT_TRUE(eventually([&] { return rig.c().trace_write_failures() > 0; }))
      << "no trace line was dropped: the stalled file held up the I/O thread";
  ASSERT_EQ(rig.h.cmd<std::uint8_t>("permit/present"), 1) << "INCONCLUSIVE: no permit";
  const std::uint64_t epoch = rig.c().link_epoch();
  m.close();
  // The bound of DisconnectClearsPermitAtNextUpdate: the epoch moves within 3 s, the next update
  // revokes.
  const bool revoked = eventually([&] {
    rig.update();
    return rig.h.cmd<std::uint8_t>("permit/present") == 0;
  });
  EXPECT_TRUE(revoked) << "the permit outlived its link while the trace was stalled";
  EXPECT_EQ(rig.c().link_epoch(), epoch + 1);
}

namespace {

// One update, then the Status it wrote, as the manager receives it.
// The statuses waiting from earlier updates are read first: a full socket queue drops new ones.
// The I/O thread sends at most one Status per kStatusPeriod of the controller's clock, here the
// fake one.
// When the Status of the update before goes out only after this update moved the clock, the new one
// waits for that clock to move again, so after 100 ms the clock moves by kStatusPeriod.
mi::Status update_and_status(Rig& rig, Manager& m) {
  std::ignore = m.statuses();
  rig.update();
  const std::int64_t at = fake_now().ns;
  std::optional<mi::Status> got;
  const auto take = [&] {
    for (const Manager::Received& r : m.statuses()) {
      if (r.status.controller_ns == at) got = r.status;
    }
    return got.has_value();
  };
  if (!eventually(take, Ms(100))) advance(ptc::kStatusPeriod);
  EXPECT_TRUE(eventually(take)) << "no Status of the update at " << at << "; link epoch "
                                << rig.c().link_epoch() << ", link closed " << m.closed();
  return got.value_or(mi::Status{});
}

}  // namespace

// The trace FIFO's reader goes away mid-run: the lost lines are counted, and the process lives.
TEST(PermitTrajectoryController, TraceReaderCloseIsCountedNotFatal) {
  ClockScope clock;
  TempDir fifo_dir;
  const std::string fifo = fifo_dir.file("trace.fifo");
  ASSERT_EQ(::mkfifo(fifo.c_str(), 0600), 0) << std::strerror(errno);
  // Open before the controller, so its open of the FIFO for writing finds a reader.
  int reader = ::open(fifo.c_str(), O_RDONLY | O_NONBLOCK);
  ASSERT_GE(reader, 0) << std::strerror(errno);
  Rig rig([&](std::vector<rclcpp::Parameter>& p) {
    for (rclcpp::Parameter& x : p) {
      if (x.get_name() == "trace_path") x = rclcpp::Parameter("trace_path", fifo);
    }
  });
  rig.start();
  // The open did not wait, but the writer's writes do: a slow reader loses no line.
  EXPECT_EQ(write_ends_block(fifo), std::optional<bool>(true))
      << "the trace FIFO is not open for blocking writes";
  Manager m(rig.ipc());
  rig.adopt(m);
  std::array<char, 4096> buf{};
  ASSERT_TRUE(eventually([&] { return ::read(reader, buf.data(), buf.size()) > 0; }))
      << "INCONCLUSIVE: no trace line reached the reader";
  ::close(reader);
  ASSERT_TRUE(eventually([&] {
    rig.update();
    return rig.c().trace_write_failures() > 0;
  })) << "writes to a FIFO without a reader were not counted";
  const mi::Status s = update_and_status(rig, m);
  EXPECT_GT(s.trace_drops, 0U) << "Status does not count the lost lines";
  rig.finish();
}

// A trace FIFO that nobody reads fails configure at once; configure never waits for a reader.
TEST(PermitTrajectoryController, TraceFifoWithoutReaderFailsConfigure) {
  ClockScope clock;
  TempDir fifo_dir;
  const std::string fifo = fifo_dir.file("trace.fifo");
  ASSERT_EQ(::mkfifo(fifo.c_str(), 0600), 0) << std::strerror(errno);
  Rig rig([&](std::vector<rclcpp::Parameter>& p) {
    for (rclcpp::Parameter& x : p) {
      if (x.get_name() == "trace_path") x = rclcpp::Parameter("trace_path", fifo);
    }
  });
  std::future<bool> configured = std::async(std::launch::async, [&] { return rig.configure(); });
  if (configured.wait_for(Ms(3000)) != std::future_status::ready) {
    // A reader lets the blocked open return, so the test ends instead of hanging.
    const int reader = ::open(fifo.c_str(), O_RDONLY | O_NONBLOCK);
    configured.wait();
    if (reader >= 0) ::close(reader);
    FAIL() << "configure waited 3 s for a reader of the trace FIFO";
  }
  EXPECT_FALSE(configured.get()) << "configure succeeded with nobody reading the trace";
  EXPECT_NE(rig.c().last_error().find("trace_path"), std::string::npos) << rig.c().last_error();
}

// Lines the file refused are trace drops in Status, not only in the controller's own counter.
TEST(PermitTrajectoryController, TraceWriteFailuresReachStatus) {
  ClockScope clock;
  Rig rig([](std::vector<rclcpp::Parameter>& p) {
    for (rclcpp::Parameter& x : p) {
      if (x.get_name() == "trace_path") x = rclcpp::Parameter("trace_path", "/dev/full");
    }
  });
  rig.start();
  Manager m(rig.ipc());
  rig.adopt(m);
  ASSERT_TRUE(eventually([&] {
    rig.update();
    return rig.c().trace_write_failures() > 0;
  })) << "INCONCLUSIVE: no write to the full device failed";
  const std::uint64_t failures = rig.c().trace_write_failures();
  const mi::Status s = update_and_status(rig, m);
  EXPECT_GE(s.trace_drops, failures) << "Status leaves out the lines the file refused";
}

// A position that cannot be read keeps its old value, which is no fresh goal sample, however new
// hal/sampled_at is.
namespace {

// Adopts, holds and runs a short move of joint 0 until final_hold; returns its points.
// The HAL reports no applied seq yet.
std::vector<mi::Point> run_to_final_hold(Rig& rig, Manager& m) {
  rig.adopt(m);
  rig.h.set_state("hal/arm_state", kArmed);
  rig.h.set_state64("hal/armed_request_id", rig.h.cmd64("arm", "request_id"));
  rig.update();
  EXPECT_EQ(rig.c().last_cycle().output_state, mi::OutputState::kHolding) << "INCONCLUSIVE";
  auto t = std::make_unique<mi::Trajectory>();
  const std::vector<mi::Point> points = plan_move(kStart, 0, 0.02, 0.4, 2.0);
  t->id = kG1;
  t->trajectory_id = 1;
  t->request_seq = 1;
  t->count = static_cast<std::uint32_t>(points.size());
  t->accept_by_ns = (fake_now() + rc::milliseconds(100)).ns;
  t->end_limit_ns = (fake_now() + rc::milliseconds(5000)).ns;
  t->period_ns = kT.ns;
  std::copy(points.begin(), points.end(), t->points.begin());
  m.trajectory(*t);
  rig.wait_received(4);
  for (std::size_t k = 0; k < points.size() + 2; ++k) rig.update();
  EXPECT_EQ(rig.c().last_cycle().output_state, mi::OutputState::kFinalHold) << "INCONCLUSIVE";
  return points;
}

}  // namespace

TEST(PermitTrajectoryController, StalePositionIsNoGoalSample) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  const std::vector<mi::Point> points = run_to_final_hold(rig, m);
  ASSERT_EQ(rig.c().last_cycle().output_state, mi::OutputState::kFinalHold) << "INCONCLUSIVE";
  // The terminal transaction applied, the arm at the goal, one fresh sample.
  rig.h.set_state64("hal/applied_seq", rig.h.cmd64("setpoint", "seq"));
  rig.h.set_measured(points.back());
  std::uint64_t sampled = 1'000;
  rig.h.set_state64("hal/sampled_at_ns", ++sampled);
  ASSERT_FALSE(update_and_status(rig, m).goal_reached) << "INCONCLUSIVE";
  // wrist_1's position cannot be read from here on; the feedback keeps arriving.
  BusyHandle busy(rig.h.state.at("wrist_1_joint/position"));
  for (int k = 0; k < 8; ++k) {
    rig.h.set_state64("hal/sampled_at_ns", ++sampled);
    EXPECT_FALSE(update_and_status(rig, m).goal_reached)
        << "goal reached on a position not read for " << k + 1 << " samples";
  }
}

// A position read fails on the very update whose feedback first reports the terminal applied.
// The kept position is from before the terminal was applied, so that update counts no goal sample:
// the goal needs goal_samples (5) fresh samples after it.
TEST(PermitTrajectoryController, KeptPositionBeforeTerminalIsNoGoalSample) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  const std::vector<mi::Point> points = run_to_final_hold(rig, m);
  ASSERT_EQ(rig.c().last_cycle().output_state, mi::OutputState::kFinalHold) << "INCONCLUSIVE";
  // At the goal, sampled, but the terminal not yet applied: no sample counted.
  rig.h.set_state64("hal/applied_seq", 0);
  rig.h.set_measured(points.back());
  std::uint64_t sampled = 1'000;
  rig.h.set_state64("hal/sampled_at_ns", ++sampled);
  ASSERT_FALSE(update_and_status(rig, m).goal_reached) << "INCONCLUSIVE";
  {
    // The next feedback reports the terminal applied, and wrist_1's position cannot be read.
    BusyHandle busy(rig.h.state.at("wrist_1_joint/position"));
    rig.h.set_state64("hal/applied_seq", rig.h.cmd64("setpoint", "seq"));
    rig.h.set_state64("hal/sampled_at_ns", ++sampled);
    ASSERT_FALSE(update_and_status(rig, m).goal_reached);
  }
  for (int k = 1; k <= 4; ++k) {
    rig.h.set_state64("hal/sampled_at_ns", ++sampled);
    EXPECT_FALSE(update_and_status(rig, m).goal_reached)
        << "goal reached after " << k << " samples taken after the terminal was applied";
  }
  rig.h.set_state64("hal/sampled_at_ns", ++sampled);
  EXPECT_TRUE(update_and_status(rig, m).goal_reached) << "INCONCLUSIVE: the fifth sample";
}

// The hardware publishes a sample while one position handle is busy, so that position keeps the
// sample before; the handle is free again by the controller's update.
// That sample is no goal sample: here the busy joint has left the goal, and four samples at the
// goal came before it.
TEST(PermitTrajectoryController, PartlyPublishedSampleIsNoGoalSample) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  const std::vector<mi::Point> points = run_to_final_hold(rig, m);
  ASSERT_EQ(rig.c().last_cycle().output_state, mi::OutputState::kFinalHold) << "INCONCLUSIVE";
  const std::uint64_t terminal = rig.h.cmd64("setpoint", "seq");
  hc::Joints goal{};
  std::copy(points.back().begin(), points.back().end(), goal.begin());
  std::uint64_t sampled = 1'000;
  for (int k = 1; k <= 4; ++k) {
    rig.h.publish(goal, terminal, ++sampled);
    ASSERT_FALSE(update_and_status(rig, m).goal_reached) << "INCONCLUSIVE: sample " << k;
  }
  hc::Joints away = goal;
  away[3] += 0.1;
  {
    BusyHandle busy(rig.h.state.at("wrist_1_joint/position"));
    rig.h.publish(away, terminal, ++sampled);
  }
  const mi::Status s = update_and_status(rig, m);
  EXPECT_FALSE(s.goal_reached)
      << "goal reached on a sample whose wrist_1 position was never published";
  EXPECT_EQ(s.hal_sampled_ns, static_cast<std::int64_t>(sampled - 1))
      << "Status reports the time of a sample the controller did not take";
}

// A 64-bit value is taken from one sample only.
// Here hal/sampled_at_ns_lo cannot be read on the update whose sample crossed a low-word rollover;
// its old low half with the new high half would read about 4.29 s ahead.
TEST(PermitTrajectoryController, HalfReadSampleTimeIsNeverJoined) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  const std::vector<mi::Point> points = run_to_final_hold(rig, m);
  ASSERT_EQ(rig.c().last_cycle().output_state, mi::OutputState::kFinalHold) << "INCONCLUSIVE";
  const std::uint64_t terminal = rig.h.cmd64("setpoint", "seq");
  hc::Joints goal{};
  std::copy(points.back().begin(), points.back().end(), goal.begin());
  const std::uint64_t before = 0xFFFF'FFF0ULL;
  rig.h.publish(goal, terminal, before);
  ASSERT_FALSE(update_and_status(rig, m).goal_reached) << "INCONCLUSIVE";
  std::uint64_t sampled = 0x1'0000'0005ULL;
  rig.h.publish(goal, terminal, sampled);
  {
    BusyHandle busy(rig.h.state.at("hal/sampled_at_ns_lo"));
    const mi::Status s = update_and_status(rig, m);
    const auto got = static_cast<std::uint64_t>(s.hal_sampled_ns);
    EXPECT_TRUE(got == before || got == sampled)
        << "hal_sampled_ns " << got << " is neither sample's time";
  }
  // The goal needs goal_samples (5) samples; the first was before, three more do not reach it.
  for (int k = 1; k <= 3; ++k) {
    rig.h.publish(goal, terminal, ++sampled);
    ASSERT_FALSE(update_and_status(rig, m).goal_reached) << "sample " << k;
  }
  rig.h.publish(goal, terminal, ++sampled);
  EXPECT_TRUE(update_and_status(rig, m).goal_reached)
      << "four genuine samples after the half-read one did not reach the goal";
}

// The update that first sees the arm confirmation cannot read wrist_1's position.
// The hold is frozen to one whole sample, never to new positions with wrist_1's old one.
TEST(PermitTrajectoryController, ArmConfirmationFreezesNoMixedHold) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  rig.adopt(m);
  ASSERT_EQ(rig.c().last_cycle().output_state, mi::OutputState::kFollowing) << "INCONCLUSIVE";
  hc::Joints moved = kStart;
  for (double& q : moved) q += 0.05;
  rig.h.publish(moved, 0, 2'000);
  rig.h.set_state("hal/arm_state", kArmed);
  rig.h.set_state64("hal/armed_request_id", rig.h.cmd64("arm", "request_id"));
  const auto whole = [](const auto& got, const hc::Joints& want) {
    for (std::size_t j = 0; j < 6; ++j) {
      if (std::abs(got[j] - want[j]) > 1e-12) return false;
    }
    return true;
  };
  {
    BusyHandle busy(rig.h.state.at("wrist_1_joint/position"));
    rig.update();
    const tc::CycleRecord c = rig.c().last_cycle();
    EXPECT_TRUE(whole(c.positions, kStart) || whole(c.positions, moved))
        << "state " << static_cast<int>(c.output_state) << ", wrist_1 " << c.positions[3]
        << ", wrist_2 " << c.positions[4] << ": a mix of two samples";
  }
  rig.update();
  const tc::CycleRecord c = rig.c().last_cycle();
  EXPECT_EQ(c.output_state, mi::OutputState::kHolding);
  EXPECT_TRUE(whole(c.positions, moved)) << "wrist_1 " << c.positions[3];
}

TEST(PermitTrajectoryController, DisconnectClearsPermitAtNextUpdate) {
  ClockScope clock;
  Rig rig;
  rig.start();
  // A peer that connects and closes at once (Listener::open's probe): own, then a normal drop.
  {
    Manager probe(rig.ipc());
    ASSERT_TRUE(probe.connected());
  }
  ASSERT_TRUE(eventually([&] { return rig.c().link_epoch() == 2; })) << rig.c().link_epoch();
  Manager m(rig.ipc());
  ASSERT_TRUE(eventually([&] { return rig.c().link_epoch() == 3; }));
  rig.adopt(m);
  rig.update();
  const hc::CommandTransaction before = rig.h.transaction();
  ASSERT_EQ(before.permit.present, 1);
  ASSERT_NE(before.arm.request_id, 0U);
  m.close();
  ASSERT_TRUE(eventually([&] { return rig.c().link_epoch() == 4; })) << rig.c().link_epoch();
  rig.update();
  const hc::CommandTransaction after = rig.h.transaction();
  EXPECT_EQ(after.permit.present, 0) << "the permit outlived its link";
  EXPECT_EQ(after.permit.expires_ns, 0U);
  EXPECT_EQ(after.arm.request_id, 0U);
  EXPECT_EQ(after.setpoint.snapshot.position, before.setpoint.snapshot.position);
  EXPECT_EQ(after.setpoint.id, before.setpoint.id);
  EXPECT_GT(after.setpoint.snapshot.source_seq, before.setpoint.snapshot.source_seq);
  EXPECT_EQ(rig.h.digest(), hc::transaction_digest(after)) << "the revocation is not sealed";
  EXPECT_EQ(rig.c().last_cycle().epoch, 4U) << "the revocation cycle carries the new epoch";
  const std::vector<std::string> lines = rig.finish();
  std::vector<std::string> link;
  for (const std::string& l : lines) {
    if (kind(l) == "\"link\"") link.push_back(*field(l, "event") + *field(l, "reason"));
  }
  const std::vector<std::string> expected{"\"up\"\"none\"", "\"down\"\"peer_closed\"",
                                          "\"up\"\"none\"", "\"down\"\"peer_closed\""};
  EXPECT_EQ(link, expected);
}

TEST(PermitTrajectoryController, SecondConnectionRefusedOwnerKept) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager owner(rig.ipc());
  rig.adopt(owner);
  const std::uint64_t epoch = rig.c().link_epoch();
  // A second client, then a second listener's open on the live path, which finds the path's lock
  // held and never connects.
  Manager second(rig.ipc(), 200, 9);
  ASSERT_TRUE(second.connected());
  ASSERT_TRUE(eventually([&] { return second.closed(); })) << "the second client was kept";
  const mi::ListenResult probe = mi::Listener::open(rig.ipc());
  EXPECT_EQ(probe.error, mi::ListenError::kInUse);
  ASSERT_TRUE(std::filesystem::exists(rig.ipc())) << "the probe removed the live path";
  std::optional<mi::Status> last;
  ASSERT_TRUE(eventually([&] {
    rig.update();
    for (const Manager::Received& r : owner.statuses()) last = r.status;
    return last && last->refused_connections == 1;
  })) << "refused_connections "
      << (last ? last->refused_connections : 0);
  EXPECT_EQ(rig.c().link_epoch(), epoch) << "a refusal moved the owner's epoch";
  EXPECT_EQ(last->link_drops, 0U);
  EXPECT_EQ(last->adopted, kG1);
  EXPECT_FALSE(owner.closed());
  // The owner's link still works: a new permit is relayed.
  const std::int64_t expires = (fake_now() + rc::milliseconds(40)).ns;
  owner.permit(kG1, expires);
  rig.wait_received(4);
  rig.update();
  EXPECT_EQ(rig.h.cmd64("permit", "expires_ns"), static_cast<std::uint64_t>(expires));
  EXPECT_EQ(rig.h.cmd<std::uint8_t>("permit/present"), 1);
}

TEST(PermitTrajectoryController, RingOverflowDropsLink) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  m.hello();
  // The I/O thread may drop the link while later datagrams are still being sent.
  // So a send that comes after the ring could have filled may see the link closed.
  for (std::size_t k = 0; k < 20; ++k) {
    const mi::IoStatus s = m.try_send(mi::Permit{kG1, (fake_now() + rc::milliseconds(48)).ns});
    if (k < trajectory_core::kRxSlots) {
      ASSERT_EQ(s, mi::IoStatus::kOk) << "send " << k << " failed before the ring could fill";
    } else if (s == mi::IoStatus::kClosed) {
      break;
    } else {
      ASSERT_EQ(s, mi::IoStatus::kOk) << "send " << k;
    }
  }
  // No update drains the ring: the 17th datagram does not fit.
  ASSERT_TRUE(eventually([&] { return m.closed(); })) << "the link survived a full RX ring";
  EXPECT_EQ(rig.c().received(), trajectory_core::kRxSlots);
  EXPECT_EQ(rig.c().link_epoch(), 2U);
  rig.update();
  EXPECT_EQ(rig.h.cmd<std::uint8_t>("permit/present"), 0)
      << "a permit queued under the dropped link was relayed";
  EXPECT_EQ(rig.c().last_cycle().epoch, 2U);
  // The next manager learns of the drop.
  Manager next(rig.ipc(), 101);
  next.hello();
  std::optional<mi::Status> last;
  ASSERT_TRUE(eventually([&] {
    rig.update();
    for (const Manager::Received& r : next.statuses()) last = r.status;
    return last.has_value();
  }));
  EXPECT_EQ(last->link_drops, 1U);
  bool full = false;
  for (const std::string& l : rig.finish()) {
    full = full || (kind(l) == "\"link\"" && field(l, "reason") == "\"rx_ring_full\"");
  }
  EXPECT_TRUE(full) << "no link down with reason rx_ring_full";
}

TEST(PermitTrajectoryController, UpdateDoesNotBlockOnStalledIoThread) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  rig.adopt(m);
  HookScope hook;
  ASSERT_TRUE(eventually([] { return g_held.load() == 1; })) << "INCONCLUSIVE: never stalled";
  const auto begin = std::chrono::steady_clock::now();
  for (int k = 0; k < 1000; ++k) rig.update();
  const auto took = std::chrono::steady_clock::now() - begin;
  EXPECT_LT(took, std::chrono::seconds(5))
      << std::chrono::duration_cast<Ms>(took).count() << " ms for 1000 updates";
  EXPECT_EQ(g_held.load(), 1) << "INCONCLUSIVE: the thread was released early";
  EXPECT_EQ(rig.c().last_cycle().ordinal, 1001U);
  hook.release();
}

TEST(PermitTrajectoryController, DeactivateClearsPresent) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  rig.adopt(m);
  rig.update();
  const hc::CommandTransaction before = rig.h.transaction();
  ASSERT_EQ(before.permit.present, 1);
  rig.deactivate();
  const hc::CommandTransaction after = rig.h.transaction();
  EXPECT_EQ(after.permit.present, 0);
  EXPECT_EQ(after.arm.request_id, 0U);
  EXPECT_EQ(after.setpoint.snapshot.position, before.setpoint.snapshot.position);
  EXPECT_EQ(after.setpoint.snapshot.source_seq, before.setpoint.snapshot.source_seq);
  EXPECT_NE(rig.h.digest(), 0U);
  EXPECT_EQ(rig.h.digest(), hc::transaction_digest(after)) << "the deactivation is not sealed";
}

TEST(PermitTrajectoryController, EvaluationBaselineAfterDelayedActivation) {
  ClockScope clock;
  Rig rig;
  rig.hal_evals = false;
  // The hardware has written 500 times before this controller is activated.
  rig.h.set_eval(500, 0, static_cast<std::uint64_t>(fake_now().ns), 2);
  rig.start();
  rig.update();
  EXPECT_TRUE(rig.c().last_cycle().hal_eval_ok) << "the first valid record is the baseline";
  EXPECT_EQ(rig.c().last_cycle().hal_eval_ordinal, 500U);
  for (std::uint64_t o = 501; o < 510; ++o) {
    rig.h.set_eval(o, 0, static_cast<std::uint64_t>(fake_now().ns), 2);
    rig.update();
    EXPECT_TRUE(rig.c().last_cycle().hal_eval_ok) << o;
    EXPECT_EQ(rig.c().last_cycle().hal_eval_ordinal, o);
  }
}

TEST(PermitTrajectoryController, FrozenCheckedRecordFlagged) {
  ClockScope clock;
  Rig rig;
  rig.hal_evals = false;
  rig.h.set_eval(7, 0, 1, 2);
  rig.start();
  rig.update();
  rig.h.set_eval(8, 0, 2, 2);
  rig.update();
  ASSERT_TRUE(rig.c().last_cycle().hal_eval_ok) << "INCONCLUSIVE: no baseline";
  // The hardware did not write: the same sealed record is read again.
  rig.update();
  EXPECT_FALSE(rig.c().last_cycle().hal_eval_ok) << "a frozen record was accepted";
  EXPECT_EQ(rig.c().last_cycle().hal_eval_ordinal, 8U);
  // A record whose seal does not match.
  rig.h.set_eval(9, 0, 3, 2);
  rig.h.set_state("hal/eval_digest", std::uint32_t{12345});
  rig.update();
  EXPECT_FALSE(rig.c().last_cycle().hal_eval_ok) << "an unsealed record was accepted";
  // The next one in order is accepted again.
  rig.h.set_eval(9, 0, 3, 2);
  rig.update();
  EXPECT_TRUE(rig.c().last_cycle().hal_eval_ok);
  EXPECT_EQ(rig.c().last_cycle().hal_eval_ordinal, 9U);
}

TEST(PermitTrajectoryController, ForwardedRequestIdIncreasesAcrossReload) {
  ClockScope clock;
  std::uint64_t last = 0;
  {
    Rig a;
    a.start();
    Manager m(a.ipc());
    a.adopt(m);
    // Two more arms at the same instant: max(now, last + 1).
    for (std::uint64_t r = 2; r <= 3; ++r) {
      m.arm(kG1, r, (fake_now() + rc::milliseconds(1000)).ns);
      a.wait_received(2 + r);
      a.update(rc::Duration{0});
      const std::uint64_t f = a.h.cmd64("arm", "request_id");
      EXPECT_GT(f, last);
      last = f;
    }
    EXPECT_EQ(last, static_cast<std::uint64_t>(fake_now().ns) + 2);
  }
  // A new controller instance (a reload) one millisecond later.
  Rig b;
  b.start();
  Manager m(b.ipc());
  b.adopt(m);
  const std::uint64_t f = b.h.cmd64("arm", "request_id");
  EXPECT_GT(f, last) << "a reloaded controller reused a forwarded request id";
  // The same instance after cleanup and configure again.
  b.deactivate();
  ASSERT_EQ(b.c().get_node()->cleanup().id(), LState::PRIMARY_STATE_UNCONFIGURED);
  b.start();
  Manager m2(b.ipc(), 101);
  b.adopt(m2);
  EXPECT_GT(b.h.cmd64("arm", "request_id"), f);
}

TEST(PermitTrajectoryController, StatusReachesManager) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc(), 300, 11);
  rig.adopt(m);
  std::vector<Manager::Received> got;
  ASSERT_TRUE(eventually([&] {
    for (const Manager::Received& r : m.statuses()) got.push_back(r);
    if (got.size() >= 3) return true;
    rig.update();
    return false;
  }));
  for (std::size_t k = 0; k < got.size(); ++k) {
    EXPECT_EQ(got[k].header.kind, mi::Kind::kStatus);
    EXPECT_EQ(got[k].header.manager, 300U);
    EXPECT_EQ(got[k].header.link_session, 11U);
    EXPECT_EQ(got[k].header.msg_seq, k + 1) << "Status msg_seq counts from 1";
  }
  const mi::Status& s = got.back().status;
  EXPECT_EQ(s.adopted, authority(300, 1, 1));
  EXPECT_EQ(s.manager_request_id, 1U);
  EXPECT_EQ(s.forwarded_request_id, rig.h.cmd64("arm", "request_id"));
  EXPECT_EQ(s.output_state, mi::OutputState::kFollowing);
  EXPECT_EQ(s.measured, kStart);
  EXPECT_GT(s.controller_ns, 0);
  EXPECT_EQ(s.torn_writes, 0U);
  EXPECT_EQ(s.link_drops, 0U);
  EXPECT_EQ(s.hal_eval_gaps, 0U);
  // Never more often than every 5 ms of the controller's clock.
  for (std::size_t k = 1; k < got.size(); ++k) {
    EXPECT_GE(got[k].header.sent_ns - got[k - 1].header.sent_ns, 5'000'000U);
  }
}

TEST(PermitTrajectoryController, TraceRecordsEveryUpdate) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  rig.adopt(m);
  // The HAL reports the forwarded arm complete: the hold freezes.
  rig.h.set_state("hal/arm_state", kArmed);
  rig.h.set_state64("hal/armed_request_id", rig.h.cmd64("arm", "request_id"));
  rig.update();
  rig.update();
  ASSERT_EQ(rig.c().last_cycle().output_state, mi::OutputState::kHolding);
  // One admitted trajectory and one rejected (wrong period).
  auto t = std::make_unique<mi::Trajectory>();
  const std::vector<mi::Point> points = plan_move(kStart, 0, 0.01, 0.4, 2.0);
  t->id = kG1;
  t->trajectory_id = 1;
  t->request_seq = 1;
  t->count = static_cast<std::uint32_t>(points.size());
  t->accept_by_ns = (fake_now() + rc::milliseconds(100)).ns;
  t->end_limit_ns = (fake_now() + rc::milliseconds(2000)).ns;
  t->period_ns = kT.ns;
  std::copy(points.begin(), points.end(), t->points.begin());
  m.trajectory(*t);
  t->trajectory_id = 2;
  t->request_seq = 2;
  t->period_ns = 2 * kT.ns;
  m.trajectory(*t);
  rig.wait_received(5);
  const std::size_t updates = 30;
  for (std::size_t k = 0; k < updates - 3; ++k) {
    m.permit(kG1, (fake_now() + rc::milliseconds(48)).ns);
    rig.wait_received(6 + k);
    rig.update();
  }
  const std::vector<std::string> lines = rig.finish();
  if (const char* out = std::getenv("PTC_TRACE_SAMPLE_OUT")) {
    std::filesystem::copy_file(rig.trace_path(), out,
                               std::filesystem::copy_options::overwrite_existing);
  }
  ASSERT_FALSE(lines.empty());
  std::vector<std::uint64_t> ordinals;
  std::map<std::string, int> kinds;
  for (const std::string& l : lines) {
    ++kinds[kind(l)];
    if (kind(l) == "\"cycle\"") ordinals.push_back(unum(l, "ordinal"));
  }
  std::vector<std::uint64_t> expected(updates);
  for (std::size_t k = 0; k < updates; ++k) expected[k] = k + 1;
  EXPECT_EQ(ordinals, expected) << "every update traced once, in order";
  EXPECT_EQ(kind(lines.back()), "\"exit\"") << lines.back();
  EXPECT_EQ(unum(lines.back(), "trace_overflow"), 0U);
  EXPECT_EQ(kinds["\"lifecycle\""], 2) << "activate and deactivate";
  EXPECT_EQ(kinds["\"hold_freeze\""], 1);
  EXPECT_EQ(kinds["\"admit\""], 1);
  EXPECT_EQ(kinds["\"reject\""], 1);
  EXPECT_EQ(kinds["\"link\""], 2) << "up, and down (shutdown) before exit";
  EXPECT_EQ(kinds["\"exit\""], 1);
}

namespace {

// I1: a new owner accepted, and its Hello queued, between update()'s epoch read and its drain.
ptc::PermitTrajectoryController* g_racing = nullptr;
std::string g_racing_path;
std::unique_ptr<Manager> g_late_owner;
void connect_during_update() {
  if (g_racing == nullptr) return;
  ptc::PermitTrajectoryController* c = g_racing;
  g_racing = nullptr;
  g_late_owner = std::make_unique<Manager>(g_racing_path, 400, 5);
  g_late_owner->hello();
  // The Hello is in the ring, tagged with the new epoch, before this update drains it.
  ASSERT_TRUE(eventually([&] { return c->received() == 1; }))
      << "INCONCLUSIVE: the Hello was not queued in time";
}

// M1: the I/O thread held between a dropped link's line and its epoch change.
std::atomic<bool> g_drop_hold{false};
std::atomic<bool> g_drop_held{false};
void hold_drop() {
  g_drop_held.store(true);
  while (g_drop_hold.load()) std::this_thread::sleep_for(Ms(1));
}

// R5-L1 (a): the owner queues a permit, then drops, between update()'s epoch read and its drain.
ptc::PermitTrajectoryController* g_dropping = nullptr;
Manager* g_dropping_owner = nullptr;
void drop_owner_during_update() {
  if (g_dropping == nullptr) return;
  ptc::PermitTrajectoryController* c = g_dropping;
  g_dropping = nullptr;
  const std::uint64_t epoch = c->link_epoch();
  const std::uint64_t received = c->received();
  g_dropping_owner->permit(kG1, (fake_now() + rc::milliseconds(48)).ns);
  ASSERT_TRUE(eventually([&] { return c->received() == received + 1; }))
      << "INCONCLUSIVE: the permit was not queued in time";
  g_dropping_owner->close();
  ASSERT_TRUE(eventually([&] { return c->link_epoch() == epoch + 1; }))
      << "INCONCLUSIVE: the drop did not advance the epoch in time";
}

// R5-L1 (b): a manager connects, queues Hello, Arm and Permit under epoch 1, and drops (epoch 2),
// all between update()'s read of epoch 0 and its drain.
std::string g_brief_path;
ptc::PermitTrajectoryController* g_brief = nullptr;
void brief_owner_during_update() {
  if (g_brief == nullptr) return;
  ptc::PermitTrajectoryController* c = g_brief;
  g_brief = nullptr;
  Manager m(g_brief_path, 400, 5);
  m.hello();
  m.arm(authority(400, 1, 1), 1, (fake_now() + rc::milliseconds(1000)).ns);
  m.permit(authority(400, 1, 1), (fake_now() + rc::milliseconds(48)).ns);
  ASSERT_TRUE(eventually([&] { return c->received() == 3; }))
      << "INCONCLUSIVE: the records were not queued in time";
  m.close();
  ASSERT_TRUE(eventually([&] { return c->link_epoch() == 2; }))
      << "INCONCLUSIVE: the drop did not advance the epoch in time";
}

}  // namespace

TEST(PermitTrajectoryController, HelloQueuedBetweenEpochReadAndDrainIsKept) {
  ClockScope clock;
  Rig rig;
  rig.start();
  rig.update();
  ASSERT_EQ(rig.c().link_epoch(), 0U);
  g_racing_path = rig.ipc();
  g_racing = &rig.c();
  ptc::testing::set_update_hook(&connect_during_update);
  rig.update();
  ptc::testing::set_update_hook(nullptr);
  ASSERT_NE(g_late_owner, nullptr) << "INCONCLUSIVE: the hook did not run";
  EXPECT_EQ(rig.c().last_cycle().epoch, 1U) << "the update did not move to the new owner's epoch";
  // The Hello was taken: the owner's Arm and Permit are adopted and relayed.
  g_late_owner->arm(authority(400, 1, 1), 1, (fake_now() + rc::milliseconds(1000)).ns);
  g_late_owner->permit(authority(400, 1, 1), (fake_now() + rc::milliseconds(48)).ns);
  rig.wait_received(3);
  rig.update();
  EXPECT_EQ(rig.h.cmd<std::uint8_t>("permit/present"), 1)
      << "the new owner's Hello was discarded and the link wedged";
  EXPECT_NE(rig.h.cmd64("arm", "request_id"), 0U);
  g_late_owner.reset();
}

// R5-L1: the owner dropped while update() drains its records loses its authority in that update.
// No transaction of the update carries its arm, permit or trajectory, and the cycle is the
// revocation cycle of the new epoch.
TEST(PermitTrajectoryController, OwnerDroppedBeforeTheDrainIsRevokedInThatUpdate) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  rig.adopt(m);
  ASSERT_EQ(rig.c().link_epoch(), 1U) << "INCONCLUSIVE";
  const hc::CommandTransaction before = rig.h.transaction();
  g_dropping = &rig.c();
  g_dropping_owner = &m;
  ptc::testing::set_update_hook(&drop_owner_during_update);
  rig.update();
  ptc::testing::set_update_hook(nullptr);
  ASSERT_EQ(g_dropping, nullptr) << "INCONCLUSIVE: the hook did not run";
  const hc::CommandTransaction after = rig.h.transaction();
  EXPECT_EQ(after.permit.present, 0) << "the dropped owner's permit was relayed";
  EXPECT_EQ(after.permit.expires_ns, 0U);
  EXPECT_EQ(after.arm.request_id, 0U) << "the dropped owner's arm was forwarded";
  EXPECT_EQ(after.setpoint.snapshot.position, before.setpoint.snapshot.position);
  EXPECT_GT(after.setpoint.snapshot.source_seq, before.setpoint.snapshot.source_seq);
  EXPECT_EQ(rig.h.digest(), hc::transaction_digest(after)) << "the revocation is not sealed";
  EXPECT_EQ(rig.c().last_cycle().epoch, 2U) << "the revocation cycle carries the new epoch";
}

TEST(PermitTrajectoryController, OwnerConnectedAndDroppedBeforeTheDrainIsNeverAdopted) {
  ClockScope clock;
  Rig rig;
  rig.start();
  ASSERT_EQ(rig.c().link_epoch(), 0U) << "INCONCLUSIVE";
  g_brief_path = rig.ipc();
  g_brief = &rig.c();
  ptc::testing::set_update_hook(&brief_owner_during_update);
  rig.update();
  ptc::testing::set_update_hook(nullptr);
  ASSERT_EQ(g_brief, nullptr) << "INCONCLUSIVE: the hook did not run";
  EXPECT_EQ(rig.h.cmd<std::uint8_t>("permit/present"), 0)
      << "the dropped owner's permit was relayed";
  EXPECT_EQ(rig.h.cmd64("arm", "request_id"), 0U) << "the dropped owner's arm was forwarded";
  EXPECT_EQ(rig.c().last_cycle().epoch, 2U);
  // The next owner is adopted as usual.
  Manager next(rig.ipc(), 401, 6);
  ASSERT_TRUE(eventually([&] { return rig.c().link_epoch() == 3; })) << "INCONCLUSIVE";
  rig.adopt(next, 3);
  EXPECT_NE(rig.h.cmd64("arm", "request_id"), 0U);
}

// FR-M1 (kept behaviour): a Hello, Arm and Permit the owner sent while the controller was inactive
// are taken by the first update after activation.
// The permit is relayed unchanged: its expiry is the manager's, never moved, so it bounds its use.
TEST(PermitTrajectoryController, MessagesQueuedBeforeActivationAreTakenAfterIt) {
  ClockScope clock;
  Rig rig;
  ASSERT_TRUE(rig.configure()) << rig.c().last_error();
  rig.claim();
  Manager m(rig.ipc());
  ASSERT_TRUE(m.connected());
  m.hello();
  m.arm(kG1, 1, (fake_now() + rc::milliseconds(1000)).ns);
  const std::int64_t expires = (fake_now() + rc::milliseconds(48)).ns;
  m.permit(kG1, expires);
  rig.wait_received(3);
  advance(rc::milliseconds(20));
  ASSERT_TRUE(rig.activate()) << rig.c().last_error();
  rig.update();
  EXPECT_EQ(rig.h.cmd<std::uint8_t>("permit/present"), 1) << "the queued permit was not relayed";
  EXPECT_EQ(rig.h.cmd_id("permit"), kG1);
  EXPECT_EQ(rig.h.cmd64("permit", "expires_ns"), static_cast<std::uint64_t>(expires))
      << "the queued permit was not relayed unchanged";
  EXPECT_NE(rig.h.cmd64("arm", "request_id"), 0U) << "the queued arm was not forwarded";
  // Past its expiry the permit is still the manager's value: never extended by the controller.
  while (fake_now().ns <= expires) {
    rig.update();
    EXPECT_EQ(rig.h.cmd64("permit", "expires_ns"), static_cast<std::uint64_t>(expires));
  }
  EXPECT_LT(rig.h.cmd64("permit", "expires_ns"), static_cast<std::uint64_t>(fake_now().ns));
}

TEST(PermitTrajectoryController, ActivateRefusedAfterFailedCleanup) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  rig.adopt(m);
  rig.deactivate();
  HookScope hook;
  ASSERT_TRUE(eventually([] { return g_held.load() == 1; })) << "INCONCLUSIVE: never stalled";
  ASSERT_EQ(rig.c().get_node()->cleanup().id(), LState::PRIMARY_STATE_INACTIVE)
      << "INCONCLUSIVE: cleanup succeeded with a stalled thread";
  rig.claim();
  EXPECT_FALSE(rig.activate()) << "activated over an I/O thread that is ending";
  EXPECT_NE(rig.c().last_error().find("ending"), std::string::npos) << rig.c().last_error();
  rig.c().release_interfaces();
  hook.release();
  EXPECT_EQ(rig.c().get_node()->cleanup().id(), LState::PRIMARY_STATE_UNCONFIGURED);
}

TEST(PermitTrajectoryController, CleanupDropsTheLinkBeforeExit) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  rig.adopt(m);
  const std::vector<std::string> lines = rig.finish();
  EXPECT_TRUE(eventually([&] { return m.closed(); })) << "the owner's socket stayed open";
  ASSERT_GE(lines.size(), 2U);
  const std::string& down = lines[lines.size() - 2];
  EXPECT_EQ(kind(down), "\"link\"") << down;
  EXPECT_EQ(field(down, "event"), "\"down\"") << down;
  EXPECT_EQ(field(down, "reason"), "\"shutdown\"") << down;
  EXPECT_EQ(unum(down, "old_epoch"), 1U);
  EXPECT_EQ(unum(down, "new_epoch"), 2U);
  EXPECT_EQ(kind(lines.back()), "\"exit\"");
}

// A record produced once the I/O thread is ending is not pushed where nobody writes it.
// It is refused and counted.
TEST(PermitTrajectoryController, ATraceRecordAfterTheThreadEndsIsRefusedAndCounted) {
  ClockScope clock;
  Rig rig;
  rig.start();
  ASSERT_EQ(rig.c().trace_refused(), 0U) << "INCONCLUSIVE: refused before the test";
  {
    // The held thread cannot end within the join, so shutdown fails with the thread stopping.
    HookScope hold;
    ASSERT_TRUE(eventually([] { return g_held.load() == 1; })) << "INCONCLUSIVE: thread not held";
    std::ignore = rig.c().get_node()->shutdown();
    rig.update();
    EXPECT_GT(rig.c().trace_refused(), 0U) << "a record after the thread stopped was not refused";
  }
}

TEST(PermitTrajectoryController, LinkDownPrecedesRevocationCycle) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  rig.adopt(m);
  g_drop_held.store(false);
  g_drop_hold.store(true);
  ptc::testing::set_drop_hook(&hold_drop);
  m.close();
  ASSERT_TRUE(eventually([] { return g_drop_held.load(); })) << "INCONCLUSIVE: no drop";
  // While the I/O thread is held between the line and the epoch change, an update runs.
  rig.update();
  g_drop_hold.store(false);
  ptc::testing::set_drop_hook(nullptr);
  ASSERT_TRUE(eventually([&] { return rig.c().link_epoch() == 2; }));
  rig.update();
  const std::vector<std::string> lines = rig.finish();
  std::optional<std::size_t> down;
  std::optional<std::size_t> revocation;
  for (std::size_t k = 0; k < lines.size(); ++k) {
    if (!down && kind(lines[k]) == "\"link\"" && field(lines[k], "event") == "\"down\"") down = k;
    if (!revocation && kind(lines[k]) == "\"cycle\"" && unum(lines[k], "epoch") == 2) {
      revocation = k;
    }
  }
  ASSERT_TRUE(down && revocation) << "INCONCLUSIVE";
  EXPECT_LT(*down, *revocation) << "the revocation cycle was written before its link down line";
}

// A status the control thread wrote under the dropped owner is never sent to the next one.
// It sits in the slot when the link drops, and the next owner says Hello before any update.
TEST(PermitTrajectoryController, StatusOfTheDroppedOwnerNeverReachesTheNext) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager first(rig.ipc());
  rig.adopt(first);
  {
    HookScope hook;
    ASSERT_TRUE(eventually([] { return g_held.load() == 1; })) << "INCONCLUSIVE: never stalled";
    rig.update();  // the slot now holds a status of the first owner
    first.close();
    hook.release();
  }
  ASSERT_TRUE(eventually([&] { return rig.c().link_epoch() == 2; })) << "INCONCLUSIVE: no drop";
  Manager next(rig.ipc(), 101);
  next.hello();
  rig.wait_received(4);
  std::vector<Manager::Received> got;
  std::ignore = eventually(
      [&] {
        for (const Manager::Received& r : next.statuses()) got.push_back(r);
        return !got.empty();
      },
      Ms(200));
  for (const Manager::Received& r : got) {
    EXPECT_NE(r.status.adopted, kG1) << "the next owner got the dropped owner's status";
  }
}

TEST(PermitTrajectoryController, ShutdownFromActiveClearsPresent) {
  ClockScope clock;
  Rig rig;
  rig.start();
  Manager m(rig.ipc());
  rig.adopt(m);
  rig.update();
  const hc::CommandTransaction before = rig.h.transaction();
  ASSERT_EQ(before.permit.present, 1);
  ASSERT_EQ(rig.c().get_node()->shutdown().id(), LState::PRIMARY_STATE_FINALIZED);
  const hc::CommandTransaction after = rig.h.transaction();
  EXPECT_EQ(after.permit.present, 0) << "shutdown from Active left the permit present";
  EXPECT_EQ(after.arm.request_id, 0U);
  EXPECT_EQ(after.setpoint.snapshot.position, before.setpoint.snapshot.position);
  EXPECT_EQ(rig.h.digest(), hc::transaction_digest(after)) << "the shutdown write is not sealed";
}

TEST(PermitTrajectoryController, TraceWriteFailuresCounted) {
  ClockScope clock;
  Rig rig([](std::vector<rclcpp::Parameter>& p) {
    for (rclcpp::Parameter& x : p) {
      if (x.get_name() == "trace_path") x = rclcpp::Parameter("trace_path", "/dev/full");
    }
  });
  rig.start();
  EXPECT_TRUE(eventually([&] {
    rig.update();
    return rig.c().trace_write_failures() > 0;
  })) << "lines written to a full device were not counted";
}

TEST(PermitTrajectoryController, ManagerInstanceRemembersAcrossReconfigure) {
  ClockScope clock;
  Rig rig;
  rig.start();
  {
    Manager first(rig.ipc(), 300, 1);
    rig.adopt(first);
  }
  rig.deactivate();
  ASSERT_EQ(rig.c().get_node()->cleanup().id(), LState::PRIMARY_STATE_UNCONFIGURED);
  rig.start();
  // The same instance on a new configure is a replay (D7): the link is refused.
  Manager replay(rig.ipc(), 300, 2);
  replay.hello();
  replay.arm(kG1, 1, (fake_now() + rc::milliseconds(1000)).ns);
  replay.permit(kG1, (fake_now() + rc::milliseconds(48)).ns);
  rig.wait_received(3);
  rig.update();
  EXPECT_EQ(rig.h.cmd<std::uint8_t>("permit/present"), 0) << "a replayed instance was adopted";
  EXPECT_TRUE(eventually([&] {
    rig.update();
    return replay.closed();
  })) << "the replayed instance's link was not dropped";
  // A higher instance is accepted.
  Manager next(rig.ipc(), 301, 3);
  rig.adopt(next, 3);
  EXPECT_NE(rig.h.cmd64("arm", "request_id"), 0U);
}
