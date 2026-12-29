// SPDX-License-Identifier: Apache-2.0
// The controller in an in-process controller_manager::ControllerManager with arm_hw/DirectArmHw
// (test/arm_direct.urdf, a HAL trace), one fake clock for both, read/update/write every 10 ms of
// that clock, switch_controller on another thread, and a manager on the IPC link played by the
// test.
// Evidence: each update's cycle record, taken from the controller after the update, and the HAL
// trace the hardware wrote.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "arm_hw/arm_system.hpp"
#include "controller_manager/controller_manager.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "hal_contract/records.hpp"
#include "hal_contract/transaction.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "hardware_interface/types/hardware_component_params.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "permit_trajectory_controller/controller.hpp"
#include "permit_trajectory_controller/io_thread.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "test_support.hpp"

namespace {

using namespace ptc_test;  // NOLINT(google-build-using-namespace)
namespace ptc = permit_trajectory_controller;
namespace tc = trajectory_core;
namespace hi = hardware_interface;
using Verdict = hc::HalVerdict;
using Switch = controller_manager_msgs::srv::SwitchController;

const hc::AuthorityId kG1 = authority(500, 1, 1);
constexpr std::uint8_t kSend = static_cast<std::uint8_t>(Verdict::kSend);
constexpr std::uint8_t kDuplicate = static_cast<std::uint8_t>(Verdict::kDuplicate);
constexpr char kName[] = "permit_trajectory_controller";

// One HAL trace eval record.
struct Eval {
  std::uint64_t ordinal{0};
  std::uint64_t seq{0};
  std::int64_t ns{0};
  std::uint8_t verdict{0};
};

// What a test drives on either rig: cycles every 10 ms of the fake clock, the manager's permits,
// and each update's cycle record.
class LoopRig {
 public:
  virtual ~LoopRig() = default;
  LoopRig() = default;
  LoopRig(const LoopRig&) = delete;
  LoopRig& operator=(const LoopRig&) = delete;

  // One read/update/write cycle `step` after the previous one.
  void cycle(rc::Duration step = kT) {
    advance(step);
    run(rclcpp::Time(g_now.load(), RCL_STEADY_TIME), rclcpp::Duration::from_nanoseconds(step.ns));
    record();
  }

  // Sends a permit for 48 ms, waits until the controller has queued it, then one cycle.
  void renewed_cycle(Manager& m, const hc::AuthorityId& id, rc::Duration step = kT) {
    m.permit(id, (fake_now() + step + rc::milliseconds(48)).ns);
    wait_queued(++sent_);
    cycle(step);
  }
  void wait_queued(std::uint64_t n) {
    ASSERT_TRUE(eventually([&] { return controller_->received() >= n; }))
        << "the I/O thread queued " << controller_->received() << " of " << n;
  }
  void count_sent(std::uint64_t n) { sent_ += n; }

  // Hello and Arm kG1, then permits every cycle until the hold is sent (kSend evaluated).
  void arm_and_hold(Manager& m) {
    m.hello();
    m.arm(kG1, 1, (fake_now() + rc::milliseconds(1000)).ns);
    count_sent(2);
    for (int k = 0; k < 300; ++k) {
      renewed_cycle(m, kG1);
      const tc::CycleRecord& c = cycles.back();
      if (c.output_state == mi::OutputState::kHolding && c.hal_eval_ok && c.hal_verdict == kSend) {
        return;
      }
    }
    FAIL() << "INCONCLUSIVE: the hold was never sent";
  }

  // An admitted move of joint 0 by `distance` from the current output.
  void send_move(Manager& m, double distance, std::uint64_t id) {
    auto t = std::make_unique<mi::Trajectory>();
    mi::Point start{};
    std::copy(cycles.back().positions.begin(), cycles.back().positions.end(), start.begin());
    const std::vector<mi::Point> points = plan_move(start, 0, distance, 0.4, 2.0);
    t->id = kG1;
    t->trajectory_id = id;
    t->request_seq = id;
    t->count = static_cast<std::uint32_t>(points.size());
    t->accept_by_ns = (fake_now() + rc::milliseconds(100)).ns;
    t->end_limit_ns = (fake_now() + rc::Duration{kT.ns * static_cast<std::int64_t>(points.size())} +
                       rc::milliseconds(1000))
                          .ns;
    t->period_ns = kT.ns;
    std::copy(points.begin(), points.end(), t->points.begin());
    target = points.back();
    m.trajectory(*t);
    count_sent(1);
  }

  double joint0() const { return static_cast<double>(cycles.back().measured_urad[0]) * 1e-6; }

  std::vector<tc::CycleRecord> cycles;
  mi::Point target{};

 protected:
  // The hardware's read, the controller's update and the hardware's write at `t`.
  virtual void run(const rclcpp::Time& t, const rclcpp::Duration& period) = 0;
  // Keeps the cycle record of an update the active controller ran.
  void record() {
    if (controller_->get_lifecycle_state().id() ==
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE &&
        controller_->last_cycle().ordinal != (cycles.empty() ? 0 : cycles.back().ordinal)) {
      cycles.push_back(controller_->last_cycle());
    }
  }
  static std::vector<rclcpp::Parameter> parameters(const TempDir& dir) {
    return {rclcpp::Parameter("joints",
                              std::vector<std::string>(kJointNames.begin(), kJointNames.end())),
            rclcpp::Parameter("ipc_path", dir.file("ipc.sock")),
            rclcpp::Parameter("trace_path", dir.file("controller.jsonl")),
            rclcpp::Parameter("v_max", 1.0),
            rclcpp::Parameter("a_max", 10.0),
            rclcpp::Parameter("continuity_tol", 1e-3),
            rclcpp::Parameter("goal_tol", 0.01),
            rclcpp::Parameter("position_min", std::vector<double>(6, -kPositionLimit)),
            rclcpp::Parameter("position_max", std::vector<double>(6, kPositionLimit))};
  }

  std::shared_ptr<ptc::PermitTrajectoryController> controller_;
  std::uint64_t sent_{0};
};

class CmRig : public LoopRig {
 public:
  CmRig() {
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    // The hardware is configured and activated in real time (its lifecycle ops are awaited).
    auto rm = std::make_unique<hi::ResourceManager>(
        urdf(dir_.file("hal.jsonl")), std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME),
        rclcpp::get_logger("resource_manager"), true, 100);
    rm_ = rm.get();
    cm_ = std::make_shared<controller_manager::ControllerManager>(
        std::move(rm), executor_, "cm" + std::to_string(counter_++));
    // From here one fake clock drives both plugins.
    g_now.store(rc::SystemMonotonicClock{}.now().ns);
    arm_hw::testing::set_clock(&fake_now);
    ptc::testing::set_clock(&fake_now);
    controller_ = std::make_shared<ptc::PermitTrajectoryController>();
    if (!cm_->add_controller(controller_, kName,
                             "permit_trajectory_controller/PermitTrajectoryController")) {
      throw std::runtime_error("add_controller failed");
    }
    const auto results = controller_->get_node()->set_parameters(parameters(dir_));
    for (const auto& r : results) {
      if (!r.successful) throw std::runtime_error("parameter: " + r.reason);
    }
    if (cm_->configure_controller(kName) != controller_interface::return_type::OK) {
      throw std::runtime_error("configure failed: " + controller_->last_error());
    }
    switch_to(true);
  }
  ~CmRig() override {
    try {
      if (!finished_) std::ignore = finish();
    } catch (const std::exception& e) {
      ADD_FAILURE() << "teardown: " << e.what();
    }
    arm_hw::testing::set_clock(nullptr);
    ptc::testing::set_clock(nullptr);
  }
  CmRig(const CmRig&) = delete;
  CmRig& operator=(const CmRig&) = delete;

  std::string ipc() const { return dir_.file("ipc.sock"); }

  // switch_controller blocks until the control loop runs the switch: it is called on another thread
  // while this one keeps cycling.
  void switch_to(bool active) {
    const std::vector<std::string> on{kName};
    const std::vector<std::string> none{};
    auto done = std::async(std::launch::async, [&] {
      return cm_->switch_controller(active ? on : none, active ? none : on, Switch::Request::STRICT,
                                    true, rclcpp::Duration::from_seconds(5.0));
    });
    while (done.wait_for(Ms(1)) != std::future_status::ready) cycle();
    if (done.get() != controller_interface::return_type::OK) {
      throw std::runtime_error("switch_controller failed");
    }
  }

  // Deactivates, cleans up and destroys the manager (the HAL trace is then complete) and returns
  // the HAL trace's evals of the last activation.
  std::vector<Eval> finish() {
    finished_ = true;
    switch_to(false);
    std::ignore = cm_->cleanup_controller(kName);
    const auto note = [&](const char* when) {
      const std::vector<std::string> lines = read_lines(dir_.file("hal.jsonl"));
      hal_note += std::string(when) + ": exists " +
                  std::to_string(std::filesystem::exists(dir_.file("hal.jsonl"))) + ", " +
                  std::to_string(lines.size()) + " lines, first '" +
                  (lines.empty() ? std::string() : lines.front().substr(0, 60)) + "', last '" +
                  (lines.empty() ? std::string() : lines.back().substr(0, 60)) + "'; ";
    };
    note("before reset");
    controller_.reset();
    cm_.reset();
    note("after reset");
    std::vector<Eval> evals;
    for (const std::string& l : read_lines(dir_.file("hal.jsonl"))) {
      if (kind(l) == "\"activate\"") evals.clear();
      if (kind(l) != "\"eval\"") continue;
      evals.push_back(Eval{unum(l, "ordinal"), unum(l, "seq"), num(l, "ns"),
                           static_cast<std::uint8_t>(unum(l, "verdict"))});
    }
    return evals;
  }

  std::string hal_note;

  // Moves the hardware component "arm" to the lifecycle state `id`, as the controller manager's
  // set_hardware_component_state service does (ResourceManager::set_component_state), with no
  // controller switch.
  // The hardware awaits its lifecycle op on the fake clock, so this thread keeps cycling meanwhile.
  bool set_hardware(std::uint8_t id, const char* label) {
    auto done = std::async(std::launch::async, [&] {
      rclcpp_lifecycle::State target(id, label);
      return rm_->set_component_state("arm", target);
    });
    while (done.wait_for(Ms(1)) != std::future_status::ready) cycle();
    return done.get() == hi::return_type::OK;
  }
  bool controller_active() const {
    return controller_->get_lifecycle_state().id() ==
           lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  }

 protected:
  void run(const rclcpp::Time& t, const rclcpp::Duration& period) override {
    cm_->read(t, period);
    std::ignore = cm_->update(t, period);
    cm_->write(t, period);
  }

 private:
  inline static int counter_ = 0;
  TempDir dir_;
  std::shared_ptr<rclcpp::Executor> executor_;
  std::shared_ptr<controller_manager::ControllerManager> cm_;
  hi::ResourceManager* rm_{nullptr};  // owned by cm_
  bool finished_{false};
};

// The controller and arm_hw/DirectArmHw (test/arm_direct.urdf) over the handles the hardware
// exports, with no controller manager in between, so a test can hold one of those handles busy
// while the hardware publishes.
class HwRig : public LoopRig {
 public:
  HwRig() {
    hi::HardwareComponentParams p;
    p.hardware_info = hi::parse_control_resources_from_urdf(urdf(dir_.file("hal.jsonl"))).at(0);
    p.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
    p.logger = rclcpp::get_logger("hw_rig");
    hw_ = std::make_unique<arm_hw::DirectArmHw>();
    if (hw_->init(p) != hi::CallbackReturn::SUCCESS) throw std::runtime_error("hardware init");
    for (const auto& s : hw_->on_export_state_interfaces()) state_[s->get_name()] = s;
    for (const auto& c : hw_->on_export_command_interfaces()) command_[c->get_name()] = c;
    // The hardware is configured and activated in real time (its lifecycle ops are awaited).
    const rclcpp_lifecycle::State any;
    if (hw_->on_configure(any) != hi::CallbackReturn::SUCCESS ||
        hw_->on_activate(any) != hi::CallbackReturn::SUCCESS) {
      throw std::runtime_error("hardware start: " + hw_->last_error());
    }
    g_now.store(rc::SystemMonotonicClock{}.now().ns);
    arm_hw::testing::set_clock(&fake_now);
    ptc::testing::set_clock(&fake_now);
    controller_ = std::make_shared<ptc::PermitTrajectoryController>();
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = std::string(kName) + "_hw" + std::to_string(counter_++);
    params.update_rate = 100;
    params.controller_manager_update_rate = 100;
    params.node_options = rclcpp::NodeOptions().parameter_overrides(parameters(dir_));
    if (controller_->init(params) != controller_interface::return_type::OK ||
        controller_->configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
      throw std::runtime_error("controller configure: " + controller_->last_error());
    }
    std::vector<hi::LoanedCommandInterface> cmd;
    std::vector<hi::LoanedStateInterface> st;
    for (const std::string& n : controller_->command_interface_configuration().names) {
      cmd.emplace_back(command_.at(n), nullptr);
    }
    for (const std::string& n : controller_->state_interface_configuration().names) {
      st.emplace_back(state_.at(n), nullptr);
    }
    controller_->assign_interfaces(std::move(cmd), std::move(st));
    // The first read publishes a sample before the controller starts from it.
    cycle();
    if (controller_->get_node()->activate().id() !=
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      throw std::runtime_error("controller activate: " + controller_->last_error());
    }
  }
  ~HwRig() override {
    const rclcpp_lifecycle::State any;
    std::ignore = controller_->get_node()->deactivate();
    controller_->release_interfaces();
    std::ignore = controller_->get_node()->cleanup();
    // The hardware awaits its deactivation on a clock that moves.
    arm_hw::testing::set_clock(nullptr);
    ptc::testing::set_clock(nullptr);
    std::ignore = hw_->on_deactivate(any);
    std::ignore = hw_->on_cleanup(any);
  }
  HwRig(const HwRig&) = delete;
  HwRig& operator=(const HwRig&) = delete;

  std::string ipc() const { return dir_.file("ipc.sock"); }
  // While this is set, the named state handle is held busy for the hardware's read only.
  std::string busy_during_read;
  // Whether hal/feedback_digest sealed the sample the state handles held after the last read.
  bool sealed_after_read{false};

 protected:
  void run(const rclcpp::Time& t, const rclcpp::Duration& period) override {
    if (busy_during_read.empty()) {
      std::ignore = hw_->read(t, period);
    } else {
      BusyHandle busy(state_.at(busy_during_read));
      std::ignore = hw_->read(t, period);
    }
    sealed_after_read = sample_sealed();
    if (controller_->get_lifecycle_state().id() ==
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      std::ignore = controller_->update(t, period);
    }
    std::ignore = hw_->write(t, period);
  }

 private:
  std::uint32_t hal32(const std::string& name) const {
    std::uint32_t v = 0;
    if (!state_.at("hal/" + name)->get_value(v, true)) throw std::runtime_error("read hal/" + name);
    return v;
  }
  std::uint64_t hal_wide(const std::string& field) const {
    return arm_hw::join(arm_hw::Halves{hal32(field + "_lo"), hal32(field + "_hi")});
  }
  bool sample_sealed() const {
    hal_contract::FeedbackSample f{};
    for (std::size_t i = 0; i < f.position.size(); ++i) {
      const std::string name = std::string(kJointNames.at(i)) + "/position";
      if (!state_.at(name)->get_value(f.position.at(i), true)) {
        throw std::runtime_error("read " + name);
      }
    }
    std::uint8_t arm_state = 0;
    if (!state_.at("hal/arm_state")->get_value(arm_state, true)) {
      throw std::runtime_error("read hal/arm_state");
    }
    f.arm_state = arm_state;
    f.armed_request_id = hal_wide("armed_request_id");
    f.applied_seq = hal_wide("applied_seq");
    f.sampled_at_ns = hal_wide("sampled_at_ns");
    return hal_contract::feedback_digest(f) == hal32("feedback_digest");
  }

  inline static int counter_ = 0;
  TempDir dir_;
  std::unique_ptr<arm_hw::DirectArmHw> hw_;
  std::map<std::string, hi::StateInterface::ConstSharedPtr> state_;
  std::map<std::string, hi::CommandInterface::SharedPtr> command_;
};

// The first `n` cycles (those before the switch that ended the run).
std::vector<tc::CycleRecord> first(std::vector<tc::CycleRecord> cycles, std::size_t n) {
  cycles.resize(std::min(n, cycles.size()));
  return cycles;
}

// R5-6: one HAL evaluation per controller update, and each cycle's hal_eval_* is exactly the HAL
// trace's record of that ordinal; the transaction written in update k is the one evaluated in
// k's write (its record is read in update k + 1).
void expect_one_eval_per_cycle(const std::vector<tc::CycleRecord>& cycles,
                               const std::vector<Eval>& evals) {
  ASSERT_GE(cycles.size(), 2U);
  std::map<std::uint64_t, Eval> by_ordinal;
  for (const Eval& e : evals) by_ordinal[e.ordinal] = e;
  for (std::size_t k = 1; k < cycles.size(); ++k) {
    const tc::CycleRecord& c = cycles[k];
    const tc::CycleRecord& wrote = cycles[k - 1];
    ASSERT_TRUE(c.hal_eval_ok) << "cycle " << c.ordinal << ": hal_eval_ok false after the baseline";
    EXPECT_EQ(c.hal_eval_ordinal, cycles[k - 1].hal_eval_ordinal + 1) << "cycle " << c.ordinal;
    EXPECT_EQ(c.hal_eval_seq, wrote.seq) << "cycle " << c.ordinal;
    // One clock: the HAL evaluated at the instant the controller updated.
    EXPECT_EQ(static_cast<std::int64_t>(c.hal_eval_ns), wrote.t_ns) << "cycle " << c.ordinal;
    const auto e = by_ordinal.find(c.hal_eval_ordinal);
    ASSERT_NE(e, by_ordinal.end())
        << "no HAL eval with ordinal " << c.hal_eval_ordinal << " (cycle " << c.ordinal << "); the"
        << " HAL trace has " << evals.size() << " evals"
        << (evals.empty() ? std::string()
                          : ", ordinals " + std::to_string(evals.front().ordinal) + ".." +
                                std::to_string(evals.back().ordinal));
    EXPECT_EQ(e->second.seq, c.hal_eval_seq);
    EXPECT_EQ(e->second.ns, static_cast<std::int64_t>(c.hal_eval_ns));
    EXPECT_EQ(e->second.verdict, c.hal_verdict);
  }
}

// From the first kSend on: every evaluated transaction is kSend, or kDuplicate when its update
// was suppressed.
// Returns the suppressed updates seen.
int expect_only_send_or_suppressed_duplicate(const std::vector<tc::CycleRecord>& cycles,
                                             std::size_t until) {
  bool sent = false;
  int duplicates = 0;
  for (std::size_t k = 1; k < until; ++k) {
    const tc::CycleRecord& c = cycles[k];
    sent = sent || c.hal_verdict == kSend;
    if (!sent) continue;
    if (c.hal_verdict == kDuplicate && cycles[k - 1].suppressed) {
      ++duplicates;
      continue;
    }
    EXPECT_EQ(c.hal_verdict, kSend)
        << "cycle " << c.ordinal << ": " << hc::to_string(static_cast<Verdict>(c.hal_verdict))
        << " (suppressed " << cycles[k - 1].suppressed << ")";
  }
  EXPECT_TRUE(sent) << "INCONCLUSIVE: nothing was sent";
  return duplicates;
}

}  // namespace

TEST(ControllerWithDirectArmHw, ArmPermitTrajectoryMoves) {
  CmRig rig;
  Manager m(rig.ipc(), 500, 3);
  ASSERT_TRUE(m.connected());
  rig.arm_and_hold(m);
  const double start = rig.joint0();
  rig.send_move(m, 0.3, 1);
  bool reached = false;
  for (int k = 0; k < 400 && !reached; ++k) {
    rig.renewed_cycle(m, kG1);
    reached = rig.cycles.back().output_state == mi::OutputState::kFinalHold &&
              std::abs(rig.joint0() - rig.target[0]) <= 0.01;
  }
  ASSERT_TRUE(reached) << "joint 0 at " << rig.joint0() << ", target " << rig.target[0];
  for (int k = 0; k < 10; ++k) rig.renewed_cycle(m, kG1);
  EXPECT_NEAR(rig.joint0() - start, 0.3, 0.01);
  const std::size_t until = rig.cycles.size();
  const std::vector<Eval> evals = rig.finish();
  expect_one_eval_per_cycle(first(rig.cycles, until), evals);
  expect_only_send_or_suppressed_duplicate(rig.cycles, until);
  if (::testing::Test::HasFailure()) ADD_FAILURE() << rig.hal_note;
}

TEST(ControllerWithDirectArmHw, PermitExpiryStopsMotion) {
  CmRig rig;
  Manager m(rig.ipc(), 500, 3);
  rig.arm_and_hold(m);
  rig.send_move(m, 0.3, 1);
  for (int k = 0; k < 30; ++k) rig.renewed_cycle(m, kG1);
  ASSERT_EQ(rig.cycles.back().output_state, mi::OutputState::kExecuting)
      << "INCONCLUSIVE: not moving when the permits stop";
  const std::int64_t expiry = rig.cycles.back().permit_expires_ns;
  // No more permits.
  for (int k = 0; k < 60; ++k) rig.cycle();
  const std::size_t until = rig.cycles.size();
  const double a = rig.joint0();
  for (int k = 0; k < 20; ++k) rig.cycle();
  EXPECT_NEAR(rig.joint0(), a, 1e-6) << "the joint still moves long after the permit expired";
  std::vector<tc::CycleRecord> cycles = rig.cycles;
  const std::vector<Eval> evals = rig.finish();
  // Every evaluation at or after the expiry refuses: kPermitExpired or kExpiresBeforeApplication,
  // or kInhibited once the drives' own expiry stop has latched the inhibit (C17).
  // DirectBackend latches it at the device-side expiry, before the next 10 ms write, so on this
  // grid the first refusal is already kInhibited (measured 2026-12-07: kSend at -8 ms, kInhibited
  // from +2 ms on).
  int refusals = 0;
  std::string around;
  for (const Eval& e : evals) {
    if (e.ns >= expiry - 60'000'000 && around.size() < 400) {
      around += std::to_string((e.ns - expiry) / 1'000'000) +
                "ms:" + hc::to_string(static_cast<Verdict>(e.verdict)) + " ";
    }
    if (e.ns < expiry) continue;
    const auto v = static_cast<Verdict>(e.verdict);
    EXPECT_TRUE(v == Verdict::kPermitExpired || v == Verdict::kExpiresBeforeApplication ||
                v == Verdict::kInhibited)
        << "evaluated " << (e.ns - expiry) << " ns after the expiry: " << hc::to_string(v);
    ++refusals;
  }
  EXPECT_GT(refusals, 0) << "nothing evaluated after the expiry; " << around;
  cycles.resize(until);
  expect_one_eval_per_cycle(cycles, evals);
}

TEST(ControllerWithDirectArmHw, GenerationMismatchRefusedAtHal) {
  CmRig rig;
  Manager m(rig.ipc(), 500, 3);
  rig.arm_and_hold(m);
  for (int k = 0; k < 5; ++k) rig.renewed_cycle(m, kG1);
  ASSERT_EQ(rig.cycles.back().hal_verdict, kSend) << "INCONCLUSIVE";
  const double held = rig.joint0();
  // A permit for a generation that was never armed, relayed unchanged.
  const hc::AuthorityId foreign = authority(500, 1, 2);
  const std::size_t from = rig.cycles.size();
  for (int k = 0; k < 20; ++k) rig.renewed_cycle(m, foreign);
  const std::vector<tc::CycleRecord> cycles = rig.cycles;
  // Status counts every refusal of a transaction that relayed the foreign permit, and no send.
  std::uint64_t refused = 0;
  for (std::size_t k = from + 1; k < cycles.size(); ++k) {
    if (cycles[k].hal_eval_ok &&
        static_cast<Verdict>(cycles[k].hal_verdict) == Verdict::kIdentityMismatch) {
      ++refused;
    }
  }
  mi::Status newest{};
  // The I/O thread sends at most one status per kStatusPeriod of the fake clock, which the last
  // cycle may have used up; past it, the newest status is sent whatever the thread's timing.
  advance(ptc::kStatusPeriod);
  EXPECT_TRUE(eventually([&] {
    for (const auto& r : m.statuses()) newest = r.status;
    return newest.hal_refusals_foreign == refused;
  })) << "hal_refusals_foreign "
      << newest.hal_refusals_foreign << ", refusals " << refused;
  EXPECT_GT(refused, 0U);
  EXPECT_EQ(newest.hal_sends_after_foreign, 0U);
  std::ignore = rig.finish();
  EXPECT_EQ(cycles[from].permit_generation, 2U) << "the foreign permit was not relayed unchanged";
  EXPECT_EQ(cycles[from].generation, 1U);
  // Its verdict is read in the next update: the HAL compares the permit with the adopted identity
  // before its guard, so a foreign generation is kIdentityMismatch (D20 generation_block).
  for (std::size_t k = from + 1; k < cycles.size(); ++k) {
    const auto v = static_cast<Verdict>(cycles[k].hal_verdict);
    EXPECT_TRUE(v == Verdict::kIdentityMismatch || v == Verdict::kInhibited)
        << "cycle " << cycles[k].ordinal << ": " << hc::to_string(v);
  }
  EXPECT_EQ(static_cast<Verdict>(cycles[from + 1].hal_verdict), Verdict::kIdentityMismatch);
  EXPECT_NEAR(static_cast<double>(cycles.back().measured_urad[0]) * 1e-6, held, 1e-3);
}

TEST(ControllerWithDirectArmHw, LateUpdateDoesNotTripGuard) {
  CmRig rig;
  Manager m(rig.ipc(), 500, 3);
  rig.arm_and_hold(m);
  rig.send_move(m, 0.3, 1);
  // Late (16, 20 ms) and early (3, 4 ms) updates among on-time ones.
  const std::vector<std::int64_t> pattern{10, 16, 4, 10, 20, 3, 10, 10, 6, 14};
  bool reached = false;
  int late = 0;
  for (std::size_t k = 0; k < 600 && !reached; ++k) {
    const std::int64_t ms = pattern[k % pattern.size()];
    late += ms >= 15 ? 1 : 0;
    rig.renewed_cycle(m, kG1, rc::milliseconds(ms));
    reached = rig.cycles.back().output_state == mi::OutputState::kFinalHold &&
              std::abs(rig.joint0() - rig.target[0]) <= 0.01;
  }
  ASSERT_TRUE(reached) << "joint 0 at " << rig.joint0() << ", target " << rig.target[0];
  const std::size_t until = rig.cycles.size();
  const std::vector<Eval> evals = rig.finish();
  const std::vector<tc::CycleRecord> cycles = first(rig.cycles, until);
  const int duplicates = expect_only_send_or_suppressed_duplicate(cycles, until);
  EXPECT_GT(duplicates, 0) << "INCONCLUSIVE: no early update was suppressed";
  EXPECT_GT(late, 10) << "INCONCLUSIVE: too few late updates";
  for (const Eval& e : evals) {
    const auto v = static_cast<Verdict>(e.verdict);
    EXPECT_NE(v, Verdict::kVelocityLimit) << e.ordinal;
    EXPECT_NE(v, Verdict::kAccelerationLimit) << e.ordinal;
    EXPECT_NE(v, Verdict::kDuplicateMismatch) << e.ordinal;
  }
  expect_one_eval_per_cycle(cycles, evals);
}

// The hardware publishes a sample while joint 0's position handle is busy, so that position keeps
// the sample before; the handle is free again by the controller's update.
// The controller takes no part of that sample: a newer sample time never comes with joint 0's
// position of the sample before while joint 0 moves.
TEST(ControllerWithDirectArmHw, PartlyPublishedSampleIsNotTaken) {
  HwRig rig;
  Manager m(rig.ipc(), 500, 3);
  ASSERT_TRUE(m.connected());
  rig.arm_and_hold(m);
  rig.send_move(m, 0.3, 1);
  bool moving = false;
  for (int k = 0; k < 100 && !moving; ++k) {
    rig.renewed_cycle(m, kG1);
    const std::size_t n = rig.cycles.size();
    moving =
        n >= 2 && rig.cycles[n - 1].output_state == mi::OutputState::kExecuting &&
        std::abs(rig.cycles[n - 1].measured_urad[0] - rig.cycles[n - 2].measured_urad[0]) > 100;
  }
  ASSERT_TRUE(moving) << "INCONCLUSIVE: joint 0 never moved";
  const tc::CycleRecord before = rig.cycles.back();
  rig.busy_during_read = std::string(kJointNames[0]) + "/position";
  rig.renewed_cycle(m, kG1);
  rig.busy_during_read.clear();
  ASSERT_FALSE(rig.sealed_after_read)
      << "INCONCLUSIVE: the read with joint 0's position held busy left a sealed sample";
  const tc::CycleRecord after = rig.cycles.back();
  if (after.hal_sampled_ns != before.hal_sampled_ns) {
    EXPECT_NE(after.measured_urad[0], before.measured_urad[0])
        << "sample at " << after.hal_sampled_ns
        << " taken with joint 0's position of the sample at " << before.hal_sampled_ns;
  } else {
    EXPECT_EQ(after.measured_urad, before.measured_urad) << "the kept sample changed";
  }
  // The next sample, published whole, is taken.
  rig.renewed_cycle(m, kG1);
  EXPECT_TRUE(rig.sealed_after_read) << "a read with no handle held left an unsealed sample";
  EXPECT_GT(rig.cycles.back().hal_sampled_ns, after.hal_sampled_ns);
  EXPECT_NE(rig.cycles.back().measured_urad[0], before.measured_urad[0]);
}

// A command interface write fails mid-cruise on an interface that already holds its value
// (arm/manager_lo), so DirectArmHw reads the whole transaction and its HAL sends it.
// That point counts as applied by the HAL's evaluation record: it is not written again under a new
// seq, which the HAL's acceleration guard would refuse at 0.4 rad/s, and the move completes.
TEST(ControllerWithDirectArmHw, AppliedTornWriteKeepsTrajectory) {
  CmRig rig;
  Manager m(rig.ipc(), 500, 3);
  ASSERT_TRUE(m.connected());
  rig.arm_and_hold(m);
  rig.send_move(m, 0.3, 1);
  // plan_move reaches 0.4 rad/s after 0.2 s.
  for (int k = 0; k < 30; ++k) rig.renewed_cycle(m, kG1);
  ASSERT_EQ(rig.cycles.back().output_state, mi::OutputState::kExecuting)
      << "INCONCLUSIVE: not cruising";
  ptc::testing::fail_next_set("arm/manager_lo");
  const std::size_t torn_at = rig.cycles.size();
  bool reached = false;
  for (int k = 0; k < 400 && !reached; ++k) {
    rig.renewed_cycle(m, kG1);
    reached = rig.cycles.back().output_state == mi::OutputState::kFinalHold &&
              std::abs(rig.joint0() - rig.target[0]) <= 0.01;
  }
  ptc::testing::fail_next_set("");
  ASSERT_TRUE(rig.cycles[torn_at].torn) << "INCONCLUSIVE: no torn write";
  EXPECT_TRUE(reached) << "joint 0 at " << rig.joint0() << ", target " << rig.target[0];
  const std::size_t until = rig.cycles.size();
  const std::int64_t torn_ns = rig.cycles[torn_at].t_ns;
  const std::int64_t end_ns = rig.cycles[until - 1].t_ns;
  const std::vector<Eval> evals = rig.finish();
  int after = 0;
  for (const Eval& e : evals) {
    if (e.ns < torn_ns || e.ns > end_ns) continue;
    ++after;
    const auto v = static_cast<Verdict>(e.verdict);
    EXPECT_TRUE(v == Verdict::kSend || v == Verdict::kDuplicate)
        << "eval " << e.ordinal << ", " << (e.ns - torn_ns) / 1'000'000
        << " ms after the torn write: " << hc::to_string(v);
  }
  EXPECT_GT(after, 10) << "INCONCLUSIVE";
  expect_only_send_or_suppressed_duplicate(first(rig.cycles, until), until);
  expect_one_eval_per_cycle(first(rig.cycles, until), evals);
}

// ros2_control 4.48.1 lets a hardware component be deactivated and activated again while a
// controller that claims its interfaces stays active: set_hardware_component_state calls
// ResourceManager::set_component_state and switches no controller.
// The HAL restarts its evaluation ordinals at the new activation, so the controller must take that
// activation's records at once; otherwise no point is confirmed until the old ordinal is passed.
TEST(ControllerWithDirectArmHw, HardwareReactivationKeepsEvaluationsFlowing) {
  using lifecycle_msgs::msg::State;
  CmRig rig;
  Manager m(rig.ipc(), 500, 3);
  ASSERT_TRUE(m.connected());
  rig.arm_and_hold(m);
  for (int k = 0; k < 100; ++k) rig.renewed_cycle(m, kG1);
  const std::uint64_t before = rig.cycles.back().hal_eval_ordinal;
  ASSERT_GT(before, 100U) << "INCONCLUSIVE";
  ASSERT_TRUE(rig.set_hardware(State::PRIMARY_STATE_INACTIVE, "inactive"));
  for (int k = 0; k < 3; ++k) rig.renewed_cycle(m, kG1);
  ASSERT_TRUE(rig.set_hardware(State::PRIMARY_STATE_ACTIVE, "active"));
  ASSERT_TRUE(rig.controller_active()) << "INCONCLUSIVE: the controller was deactivated";
  const std::size_t reactivated = rig.cycles.size();
  // The first update reads the activation's own record (ordinal 0, evaluated at time 0), which
  // evaluates no write; from the next one every update takes the evaluation of the write before.
  rig.renewed_cycle(m, kG1);
  for (int k = 1; k < 4; ++k) {
    rig.renewed_cycle(m, kG1);
    const tc::CycleRecord& c = rig.cycles.back();
    EXPECT_TRUE(c.hal_eval_ok) << "cycle " << k << " after the reactivation: last ordinal "
                               << c.hal_eval_ordinal << ", before " << before;
  }
  EXPECT_LT(rig.cycles.back().hal_eval_ordinal, before)
      << "the records of the new activation were not taken";
  // The new activation starts disarmed (kNotArmed): the manager arms again, and the new hold is
  // sent within a few updates.
  m.arm(kG1, 2, (fake_now() + rc::milliseconds(1000)).ns);
  rig.count_sent(1);
  bool held = false;
  for (int k = 0; k < 20 && !held; ++k) {
    rig.renewed_cycle(m, kG1);
    const tc::CycleRecord& c = rig.cycles.back();
    held = c.output_state == mi::OutputState::kHolding && c.hal_eval_ok && c.hal_verdict == kSend;
  }
  ASSERT_TRUE(held) << "the hold of the new Arm was not sent";
  rig.send_move(m, 0.05, 1);
  bool reached = false;
  for (int k = 0; k < 200 && !reached; ++k) {
    rig.renewed_cycle(m, kG1);
    reached = rig.cycles.back().output_state == mi::OutputState::kFinalHold &&
              std::abs(rig.joint0() - rig.target[0]) <= 0.01;
  }
  std::string verdicts;
  for (std::size_t k = reactivated; k < rig.cycles.size() && k < reactivated + 40; ++k) {
    const tc::CycleRecord& c = rig.cycles[k];
    verdicts += std::to_string(static_cast<int>(c.output_state)) + ":" +
                (c.hal_eval_ok ? hc::to_string(static_cast<Verdict>(c.hal_verdict)) : "-") + " ";
  }
  EXPECT_TRUE(reached) << "state " << static_cast<int>(rig.cycles.back().output_state)
                       << ", joint 0 at " << rig.joint0() << ", target " << rig.target[0]
                       << "; state:verdict after the reactivation: " << verdicts;
}

// #45: robot_bringup/config/bpath_controllers.yaml as the controller manager's only parameter
// file, the controller loaded by name as `ros2 control load_controller` does (no type given).
// The controller manager looks the type up in its own parameters, and the controller's node takes
// its parameters from the same file.
TEST(BpathControllersYaml, ControllerLoadsByNameFromTheFileAlone) {
  TempDir dir;
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto rm = std::make_unique<hi::ResourceManager>(
      urdf(dir.file("hal.jsonl")), std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME),
      rclcpp::get_logger("resource_manager"), false, 100);
  rclcpp::NodeOptions options = controller_manager::get_cm_node_options();
  options.arguments({"--ros-args", "--params-file", PTC_BPATH_CONTROLLERS_YAML});
  auto cm = std::make_shared<controller_manager::ControllerManager>(
      std::move(rm), executor, "controller_manager", "", options);
  const auto controller = cm->load_controller(kName);
  ASSERT_NE(controller, nullptr) << "not loaded by name from " << PTC_BPATH_CONTROLLERS_YAML;
  std::string type;
  ASSERT_TRUE(cm->get_parameter(std::string(kName) + ".type", type));
  EXPECT_EQ(type, "permit_trajectory_controller/PermitTrajectoryController");
  const auto node = controller->get_node();
  EXPECT_EQ(node->get_parameter("joints").as_string_array(),
            std::vector<std::string>(kJointNames.begin(), kJointNames.end()));
  EXPECT_EQ(node->get_parameter("v_max").as_double(), 1.0);
  EXPECT_EQ(node->get_parameter("position_max").as_double_array(),
            std::vector<double>(6, kPositionLimit));
  EXPECT_EQ(cm->unload_controller(kName), controller_interface::return_type::OK);
}
