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
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "arm_hw/arm_system.hpp"
#include "controller_manager/controller_manager.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "hal_contract/records.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "permit_trajectory_controller/controller.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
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

class CmRig {
 public:
  CmRig() {
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    // The hardware is configured and activated in real time (its lifecycle ops are awaited).
    auto rm = std::make_unique<hi::ResourceManager>(
        urdf(dir_.file("hal.jsonl")), std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME),
        rclcpp::get_logger("resource_manager"), true, 100);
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
    const auto results = controller_->get_node()->set_parameters(
        {rclcpp::Parameter("joints",
                           std::vector<std::string>(kJointNames.begin(), kJointNames.end())),
         rclcpp::Parameter("ipc_path", dir_.file("ipc.sock")),
         rclcpp::Parameter("trace_path", dir_.file("controller.jsonl")),
         rclcpp::Parameter("v_max", 1.0), rclcpp::Parameter("a_max", 10.0),
         rclcpp::Parameter("continuity_tol", 1e-3), rclcpp::Parameter("goal_tol", 0.01),
         rclcpp::Parameter("position_min", std::vector<double>(6, -kPositionLimit)),
         rclcpp::Parameter("position_max", std::vector<double>(6, kPositionLimit))});
    for (const auto& r : results) {
      if (!r.successful) throw std::runtime_error("parameter: " + r.reason);
    }
    if (cm_->configure_controller(kName) != controller_interface::return_type::OK) {
      throw std::runtime_error("configure failed: " + controller_->last_error());
    }
    switch_to(true);
  }
  ~CmRig() {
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

  // One read/update/write cycle `step` after the previous one.
  void cycle(rc::Duration step = kT) {
    advance(step);
    const rclcpp::Time t(g_now.load(), RCL_STEADY_TIME);
    const rclcpp::Duration period = rclcpp::Duration::from_nanoseconds(step.ns);
    cm_->read(t, period);
    std::ignore = cm_->update(t, period);
    cm_->write(t, period);
    if (controller_->get_lifecycle_state().id() ==
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE &&
        controller_->last_cycle().ordinal != (cycles.empty() ? 0 : cycles.back().ordinal)) {
      cycles.push_back(controller_->last_cycle());
    }
  }

  // switch_controller blocks until the control loop runs the switch: it is called on another
  // thread while this one keeps cycling.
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

  std::vector<tc::CycleRecord> cycles;
  mi::Point target{};
  std::string hal_note;

 private:
  inline static int counter_ = 0;
  TempDir dir_;
  std::shared_ptr<rclcpp::Executor> executor_;
  std::shared_ptr<controller_manager::ControllerManager> cm_;
  std::shared_ptr<ptc::PermitTrajectoryController> controller_;
  std::uint64_t sent_{0};
  bool finished_{false};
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
