// SPDX-License-Identifier: Apache-2.0
// The arm_hw plugins as components (C12, C13): each test parses the test URDF (fixture.hpp) into a
// HardwareInfo, exports the handles, sets command handles and calls the lifecycle callbacks and
// read()/write() directly (no controller), or goes through hardware_interface::ResourceManager
// where ros2_control's own sequencing matters (on_error from read()).
// CanopenArmHw runs its real worker thread over the wall-clock in-memory drive bus
// (drive_bus_transport.hpp).
#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <shared_mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "arm_hw/arm_system.hpp"
#include "arm_hw/hal_trace.hpp"
#include "arm_hw/interfaces.hpp"
#include "direct_backend/direct_backend.hpp"
#include "drive_bus_transport.hpp"
#include "fixture.hpp"
#include "hal_contract/faults.hpp"
#include "hal_contract/hal.hpp"
#include "hal_contract/records.hpp"
#include "hal_contract/transaction.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rcutils/logging.h"
#include "runtime_core/time.hpp"

namespace {

namespace ah = arm_hw;
namespace at = arm_hw::test;
namespace hc = hal_contract;
namespace hi = hardware_interface;
namespace rc = runtime_core;
using CallbackReturn = hi::CallbackReturn;
using Ms = std::chrono::milliseconds;

constexpr Ms kWatchdog{5000};

// ---- the log, as ros2_control's logger writes it ----

std::mutex g_log_mu;
std::string g_log;
rcutils_logging_output_handler_t g_default_handler = nullptr;

void capture(const rcutils_log_location_t* location, int severity, const char* name,
             rcutils_time_point_value_t timestamp, const char* format, va_list* args) {
  va_list copy;
  va_copy(copy, *args);
  char buf[2048];
  std::vsnprintf(buf, sizeof buf, format, copy);
  va_end(copy);
  {
    std::lock_guard<std::mutex> lock(g_log_mu);
    g_log += buf;
    g_log += '\n';
  }
  if (g_default_handler != nullptr)
    g_default_handler(location, severity, name, timestamp, format, args);
}

std::string take_log() {
  std::lock_guard<std::mutex> lock(g_log_mu);
  std::string out;
  out.swap(g_log);
  return out;
}

class LogCapture {
 public:
  LogCapture() {
    g_default_handler = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(capture);
    take_log();
  }
  ~LogCapture() { rcutils_logging_set_output_handler(g_default_handler); }
  LogCapture(const LogCapture&) = delete;
  LogCapture& operator=(const LogCapture&) = delete;
};

// ---- the transport hook of CanopenArmHw ----

std::shared_ptr<at::DriveBusSim> g_sim;

std::unique_ptr<canopen_backend::Transport> sim_transport(const std::string& /*iface*/,
                                                          std::string* error) {
  if (!g_sim) {
    *error = "test: no drive bus";
    return nullptr;
  }
  return std::make_unique<at::DriveBusTransport>(g_sim);
}

class SimBus {
 public:
  SimBus() {
    g_sim = std::make_shared<at::DriveBusSim>();
    // Past the drives' boot quarantine (100 ms), as a bench looks before a test.
    std::this_thread::sleep_for(Ms(200));
    ah::testing::set_transport_factory(&sim_transport);
  }
  ~SimBus() {
    g_sim->unhold();
    ah::testing::set_transport_factory(nullptr);
    g_sim.reset();
  }
  SimBus(const SimBus&) = delete;
  SimBus& operator=(const SimBus&) = delete;
  at::DriveBusSim& operator*() { return *g_sim; }
  at::DriveBusSim* operator->() { return g_sim.get(); }
};

rc::MonoTime mono_now() { return rc::SystemMonotonicClock{}.now(); }
std::uint64_t ns(rc::MonoTime t) { return static_cast<std::uint64_t>(t.ns); }

// ---- one component, driven directly ----

class Component {
 public:
  explicit Component(std::unique_ptr<ah::ArmSystem> sys, const at::UrdfOptions& o = {})
      : sys_(std::move(sys)) {
    init_result_ = sys_->init(at::component_params(o));
    if (init_result_ != CallbackReturn::SUCCESS) return;
    for (const auto& s : sys_->on_export_state_interfaces()) states_[s->get_name()] = s;
    for (const auto& c : sys_->on_export_command_interfaces()) commands_[c->get_name()] = c;
  }

  CallbackReturn init_result() const { return init_result_; }
  ah::ArmSystem& operator*() { return *sys_; }
  ah::ArmSystem* operator->() { return sys_.get(); }
  std::unique_ptr<ah::ArmSystem>& owner() { return sys_; }

  CallbackReturn configure() { return sys_->on_configure(state()); }
  CallbackReturn activate() { return sys_->on_activate(state()); }
  CallbackReturn deactivate() { return sys_->on_deactivate(state()); }
  CallbackReturn cleanup() { return sys_->on_cleanup(state()); }
  CallbackReturn error() { return sys_->on_error(state()); }
  hi::return_type read() { return sys_->read(rclcpp::Time(), rclcpp::Duration(0, 0)); }
  // Seals the command handles as the controller does last in its update, then write().
  hi::return_type write() {
    seal();
    return write_unsealed();
  }
  hi::return_type write_unsealed() { return sys_->write(rclcpp::Time(), rclcpp::Duration(0, 0)); }
  void seal() { at::seal(commands_); }
  std::uint32_t digest() {
    std::uint32_t v = 0;
    EXPECT_TRUE(cmd("seal", "digest")->get_value(v, true));
    return v;
  }
  void set_half(std::string_view gpio, std::string_view name, std::uint32_t v) {
    ASSERT_TRUE(cmd(gpio, name)->set_value(v, true));
  }

  void set_wide(std::string_view gpio, std::string_view field, std::uint64_t v) {
    const ah::Halves h = ah::split(v);
    ASSERT_TRUE(cmd(gpio, std::string(field) + "_lo")->set_value(h.lo, true));
    ASSERT_TRUE(cmd(gpio, std::string(field) + "_hi")->set_value(h.hi, true));
  }
  std::uint64_t cmd_wide(std::string_view gpio, std::string_view field) {
    ah::Halves h;
    EXPECT_TRUE(cmd(gpio, std::string(field) + "_lo")->get_value(h.lo, true));
    EXPECT_TRUE(cmd(gpio, std::string(field) + "_hi")->get_value(h.hi, true));
    return ah::join(h);
  }
  void set_present(std::uint8_t v) { ASSERT_TRUE(cmd("permit", "present")->set_value(v, true)); }
  std::uint8_t present() {
    std::uint8_t v = 0xFF;
    EXPECT_TRUE(cmd("permit", "present")->get_value(v, true));
    return v;
  }
  void set_joints(const hc::Joints& q) {
    for (std::size_t i = 0; i < q.size(); ++i) {
      ASSERT_TRUE(
          commands_.at(std::string(at::kJointNames.at(i)) + "/position")->set_value(q.at(i), true));
    }
  }
  std::uint8_t hal8(std::string_view name) {
    std::uint8_t v = 0xFF;
    EXPECT_TRUE(states_.at("hal/" + std::string(name))->get_value(v, true));
    return v;
  }
  std::uint32_t hal32(std::string_view name) {
    std::uint32_t v = 0;
    EXPECT_TRUE(states_.at("hal/" + std::string(name))->get_value(v, true));
    return v;
  }
  std::uint64_t hal_wide(std::string_view field) {
    return ah::join(
        ah::Halves{hal32(std::string(field) + "_lo"), hal32(std::string(field) + "_hi")});
  }
  hc::HalVerdict verdict() { return static_cast<hc::HalVerdict>(hal8("verdict")); }
  // The evaluation record as published.
  struct Record {
    std::uint64_t ordinal{0};
    std::uint64_t seq{0};
    std::uint64_t ns{0};
    std::uint8_t verdict{0};
    std::uint32_t digest{0};
    bool valid() const { return hc::evaluation_digest(ordinal, seq, ns, verdict) == digest; }
  };
  Record record() {
    return Record{hal_wide("eval_ordinal"), hal_wide("evaluated_seq"), hal_wide("evaluated_ns"),
                  hal8("verdict"), hal32("eval_digest")};
  }
  hc::Joints joints() {
    hc::Joints q{};
    for (std::size_t i = 0; i < q.size(); ++i) {
      EXPECT_TRUE(
          states_.at(std::string(at::kJointNames.at(i)) + "/position")->get_value(q.at(i), true));
    }
    return q;
  }

  // An arm request under identity (1, 1, 1), holding 500 ms.
  void request_arm(std::uint64_t request_id) {
    set_wide("arm", "manager", 1);
    set_wide("arm", "session", 1);
    set_wide("arm", "generation", 1);
    set_wide("arm", "hold_until_ns", ns(mono_now() + rc::milliseconds(500)));
    set_wide("arm", "request_id", request_id);
  }
  // A permit for (1, 1, 1) open for 100 ms.
  void grant_permit() {
    set_wide("permit", "manager", 1);
    set_wide("permit", "session", 1);
    set_wide("permit", "generation", 1);
    set_wide("permit", "expires_ns", ns(mono_now() + rc::milliseconds(100)));
    set_present(1);
  }
  void setpoint(std::uint64_t seq, const hc::Joints& q) {
    set_wide("setpoint", "manager", 1);
    set_wide("setpoint", "session", 1);
    set_wide("setpoint", "generation", 1);
    set_wide("setpoint", "seq", seq);
    set_joints(q);
  }
  // Reads every 2 ms until hal/arm_state is `code` or `limit` passed.
  bool read_until_arm_state(ah::ArmCode code, Ms limit) {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < end) {
      read();
      if (hal8("arm_state") == static_cast<std::uint8_t>(code)) return true;
      std::this_thread::sleep_for(Ms(2));
    }
    return false;
  }
  // configure, activate, arm with request id 7.
  void arm() {
    ASSERT_EQ(configure(), CallbackReturn::SUCCESS) << sys_->last_error();
    ASSERT_EQ(activate(), CallbackReturn::SUCCESS) << sys_->last_error();
    request_arm(7);
    ASSERT_EQ(write(), hi::return_type::OK);
    ASSERT_TRUE(read_until_arm_state(ah::ArmCode::kArmed, Ms(1000)))
        << "INCONCLUSIVE: the arm never completed (arm_state " << int{hal8("arm_state")} << ")";
  }

 private:
  static rclcpp_lifecycle::State state() { return rclcpp_lifecycle::State(); }
  hi::CommandInterface::SharedPtr cmd(std::string_view gpio, std::string_view name) {
    return commands_.at(std::string(gpio) + "/" + std::string(name));
  }

  std::unique_ptr<ah::ArmSystem> sys_;
  CallbackReturn init_result_{CallbackReturn::ERROR};
  std::map<std::string, hi::StateInterface::ConstSharedPtr> states_;
  std::map<std::string, hi::CommandInterface::SharedPtr> commands_;

 public:
  const hi::StateInterface::ConstSharedPtr& state_handle(const std::string& name) const {
    return states_.at(name);
  }
  // The feedback sample the hal state interfaces hold now, and whether feedback_digest seals it.
  bool sample_sealed() {
    hc::FeedbackSample f{};
    f.position = joints();
    f.arm_state = hal8("arm_state");
    f.armed_request_id = hal_wide("armed_request_id");
    f.applied_seq = hal_wide("applied_seq");
    f.sampled_at_ns = hal_wide("sampled_at_ns");
    return hc::feedback_digest(f) == hal32("feedback_digest");
  }
};

at::UrdfOptions canopen_urdf() {
  at::UrdfOptions o;
  o.plugin = "arm_hw/CanopenArmHw";
  return o;
}

std::unique_ptr<ah::ArmSystem> direct() { return std::make_unique<ah::DirectArmHw>(); }
std::unique_ptr<ah::ArmSystem> canopen() { return std::make_unique<ah::CanopenArmHw>(); }

// A call that must not block: on a timeout the process ends (the blocked thread cannot be
// joined), which fails the test rather than hanging the suite.
template <class F>
void must_return(const char* what, F f) {
  if (!at::returns_within(kWatchdog, std::move(f))) {
    std::fprintf(stderr, "FAIL: %s did not return within %lld ms\n", what,
                 static_cast<long long>(kWatchdog.count()));
    std::_Exit(3);
  }
}

}  // namespace

// ---- interfaces ----

TEST(ArmSystem, HalvesRoundTripExactly) {
  for (const std::uint64_t v :
       {std::uint64_t{0}, std::uint64_t{1}, (std::uint64_t{1} << 53U) + 1U,
        std::numeric_limits<std::uint64_t>::max(), std::uint64_t{0x8000'0000'0000'0000ULL}}) {
    EXPECT_EQ(ah::join(ah::split(v)), v) << v;
  }
  // The point of the halves: a double cannot carry 2^53 + 1.
  const std::uint64_t odd = (std::uint64_t{1} << 53U) + 1U;
  EXPECT_NE(static_cast<std::uint64_t>(static_cast<double>(odd)), odd);
  EXPECT_EQ(ah::split(std::numeric_limits<std::uint64_t>::max()),
            (ah::Halves{0xFFFF'FFFFU, 0xFFFF'FFFFU}));
  // And through real uint32 handles of the exported interfaces.
  Component c(direct());
  ASSERT_EQ(c.init_result(), CallbackReturn::SUCCESS) << c->last_error();
  for (const std::uint64_t v : {odd, std::numeric_limits<std::uint64_t>::max()}) {
    c.set_wide("arm", "request_id", v);
    EXPECT_EQ(c.cmd_wide("arm", "request_id"), v);
  }
}

TEST(ArmSystem, GpioWithoutInitialValueIsRejected) {
  at::UrdfOptions o;
  o.omit_request_initial = true;
  LogCapture log;
  Component c(direct(), o);
  EXPECT_EQ(c.init_result(), CallbackReturn::ERROR);
  EXPECT_NE(c->last_error().find("arm/request_id_lo needs an explicit initial_value of 0"),
            std::string::npos)
      << c->last_error();
}

TEST(ArmSystem, OutOfProfileTimingRefused) {
  struct Case {
    const char* key;
    const char* value;
  };
  for (const Case k : {Case{"bus_period_ms", "9"}, Case{"bus_period_ms", "11"},
                       Case{"lease_ms", "0"}, Case{"lease_ms", "49"},
                       Case{"max_feedback_age_ms", "19"}, Case{"max_feedback_age_ms", "31"}}) {
    at::UrdfOptions o;
    o.params[k.key] = k.value;
    LogCapture log;
    Component c(direct(), o);
    ASSERT_EQ(c.init_result(), CallbackReturn::SUCCESS) << k.key << "=" << k.value;
    EXPECT_EQ(c.configure(), CallbackReturn::FAILURE) << k.key << "=" << k.value;
    EXPECT_NE(c->last_error().find(ah::kTimingProfileAllowed), std::string::npos)
        << c->last_error();
    EXPECT_NE(take_log().find(ah::kTimingProfileAllowed), std::string::npos)
        << "the allowed values are not in the log";
    EXPECT_EQ(c->hal(), nullptr) << "a refused configure built a Hal";
  }
  // The edges of the profile are accepted.
  at::UrdfOptions edge;
  edge.params["lease_ms"] = "1";
  edge.params["max_feedback_age_ms"] = "20";
  Component c(direct(), edge);
  EXPECT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
}

// ---- DirectArmHw ----

TEST(ArmSystem, UntouchedHandlesAreInert) {
  Component c(direct());
  ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(c.activate(), CallbackReturn::SUCCESS) << c->last_error();
  // The exported command handles as the URDF initialized them.
  EXPECT_EQ(c.present(), 0);
  EXPECT_EQ(c.cmd_wide("arm", "request_id"), 0U);
  EXPECT_EQ(c.cmd_wide("permit", "expires_ns"), 0U);
  EXPECT_EQ(c.digest(), 0U);
  // Activation publishes the baseline record: ordinal 0, checksummed.
  const Component::Record baseline = c.record();
  EXPECT_EQ(baseline.ordinal, 0U);
  EXPECT_TRUE(baseline.valid());
  // Nobody seals: the all-zero transaction with digest 0 is inert, never torn.
  for (int k = 0; k < 20; ++k) {
    ASSERT_EQ(c.read(), hi::return_type::OK);
    ASSERT_EQ(c.write_unsealed(), hi::return_type::OK);
    std::this_thread::sleep_for(Ms(2));
  }
  const Component::Record last = c.record();
  EXPECT_EQ(last.ordinal, 20U);
  EXPECT_TRUE(last.valid());
  EXPECT_EQ(c->hal()->arm_state(), hc::ArmState::kIdle) << "an untouched arm/request_id armed";
  EXPECT_FALSE(c->hal()->adopted().has_value());
  EXPECT_EQ(c.hal8("arm_state"), static_cast<std::uint8_t>(ah::ArmCode::kIdle));
  EXPECT_EQ(c.verdict(), hc::HalVerdict::kNoPermit) << hc::to_string(c.verdict());
}

TEST(ArmSystem, ArmRequestPostsOpWithoutWaiting) {
  Component c(direct());
  ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(c.activate(), CallbackReturn::SUCCESS) << c->last_error();
  c.request_arm(42);
  ASSERT_EQ(c.write(), hi::return_type::OK);
  // DirectArmHw advances only in read(): nothing has stepped, so the op can only be posted.
  EXPECT_EQ(c->hal()->arm_state(), hc::ArmState::kArming);
  // The same request id again posts nothing new.
  ASSERT_EQ(c.write(), hi::return_type::OK);
  ASSERT_TRUE(c.read_until_arm_state(ah::ArmCode::kArmed, Ms(1000)));
  EXPECT_EQ(c.hal_wide("armed_request_id"), 42U);
  EXPECT_EQ(c->hal()->armed_request_id(), 42U);
}

TEST(ArmSystem, MissingPermitIsNoPermitVerdict) {
  Component c(direct());
  c.arm();
  c.read();
  const hc::Joints at = c.joints();
  c.grant_permit();
  c.setpoint(1, at);
  c.read();
  ASSERT_EQ(c.write(), hi::return_type::OK);
  ASSERT_EQ(c.verdict(), hc::HalVerdict::kSend)
      << "INCONCLUSIVE: a valid write was refused: " << hc::to_string(c.verdict());
  std::uint64_t seq = 1;
  for (const std::uint8_t present : {std::uint8_t{0}, std::uint8_t{2}, std::uint8_t{255}}) {
    c.set_present(present);
    c.setpoint(++seq, at);
    c.read();
    EXPECT_EQ(c.write(), hi::return_type::OK);
    EXPECT_EQ(c.verdict(), hc::HalVerdict::kNoPermit)
        << "present = " << int{present} << ": " << hc::to_string(c.verdict());
  }
}

// A clock the test steps itself (arm_hw::testing::set_clock), restored at scope exit.
rc::MonoTime g_test_now{};
rc::MonoTime test_now() { return g_test_now; }
struct SteppedClock {
  explicit SteppedClock(rc::MonoTime start) {
    g_test_now = start;
    ah::testing::set_clock(&test_now);
  }
  ~SteppedClock() { ah::testing::set_clock(nullptr); }
  SteppedClock(const SteppedClock&) = delete;
  SteppedClock& operator=(const SteppedClock&) = delete;
  void advance(rc::Duration d) { g_test_now = g_test_now + d; }
};

// The device takes an approved command no earlier than the write that approved it.
// read() replays the device steps since the previous read, so write() must catch up first.
TEST(ArmSystem, DirectCommandIsNeverTakenBeforeItsApproval) {
  struct Sink {
    std::vector<direct_backend::Event> events;
    static void put(void* self, const direct_backend::Event& e) {
      static_cast<Sink*>(self)->events.push_back(e);
    }
  };
  Component c(direct());
  c.arm();
  Sink sink;
  dynamic_cast<ah::DirectArmHw&>(*c).backend()->set_event_sink(&Sink::put, &sink);
  // From here time moves only when the test says so.
  SteppedClock clock(mono_now());
  c.read();
  c.grant_permit();
  c.setpoint(1, c.joints());
  // Five device steps are due since this read when the write comes, 10 ms later.
  clock.advance(rc::milliseconds(10));
  const rc::MonoTime approved = g_test_now;
  ASSERT_EQ(c.write(), hi::return_type::OK);
  ASSERT_EQ(c.verdict(), hc::HalVerdict::kSend) << "INCONCLUSIVE: " << hc::to_string(c.verdict());
  for (int k = 0; k < 5; ++k) {
    clock.advance(rc::milliseconds(2));
    c.read();
  }
  bool applied = false;
  for (const direct_backend::Event& e : sink.events) {
    if (e.kind != direct_backend::EventKind::kActuated || e.source_seq != 1U) continue;
    applied = true;
    EXPECT_GE(e.at, approved) << "applied " << (approved - e.at).ns << " ns before its approval";
  }
  ASSERT_TRUE(applied) << "INCONCLUSIVE: the command was never applied";
}

TEST(ArmSystem, GuardRefusalReturnsOk) {
  Component c(direct());
  c.arm();
  c.read();
  const hc::Joints at = c.joints();
  c.grant_permit();
  c.setpoint(1, at);
  c.read();
  ASSERT_EQ(c.write(), hi::return_type::OK);
  ASSERT_EQ(c.verdict(), hc::HalVerdict::kSend) << "INCONCLUSIVE: " << hc::to_string(c.verdict());
  hc::Joints beyond = at;
  beyond.at(2) = 7.0;  // past the URDF max of 6.28
  c.setpoint(2, beyond);
  c.read();
  EXPECT_EQ(c.write(), hi::return_type::OK) << "a guard refusal is a verdict, never an error";
  EXPECT_EQ(c.verdict(), hc::HalVerdict::kPositionLimit) << hc::to_string(c.verdict());
  for (int k = 0; k < 20; ++k) {
    EXPECT_EQ(c.read(), hi::return_type::OK);
    std::this_thread::sleep_for(Ms(2));
  }
  EXPECT_LT(std::abs(dynamic_cast<ah::DirectArmHw&>(*c).backend()->joint_position().at(2)), 0.1)
      << "the refused target reached the joint";
}

TEST(ArmSystem, ActivationRefusedReturnsFailure) {
  at::UrdfOptions o;
  o.params["backend_profile_limit"] = "generic_cia402";
  o.params["required_capabilities"] = "all";
  LogCapture log;
  Component c(direct(), o);
  ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
  EXPECT_EQ(c.activate(), CallbackReturn::FAILURE);
  const std::string text = take_log();
  EXPECT_NE(text.find("missing capabilities"), std::string::npos) << text;
  EXPECT_NE(text.find("DEVICE_SIDE_EXPIRY"), std::string::npos) << text;
  // Without the limit the same requirements pass on the direct profile.
  at::UrdfOptions plain;
  plain.params["required_capabilities"] = "all";
  Component d(direct(), plain);
  ASSERT_EQ(d.configure(), CallbackReturn::SUCCESS) << d->last_error();
  EXPECT_EQ(d.activate(), CallbackReturn::SUCCESS) << d->last_error();
}

// Carried from Task 5: Hal::configure clears the Hal's state before a backend can refuse a
// configure while armed, so a cycle's Hal is never reconfigured: on_configure refuses while active
// and a new cycle builds a new Hal.
TEST(ArmSystem, ConfigureWhileActiveIsRefused) {
  Component c(direct());
  c.arm();
  hc::Hal* armed = c->hal();
  EXPECT_EQ(c.configure(), CallbackReturn::FAILURE);
  EXPECT_NE(c->last_error().find("deactivate before configure"), std::string::npos)
      << c->last_error();
  EXPECT_EQ(c->hal(), armed);
  EXPECT_EQ(armed->arm_state(), hc::ArmState::kArmed) << "the refused configure touched the Hal";
  ASSERT_EQ(c.deactivate(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(c.cleanup(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
  EXPECT_EQ(c->hal()->arm_state(), hc::ArmState::kIdle);
  EXPECT_FALSE(c->hal()->adopted().has_value());
  // After an error from an armed state, too: the next configure starts a fresh cycle.
  ASSERT_EQ(c.activate(), CallbackReturn::SUCCESS) << c->last_error();
  c.request_arm(8);
  c.write();
  ASSERT_TRUE(c.read_until_arm_state(ah::ArmCode::kArmed, Ms(1000)));
  ASSERT_EQ(c.error(), CallbackReturn::SUCCESS);
  // The error's stop is confirmed first (DirectConfigureAfterErrorWaitsForTheStopOutcome).
  bool configured = false;
  const auto end = std::chrono::steady_clock::now() + Ms(1000);
  while (!configured && std::chrono::steady_clock::now() < end) {
    configured = c.configure() == CallbackReturn::SUCCESS;
    if (!configured) std::this_thread::sleep_for(Ms(2));
  }
  ASSERT_TRUE(configured) << c->last_error();
  EXPECT_EQ(c->hal()->arm_state(), hc::ArmState::kIdle);
}

// Contract.ConfigureRefusedWhileAStopIsUnresolved, at the plugin: after on_error the next
// configure must not drop a DirectBackend whose stop is still being confirmed.
// Once that stop has its outcome, configure starts a fresh cycle.
TEST(ArmSystem, DirectConfigureAfterErrorWaitsForTheStopOutcome) {
  Component c(direct());
  c.arm();
  SteppedClock clock(mono_now());
  c.read();
  ASSERT_EQ(c.error(), CallbackReturn::SUCCESS);
  hc::Hal* before = c->hal();
  EXPECT_EQ(c.configure(), CallbackReturn::FAILURE)
      << "configure dropped a backend whose stop had no outcome yet";
  EXPECT_EQ(c->hal(), before);
  clock.advance(rc::milliseconds(100));
  ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
  EXPECT_EQ(c->hal()->arm_state(), hc::ArmState::kIdle);
}

// ---- the sealed transaction and the evaluation record (v5 D14, D15) ----

namespace {

// Arms, then one sealed send of seq 1 at the measured position under a 100 ms permit.
hc::Joints armed_and_sent(Component& c) {
  c.arm();
  c.read();
  const hc::Joints at = c.joints();
  c.grant_permit();
  c.setpoint(1, at);
  c.read();
  EXPECT_EQ(c.write(), hi::return_type::OK);
  EXPECT_EQ(c.verdict(), hc::HalVerdict::kSend) << "INCONCLUSIVE: " << hc::to_string(c.verdict());
  return at;
}

}  // namespace

// A controller stall longer than the command timeout just before the deactivate.
// The device steps it missed are replayed before the deactivate is posted, so the policy stop
// they hold, and its inhibit (C17), are not lost.
TEST(ArmSystem, DirectDeactivateKeepsThePolicyStopOfAStall) {
  Component c(direct());
  armed_and_sent(c);
  std::this_thread::sleep_for(Ms(60));  // twice the 30 ms command timeout, no read or write
  const CallbackReturn r = c.deactivate();
  direct_backend::DirectBackend* b = dynamic_cast<ah::DirectArmHw&>(*c).backend();
  ASSERT_NE(b, nullptr);
  EXPECT_TRUE(b->inhibited()) << "deactivate returned " << static_cast<int>(r);
  EXPECT_TRUE(b->poll(mono_now()).faults.has(hc::Fault::kPolicyStop));
}

// A controller update caught between the two halves of permit/expires_ns: the arm request and the
// permit of that update must both stay unread.
TEST(ArmSystem, TornPermitHalfPostsNothing) {
  Component c(direct());
  const hc::Joints at = armed_and_sent(c);
  const std::uint64_t old_expiry = c.cmd_wide("permit", "expires_ns");
  // The next update as the controller intends it: a new arm request and a new expiry whose two
  // halves both differ from the old one.
  const std::uint64_t new_expiry = old_expiry + (std::uint64_t{1} << 32U) + 5U;
  c.request_arm(8);
  c.set_wide("permit", "expires_ns", new_expiry);
  c.setpoint(2, at);
  c.seal();
  // What the hardware reads: expires_ns_lo still old, _hi already new.
  c.set_half("permit", "expires_ns_lo", ah::split(old_expiry).lo);
  c.read();
  ASSERT_EQ(c.write_unsealed(), hi::return_type::OK);
  EXPECT_EQ(c.verdict(), hc::HalVerdict::kTornSnapshot) << hc::to_string(c.verdict());
  EXPECT_EQ(c->hal()->arm_state(), hc::ArmState::kArmed) << "the torn update posted its arm";
  EXPECT_EQ(c->hal()->armed_request_id(), 7U);
  for (int k = 0; k < 5; ++k) {
    c.read();
    std::this_thread::sleep_for(Ms(2));
  }
  EXPECT_NE(c.hal_wide("applied_seq"), 2U) << "the torn update's setpoint was applied";
  EXPECT_EQ(c->hal()->arm_state(), hc::ArmState::kArmed);
  // Once the second half lands, the same update is sealed: its arm is posted.
  c.set_half("permit", "expires_ns_lo", ah::split(new_expiry).lo);
  ASSERT_EQ(c.write_unsealed(), hi::return_type::OK);
  EXPECT_NE(c->hal()->arm_state(), hc::ArmState::kArmed) << "the sealed update posted no arm";
  EXPECT_EQ(c.verdict(), hc::HalVerdict::kNotArmed) << hc::to_string(c.verdict());
}

// A revocation (present 0, a new seq) whose seal has not landed is refused like any torn update:
// the old permit is not used for it either.
TEST(ArmSystem, TornRevocationRefused) {
  Component c(direct());
  const hc::Joints at = armed_and_sent(c);
  const std::uint32_t old_seal = c.digest();
  c.set_present(0);
  c.set_wide("arm", "request_id", 0);
  c.setpoint(2, at);
  c.read();
  ASSERT_EQ(c.write_unsealed(), hi::return_type::OK);
  EXPECT_EQ(c.digest(), old_seal);
  EXPECT_EQ(c.verdict(), hc::HalVerdict::kTornSnapshot) << hc::to_string(c.verdict());
  EXPECT_EQ(c.record().seq, 2U);
  for (int k = 0; k < 5; ++k) {
    c.read();
    std::this_thread::sleep_for(Ms(2));
  }
  EXPECT_NE(c.hal_wide("applied_seq"), 2U);
  // Sealed, it is the revocation: no permit.
  ASSERT_EQ(c.write(), hi::return_type::OK);
  EXPECT_EQ(c.verdict(), hc::HalVerdict::kNoPermit) << hc::to_string(c.verdict());
}

TEST(ArmSystem, SampledAtPublished) {
  Component c(direct());
  c.arm();
  std::this_thread::sleep_for(Ms(10));
  ASSERT_EQ(c.read(), hi::return_type::OK);
  const std::uint64_t published = c.hal_wide("sampled_at_ns");
  const rc::MonoTime source =
      dynamic_cast<ah::DirectArmHw&>(*c).backend()->poll(mono_now()).sampled_at;
  EXPECT_GT(published, 0U);
  EXPECT_EQ(published, ns(source)) << "hal/sampled_at_ns is not the feedback's source time";
  EXPECT_LE(published, ns(mono_now()));
  // It moves with the samples, never with the read.
  std::this_thread::sleep_for(Ms(10));
  ASSERT_EQ(c.read(), hi::return_type::OK);
  EXPECT_GT(c.hal_wide("sampled_at_ns"), published);
}

// read() writes feedback_digest last, over the sample it meant to publish.
// A position it could not write (its handle busy) leaves the published values unsealed.
TEST(ArmSystem, FeedbackSealedLast) {
  Component c(direct());
  c.arm();
  std::this_thread::sleep_for(Ms(10));
  ASSERT_EQ(c.read(), hi::return_type::OK);
  EXPECT_TRUE(c.sample_sealed()) << "a sample published whole is not sealed";
  const std::uint64_t sealed_at = c.hal_wide("sampled_at_ns");
  {
    const hi::StateInterface::ConstSharedPtr& h =
        c.state_handle(std::string(at::kJointNames.at(3)) + "/position");
    std::atomic<bool> locked{false};
    std::atomic<bool> release{false};
    // Another writer holds joint 4's handle and leaves a value of its own there.
    std::thread holder([&] {
      std::unique_lock<std::shared_mutex> lock(h->get_mutex());
      std::ignore = std::const_pointer_cast<hi::StateInterface>(h)->set_value(lock, 9.0);
      locked.store(true);
      while (!release.load()) std::this_thread::sleep_for(Ms(1));
    });
    while (!locked.load()) std::this_thread::sleep_for(Ms(1));
    std::this_thread::sleep_for(Ms(10));
    ASSERT_EQ(c.read(), hi::return_type::OK);
    release.store(true);
    holder.join();
  }
  ASSERT_GT(c.hal_wide("sampled_at_ns"), sealed_at) << "INCONCLUSIVE: no newer sample published";
  EXPECT_FALSE(c.sample_sealed()) << "a sample with a position from the sample before is sealed";
  std::this_thread::sleep_for(Ms(10));
  ASSERT_EQ(c.read(), hi::return_type::OK);
  EXPECT_TRUE(c.sample_sealed()) << "the next sample, published whole, is not sealed";
}

TEST(ArmSystem, VerdictCarriesEvaluatedTransaction) {
  Component c(direct());
  c.arm();
  SteppedClock clock(mono_now());
  c.read();
  const hc::Joints at = c.joints();
  c.grant_permit();
  c.set_wide("permit", "expires_ns", ns(g_test_now + rc::milliseconds(100)));
  c.setpoint(7, at);
  const Component::Record before = c.record();
  ASSERT_EQ(c.write(), hi::return_type::OK);
  const Component::Record first = c.record();
  EXPECT_EQ(first.ordinal, before.ordinal + 1U);
  EXPECT_EQ(first.seq, 7U);
  EXPECT_EQ(first.ns, ns(g_test_now));
  EXPECT_EQ(first.verdict, static_cast<std::uint8_t>(hc::HalVerdict::kSend));
  EXPECT_TRUE(first.valid());
  clock.advance(rc::milliseconds(10));
  c.read();
  c.setpoint(8, at);
  ASSERT_EQ(c.write(), hi::return_type::OK);
  const Component::Record second = c.record();
  EXPECT_EQ(second.ordinal, first.ordinal + 1U);
  EXPECT_EQ(second.seq, 8U);
  EXPECT_EQ(second.ns, ns(g_test_now));
  EXPECT_EQ(second.verdict, static_cast<std::uint8_t>(hc::HalVerdict::kSend));
  EXPECT_TRUE(second.valid());
  // A repeat of seq 8 is evaluated again: a new ordinal, the same seq, kDuplicate.
  ASSERT_EQ(c.write(), hi::return_type::OK);
  const Component::Record third = c.record();
  EXPECT_EQ(third.ordinal, second.ordinal + 1U);
  EXPECT_EQ(third.seq, 8U);
  EXPECT_EQ(third.verdict, static_cast<std::uint8_t>(hc::HalVerdict::kDuplicate));
  EXPECT_TRUE(third.valid());
}

// A reader that takes some fields of one record and some of the next sees a digest that matches
// neither: every field is covered.
TEST(ArmSystem, TornEvaluationRecordDetected) {
  Component c(direct());
  c.arm();
  SteppedClock clock(mono_now());
  c.read();
  const hc::Joints at = c.joints();
  c.grant_permit();
  c.set_wide("permit", "expires_ns", ns(g_test_now + rc::milliseconds(100)));
  c.setpoint(7, at);
  ASSERT_EQ(c.write(), hi::return_type::OK);
  const Component::Record a = c.record();
  clock.advance(rc::milliseconds(10));
  c.read();
  c.set_present(0);  // a different verdict too
  c.setpoint(8, at);
  ASSERT_EQ(c.write(), hi::return_type::OK);
  const Component::Record b = c.record();
  ASSERT_TRUE(a.valid());
  ASSERT_TRUE(b.valid());
  ASSERT_NE(a.verdict, b.verdict) << "INCONCLUSIVE: the two records share their verdict";
  for (int field = 0; field < 4; ++field) {
    Component::Record mixed = b;
    if (field == 0) mixed.ordinal = a.ordinal;
    if (field == 1) mixed.seq = a.seq;
    if (field == 2) mixed.ns = a.ns;
    if (field == 3) mixed.verdict = a.verdict;
    EXPECT_FALSE(mixed.valid()) << "field " << field;
    mixed.digest = a.digest;
    EXPECT_FALSE(mixed.valid()) << "field " << field << " with the older digest";
  }
  // One 32-bit half of the ordinal from the other record is caught as well.
  Component::Record half = b;
  half.ordinal = ah::join(ah::Halves{ah::split(b.ordinal).lo, 1U});
  EXPECT_FALSE(half.valid());
}

// ---- the HAL trace (v5 D14, R5-6) ----

namespace {

// One trace line as its raw member values (flat objects only, as the writer produces them).
using Line = std::map<std::string, std::string>;

std::vector<Line> read_trace(const std::string& path) {
  std::vector<Line> out;
  std::ifstream in(path);
  std::string text;
  while (std::getline(in, text)) {
    Line line;
    std::size_t at = text.find('{');
    while (at != std::string::npos && at + 1 < text.size()) {
      const std::size_t k0 = text.find('"', at + 1);
      if (k0 == std::string::npos) break;
      const std::size_t k1 = text.find('"', k0 + 1);
      const std::size_t colon = text.find(':', k1);
      std::size_t end = text.find_first_of(",}", colon);
      std::string value = text.substr(colon + 1, end - colon - 1);
      if (!value.empty() && value.front() == '"') value = value.substr(1, value.size() - 2);
      line[text.substr(k0 + 1, k1 - k0 - 1)] = value;
      at = text[end] == '}' ? std::string::npos : end;
    }
    out.push_back(line);
  }
  return out;
}

std::uint64_t u(const Line& l, const char* key) { return std::stoull(l.at(key)); }
std::int64_t i64(const Line& l, const char* key) { return std::stoll(l.at(key)); }

std::string trace_path(const char* name) {
  return ::testing::TempDir() + "hal_trace_" + name + "_" + std::to_string(::getpid()) + ".jsonl";
}

at::UrdfOptions traced(const std::string& path) {
  at::UrdfOptions o;
  o.params["hal_trace_path"] = path;
  return o;
}

// The keys of each record kind, as bpath_schema.py's stream `hal` declares them.
const std::map<std::string, std::set<std::string>> kKeys{
    {"start", {"kind", "t_ns"}},
    {"activate", {"kind", "t_ns"}},
    {"eval", {"kind", "ordinal", "seq", "ns", "verdict", "valid_until_ns"}},
    {"dispatch", {"kind", "wire_seq", "approved", "source_seq", "at_ns"}},
    {"exit", {"kind", "t_ns", "trace_overflow", "evals", "dispatches", "activations"}},
};

void expect_shape(const std::vector<Line>& lines) {
  ASSERT_GE(lines.size(), 2U);
  EXPECT_EQ(lines.front().at("kind"), "start");
  EXPECT_EQ(lines.back().at("kind"), "exit");
  for (std::size_t k = 0; k < lines.size(); ++k) {
    const Line& l = lines.at(k);
    std::set<std::string> keys;
    for (const auto& [key, value] : l) keys.insert(key);
    ASSERT_TRUE(kKeys.contains(l.at("kind"))) << "line " << k;
    EXPECT_EQ(keys, kKeys.at(l.at("kind"))) << "line " << k;
  }
}

// A stepped run: arm, then `sends` sealed sends 10 ms apart, each followed by the read that lets
// the device take it.
// Returns the number of write() calls.
int traced_run(Component& c, int sends, rc::Duration permit_open) {
  c.arm();
  int writes = 1;  // the arm's
  SteppedClock clock(mono_now());
  c.read();
  const hc::Joints at = c.joints();
  c.grant_permit();
  for (int k = 1; k <= sends; ++k) {
    c.set_wide("permit", "expires_ns", ns(g_test_now + permit_open));
    c.setpoint(static_cast<std::uint64_t>(k), at);
    c.write();
    ++writes;
    clock.advance(rc::milliseconds(10));
    c.read();
  }
  return writes;
}

std::atomic<bool> g_stall{false};
void stall_writer() {
  while (g_stall.load()) std::this_thread::sleep_for(Ms(1));
}

// Holds the trace writer before each line while alive.
// The destructor releases it, so a failing test cannot leave later tests a stalled writer.
class StalledWriter {
 public:
  StalledWriter() {
    g_stall.store(true);
    ah::testing::set_trace_line_hook(&stall_writer);
  }
  ~StalledWriter() { release(); }
  StalledWriter(const StalledWriter&) = delete;
  StalledWriter& operator=(const StalledWriter&) = delete;
  void release() {
    g_stall.store(false);
    ah::testing::set_trace_line_hook(nullptr);
  }
};

// The number of lines of `kind`.
std::size_t count(const std::vector<Line>& lines, const char* kind) {
  std::size_t n = 0;
  for (const Line& l : lines) n += l.at("kind") == kind ? 1U : 0U;
  return n;
}

}  // namespace

TEST(HalTrace, RecordsEveryEvalAndDispatch) {
  const std::string path = trace_path("records");
  constexpr int kSends = 20;
  int writes = 0;
  {
    Component c(direct(), traced(path));
    ASSERT_EQ(c.init_result(), CallbackReturn::SUCCESS) << c->last_error();
    writes = traced_run(c, kSends, rc::milliseconds(100));
    // The exit record is written before cleanup returns.
    // No deactivate: the stepped clock has run ahead of CLOCK_MONOTONIC, which the stop
    // confirmation would wait for.
    ASSERT_EQ(c.cleanup(), CallbackReturn::SUCCESS) << c->last_error();
    const std::vector<Line> lines = read_trace(path);
    expect_shape(lines);
    std::vector<std::uint64_t> ordinals;
    std::set<std::uint64_t> sent;
    std::map<std::uint64_t, const Line*> dispatched;
    std::size_t dispatches = 0;
    for (const Line& l : lines) {
      if (l.at("kind") == "eval") {
        ordinals.push_back(u(l, "ordinal"));
        if (u(l, "verdict") == 0U) sent.insert(u(l, "seq"));
      } else if (l.at("kind") == "dispatch") {
        ++dispatches;
        if (l.at("approved") == "true") dispatched[u(l, "source_seq")] = &l;
      }
    }
    ASSERT_EQ(ordinals.size(), static_cast<std::size_t>(writes));
    for (std::size_t k = 0; k < ordinals.size(); ++k) EXPECT_EQ(ordinals.at(k), k + 1U);
    EXPECT_EQ(sent.size(), static_cast<std::size_t>(kSends)) << "INCONCLUSIVE: sends refused";
    for (const std::uint64_t seq : sent) {
      ASSERT_TRUE(dispatched.contains(seq)) << "seq " << seq << " sent, never dispatched";
      EXPECT_EQ(u(*dispatched.at(seq), "wire_seq"), seq);
    }
    const Line& exit = lines.back();
    EXPECT_EQ(u(exit, "trace_overflow"), 0U);
    EXPECT_EQ(u(exit, "evals"), static_cast<std::uint64_t>(writes));
    EXPECT_EQ(u(exit, "dispatches"), dispatches);
    EXPECT_GT(dispatches, static_cast<std::size_t>(kSends)) << "the arm hold was not dispatched";
  }
  // The recorded sample of tools/oracle/tests (test_bpath_schema_hal.py) comes from this run.
  if (const char* out = std::getenv("HAL_TRACE_SAMPLE_OUT")) {
    std::ifstream from(path);
    std::ofstream to(out);
    to << from.rdbuf();
  }
  std::remove(path.c_str());
}

TEST(HalTrace, StalledWriterDoesNotBlockWrite) {
  const std::string path = trace_path("stalled");
  Component c(direct(), traced(path));
  ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(c.activate(), CallbackReturn::SUCCESS) << c->last_error();
  StalledWriter stall;
  constexpr int kWrites = 2000;
  must_return("2000 write() calls with a stalled trace writer", [&] {
    for (int k = 1; k <= kWrites; ++k) {
      c.setpoint(static_cast<std::uint64_t>(k), hc::Joints{});
      if (c.write() != hi::return_type::OK) ADD_FAILURE() << "write " << k << " returned ERROR";
    }
  });
  // A cleanup while the writer is stalled is refused, and can be retried.
  ASSERT_EQ(c.deactivate(), CallbackReturn::SUCCESS) << c->last_error();
  EXPECT_EQ(c.cleanup(), CallbackReturn::FAILURE);
  EXPECT_NE(c->last_error().find("hal trace writer"), std::string::npos) << c->last_error();
  stall.release();
  ASSERT_EQ(c.cleanup(), CallbackReturn::SUCCESS) << c->last_error();
  const std::vector<Line> lines = read_trace(path);
  expect_shape(lines);
  const Line& exit = lines.back();
  const std::uint64_t dropped = u(exit, "trace_overflow");
  EXPECT_EQ(u(exit, "evals"), static_cast<std::uint64_t>(kWrites));
  // The writer holds at most one record outside the ring when it stalls.
  EXPECT_GE(dropped, static_cast<std::uint64_t>(kWrites) - ah::HalTrace::kCapacity - 1U);
  EXPECT_EQ(u(exit, "evals") + u(exit, "dispatches") + u(exit, "activations") - dropped,
            lines.size() - 2U)
      << "every record is either written or counted as dropped";
  std::remove(path.c_str());
}

// A device that refuses every byte: the records are lost, so the finish is not a clean one.
TEST(HalTrace, WriteErrorsFailFinish) {
  std::string error;
  std::unique_ptr<ah::HalTrace> trace = ah::HalTrace::open("/dev/full", mono_now(), &error);
  ASSERT_NE(trace, nullptr) << error;
  for (std::uint64_t k = 1; k <= 10; ++k) trace->eval(k, k, 0, 0, 0);
  EXPECT_FALSE(trace->finish(mono_now(), rc::milliseconds(1000)))
      << "finish reported success after every line was lost";
  EXPECT_FALSE(trace->running()) << "the writer thread did not end";
  EXPECT_GT(trace->write_failures(), 0U);
  EXPECT_FALSE(trace->finish(mono_now(), rc::milliseconds(1000)))
      << "a second finish forgot the lost lines";
}

// The hardware's cleanup says the trace lost lines, once; the trace is closed, so a retry passes.
TEST(HalTrace, CleanupReportsLostLines) {
  Component c(direct(), traced("/dev/full"));
  ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(c.activate(), CallbackReturn::SUCCESS) << c->last_error();
  for (int k = 0; k < 10; ++k) ASSERT_EQ(c.write(), hi::return_type::OK);
  ASSERT_EQ(c.deactivate(), CallbackReturn::SUCCESS) << c->last_error();
  EXPECT_EQ(c.cleanup(), CallbackReturn::FAILURE);
  EXPECT_NE(c->last_error().find("hal trace lost lines"), std::string::npos) << c->last_error();
  EXPECT_EQ(c.cleanup(), CallbackReturn::SUCCESS) << c->last_error();
}

TEST(HalTrace, ValidUntilOnSendOnly) {
  const std::string path = trace_path("valid_until");
  {
    Component c(direct(), traced(path));
    c.arm();
    SteppedClock clock(mono_now());
    c.read();
    const hc::Joints at = c.joints();
    c.grant_permit();
    std::uint64_t seq = 0;
    // A permit that closes before the lease (30 ms < 48 ms), one that outlasts it, a refusal by
    // position, a missing permit.
    for (const std::int64_t open_ms : {30, 100}) {
      c.set_wide("permit", "expires_ns", ns(g_test_now + rc::milliseconds(open_ms)));
      c.setpoint(++seq, at);
      c.write();
      clock.advance(rc::milliseconds(10));
      c.read();
    }
    hc::Joints beyond = at;
    beyond.at(1) = 7.0;
    c.setpoint(++seq, beyond);
    c.write();
    c.set_present(0);
    c.setpoint(++seq, at);
    c.write();
    ASSERT_EQ(c.cleanup(), CallbackReturn::SUCCESS) << c->last_error();
  }
  const std::vector<Line> lines = read_trace(path);
  expect_shape(lines);
  int sends = 0;
  int refusals = 0;
  for (const Line& l : lines) {
    if (l.at("kind") != "eval") continue;
    const std::int64_t until = i64(l, "valid_until_ns");
    if (u(l, "verdict") == 0U) {
      ++sends;
      const std::int64_t lease_end = i64(l, "ns") + rc::milliseconds(48).ns;
      EXPECT_GT(until, i64(l, "ns"));
      EXPECT_LE(until, lease_end);
      // seq 1 closes with its 30 ms permit; seq 2 with the 48 ms lease.
      if (u(l, "seq") == 1U) {
        EXPECT_EQ(until, i64(l, "ns") + rc::milliseconds(30).ns);
      }
      if (u(l, "seq") == 2U) {
        EXPECT_EQ(until, lease_end);
      }
    } else {
      ++refusals;
      EXPECT_EQ(until, 0) << "verdict " << u(l, "verdict") << " carries a valid_until";
    }
  }
  EXPECT_EQ(sends, 2);
  EXPECT_GE(refusals, 3);  // the arm's write, the position refusal, the missing permit
  std::remove(path.c_str());
}

// Ordinals restart at every activation; the trace marks each one before its first eval.
TEST(HalTrace, ActivateMarksEachActivation) {
  const std::string path = trace_path("activations");
  {
    Component c(direct(), traced(path));
    ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
    for (const int writes : {3, 2}) {
      ASSERT_EQ(c.activate(), CallbackReturn::SUCCESS) << c->last_error();
      for (int k = 0; k < writes; ++k) ASSERT_EQ(c.write(), hi::return_type::OK);
      ASSERT_EQ(c.deactivate(), CallbackReturn::SUCCESS) << c->last_error();
    }
    ASSERT_EQ(c.cleanup(), CallbackReturn::SUCCESS) << c->last_error();
  }
  const std::vector<Line> lines = read_trace(path);
  expect_shape(lines);
  std::vector<std::string> shape;
  for (const Line& l : lines) {
    shape.push_back(l.at("kind") == "eval" ? "eval" + l.at("ordinal") : l.at("kind"));
  }
  const std::vector<std::string> expected{"start",    "activate", "eval1", "eval2", "eval3",
                                          "activate", "eval1",    "eval2", "exit"};
  EXPECT_EQ(shape, expected);
  EXPECT_EQ(u(lines.back(), "activations"), 2U);
  std::remove(path.c_str());
}

// ros2_control calls write() on an inactive component too (configured, or deactivated).
// Those evaluations belong to no activation, so the trace leaves them out and every eval follows
// its activation's activate record (stream `hal` of bpath_schema.py).
TEST(HalTrace, InactiveWritesAreNotTraced) {
  const std::string path = trace_path("inactive");
  {
    Component c(direct(), traced(path));
    ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
    for (int k = 0; k < 2; ++k) ASSERT_EQ(c.write(), hi::return_type::OK);
    ASSERT_EQ(c.activate(), CallbackReturn::SUCCESS) << c->last_error();
    for (int k = 0; k < 2; ++k) ASSERT_EQ(c.write(), hi::return_type::OK);
    ASSERT_EQ(c.deactivate(), CallbackReturn::SUCCESS) << c->last_error();
    ASSERT_EQ(c.write(), hi::return_type::OK);
    ASSERT_EQ(c.cleanup(), CallbackReturn::SUCCESS) << c->last_error();
  }
  const std::vector<Line> lines = read_trace(path);
  expect_shape(lines);
  std::vector<std::string> shape;
  for (const Line& l : lines) {
    shape.push_back(l.at("kind") == "eval" ? "eval" + l.at("ordinal") : l.at("kind"));
  }
  const std::vector<std::string> expected{"start", "activate", "eval1", "eval2", "exit"};
  EXPECT_EQ(shape, expected);
  EXPECT_EQ(u(lines.back(), "evals"), 2U);
  // test_bpath_schema_hal.py loads the recorded sample of this run.
  if (const char* out = std::getenv("HAL_TRACE_INACTIVE_SAMPLE_OUT")) {
    std::ifstream from(path);
    std::ofstream to(out);
    to << from.rdbuf();
  }
  std::remove(path.c_str());
}

// The trace FIFO's reader goes away: the writer counts the lost lines, and the process lives.
TEST(HalTrace, ReaderCloseIsCountedNotFatal) {
  const std::string path = trace_path("fifo");
  std::remove(path.c_str());
  ASSERT_EQ(::mkfifo(path.c_str(), 0600), 0) << std::strerror(errno);
  // Open before the trace, so its open of the FIFO for writing finds a reader.
  const int reader = ::open(path.c_str(), O_RDONLY | O_NONBLOCK);
  ASSERT_GE(reader, 0) << std::strerror(errno);
  std::string error;
  std::unique_ptr<ah::HalTrace> trace = ah::HalTrace::open(path, mono_now(), &error);
  ASSERT_NE(trace, nullptr) << error;
  // The open did not wait, but the writer's writes do: a slow reader loses no line.
  EXPECT_EQ(at::write_ends_block(path), std::optional<bool>(true))
      << "the hal trace FIFO is not open for blocking writes";
  std::array<char, 256> buf{};
  bool started = false;
  const auto end = std::chrono::steady_clock::now() + kWatchdog;
  while (!started && std::chrono::steady_clock::now() < end) {
    started = ::read(reader, buf.data(), buf.size()) > 0;
    if (!started) std::this_thread::sleep_for(Ms(1));
  }
  ASSERT_TRUE(started) << "INCONCLUSIVE: the start line never reached the reader";
  ::close(reader);
  for (std::uint64_t k = 1; k <= 10; ++k) trace->eval(k, k, 0, 0, 0);
  EXPECT_FALSE(trace->finish(mono_now(), rc::milliseconds(1000)))
      << "finish reported success with no reader left";
  EXPECT_FALSE(trace->running()) << "the writer thread did not end";
  EXPECT_GT(trace->write_failures(), 0U);
  std::remove(path.c_str());
}

// A trace FIFO that nobody reads fails configure at once; configure never waits for a reader.
TEST(HalTrace, FifoWithoutReaderFailsConfigure) {
  const std::string path = trace_path("no_reader");
  std::remove(path.c_str());
  ASSERT_EQ(::mkfifo(path.c_str(), 0600), 0) << std::strerror(errno);
  Component c(direct(), traced(path));
  ASSERT_EQ(c.init_result(), CallbackReturn::SUCCESS);
  auto result = std::make_shared<std::atomic<int>>(-1);
  const bool returned = at::returns_within(kWatchdog, [&c, result] {
    result->store(static_cast<int>(c.configure() == CallbackReturn::SUCCESS));
  });
  if (!returned) {
    // A reader lets the blocked open return, so the test ends instead of hanging.
    const int reader = ::open(path.c_str(), O_RDONLY | O_NONBLOCK);
    while (result->load() < 0) std::this_thread::sleep_for(Ms(1));
    if (reader >= 0) ::close(reader);
    std::ignore = c.cleanup();
    std::remove(path.c_str());
    FAIL() << "configure waited for a reader of the hal trace FIFO";
  }
  EXPECT_EQ(result->load(), 0) << "configure succeeded with nobody reading the hal trace";
  std::remove(path.c_str());
}

// ---- CanopenArmHw over its worker thread ----

TEST(ArmSystem, TransportLossReturnsErrorOnce) {
  SimBus sim;
  Component c(canopen(), canopen_urdf());
  ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(c.activate(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(c.read(), hi::return_type::OK) << "INCONCLUSIVE: ERROR before the loss";
  sim->lose();
  ASSERT_TRUE(sim->wait_polls(3, Ms(1000))) << "INCONCLUSIVE: the worker stopped polling";
  int errors = 0;
  for (int k = 0; k < 20; ++k) {
    if (c.read() == hi::return_type::ERROR) ++errors;
    std::this_thread::sleep_for(Ms(2));
  }
  EXPECT_EQ(errors, 1);
  EXPECT_TRUE(hc::FaultSet(c.hal32("faults")).has(hc::Fault::kTransportLost));
  EXPECT_EQ(c.write(), hi::return_type::OK);
  EXPECT_EQ(c.verdict(), hc::HalVerdict::kInhibited) << hc::to_string(c.verdict());
  EXPECT_EQ(c.error(), CallbackReturn::SUCCESS);
}

TEST(ArmSystem, CleanupRequestsShutdown) {
  SimBus sim;
  Component c(canopen(), canopen_urdf());
  ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(c.activate(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(c.deactivate(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(sim->releases(), 0) << "INCONCLUSIVE: released before cleanup";
  EXPECT_EQ(c.cleanup(), CallbackReturn::SUCCESS) << c->last_error();
  EXPECT_EQ(sim->releases(), 1) << "the worker did not release (close) its transport";
  EXPECT_EQ(sim->destroyed_count(), 1) << "the worker state outlived cleanup";
  EXPECT_EQ(c->hal(), nullptr);
  // One Worker per configure cycle: the next configure makes a new one.
  EXPECT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
  EXPECT_EQ(sim->created_count(), 2);
}

TEST(ArmSystem, DestructorWithStalledWorkerDoesNotCrash) {
  SimBus sim;
  Component c(canopen(), canopen_urdf());
  ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(c.activate(), CallbackReturn::SUCCESS) << c->last_error();
  sim->hold();
  ASSERT_TRUE(sim->wait_blocked(Ms(1000))) << "INCONCLUSIVE: the worker never blocked";
  std::unique_ptr<ah::ArmSystem>& owner = c.owner();
  const auto t0 = std::chrono::steady_clock::now();
  must_return("the destructor", [&] { owner.reset(); });
  const auto took = std::chrono::steady_clock::now() - t0;
  std::printf("destructor with a stalled worker took %.0f ms\n",
              std::chrono::duration<double, std::milli>(took).count());
  EXPECT_GE(took, Ms(990)) << "the destructor did not give the worker its 1 s";
  // Only once: the worker's own destructor does not wait again.
  // Waiting twice takes about 2000 ms; 1800 ms leaves room for a loaded host.
  EXPECT_LT(took, Ms(1800)) << "the destructor waited for the worker twice";
  EXPECT_TRUE(ah::CanopenArmHw::library_pinned());
  EXPECT_EQ(sim->destroyed_count(), 0) << "INCONCLUSIVE: the worker state went with the object";
  // The detached worker ends once released, and frees what it owns.
  sim->unhold();
  EXPECT_TRUE(sim->wait_destroyed(1, Ms(3000))) << "the detached worker never exited";
  EXPECT_EQ(sim->releases(), 1);
}

TEST(CanopenArmHw, WriteDoesNotBlockOnStalledWorker) {
  SimBus sim;
  Component c(canopen(), canopen_urdf());
  ASSERT_EQ(c.configure(), CallbackReturn::SUCCESS) << c->last_error();
  ASSERT_EQ(c.activate(), CallbackReturn::SUCCESS) << c->last_error();
  c.read();
  sim->hold();
  ASSERT_TRUE(sim->wait_blocked(Ms(1000))) << "INCONCLUSIVE: the worker never blocked";
  // Every path of write(): a new arm request each call (each posted to the blocked worker; past
  // the op queue's 8 they are refused there), a permit, a setpoint.
  c.request_arm(5);
  c.grant_permit();
  std::vector<double> us;
  us.reserve(1000);
  must_return("1000 write() calls", [&] {
    for (std::uint64_t k = 1; k <= 1000; ++k) {
      c.setpoint(k, hc::Joints{});
      c.set_wide("arm", "request_id", 1000 + k);
      const auto t0 = std::chrono::steady_clock::now();
      const hi::return_type r = c.write();
      us.push_back(
          std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
      if (r != hi::return_type::OK) ADD_FAILURE() << "write " << k << " returned ERROR";
      std::ignore = c.read();
    }
  });
  ASSERT_TRUE(sim->wait_blocked(Ms(0))) << "INCONCLUSIVE: the worker was released during the test";
  ASSERT_EQ(us.size(), 1000U);
  std::sort(us.begin(), us.end());
  std::printf("write() with a blocked worker, us: median %.1f p99 %.1f max %.1f\n", us.at(500),
              us.at(989), us.back());
  // Arm ops were posted (past the worker's op queue they fail at once), none completed.
  EXPECT_NE(c->hal()->arm_state(), hc::ArmState::kIdle) << "no arm op was posted";
  EXPECT_NE(c->hal()->arm_state(), hc::ArmState::kArmed);
  sim->unhold();
}

// What the worker dispatched after the last read() before on_error is still traced: the next
// configure drops that cycle only after taking its queued dispatch records.
// A worker that forwards no dispatch records leaves none to find (tracing must turn them on).
TEST(CanopenArmHw, TraceKeepsDispatchesAcrossOnError) {
  SimBus sim;
  const std::string path = trace_path("canopen_error");
  at::UrdfOptions o = canopen_urdf();
  o.params["hal_trace_path"] = path;
  {
    Component c(canopen(), o);
    c.arm();
    c.read();
    const hc::Joints at = c.joints();
    std::uint64_t last_sent = 0;
    for (std::uint64_t k = 1; k <= 10; ++k) {
      c.read();
      c.grant_permit();
      c.setpoint(k, at);
      ASSERT_EQ(c.write(), hi::return_type::OK);
      if (c.verdict() == hc::HalVerdict::kSend) last_sent = k;
      std::this_thread::sleep_for(Ms(10));
    }
    ASSERT_GT(last_sent, 0U) << "INCONCLUSIVE: nothing was sent";
    // No read() from here: what the worker dispatches now stays in its queue.
    std::this_thread::sleep_for(Ms(30));
    ASSERT_EQ(c.error(), CallbackReturn::SUCCESS);
    // The next configure waits for the previous worker to exit, then drops that cycle before it
    // builds a new one.
    // Whether the new cycle configures does not matter here (the drives may still carry this
    // master's state).
    bool dropped = false;
    const auto end = std::chrono::steady_clock::now() + Ms(3000);
    while (!dropped && std::chrono::steady_clock::now() < end) {
      std::ignore = c.configure();
      dropped = c->last_error().find("still running") == std::string::npos;
      if (!dropped) std::this_thread::sleep_for(Ms(20));
    }
    ASSERT_TRUE(dropped) << "INCONCLUSIVE: the previous worker never exited";
    ASSERT_EQ(c.cleanup(), CallbackReturn::SUCCESS) << c->last_error();
    const std::vector<Line> lines = read_trace(path);
    expect_shape(lines);
    // One trace across on_error: one start, one activation.
    EXPECT_EQ(count(lines, "start"), 1U);
    EXPECT_EQ(count(lines, "activate"), 1U);
    std::set<std::uint64_t> approved;
    for (const Line& l : lines) {
      if (l.at("kind") == "dispatch" && l.at("approved") == "true") {
        approved.insert(u(l, "source_seq"));
      }
    }
    EXPECT_FALSE(approved.empty()) << "tracing did not turn on the worker's dispatch records";
    EXPECT_TRUE(approved.contains(last_sent))
        << "seq " << last_sent << ", sent before on_error, was never traced as dispatched";
    EXPECT_EQ(u(lines.back(), "dispatches"), count(lines, "dispatch"));
    EXPECT_EQ(u(lines.back(), "trace_overflow"), 0U);
  }
  std::remove(path.c_str());
}

// What the worker dispatched after the last read() is still traced when the plugin is destroyed
// without a cleanup: ~CanopenArmHw stops the worker, then takes its queued dispatch records.
TEST(CanopenArmHw, DestructorTracesQueuedDispatches) {
  SimBus sim;
  const std::string path = trace_path("canopen_destroyed");
  at::UrdfOptions o = canopen_urdf();
  o.params["hal_trace_path"] = path;
  std::uint64_t last = 0;
  {
    Component c(canopen(), o);
    c.arm();
    c.read();
    const hc::Joints at = c.joints();
    for (std::uint64_t k = 1; k <= 10; ++k) {
      c.read();
      c.grant_permit();
      c.setpoint(k, at);
      ASSERT_EQ(c.write(), hi::return_type::OK);
      std::this_thread::sleep_for(Ms(10));
    }
    ASSERT_EQ(c.verdict(), hc::HalVerdict::kSend)
        << "INCONCLUSIVE: the last write was not sent (" << hc::to_string(c.verdict()) << ")";
    last = 10;
    // No read() from here: what the worker dispatches now stays in its queue.
    std::this_thread::sleep_for(Ms(30));
    must_return("the destructor", [&] { c.owner().reset(); });
  }
  const std::vector<Line> lines = read_trace(path);
  expect_shape(lines);
  std::set<std::uint64_t> approved;
  for (const Line& l : lines) {
    if (l.at("kind") == "dispatch" && l.at("approved") == "true") {
      approved.insert(u(l, "source_seq"));
    }
  }
  EXPECT_TRUE(approved.contains(last))
      << "seq " << last << ", sent before the destructor, was never traced as dispatched";
  EXPECT_EQ(u(lines.back(), "dispatches"), count(lines, "dispatch"));
  EXPECT_EQ(u(lines.back(), "trace_overflow"), 0U);
  std::remove(path.c_str());
}

// ---- through hardware_interface::ResourceManager ----

namespace {

class Managed {
 public:
  Managed() : rm_(std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME), rclcpp::get_logger("rm")) {
    hi::HardwareComponentParams p = at::component_params(canopen_urdf());
    name_ = p.hardware_info.name;
    rm_.import_component(std::make_unique<ah::CanopenArmHw>(), p);
  }
  hi::return_type to(std::uint8_t id, const char* label) {
    rclcpp_lifecycle::State s(id, label);
    return rm_.set_component_state(name_, s);
  }
  hi::return_type configure() {
    return to(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  }
  hi::return_type activate() {
    return to(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
  }
  std::uint8_t state() { return rm_.get_components_status().at(name_).state.id(); }
  hi::HardwareReadWriteStatus read() {
    return rm_.read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 10'000'000));
  }

 private:
  hi::ResourceManager rm_;
  std::string name_;
};

// Configure and activate through the manager, then a transport loss the worker publishes, then
// the worker held inside its next wake.
void lose_then_block(Managed& m, at::DriveBusSim& sim) {
  ASSERT_EQ(m.configure(), hi::return_type::OK);
  ASSERT_EQ(m.activate(), hi::return_type::OK);
  ASSERT_EQ(m.read().result, hi::return_type::OK) << "INCONCLUSIVE: ERROR before the loss";
  sim.lose();
  ASSERT_TRUE(sim.wait_polls(3, Ms(1000))) << "INCONCLUSIVE: the worker stopped polling";
  sim.hold();
  ASSERT_TRUE(sim.wait_blocked(Ms(1000))) << "INCONCLUSIVE: the worker never blocked";
}

}  // namespace

TEST(CanopenArmHw, OnErrorThroughResourceManagerDoesNotBlock) {
  SimBus sim;
  Managed m;
  lose_then_block(m, *sim);
  hi::HardwareReadWriteStatus status{};
  must_return("ResourceManager::read with on_error", [&] { status = m.read(); });
  EXPECT_EQ(status.result, hi::return_type::ERROR);
  EXPECT_EQ(m.state(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED)
      << "on_error did not take the component to UNCONFIGURED";
  ASSERT_TRUE(sim->wait_blocked(Ms(0))) << "INCONCLUSIVE: the worker was not blocked throughout";
  sim->unhold();
}

TEST(ArmSystem, ErrorThenConfigureWaitsForTeardown) {
  SimBus sim;
  Managed m;
  lose_then_block(m, *sim);
  must_return("ResourceManager::read with on_error", [&] { std::ignore = m.read(); });
  ASSERT_EQ(m.state(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  // The teardown is held: the previous cycle's worker still runs, so configure must fail.
  EXPECT_NE(m.configure(), hi::return_type::OK);
  EXPECT_EQ(m.state(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(sim->created_count(), 1) << "a second worker was created while the first ran";
  sim->unhold();
  // Once that worker has exited, a configure succeeds on a new worker.
  bool configured = false;
  const auto end = std::chrono::steady_clock::now() + Ms(3000);
  while (!configured && std::chrono::steady_clock::now() < end) {
    if (sim->releases() == 1) configured = m.configure() == hi::return_type::OK;
    if (!configured) std::this_thread::sleep_for(Ms(20));
  }
  EXPECT_TRUE(configured) << "configure never succeeded after the teardown";
  EXPECT_EQ(m.state(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(sim->created_count(), 2);
}
