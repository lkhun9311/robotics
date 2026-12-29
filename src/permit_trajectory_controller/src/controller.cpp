// SPDX-License-Identifier: Apache-2.0
#include "permit_trajectory_controller/controller.hpp"

#include <dlfcn.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cstring>
#include <exception>
#include <optional>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "hal_contract/transaction.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace permit_trajectory_controller {

namespace rc = runtime_core;
namespace hc = hal_contract;
namespace mi = manager_ipc;
namespace tc = trajectory_core;
namespace ci = controller_interface;

namespace {

constexpr unsigned int kUpdateRate = 100;
constexpr int kGoalSamples = 5;
constexpr rc::Duration kJoin = rc::milliseconds(1000);
constexpr std::size_t kJoints = hc::kJoints;

// The arm_hw interface names (arm_hw/interfaces.hpp), in the order this controller claims them.
constexpr std::array<const char*, 5> kArmFields{"manager", "session", "generation", "hold_until_ns",
                                                "request_id"};
constexpr std::array<const char*, 4> kPermitFields{"manager", "session", "generation",
                                                   "expires_ns"};
constexpr std::array<const char*, 4> kSetpointFields{"manager", "session", "generation", "seq"};

// Command interface indices.
constexpr std::size_t kCmdArm = kJoints;
constexpr std::size_t kCmdPermit = kCmdArm + 2 * kArmFields.size();
constexpr std::size_t kCmdPresent = kCmdPermit + 2 * kPermitFields.size();
constexpr std::size_t kCmdSetpoint = kCmdPresent + 1;
constexpr std::size_t kCmdDigest = kCmdSetpoint + 2 * kSetpointFields.size();
constexpr std::size_t kCommandCount = kCmdDigest + 1;

// State interface indices.
constexpr std::size_t kStVelocity = kJoints;
constexpr std::size_t kStVerdict = 2 * kJoints;
constexpr std::size_t kStArmState = kStVerdict + 1;
constexpr std::size_t kStArmedRequestId = kStArmState + 1;
constexpr std::size_t kStAppliedSeq = kStArmedRequestId + 2;
constexpr std::size_t kStFaults = kStAppliedSeq + 2;
constexpr std::size_t kStStop = kStFaults + 1;
constexpr std::size_t kStSampledAt = kStStop + kJoints;
constexpr std::size_t kStEvalOrdinal = kStSampledAt + 2;
constexpr std::size_t kStEvaluatedSeq = kStEvalOrdinal + 2;
constexpr std::size_t kStEvaluatedNs = kStEvaluatedSeq + 2;
constexpr std::size_t kStEvalDigest = kStEvaluatedNs + 2;
constexpr std::size_t kStFeedbackDigest = kStEvalDigest + 1;
constexpr std::size_t kStateCount = kStFeedbackDigest + 1;

std::atomic<testing::Clock> g_clock{nullptr};
std::atomic<testing::UpdateHook> g_update_hook{nullptr};
std::atomic<bool> g_pinned{false};
// The name fail_next_set armed: its length is published last, 0 for none.
std::array<char, 128> g_fail_name{};
std::atomic<std::size_t> g_fail_length{0};
// Any object of this library: dladdr names the library that holds it.
const char g_anchor = 0;

// Marks this plugin library RTLD_NODELETE: a later dlclose leaves it mapped.
void pin_library() {
  Dl_info info{};
  if (::dladdr(&g_anchor, &info) == 0 || info.dli_fname == nullptr) return;
  // The handle is never closed.
  if (::dlopen(info.dli_fname, RTLD_NOW | RTLD_NOLOAD | RTLD_NODELETE) != nullptr) {
    g_pinned.store(true);
  }
}

std::uint64_t join(std::uint32_t lo, std::uint32_t hi) {
  return (static_cast<std::uint64_t>(hi) << 32U) | static_cast<std::uint64_t>(lo);
}
std::uint32_t lo_of(std::uint64_t v) { return static_cast<std::uint32_t>(v & 0xFFFF'FFFFULL); }
std::uint32_t hi_of(std::uint64_t v) { return static_cast<std::uint32_t>(v >> 32U); }

}  // namespace

void testing::set_clock(testing::Clock clock) { g_clock.store(clock); }
void testing::set_update_hook(testing::UpdateHook hook) { g_update_hook.store(hook); }

void testing::fail_next_set(std::string_view name) {
  g_fail_length.store(0, std::memory_order_release);
  if (name.empty() || name.size() > g_fail_name.size()) return;
  std::memcpy(g_fail_name.data(), name.data(), name.size());
  g_fail_length.store(name.size(), std::memory_order_release);
}

PermitTrajectoryController::PermitTrajectoryController() = default;

PermitTrajectoryController::~PermitTrajectoryController() {
  // A thread still running after its second may outlive this object; its code is in this
  // library, which must then stay mapped.
  if (io_ && !io_->finish(kJoin)) pin_library();
  io_.reset();
}

bool PermitTrajectoryController::library_pinned() { return g_pinned.load(); }

rc::MonoTime PermitTrajectoryController::now() {
  if (const testing::Clock clock = g_clock.load()) return clock();
  return rc::SystemMonotonicClock{}.now();
}

std::uint64_t PermitTrajectoryController::link_epoch() const { return io_ ? io_->epoch() : 0; }
std::uint64_t PermitTrajectoryController::received() const { return io_ ? io_->received() : 0; }
std::uint64_t PermitTrajectoryController::trace_write_failures() const {
  return io_ ? io_->write_failures() : 0;
}

PermitTrajectoryController::CallbackReturn PermitTrajectoryController::fail(
    const std::string& reason) {
  last_error_ = reason;
  RCLCPP_ERROR(get_node()->get_logger(), "%s", reason.c_str());
  return CallbackReturn::FAILURE;
}

PermitTrajectoryController::CallbackReturn PermitTrajectoryController::on_init() {
  try {
    auto node = get_node();
    // No defaults: each one must be given (on_configure fails otherwise).
    node->declare_parameter("joints", rclcpp::ParameterType::PARAMETER_STRING_ARRAY);
    node->declare_parameter("ipc_path", rclcpp::ParameterType::PARAMETER_STRING);
    node->declare_parameter("trace_path", rclcpp::ParameterType::PARAMETER_STRING);
    for (const char* name : {"v_max", "a_max", "continuity_tol", "goal_tol"}) {
      node->declare_parameter(name, rclcpp::ParameterType::PARAMETER_DOUBLE);
    }
    node->declare_parameter("position_min", rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY);
    node->declare_parameter("position_max", rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "parameters: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

ci::InterfaceConfiguration PermitTrajectoryController::command_interface_configuration() const {
  return {ci::interface_configuration_type::INDIVIDUAL, command_names_};
}

ci::InterfaceConfiguration PermitTrajectoryController::state_interface_configuration() const {
  return {ci::interface_configuration_type::INDIVIDUAL, state_names_};
}

bool PermitTrajectoryController::load_parameters(tc::CoreConfig& config) {
  auto node = get_node();
  const auto get = [&](const char* name, auto& out) {
    try {
      return node->get_parameter(name, out);
    } catch (const std::exception&) {
      return false;  // declared without a value
    }
  };
  const auto refuse = [&](const std::string& reason) {
    fail(reason);
    return false;
  };
  std::vector<std::string> joints;
  std::string ipc_path;
  std::string trace_path;
  std::vector<double> lo;
  std::vector<double> hi;
  if (!get("joints", joints)) return refuse("parameter joints is missing");
  if (!get("ipc_path", ipc_path) || ipc_path.empty()) {
    return refuse("parameter ipc_path is missing");
  }
  if (!get("trace_path", trace_path) || trace_path.empty()) {
    return refuse("parameter trace_path is missing");
  }
  const std::array<std::pair<const char*, double*>, 4> limits{
      {{"v_max", &config.v_max},
       {"a_max", &config.a_max},
       {"continuity_tol", &config.continuity_tol},
       {"goal_tol", &config.goal_tol}}};
  for (const auto& [name, out] : limits) {
    if (!get(name, *out)) return refuse(std::string("parameter ") + name + " is missing");
  }
  if (!get("position_min", lo) || !get("position_max", hi)) {
    return refuse("parameters position_min and position_max are required");
  }
  const std::set<std::string> distinct(joints.begin(), joints.end());
  if (joints.size() != kJoints || distinct.size() != kJoints ||
      std::any_of(joints.begin(), joints.end(), [](const std::string& j) { return j.empty(); })) {
    return refuse("joints must name six distinct joints");
  }
  if (lo.size() != kJoints || hi.size() != kJoints) {
    return refuse("position_min and position_max must have six values each");
  }
  std::copy(lo.begin(), lo.end(), config.position_min.begin());
  std::copy(hi.begin(), hi.end(), config.position_max.begin());
  joints_ = joints;
  return true;
}

PermitTrajectoryController::CallbackReturn PermitTrajectoryController::on_configure(
    const rclcpp_lifecycle::State& /*previous*/) {
  if (io_) return fail("the previous I/O thread still runs; clean up first");
  if (get_update_rate() != kUpdateRate) {
    return fail("update_rate must be " + std::to_string(kUpdateRate) + ", got " +
                std::to_string(get_update_rate()));
  }
  tc::CoreConfig config{};
  config.period = rc::Duration{1'000'000'000 / kUpdateRate};
  config.goal_samples = kGoalSamples;
  if (!load_parameters(config)) return CallbackReturn::FAILURE;
  std::unique_ptr<tc::ControllerCore> core;
  try {
    core = std::make_unique<tc::ControllerCore>(config);
  } catch (const std::invalid_argument& e) {
    return fail(std::string("invalid limits: ") + e.what());
  }

  command_names_.clear();
  state_names_.clear();
  for (const std::string& j : joints_) command_names_.push_back(j + "/position");
  const auto wide = [&](const char* gpio, const auto& fields) {
    for (const char* f : fields) {
      command_names_.push_back(std::string(gpio) + "/" + f + "_lo");
      command_names_.push_back(std::string(gpio) + "/" + f + "_hi");
    }
  };
  wide("arm", kArmFields);
  wide("permit", kPermitFields);
  command_names_.emplace_back("permit/present");
  wide("setpoint", kSetpointFields);
  command_names_.emplace_back("seal/digest");
  for (const std::string& j : joints_) state_names_.push_back(j + "/position");
  for (const std::string& j : joints_) state_names_.push_back(j + "/velocity");
  state_names_.emplace_back("hal/verdict");
  state_names_.emplace_back("hal/arm_state");
  for (const char* f : {"armed_request_id", "applied_seq"}) {
    state_names_.push_back(std::string("hal/") + f + "_lo");
    state_names_.push_back(std::string("hal/") + f + "_hi");
  }
  state_names_.emplace_back("hal/faults");
  for (std::size_t n = 1; n <= kJoints; ++n) {
    state_names_.push_back("hal/stop_status_" + std::to_string(n));
  }
  for (const char* f : {"sampled_at_ns", "eval_ordinal", "evaluated_seq", "evaluated_ns"}) {
    state_names_.push_back(std::string("hal/") + f + "_lo");
    state_names_.push_back(std::string("hal/") + f + "_hi");
  }
  state_names_.emplace_back("hal/eval_digest");
  state_names_.emplace_back("hal/feedback_digest");

  std::string ipc_path;
  std::string trace_path;
  std::ignore = get_node()->get_parameter("ipc_path", ipc_path);
  std::ignore = get_node()->get_parameter("trace_path", trace_path);
  std::string error;
  std::unique_ptr<IoThread> io =
      IoThread::start(IoConfig{ipc_path, trace_path, ::geteuid(), &now}, &error);
  if (!io) return fail(error);
  core_ = std::move(core);
  io_ = std::move(io);
  core_->set_trace_sink(&PermitTrajectoryController::sink, this);
  // D7: a Hello must carry an instance above every one this controller has seen, also in an
  // earlier configure cycle.
  if (instance_floor_) core_->raise_instance_floor(*instance_floor_);
  last_tx_.reset();
  last_error_.clear();
  return CallbackReturn::SUCCESS;
}

void PermitTrajectoryController::sink(void* context, const tc::TraceRecord& record) {
  static_cast<PermitTrajectoryController*>(context)->trace(record);
}

void PermitTrajectoryController::trace(const tc::TraceRecord& record) {
  // A full ring drops the record and counts it; after finish() nothing would write it, so it is
  // refused and counted here (both in Status.trace_drops).
  if (io_ && !io_->stopping()) {
    io_->trace().push(record);
  } else {
    ++trace_refused_;
  }
}

PermitTrajectoryController::CallbackReturn PermitTrajectoryController::on_activate(
    const rclcpp_lifecycle::State& /*previous*/) {
  if (!core_ || !io_) return fail("not configured");
  // After a failed cleanup the thread is ending: nothing would carry the link's drop or the trace.
  if (!io_->serving()) return fail("the I/O thread is ending; clean up again before activating");
  if (command_interfaces_.size() != kCommandCount || state_interfaces_.size() != kStateCount) {
    return fail("the claimed interfaces do not match the configuration");
  }
  read_view();
  // The output starts at the measured positions, so they must be one sealed feedback sample.
  if (!view_.feedback_sealed) {
    return fail("no sealed hal feedback sample to start from; activate again");
  }
  core_->on_activate(view_.measured);
  last_tx_.reset();
  // The inert transaction: no arm, no permit, no setpoint identity, seal/digest 0.
  hc::CommandTransaction inert{};
  inert.setpoint.snapshot.position = view_.measured;
  torn_writes_ += static_cast<std::uint64_t>(write_transaction(inert, 0));
  trace(tc::LifecycleRecord{tc::LifecycleEvent::kActivate});
  last_error_.clear();
  return CallbackReturn::SUCCESS;
}

PermitTrajectoryController::CallbackReturn PermitTrajectoryController::on_deactivate(
    const rclcpp_lifecycle::State& /*previous*/) {
  release();
  return CallbackReturn::SUCCESS;
}

void PermitTrajectoryController::release() {
  if (command_interfaces_.size() == kCommandCount) {
    hc::CommandTransaction tx{};
    if (last_tx_) {
      // The last setpoint repeated, with no permit and no arm request, sealed.
      tx = last_tx_->tx;
      tx.arm = {};
      tx.permit = {};
    } else {
      tx.setpoint.snapshot.position = view_.measured;
    }
    const std::uint32_t digest = hc::is_inert(tx) ? 0U : hc::transaction_digest(tx);
    torn_writes_ += static_cast<std::uint64_t>(write_transaction(tx, digest));
  }
  trace(tc::LifecycleRecord{tc::LifecycleEvent::kDeactivate});
}

PermitTrajectoryController::CallbackReturn PermitTrajectoryController::finish_io() {
  if (io_ && !io_->finish(kJoin)) {
    return fail("the I/O thread did not end within 1 s; retry");
  }
  io_.reset();
  if (core_) {
    if (const std::optional<std::uint64_t> seen = core_->highest_instance()) {
      instance_floor_ = std::max(instance_floor_.value_or(0), *seen);
    }
  }
  core_.reset();
  last_error_.clear();
  return CallbackReturn::SUCCESS;
}

PermitTrajectoryController::CallbackReturn PermitTrajectoryController::on_cleanup(
    const rclcpp_lifecycle::State& /*previous*/) {
  return finish_io();
}

PermitTrajectoryController::CallbackReturn PermitTrajectoryController::on_shutdown(
    const rclcpp_lifecycle::State& previous) {
  // rclcpp_lifecycle goes from Active to shutdown without on_deactivate: release here.
  if (previous.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) release();
  return finish_io();
}

void PermitTrajectoryController::read_view() {
  // A value that cannot be read now keeps the one read before (a stale evaluation record then
  // fails its ordinal check).
  // A 64-bit value is taken only with both its halves, so it never joins halves of two samples.
  const auto u32 = [&](std::size_t i) {
    return state_interfaces_[i].get_optional<std::uint32_t>();
  };
  const auto u8 = [&](std::size_t i) { return state_interfaces_[i].get_optional<std::uint8_t>(); };
  const auto u64 = [&](std::size_t i) -> std::optional<std::uint64_t> {
    const std::optional<std::uint32_t> lo = u32(i);
    const std::optional<std::uint32_t> hi = u32(i + 1);
    if (!lo || !hi) return std::nullopt;
    return join(*lo, *hi);
  };
  tc::HalView& v = view_;
  for (std::size_t j = 0; j < kJoints; ++j) {
    v.velocity[j] =
        state_interfaces_[kStVelocity + j].get_optional<double>().value_or(v.velocity[j]);
    v.stop[j] = u8(kStStop + j).value_or(v.stop[j]);
  }
  v.eval.verdict = u8(kStVerdict).value_or(v.eval.verdict);
  v.faults = u32(kStFaults).value_or(v.faults);
  v.eval.ordinal = u64(kStEvalOrdinal).value_or(v.eval.ordinal);
  v.eval.seq = u64(kStEvaluatedSeq).value_or(v.eval.seq);
  v.eval.ns = u64(kStEvaluatedNs).value_or(v.eval.ns);
  v.eval.digest = u32(kStEvalDigest).value_or(v.eval.digest);

  // The positions, hal/arm_state, armed_request_id, applied_seq and sampled_at are one feedback
  // sample (D9 hold freeze, D12 goal samples).
  // It is taken only when every value of it was read in this update and hal/feedback_digest seals
  // them; otherwise the view keeps the last sealed sample, marked unsealed.
  hc::FeedbackSample f{};
  bool read = true;
  for (std::size_t j = 0; j < kJoints; ++j) {
    const std::optional<double> q = state_interfaces_[j].get_optional<double>();
    read = read && q.has_value();
    f.position[j] = q.value_or(0.0);
  }
  const std::optional<std::uint8_t> arm_state = u8(kStArmState);
  const std::optional<std::uint64_t> armed_request_id = u64(kStArmedRequestId);
  const std::optional<std::uint64_t> applied_seq = u64(kStAppliedSeq);
  const std::optional<std::uint64_t> sampled_at = u64(kStSampledAt);
  const std::optional<std::uint32_t> digest = u32(kStFeedbackDigest);
  read = read && arm_state && armed_request_id && applied_seq && sampled_at && digest;
  if (read) {
    f.arm_state = *arm_state;
    f.armed_request_id = *armed_request_id;
    f.applied_seq = *applied_seq;
    f.sampled_at_ns = *sampled_at;
  }
  v.feedback_sealed = read && *digest == hc::feedback_digest(f);
  if (v.feedback_sealed) {
    v.measured = f.position;
    v.arm_state = f.arm_state;
    v.armed_request_id = f.armed_request_id;
    v.applied_seq = f.applied_seq;
    v.sampled_at = rc::MonoTime{std::bit_cast<std::int64_t>(f.sampled_at_ns)};
  }
}

bool PermitTrajectoryController::fail_requested(std::size_t index) const {
  std::size_t length = g_fail_length.load(std::memory_order_acquire);
  if (length == 0) return false;
  const std::string& name = command_names_[index];
  if (name.size() != length || std::memcmp(name.data(), g_fail_name.data(), length) != 0) {
    return false;
  }
  return g_fail_length.compare_exchange_strong(length, 0, std::memory_order_acq_rel);
}

bool PermitTrajectoryController::put(std::size_t index, std::uint32_t value) {
  if (fail_requested(index)) return false;
  return command_interfaces_[index].set_value(value);
}

bool PermitTrajectoryController::put8(std::size_t index, std::uint8_t value) {
  if (fail_requested(index)) return false;
  return command_interfaces_[index].set_value(value);
}

bool PermitTrajectoryController::put_double(std::size_t index, double value) {
  if (fail_requested(index)) return false;
  return command_interfaces_[index].set_value(value);
}

int PermitTrajectoryController::write_transaction(const hc::CommandTransaction& tx,
                                                  std::uint32_t digest) {
  int failed = 0;
  const auto wide = [&](std::size_t index, std::uint64_t value) {
    failed += put(index, lo_of(value)) ? 0 : 1;
    failed += put(index + 1, hi_of(value)) ? 0 : 1;
  };
  for (std::size_t j = 0; j < kJoints; ++j) {
    failed += put_double(j, tx.setpoint.snapshot.position[j]) ? 0 : 1;
  }
  wide(kCmdArm, tx.arm.id.manager.value);
  wide(kCmdArm + 2, tx.arm.id.session.value);
  wide(kCmdArm + 4, tx.arm.id.generation.value);
  wide(kCmdArm + 6, tx.arm.hold_until_ns);
  wide(kCmdArm + 8, tx.arm.request_id);
  wide(kCmdPermit, tx.permit.id.manager.value);
  wide(kCmdPermit + 2, tx.permit.id.session.value);
  wide(kCmdPermit + 4, tx.permit.id.generation.value);
  wide(kCmdPermit + 6, tx.permit.expires_ns);
  failed += put8(kCmdPresent, tx.permit.present) ? 0 : 1;
  wide(kCmdSetpoint, tx.setpoint.id.manager.value);
  wide(kCmdSetpoint + 2, tx.setpoint.id.session.value);
  wide(kCmdSetpoint + 4, tx.setpoint.id.generation.value);
  wide(kCmdSetpoint + 6, tx.setpoint.snapshot.source_seq);
  // v5 D14: last, over the values intended, whatever was actually written.
  failed += put(kCmdDigest, digest) ? 0 : 1;
  return failed;
}

ci::return_type PermitTrajectoryController::update(const rclcpp::Time& /*time*/,
                                                   const rclcpp::Duration& /*period*/) {
  // Time is the controller's monotonic clock, never the controller manager's (spec §5).
  const rc::MonoTime t = now();
  std::uint64_t observed = io_->epoch();
  core_->observe_epoch(observed);
  if (const testing::UpdateHook hook = g_update_hook.load(std::memory_order_relaxed)) hook();
  RxRing& rx = io_->rx();
  for (std::size_t k = 0; k < tc::kRxSlots; ++k) {
    // Read in place: a record can hold a whole trajectory.
    const tc::RxRecord* r = rx.front();
    if (r == nullptr) break;
    // Epochs only rise and records arrive in order: a record of a newer epoch than the one read
    // above (a new owner accepted since) moves the observed epoch before it is taken, so the new
    // owner's Hello is never discarded as stale.
    if (r->epoch > observed) {
      observed = r->epoch;
      core_->observe_epoch(observed);
    }
    core_->accept(r->epoch, r->header, r->message, t);
    rx.pop();
  }
  // D6: the link may have dropped (or a new owner been accepted) since the epoch was read.
  // The epoch read again now is at least every drained record's, and a change revokes what was
  // taken under the older one, so no transaction of this update carries a dropped owner's arm,
  // permit or trajectory.
  if (const std::uint64_t current = io_->epoch(); current > observed) {
    observed = current;
    core_->observe_epoch(observed);
  }
  if (core_->link_refused()) io_->refuse_link(observed);

  read_view();
  const tc::Output out = core_->update(view_, t);
  int failed = 0;
  if (out.tx) {
    failed = write_transaction(out.tx->tx, out.tx->digest);
    last_tx_ = *out.tx;
    if (failed > 0) core_->write_failed();
  }
  torn_writes_ += static_cast<std::uint64_t>(failed);
  last_cycle_ = core_->cycle_record();
  last_cycle_.torn = failed > 0;
  trace(last_cycle_);

  // R5: the transport counters are the shell's.
  mi::Status s = core_->status();
  s.torn_writes = torn_writes_;
  s.status_overwrites = io_->status().overwrites();
  s.refused_connections = io_->refused_connections();
  s.link_drops = io_->link_drops();
  // Records the full ring dropped, refused while the I/O thread ended, or lost after it (exit's
  // trace_overflow counts the first and the last).
  s.trace_drops = io_->trace().dropped() + trace_refused_ + io_->write_failures();
  // Tagged with the epoch this update ran under: the I/O thread drops it once that link is gone.
  io_->status().write(EpochStatus{observed, s});
  return ci::return_type::OK;
}

}  // namespace permit_trajectory_controller

extern "C" void permit_trajectory_controller_testing_set_io_hook(
    permit_trajectory_controller::testing::IoHook hook) {
  permit_trajectory_controller::testing::set_io_hook(hook);
}

extern "C" int permit_trajectory_controller_testing_io_states_alive() {
  return permit_trajectory_controller::testing::io_states_alive();
}

extern "C" bool permit_trajectory_controller_testing_library_pinned() {
  return permit_trajectory_controller::PermitTrajectoryController::library_pinned();
}

PLUGINLIB_EXPORT_CLASS(permit_trajectory_controller::PermitTrajectoryController,
                       controller_interface::ControllerInterface)
