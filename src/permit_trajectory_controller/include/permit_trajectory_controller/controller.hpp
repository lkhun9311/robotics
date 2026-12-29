// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "manager_ipc/messages.hpp"
#include "permit_trajectory_controller/io_thread.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "runtime_core/time.hpp"
#include "trajectory_core/core.hpp"
#include "trajectory_core/trace_record.hpp"

// permit_trajectory_controller/PermitTrajectoryController: the thin ros2_control shell around
// trajectory_core::ControllerCore with one manager IPC link in (io_thread.hpp) and one sealed
// command transaction out per update (spec §4, §6.2, §6.3; E3d-1 D2, D6, D8, D13, D21).
// It opens no ROS input: no subscription, no service, no action of its own.
//
// PARAMETERS (all required; on_configure fails on a missing or invalid one)
//   joints (6 names, the arm's joint order), ipc_path, trace_path, v_max, a_max, continuity_tol,
//   goal_tol, position_min (6), position_max (6) (the URDF command min/max per joint).
//   The controller's update_rate must be 100 (T = 10 ms).
//
// INTERFACES
//   command, claimed in this order: <joint>/position x6, arm/{manager,session,generation,
//   hold_until_ns,request_id}_{lo,hi}, permit/{manager,session,generation,expires_ns}_{lo,hi},
//   permit/present, setpoint/{manager,session,generation,seq}_{lo,hi}, seal/digest.
//   state: <joint>/position x6, <joint>/velocity x6, every hal/* state of arm_hw (interfaces.hpp).
//
// LIFECYCLE
//   on_configure  FAILURE unless update_rate is 100, there are six joints, the bounds and limits
//                 are valid, the listener is bound and the trace file is open; also FAILURE while
//                 a previous I/O thread still runs.
//   on_activate   FAILURE unless the I/O thread is serving; then
//                 ControllerCore::on_activate at the measured position, then the inert
//                 transaction (every integer interface 0, seal/digest 0) and a lifecycle record.
//   update()      observe the link epoch (and each newer epoch a record carries), drain at most 16
//                 RX records into the core, observe the link epoch again (a drop during the drain
//                 revokes in this update), read the joints and hal/*, ControllerCore::update, write
//                 every command interface with seal/digest last (the digest of the intended values,
//                 never read back), push the cycle record, publish the Status with the transport
//                 counters (R5).
//                 No allocation, lock, log or I/O; always OK (a policy event is never an ERROR).
//   on_deactivate the last transaction with present 0 and no arm request, sealed.
//   on_cleanup / on_shutdown  finish the I/O thread within 1 s; FAILURE while it runs.
//                 A failed cleanup is retryable.
//                 A failed shutdown is not: rcl_lifecycle ends it in Finalized.
//                 on_shutdown from Active first writes the on_deactivate transaction.
//                 After a failed cleanup the thread is ending: on_activate then fails.
//                 The highest manager instance seen is kept for the next configure (D7).
//   destructor    finishes the I/O thread within 1 s, otherwise detaches it and pins this plugin
//                 library (RTLD_NODELETE), as arm_hw::CanopenArmHw does with its worker.
namespace permit_trajectory_controller {

class PermitTrajectoryController : public controller_interface::ControllerInterface {
 public:
  using CallbackReturn = controller_interface::CallbackReturn;

  PermitTrajectoryController();
  PermitTrajectoryController(const PermitTrajectoryController&) = delete;
  PermitTrajectoryController& operator=(const PermitTrajectoryController&) = delete;
  ~PermitTrajectoryController() override;

  CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous) override;
  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;

  // ---- observation (tests) ----
  // The reason of the last failed transition; empty after a successful one.
  const std::string& last_error() const { return last_error_; }
  // The last update's cycle record.
  const trajectory_core::CycleRecord& last_cycle() const { return last_cycle_; }
  // The link epoch, and datagrams the I/O thread queued; 0 without an I/O thread.
  std::uint64_t link_epoch() const;
  std::uint64_t received() const;
  // Trace lines the I/O thread could not write; 0 without an I/O thread.
  std::uint64_t trace_write_failures() const;
  // Trace records refused because the I/O thread was ending.
  std::uint64_t trace_refused() const { return trace_refused_; }
  // True once a destructor had to keep this library loaded for an I/O thread that still ran.
  static bool library_pinned();

 private:
  bool load_parameters(trajectory_core::CoreConfig& config);
  CallbackReturn fail(const std::string& reason);
  CallbackReturn finish_io();
  void read_view();
  // Writes `tx` into the command interfaces, seal/digest (= `digest`) last.
  // Returns the number of writes that failed.
  int write_transaction(const hal_contract::CommandTransaction& tx, std::uint32_t digest);
  bool put(std::size_t index, std::uint32_t value);
  bool put8(std::size_t index, std::uint8_t value);
  bool put_double(std::size_t index, double value);
  bool fail_requested(std::size_t index) const;
  static void sink(void* context, const trajectory_core::TraceRecord& record);
  void trace(const trajectory_core::TraceRecord& record);
  // The last transaction with no permit and no arm request, sealed (deactivate, shutdown).
  void release();
  static runtime_core::MonoTime now();

  std::vector<std::string> joints_;
  std::vector<std::string> command_names_;
  std::vector<std::string> state_names_;
  std::string last_error_;
  std::unique_ptr<trajectory_core::ControllerCore> core_;
  std::unique_ptr<IoThread> io_;
  trajectory_core::HalView view_{};
  trajectory_core::CycleRecord last_cycle_{};
  std::optional<trajectory_core::SealedTransaction> last_tx_{};
  std::uint64_t torn_writes_{0};
  std::uint64_t trace_refused_{0};
  // The highest manager instance any earlier configure cycle accepted (D7).
  std::optional<std::uint64_t> instance_floor_{};
};

}  // namespace permit_trajectory_controller

// ---- test seam ----
namespace permit_trajectory_controller::testing {
// The clock the controller and its I/O thread read (CLOCK_MONOTONIC by default), with the same
// signature as arm_hw::testing::set_clock so one test clock drives both.
// nullptr restores CLOCK_MONOTONIC.
using Clock = runtime_core::MonoTime (*)();
void set_clock(Clock clock);
// The next write of the command interface named `name` (for example "permit/expires_ns_lo")
// fails as a busy handle would: the value is not written.
// One shot; an empty name clears it.
void fail_next_set(std::string_view name);
// Called in update() after the link epoch is read and before the RX ring is drained.
using UpdateHook = void (*)();
void set_update_hook(UpdateHook hook);
}  // namespace permit_trajectory_controller::testing

// The seams with C linkage, for a test that loads the plugin library with dlopen.
extern "C" void permit_trajectory_controller_testing_set_io_hook(
    permit_trajectory_controller::testing::IoHook hook);
extern "C" int permit_trajectory_controller_testing_io_states_alive();
extern "C" bool permit_trajectory_controller_testing_library_pinned();
