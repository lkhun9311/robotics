// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "manager_fixture/json_trace.hpp"
#include "manager_fixture/plan.hpp"
#include "manager_ipc/messages.hpp"
#include "runtime_core/ids.hpp"
#include "runtime_core/permit.hpp"
#include "runtime_core/permit_issuer.hpp"
#include "runtime_core/policy.hpp"
#include "runtime_core/time.hpp"

// A minimal manager for the trajectory controller (v5 D17).
// Pure and clock-injected: every method takes the time and returns the messages to send, and the
// caller does the socket I/O.
namespace manager_fixture {

// The controller's update period T (E3d-1 values).
inline constexpr runtime_core::Duration kPeriod{10'000'000};
// ARMING confirms only when the output holds within this of the measured position.
inline constexpr double kHoldTolerance = 1e-3;
// hal_contract::ArmState::kArmed as relayed in Status.hal_arm_state.
inline constexpr std::uint8_t kHalArmed = 2;
// scenario_begin.harness_version: the shape of this trace.
inline constexpr std::uint64_t kHarnessVersion = 1;

struct ManagerConfig {
  runtime_core::ManagerInstance manager{};
  runtime_core::Duration lease{runtime_core::milliseconds(48)};
  // How long after a permit this manager still renews it; unset means for the lease.
  // It never lengthens a permit: every permit sent lasts one lease.
  // The trace declares it as the lease, so the oracle refuses a run that renewed for longer.
  std::optional<runtime_core::Duration> renew_for{};
  runtime_core::Duration renew_feedback_age{runtime_core::milliseconds(40)};
  runtime_core::Duration hold{runtime_core::milliseconds(1000)};
  runtime_core::Duration accept_window{runtime_core::milliseconds(100)};
  runtime_core::Duration end_margin{runtime_core::milliseconds(500)};
  bool renew{true};
};

// One message to send, with the header it is sent under.
// The trace record that names it is already written and flushed when an Outgoing exists.
struct Outgoing {
  manager_ipc::Header header;
  manager_ipc::ManagerMessage message;
};

// Every method returns the messages to send, in order.
// A record that precedes a send (arm_requested, permit_issued, permit_revoked, trajectory_sent) is
// written before the Outgoing is made; if the write fails nothing is returned, scenario_failed is
// attempted and the core is failed for good.
// A refused policy transition fails the scenario the same way.
class ManagerCore {
 public:
  ManagerCore(ManagerConfig config, JsonTrace& trace);

  // scenario_begin: the first record of the trace.
  bool begin(std::string_view scenario, runtime_core::MonoTime now);
  // scenario_end: the last record of the trace.
  bool end(runtime_core::MonoTime now);
  // Records scenario_failed with `reason` and fails the core.
  void fail(std::string_view reason, runtime_core::MonoTime now);

  // A new link: link_up, then Hello with msg_seq 0; the first start also takes the policy to READY.
  std::vector<Outgoing> start(runtime_core::MonoTime now);
  // The link closed: link_down; nothing more is sent on it.
  void link_down(std::string_view reason, runtime_core::MonoTime now);

  // Traces the status; confirms ARMING (then issues the permit) or renews once in ENABLED.
  // Both need feedback no older than renew_feedback_age.
  // ARMING not confirmed before the Arm's hold_until fails the scenario with a reason that names
  // the newest status: arming_timeout:not_confirmed, arming_timeout:stale_feedback, or
  // arming_timeout:confirmed_at_hold_until.
  std::vector<Outgoing> on_status(const manager_ipc::Status& status, runtime_core::MonoTime now);
  // The same deadline without a status: a controller that stays connected but silent fails at the
  // first call at or after hold_until, the reason naming the newest status (none: not_confirmed).
  // True when this call failed the scenario.
  bool check_arming_deadline(runtime_core::MonoTime now);
  // From READY: kEnableRequest, then an Arm for a new session and generation.
  // From ENABLED: the one-step re-arm (kTrajectoryDone, kStopConfirmed, kEnableRequest), which
  // needs the newest status to be final_hold with goal_reached.
  std::vector<Outgoing> arm(runtime_core::MonoTime now);
  // A rest-to-rest plan from the newest status's output to `target` under the armed identity.
  std::vector<Outgoing> send_trajectory(const Joints& target, runtime_core::MonoTime now);
  // Revoke: renewal stops, and from ENABLED the policy takes kDisableRequest.
  std::vector<Outgoing> revoke(runtime_core::MonoTime now);
  // The trajectory `trajectory_id` again, exactly as it was first sent (a replay).
  std::vector<Outgoing> resend_trajectory(std::uint64_t trajectory_id, runtime_core::MonoTime now);
  // A one-point trajectory at the current output under the previous arming's identity, with fresh
  // request_seq and trajectory_id.
  std::vector<Outgoing> stale_authority_trajectory(runtime_core::MonoTime now);
  // A permit for a generation that was never armed; renewal stops.
  std::vector<Outgoing> foreign_permit(runtime_core::MonoTime now);
  // A permit for someone else's identity (the bypass scenario's copy), expiring after one lease.
  std::vector<Outgoing> copied_permit(const manager_ipc::AuthorityId& id,
                                      runtime_core::MonoTime now);

  bool failed() const { return failed_; }
  runtime_core::RobotState state() const { return policy_.state(); }
  const std::optional<manager_ipc::Status>& last_status() const { return last_status_; }
  // True when the newest status has feedback young enough to enable on at `now`.
  bool feedback_fresh(runtime_core::MonoTime now) const {
    return last_status_ && fresh_feedback(*last_status_, now);
  }
  // The identity of the current arming (zero before the first).
  manager_ipc::AuthorityId authority() const;
  const std::optional<runtime_core::MotionPermit>& permit() const { return permit_; }
  std::uint64_t link_session() const { return link_session_; }
  std::uint64_t last_trajectory_id() const { return trajectory_counter_; }

 private:
  bool write(const JsonRecord& record);
  manager_ipc::Header next_header(runtime_core::MonoTime now);
  bool policy(runtime_core::PolicyEvent event, const runtime_core::PolicyPreconditions& pre,
              runtime_core::MonoTime now);
  bool confirms_arming(const manager_ipc::Status& s) const;
  bool fresh_feedback(const manager_ipc::Status& s, runtime_core::MonoTime now) const;
  std::vector<Outgoing> enable_and_arm(runtime_core::MonoTime now);
  std::vector<Outgoing> send_permit(const runtime_core::MotionPermit& permit,
                                    runtime_core::MonoTime now);
  std::vector<Outgoing> send_trajectory_message(const manager_ipc::Trajectory& t,
                                                runtime_core::MonoTime now);
  bool usable() const { return !failed_ && linked_; }

  ManagerConfig config_;
  JsonTrace& trace_;
  runtime_core::PolicyStateMachine policy_;
  runtime_core::IdAllocator ids_;
  runtime_core::PermitIssuer issuer_;

  // The time of the newest call, for a scenario_failed written after a failed write.
  runtime_core::MonoTime last_write_time_{};
  bool failed_{false};
  bool linked_{false};
  bool renew_{true};
  std::uint64_t link_session_{0};
  std::uint64_t next_msg_seq_{0};

  runtime_core::SessionId session_{};
  runtime_core::Generation generation_{};
  std::optional<manager_ipc::AuthorityId> previous_;
  std::uint64_t request_counter_{0};
  std::uint64_t request_seq_counter_{0};
  std::uint64_t trajectory_counter_{0};
  std::uint64_t arm_request_id_{0};
  runtime_core::MonoTime arming_deadline_{};  // the hold_until of the newest Arm

  std::optional<runtime_core::MotionPermit> permit_;
  std::optional<manager_ipc::Status> last_status_;
  std::map<std::uint64_t, manager_ipc::Trajectory> sent_;
};

}  // namespace manager_fixture
