// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "hal_contract/records.hpp"
#include "hal_contract/transaction.hpp"
#include "manager_ipc/messages.hpp"
#include "runtime_core/time.hpp"
#include "trajectory_core/trace_record.hpp"

// The controller's rules without ROS (spec §4, §6.2, §6.3): adoption identity, admission,
// spacing, permit relay and the sealed command transaction.
//
// The ROS shell calls, once per update:
//   observe_epoch(LinkOwner epoch), accept() for each queued RX record in order, observe_epoch()
//   again with the epoch read after the drain, update(), then writes every command interface of
//   Output::tx with seal/digest last, calls write_failed() if any of those writes failed, and reads
//   cycle_record() and status().
// After construction and on_activate(), accept() and update() do not allocate, lock or do I/O;
// the trace sink, if set, is called synchronously from them.
//
// Rules, in the words of the E3d-1 plan:
//   D6   records of an epoch other than the one last observed are discarded and counted; on a new
//        epoch the adoption, trajectory, pending arm and permit are cleared, and from the first
//        update of that epoch until a new adoption every transaction is a revocation: present 0,
//        arm fields 0, the previous setpoint identity and positions, a new seq each update.
//   D7   a Hello's manager instance must exceed every instance seen before; for the current
//        instance Arm.request_id, Trajectory.request_seq and Trajectory.trajectory_id strictly
//        increase; a violation is kReplay and changes nothing.
//        Every message of an epoch whose Hello was refused is kReplay.
//   D9   an accepted Arm is adopted in the same update (following, setpoint = measured);
//        when the HAL reports armed with the forwarded request id, the hold freezes to that
//        update's measured position (holding), traced once as hold_freeze.
//        Only a feedback sample the shell read whole and found sealed (HalView::feedback_sealed)
//        freezes the hold; otherwise following goes on to the next update.
//   D10  forwarded request id = max(now, last + 1), never 0.
//   D11  admission checks, in order: replay, identity, accept_by, period, count, finite, position
//        limits, continuity with the current output, grid velocity and acceleration over [output,
//        output, point 0, ..., last point, last point], end_limit, state holding or final_hold.
//        The output stands still before point 0, so the step into point 0 is checked as an
//        acceleration from rest (continuity_tol may exceed a_max T^2).
//        A request that passes the replay check raises the high-water marks whatever follows.
//   D12  a fresh transaction whose positions differ from the previous fresh one is written only
//        period/2 after it; otherwise the update repeats the previous transaction (same seq and
//        positions) with the current arm and permit fields (suppressed).
//        The first transaction of an adoption is never suppressed, so a setpoint never carries
//        an identity other than the adopted one, nor positions from before the adoption.
//        holding and final_hold write a fresh seq every update with identical positions.
//        executing writes one point per confirmed point: a point counts as applied only when an
//        accepted evaluation record names its seq with kSend or kDuplicate.
//        Until then every update writes the same transaction again (same seq and positions, the
//        current arm and permit fields, resealed).
//        A confirmed point is never written with a new seq, though a D12-suppressed update may
//        repeat it unchanged (the HAL answers kDuplicate).
//        A refused point is never skipped and never gets a new seq.
//        The period/2 spacing of the next point counts from the last write of the point, the
//        re-sends included, because the HAL may apply it at any of them.
//        The terminal point confirmed before end_limit, the same update enters final_hold.
//        end_limit reached first gives end_limit_exceeded, which repeats the last confirmed
//        transaction (R6), or the hold written before point 0 when no point was confirmed.
//        A confirmation taken at or after end_limit still counts, so the transaction repeated is
//        the point it confirmed, the terminal one included: the HAL applied it.
//        Status.output is the positions of the transaction repeated.
//        Status.point_index is the last confirmed point.
//        Status.progress_seq is the last transaction counted as written: a torn write
//        (write_failed()) is not counted.
//        goal_reached only in final_hold, once hal applied_seq reaches the terminal seq, after
//        goal_samples fresh samples (strictly rising sampled_at) all within goal_tol.
//        An update whose feedback sample is not sealed counts no sample and resets no count.
//   D13  the newest Permit is relayed unchanged whatever its identity (R4: its int64 expiry's
//        bits, unaltered); Revoke and a new epoch clear it.
//   D14  an evaluation record is accepted when sealed and newer than the last one accepted (the
//        first sealed one after activation is the baseline).
//        One past a gap in the ordinals is the new baseline, and the gap is counted
//        (Status.hal_eval_gaps); an older or repeated ordinal is not accepted.
//        A newer ordinal must not be evaluated earlier than the last record accepted.
//        The hardware restarts its ordinals at each of its activations, which ros2_control allows
//        while this controller stays active: a record at or below the last ordinal but evaluated
//        later than the last record accepted is the new activation's baseline (not a gap).
namespace trajectory_core {

using hal_contract::Joints;

struct CoreConfig {
  runtime_core::Duration period{runtime_core::milliseconds(10)};
  double v_max{1.0};
  double a_max{10.0};
  double continuity_tol{1e-3};
  double goal_tol{0.01};
  int goal_samples{5};
  Joints position_min{};
  Joints position_max{};
};

// The HAL's evaluation record of the previous write() (hal/eval_*).
struct EvalRecord {
  std::uint64_t ordinal{0};
  std::uint64_t seq{0};
  std::uint64_t ns{0};
  std::uint8_t verdict{0};
  std::uint32_t digest{0};
};

// What the controller reads from the joints and the hal/* state interfaces.
// arm_state is hal/arm_state (hal_contract::ArmState values; 2 is armed).
// measured, arm_state, armed_request_id, applied_seq and sampled_at are one feedback sample
// (hal_contract::FeedbackSample).
// feedback_sealed is true when the shell read every value of it in this update and
// hal/feedback_digest sealed them; otherwise those fields hold the last sealed sample and the core
// takes no goal sample and freezes no hold from them.
struct HalView {
  bool feedback_sealed{false};
  Joints measured{};
  Joints velocity{};
  EvalRecord eval{};
  std::uint8_t arm_state{0};
  std::uint64_t armed_request_id{0};
  std::uint64_t applied_seq{0};
  std::uint32_t faults{0};
  runtime_core::MonoTime sampled_at{};
  std::array<std::uint8_t, kJoints> stop{};
};

struct SealedTransaction {
  hal_contract::CommandTransaction tx{};
  std::uint32_t digest{0};
  std::uint64_t trajectory_id{0};  // the admitted trajectory the positions come from, 0 for a hold
  std::uint32_t point_index{0};
};

struct Output {
  // nullopt only before the first adoption after activation.
  std::optional<SealedTransaction> tx{};
};

// Called synchronously from accept() (admit, reject) and update() (hold_freeze).
using TraceSink = void (*)(void* context, const TraceRecord& record);

class ControllerCore {
 public:
  // Throws std::invalid_argument on a non-finite value, a non-positive period, v_max or a_max, a
  // negative tolerance, goal_samples < 1, or position_min[j] >= position_max[j].
  explicit ControllerCore(CoreConfig config);

  void set_trace_sink(TraceSink sink, void* context);

  // Clears adoption, arm, permit and trajectory, starts the output at `measured`, and makes the
  // next sealed evaluation record the baseline.
  // The epoch, the link's manager instance, the replay marks, the seq and the forwarded request id
  // are kept.
  void on_activate(const Joints& measured);
  void observe_epoch(std::uint64_t epoch);
  void accept(std::uint64_t epoch, const manager_ipc::Header& header,
              const manager_ipc::ManagerMessage& message, runtime_core::MonoTime now);
  Output update(const HalView& view, runtime_core::MonoTime now);
  // A command interface write of the transaction the last update() returned failed (v5 D16).
  // The HAL may have refused that torn transaction (its digest mismatched) or applied it (the
  // failed write targeted an interface that already held the intended value).
  // Status does not count it: the last transaction and the output go back to what that update
  // found.
  // A hold or a following transaction is treated as not written: the time of the last fresh write
  // and the adoption's first-write mark go back too, and the next update writes a fresh seq.
  // A torn transaction before any write counted since activation is still revoked after a link
  // drop (D6), under its own identity and positions, since its arm and permit may stand.
  // A trajectory point stays unconfirmed until an evaluation record names its seq (D12): the next
  // update writes it again under the same seq if the HAL refused it, and the next point if the HAL
  // applied it.
  void write_failed();

  // The core-owned fields; the transport counters (torn_writes, status_overwrites,
  // refused_connections, link_drops, trace_drops) are left 0 for the shell to fill (R5).
  manager_ipc::Status status() const;
  CycleRecord cycle_record() const { return cycle_; }

  // Records discarded because their epoch was not the observed one (D6).
  std::uint64_t discarded() const { return discarded_; }
  // The current epoch's Hello carried a manager instance at or below one seen before (D7): the
  // shell drops the link.
  bool link_refused() const { return link_refused_; }

  // The highest manager instance a Hello was accepted from (D7), if any.
  std::optional<std::uint64_t> highest_instance() const;
  // A later Hello must carry an instance above `instance` (D7: above every instance this
  // controller has seen, also across a new configure that rebuilds the core).
  // Lowers nothing.
  void raise_instance_floor(std::uint64_t instance);

 private:
  using State = manager_ipc::OutputState;

  void reject(RejectReason reason, const manager_ipc::Header& header,
              const hal_contract::AuthorityId& id, std::uint64_t trajectory_id);
  void on_hello(const manager_ipc::Header& header);
  void on_arm(const manager_ipc::Header& header, const manager_ipc::Arm& arm,
              runtime_core::MonoTime now);
  void on_trajectory(const manager_ipc::Header& header, const manager_ipc::Trajectory& t,
                     runtime_core::MonoTime now);
  std::optional<RejectReason> check(const manager_ipc::Trajectory& t,
                                    runtime_core::MonoTime now) const;
  void clear_authority();
  void emit(const TraceRecord& record);
  void fill_fields(hal_contract::CommandTransaction& tx) const;
  void seal(SealedTransaction& s) const;
  void evaluate_goal(const HalView& view);
  void fill_cycle(const HalView& view, runtime_core::MonoTime now, const Output& out,
                  bool suppressed, bool eval_ok);
  // D12: takes the confirmation of the pending point from this update's accepted evaluation record.
  // The terminal point confirmed before end_limit enters final_hold; at or after it, it does not.
  void confirm(bool eval_ok, runtime_core::MonoTime now);

  // What counted as written when an update began; write_failed() puts it back.
  struct Written {
    SealedTransaction last{};
    Joints output{};
    runtime_core::MonoTime fresh_at{};
    bool adoption_unwritten{false};
    bool since_activation{false};
  };

  // Members are ordered by size, not by topic, so the class carries no padding.
  // 8-byte values.
  TraceSink sink_{nullptr};
  void* sink_context_{nullptr};
  std::uint64_t epoch_{0};             // the epoch last observed (D6)
  std::uint64_t discarded_{0};         // records of another epoch (D6)
  std::uint64_t highest_instance_{0};  // replay marks (D7)
  std::uint64_t highest_request_id_{0};
  std::uint64_t highest_request_seq_{0};
  std::uint64_t highest_trajectory_id_{0};
  std::uint64_t manager_request_id_{0};  // the adopted Arm's own request id
  std::uint64_t last_forwarded_{0};      // D10
  std::uint64_t seq_{0};                 // the last fresh setpoint seq
  std::uint64_t trajectory_id_{0};       // the admitted trajectory
  std::uint64_t terminal_seq_{0};        // the seq that carried its last point
  std::uint64_t ordinal_{0};             // updates since construction
  std::uint64_t rejected_{0};
  std::uint64_t last_reject_msg_seq_{0};
  std::uint64_t eval_gaps_{0};  // records accepted over a gap in their ordinals (v5 D14)
  // Status.hal_sends_after_foreign: kSend on a write made at or after the first write since the
  // adoption that relayed a permit for another identity, whatever permit it carried.
  std::uint64_t sends_after_foreign_{0};
  // Status.hal_refusals_foreign: kIdentityMismatch on a write whose own permit was foreign.
  std::uint64_t refusals_foreign_{0};
  std::uint64_t unattributed_{0};  // records of no known write (Status.hal_evals_unattributed)
  runtime_core::MonoTime last_fresh_at_{};  // when the last fresh transaction was written
  runtime_core::MonoTime end_limit_{};
  runtime_core::MonoTime last_goal_sample_{};
  runtime_core::MonoTime last_update_{};

  // Aggregates.
  std::optional<std::uint64_t> link_manager_{};  // the instance whose Hello this epoch accepted
  std::optional<hal_contract::AuthorityId> adopted_{};
  EvalRecord last_eval_{};  // the last accepted evaluation record (v5 D14)
  hal_contract::ArmFields arm_{};
  hal_contract::PermitFields permit_{};  // the newest permit, relayed unchanged (D13)
  Joints output_{};                      // the positions of the last fresh transaction
  Joints hold_{};                        // the frozen hold target (D9)
  CoreConfig config_;
  HalView last_view_{};
  SealedTransaction last_{};       // the last transaction written, fresh or repeated
  SealedTransaction pending_{};    // the point written and not yet confirmed (D12)
  SealedTransaction confirmed_{};  // the last confirmed point, or the hold before point 0 (R6)
  SealedTransaction torn_{};       // a torn write before any write counted since activation
  Written before_{};               // the written state the current update started from
  CycleRecord cycle_{};
  // The admitted trajectory, stored in place (512 x 6 doubles).
  std::array<manager_ipc::Point, manager_ipc::kMaxPoints> points_{};

  // Smaller values.
  std::uint32_t count_{0};
  std::uint32_t next_index_{0};  // the point to write next, or the pending one
  int goal_count_{0};
  std::uint16_t origin_{0};
  RejectReason last_reject_{};
  bool link_refused_{false};
  bool seen_instance_{false};
  bool adoption_unwritten_{false};  // adopted, no fresh transaction of the adoption written yet
  State state_{State::kIdle};
  bool written_since_activation_{false};
  bool torn_since_activation_{false};  // torn_ holds a transaction the HAL may have applied
  bool has_pending_{false};  // pending_ holds next_index_'s transaction, not yet confirmed
  bool goal_reached_{false};
  bool eval_baseline_{false};
  bool eval_ok_{false};     // the last update accepted its evaluation record
  bool sent_point_{false};  // the last update wrote the pending point, fresh or again
  // A write since the adoption relayed a permit for another identity than its setpoint.
  bool foreign_relayed_{false};

  // The writes since the last accepted evaluation record, oldest first, each with what a verdict on
  // it means; a record is attributed to the write of its seq only when every such write agrees.
  struct WriteNote {
    std::uint64_t seq{0};
    hal_contract::PermitFields permit{};
    bool foreign{false};        // its permit named another identity than its setpoint
    bool after_foreign{false};  // made at or after the first foreign write of the adoption
  };
  static constexpr std::size_t kWriteNotes = 8;
  std::array<WriteNote, kWriteNotes> notes_{};
  std::size_t note_count_{0};
};

}  // namespace trajectory_core
