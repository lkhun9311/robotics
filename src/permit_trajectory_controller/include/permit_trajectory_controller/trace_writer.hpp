// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>

#include "trajectory_core/trace_record.hpp"

// The controller trace (stream `controller` of tools/oracle/oracle/bpath_schema.py, v5 D16): one
// JSON object per line, its record kind in "kind".
//
//   cycle       {t_ns, ordinal, epoch, written, suppressed, seq, manager, session, generation,
//                output_state, trajectory_id, point_index, positions[6], measured_urad[6],
//                permit_present, permit_manager, permit_session, permit_generation,
//                permit_expires_ns, forwarded_request_id, hal_eval_ok, hal_eval_ordinal,
//                hal_eval_seq, hal_eval_ns, hal_verdict, hal_applied_seq, hal_sampled_ns,
//                hal_arm_state, torn}                                  one per update
//   lifecycle   {event: activate|deactivate}
//   link        {t_ns, event: up|down|refused, reason, old_epoch, new_epoch}   by the I/O thread
//   admit       {trajectory_id, manager, session, generation, link_session, msg_seq}
//   reject      {reason, trajectory_id, manager, session, generation, link_session, msg_seq}
//   hold_freeze {generation, measured_urad[6], hal_sampled_ns}
//   exit        {t_ns, trace_overflow}                                 last
//
// Enumerations are written as names (output_state, event, reason).
// A position is a JSON number that always parses as a float (%.17g, ".0" added when needed);
// a non-finite one is null.
// hal_eval_ns is written as the signed instant the HAL evaluated at, as the `hal` stream does.
// The functions write into a caller's buffer and never allocate; each returns the length written
// (with the newline), or 0 when the buffer is too small.
namespace permit_trajectory_controller {

inline constexpr std::size_t kLineBytes = 2048;

const char* to_string(trajectory_core::LinkEvent event);
const char* to_string(manager_ipc::OutputState state);

std::size_t format_record(const trajectory_core::TraceRecord& record, char* out, std::size_t size);
std::size_t format_link(std::int64_t t_ns, trajectory_core::LinkEvent event, const char* reason,
                        std::uint64_t old_epoch, std::uint64_t new_epoch, char* out,
                        std::size_t size);
std::size_t format_exit(std::int64_t t_ns, std::uint64_t trace_overflow, char* out,
                        std::size_t size);

}  // namespace permit_trajectory_controller
