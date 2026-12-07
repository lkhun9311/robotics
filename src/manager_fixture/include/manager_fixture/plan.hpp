// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <vector>

#include "runtime_core/time.hpp"

namespace manager_fixture {

using Joints = std::array<double, 6>;

// The plan values the fixture sends with (E3d-1 Task 5).
inline constexpr double kPlanVPeak = 0.4;
inline constexpr double kPlanAccel = 2.0;

// A synchronised rest-to-rest move from `start` to `target`, sampled every `period`.
// Every joint follows the same normalised trapezoidal (or triangular) profile, scaled by its own
// distance, so the joint that moves furthest sets the time.
// The duration is rounded up to whole periods and the profile is refit to it, so the last sample
// is exactly `target`.
// Point 0 is exactly `start`.
// On the grid, extended by one rest sample at each end, every joint keeps |dq|/T <= v_peak and
// |d2q|/T^2 <= a.
// A move of zero distance is the single point `start`.
// Throws std::invalid_argument for a non-positive or non-finite v_peak, a or period, or a
// non-finite joint value.
std::vector<Joints> plan_rest_to_rest(const Joints& start, const Joints& target, double v_peak,
                                      double a, runtime_core::Duration period);

}  // namespace manager_fixture
