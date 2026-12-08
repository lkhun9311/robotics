// SPDX-License-Identifier: Apache-2.0
#include "manager_fixture/plan.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace manager_fixture {

namespace {

// Distance travelled at time t of a rest-to-rest profile of duration tf, acceleration a and cruise
// speed v (v / a <= tf / 2).
double profile(double t, double tf, double v, double a, double distance) {
  const double ta = v / a;
  if (t <= 0) return 0;
  if (t >= tf) return distance;
  if (t < ta) return 0.5 * a * t * t;
  if (t <= tf - ta) return 0.5 * a * ta * ta + v * (t - ta);
  const double left = tf - t;
  return distance - 0.5 * a * left * left;
}

// The plan sampled at n periods, the last point exactly the target.
// Empty when no profile with acceleration a covers `distance` in exactly n periods.
std::vector<Joints> sample(const Joints& start, const Joints& target, double distance, double a,
                           double period_s, std::size_t n) {
  const double tf = static_cast<double>(n) * period_s;
  // distance = v * (tf - v / a): the slower root is the cruise speed.
  const double disc = a * a * tf * tf - 4 * a * distance;
  if (disc < 0) return {};
  const double v = 0.5 * (a * tf - std::sqrt(disc));
  std::vector<Joints> points(n + 1);
  for (std::size_t k = 0; k <= n; ++k) {
    const double s = profile(static_cast<double>(k) * period_s, tf, v, a, distance) / distance;
    for (std::size_t j = 0; j < start.size(); ++j) {
      points[k][j] = start[j] + s * (target[j] - start[j]);
    }
  }
  points.front() = start;
  points.back() = target;
  return points;
}

// The limits on the grid extended by one rest sample at each end, checked exactly as a consumer
// would, so rounding can never leave a step above a limit.
// The extended grid is indexed in place rather than copied.
// GCC 13 cannot bound the size of a copy through vector::insert here, and its Release build
// fails on -Wstringop-overflow (#54).
bool within(const Joints& start, const std::vector<Joints>& points, double v_peak, double a,
            double period_s) {
  if (points.empty()) return false;
  const std::size_t count = points.size() + 2;
  const auto grid = [&](std::size_t k) -> const Joints& {
    if (k == 0) return start;
    return k <= points.size() ? points[k - 1] : points.back();
  };
  for (std::size_t j = 0; j < start.size(); ++j) {
    for (std::size_t k = 1; k < count; ++k) {
      if (std::abs(grid(k)[j] - grid(k - 1)[j]) / period_s > v_peak) return false;
      if (k >= 2 &&
          std::abs(grid(k)[j] - 2 * grid(k - 1)[j] + grid(k - 2)[j]) / (period_s * period_s) > a) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace

std::vector<Joints> plan_rest_to_rest(const Joints& start, const Joints& target, double v_peak,
                                      double a, runtime_core::Duration period,
                                      std::size_t max_points) {
  if (!(std::isfinite(v_peak) && v_peak > 0) || !(std::isfinite(a) && a > 0) || period.ns <= 0) {
    throw std::invalid_argument("plan_rest_to_rest: v_peak, a and period must be positive");
  }
  double distance = 0;
  for (std::size_t j = 0; j < start.size(); ++j) {
    if (!std::isfinite(start[j]) || !std::isfinite(target[j])) {
      throw std::invalid_argument("plan_rest_to_rest: a joint value is not finite");
    }
    distance = std::max(distance, std::abs(target[j] - start[j]));
  }
  if (max_points < 1) {
    throw std::length_error("plan_rest_to_rest: the move needs more points than the limit");
  }
  if (distance == 0) return {start};
  const double period_s = static_cast<double>(period.ns) * 1e-9;
  // The shortest time: trapezoidal when the move is long enough to reach v_peak, else triangular.
  const double t_min = distance >= v_peak * v_peak / a ? distance / v_peak + v_peak / a
                                                       : 2 * std::sqrt(distance / a);
  // Rounding may put the exact minimum a hair above a whole period, which the tolerance absorbs;
  // the check below then decides.
  double periods = std::max(1.0, std::ceil(t_min / period_s - 1e-9));
  // The profile accelerates at a hair below `a`, so rounding in the samples cannot push a second
  // difference over it; a longer duration lowers the speed, so a few more periods satisfy both.
  const double a_fit = a * (1 - 1e-9);
  for (std::size_t tries = 0; tries < 1000; ++tries, periods += 1) {
    // A plan of n periods has n + 1 points.
    // The count is checked in floating point, before any point is allocated and before the cast,
    // which a huge or infinite count would overflow.
    if (!(periods + 1 <= static_cast<double>(max_points))) {
      throw std::length_error("plan_rest_to_rest: the move needs more points than the limit");
    }
    // Past 2^53 a double no longer counts periods exactly (periods += 1 may change nothing), and
    // near SIZE_MAX the limit itself rounds up to 2^64, which no size_t holds (#47).
    if (!(periods < 0x1p53)) {
      throw std::length_error("plan_rest_to_rest: the move needs more periods than a plan counts");
    }
    const auto n = static_cast<std::size_t>(periods);
    auto points = sample(start, target, distance, a_fit, period_s, n);
    if (!points.empty() && within(start, points, v_peak, a, period_s)) return points;
  }
  throw std::invalid_argument("plan_rest_to_rest: no plan within the limits");
}

}  // namespace manager_fixture
