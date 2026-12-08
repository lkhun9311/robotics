// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <vector>

#include "manager_fixture/plan.hpp"

namespace mf = manager_fixture;
namespace rc = runtime_core;

namespace {

constexpr double kT = 0.01;

// The grid limits of every joint over the plan, extended by one rest sample at each end.
void expect_within_limits(const mf::Joints& start, const std::vector<mf::Joints>& plan) {
  std::vector<mf::Joints> grid;
  grid.push_back(start);
  grid.insert(grid.end(), plan.begin(), plan.end());
  grid.push_back(plan.back());
  for (std::size_t j = 0; j < 6; ++j) {
    for (std::size_t k = 1; k < grid.size(); ++k) {
      const double v = std::abs(grid[k][j] - grid[k - 1][j]) / kT;
      EXPECT_LE(v, mf::kPlanVPeak) << "joint " << j << " step " << k;
    }
    for (std::size_t k = 2; k < grid.size(); ++k) {
      const double acc = std::abs(grid[k][j] - 2 * grid[k - 1][j] + grid[k - 2][j]) / (kT * kT);
      EXPECT_LE(acc, mf::kPlanAccel) << "joint " << j << " step " << k;
    }
  }
}

}  // namespace

TEST(Plan, RestToRestWithinLimitsOnGrid) {
  const std::vector<std::pair<mf::Joints, mf::Joints>> moves = {
      // Trapezoidal: long enough to cruise.
      {{0, 0, 0, 0, 0, 0}, {1.2, -0.5, 0.3, 0, 0.9, -1.1}},
      // Triangular: never reaches v_peak.
      {{0.1, 0.2, 0.3, 0.4, 0.5, 0.6}, {0.12, 0.2, 0.29, 0.4, 0.5, 0.6}},
      // One joint only, a tiny move.
      {{0, 0, 0, 0, 0, 0}, {0, 0, 0, 1e-9, 0, 0}},
      // Backwards, off-grid duration.
      {{1.0, 1.0, 1.0, 1.0, 1.0, 1.0}, {0.3333, -0.77, 1.0, 0.5, 0.123456789, 0.0}},
  };
  for (const auto& [start, target] : moves) {
    const auto plan =
        mf::plan_rest_to_rest(start, target, mf::kPlanVPeak, mf::kPlanAccel, rc::milliseconds(10));
    ASSERT_GE(plan.size(), 2U);
    ASSERT_LE(plan.size(), 512U);
    EXPECT_EQ(plan.front(), start);
    // Exactly the target, bit for bit.
    EXPECT_EQ(plan.back(), target);
    expect_within_limits(start, plan);
  }
}

TEST(Plan, MovesAtThePeakWhenTheMoveIsLong) {
  // A 1.2 rad move at 0.4 rad/s, 2 rad/s^2 takes 3.2 s, so 321 points.
  // Rounding may cost one more period, never fewer.
  const mf::Joints start{};
  const mf::Joints target{1.2, 0, 0, 0, 0, 0};
  const auto plan =
      mf::plan_rest_to_rest(start, target, mf::kPlanVPeak, mf::kPlanAccel, rc::milliseconds(10));
  EXPECT_GE(plan.size(), 321U);
  EXPECT_LE(plan.size(), 322U);
  double fastest = 0;
  for (std::size_t k = 1; k < plan.size(); ++k) {
    fastest = std::max(fastest, (plan[k][0] - plan[k - 1][0]) / kT);
  }
  EXPECT_GT(fastest, 0.39);
}

TEST(Plan, ZeroMoveIsOnePoint) {
  const mf::Joints here{0.5, -0.25, 0, 1, 2, -3};
  const auto plan =
      mf::plan_rest_to_rest(here, here, mf::kPlanVPeak, mf::kPlanAccel, rc::milliseconds(10));
  ASSERT_EQ(plan.size(), 1U);
  EXPECT_EQ(plan[0], here);
}

TEST(Plan, RefusesBadLimits) {
  const mf::Joints a{};
  const mf::Joints b{1, 0, 0, 0, 0, 0};
  EXPECT_THROW(mf::plan_rest_to_rest(a, b, 0, 2, rc::milliseconds(10)), std::invalid_argument);
  EXPECT_THROW(mf::plan_rest_to_rest(a, b, 0.4, -1, rc::milliseconds(10)), std::invalid_argument);
  EXPECT_THROW(mf::plan_rest_to_rest(a, b, 0.4, 2, rc::Duration{0}), std::invalid_argument);
  mf::Joints nan = b;
  nan[3] = std::nan("");
  EXPECT_THROW(mf::plan_rest_to_rest(a, nan, 0.4, 2, rc::milliseconds(10)), std::invalid_argument);
}

// R5-L5: a move longer than the trajectory limit is refused before its points are allocated.
// 1e12 rad at 0.4 rad/s is 2.5e14 periods, about 12 PB of points.
TEST(Plan, RefusesAMoveLongerThanTheLimitBeforeAllocating) {
  const mf::Joints start{};
  for (const double far : {1e12, 1e300}) {
    mf::Joints target{};
    target[0] = far;
    EXPECT_THROW(
        mf::plan_rest_to_rest(start, target, mf::kPlanVPeak, mf::kPlanAccel, rc::milliseconds(10)),
        std::length_error)
        << far;
  }
}

// #47: under no point limit (SIZE_MAX) a move of 2^54 or 2^64 periods is refused before any point
// is allocated.
// Past 2^53 a period count is no longer exact in a double, and 2^64 itself does not fit size_t.
// 0.4 rad/s on a 10 ms grid is 250 periods per radian.
TEST(Plan, RefusesAPeriodCountADoubleCannotHold) {
  const mf::Joints start{};
  for (const double far : {0x1p54 / 250, 0x1p64 / 250}) {
    mf::Joints target{};
    target[0] = far;
    try {
      (void)mf::plan_rest_to_rest(start, target, mf::kPlanVPeak, mf::kPlanAccel,
                                  rc::milliseconds(10), SIZE_MAX);
      ADD_FAILURE() << far << " rad: planned";
    } catch (const std::length_error& e) {
      EXPECT_NE(std::string(e.what()).find("plan_rest_to_rest"), std::string::npos)
          << far << " rad: " << e.what();
    } catch (const std::exception& e) {
      ADD_FAILURE() << far << " rad: " << typeid(e).name() << ": " << e.what();
    }
  }
}

// #47: a limit of no points refuses even the one-point move of zero distance.
TEST(Plan, ZeroPointLimitRefusesTheZeroMove) {
  const mf::Joints here{0.5, -0.25, 0, 1, 2, -3};
  EXPECT_THROW(
      mf::plan_rest_to_rest(here, here, mf::kPlanVPeak, mf::kPlanAccel, rc::milliseconds(10), 0),
      std::length_error);
  EXPECT_EQ(
      mf::plan_rest_to_rest(here, here, mf::kPlanVPeak, mf::kPlanAccel, rc::milliseconds(10), 1)
          .size(),
      1U);
}

// The limit is on points, the target included: the 1.2 rad move of 321 or 322 points is refused
// under a limit of 320 and planned under 322.
TEST(Plan, PointLimitCountsEveryPoint) {
  const mf::Joints start{};
  const mf::Joints target{1.2, 0, 0, 0, 0, 0};
  const auto plan = [&](std::size_t limit) {
    return mf::plan_rest_to_rest(start, target, mf::kPlanVPeak, mf::kPlanAccel,
                                 rc::milliseconds(10), limit);
  };
  EXPECT_THROW(plan(320), std::length_error);
  const std::size_t points = plan(322).size();
  EXPECT_EQ(plan(points).size(), points);
  EXPECT_THROW(plan(points - 1), std::length_error);
}
