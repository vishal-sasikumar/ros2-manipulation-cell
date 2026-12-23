#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>
#include <vector>

#include "manip_cell_skills/joint_margins.hpp"

using manip_cell_skills::closest_to_limit;
using manip_cell_skills::joint_margin;
using manip_cell_skills::JointLimit;

const std::vector<JointLimit> kLimits{{"joint_a", -1.0, 1.0}, {"joint_b", -2.0, 0.0}};

TEST(JointMargins, MeasuresDistanceToNearestLimit)
{
  EXPECT_DOUBLE_EQ(joint_margin(0.0, kLimits[0]), 1.0);
  EXPECT_DOUBLE_EQ(joint_margin(0.75, kLimits[0]), 0.25);
  EXPECT_DOUBLE_EQ(joint_margin(-0.75, kLimits[0]), 0.25);
}

TEST(JointMargins, IsNegativePastTheLimit)
{
  EXPECT_DOUBLE_EQ(joint_margin(1.5, kLimits[0]), -0.5);
}

TEST(JointMargins, FindsTheJointClosestToItsLimit)
{
  const auto closest = closest_to_limit({0.5, -0.25}, kLimits);
  EXPECT_EQ(closest.name, "joint_b");
  EXPECT_DOUBLE_EQ(closest.margin, 0.25);
}

TEST(JointMargins, ThrowsOnBadInput)
{
  EXPECT_THROW(closest_to_limit({}, {}), std::invalid_argument);
  EXPECT_THROW(closest_to_limit({0.0}, kLimits), std::invalid_argument);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(closest_to_limit({nan, 0.0}, kLimits), std::invalid_argument);
}
