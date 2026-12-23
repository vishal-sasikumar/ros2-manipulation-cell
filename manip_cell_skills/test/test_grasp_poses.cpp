#include <gtest/gtest.h>

#include <cmath>

#include "manip_cell_skills/grasp_poses.hpp"

using manip_cell_skills::hand_pose_above_part;
using manip_cell_skills::kHandToFingertips;

TEST(GraspPoses, PutsFingertipsAboveThePart)
{
  geometry_msgs::msg::Pose part;
  part.position.x = 0.5;
  part.position.y = -0.1;
  part.position.z = 0.23;
  part.orientation.w = 1.0;

  const auto hand = hand_pose_above_part(part, 0.1);
  EXPECT_DOUBLE_EQ(hand.position.x, 0.5);
  EXPECT_DOUBLE_EQ(hand.position.y, -0.1);
  EXPECT_NEAR(hand.position.z, 0.33 + kHandToFingertips, 1e-9);
}

TEST(GraspPoses, PointsDownAndTurnsWithThePart)
{
  // A part turned by 30 degrees around the vertical axis.
  const double half_angle = 15.0 * M_PI / 180.0;
  geometry_msgs::msg::Pose part;
  part.orientation.z = std::sin(half_angle);
  part.orientation.w = std::cos(half_angle);

  const auto q = hand_pose_above_part(part, 0.0).orientation;
  // The z part of the hand's z axis: -1 means straight down.
  EXPECT_NEAR(1.0 - 2.0 * (q.x * q.x + q.y * q.y), -1.0, 1e-9);
  // The hand's x axis must point the same way as the part's x axis.
  EXPECT_NEAR(1.0 - 2.0 * (q.y * q.y + q.z * q.z), std::cos(2 * half_angle), 1e-9);
  EXPECT_NEAR(2.0 * (q.x * q.y + q.w * q.z), std::sin(2 * half_angle), 1e-9);
}
