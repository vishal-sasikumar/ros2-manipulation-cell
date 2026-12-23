#include <gtest/gtest.h>

#include <limits>
#include <string>

#include "manip_cell_skills/goal_checks.hpp"

using manip_cell_skills::find_goal_problem;
using manip_cell_skills::find_workspace_problem;
using manip_cell_skills::Workspace;
using Goal = manip_cell_interfaces::action::PickPlace::Goal;

namespace
{

geometry_msgs::msg::PoseStamped make_pose(double x, double y, double z)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "world";
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = z;
  pose.pose.orientation.w = 1.0;
  return pose;
}

Goal make_valid_goal()
{
  Goal goal;
  goal.object_id = "part_green";
  goal.pick_pose = make_pose(0.5, 0.0, 0.23);
  goal.place_pose = make_pose(0.5, 0.3, 0.23);
  return goal;
}

}  // namespace

TEST(GoalChecks, AcceptsValidGoal)
{
  EXPECT_EQ(find_goal_problem(make_valid_goal(), Workspace{}), std::nullopt);
}

TEST(GoalChecks, RejectsEmptyObjectId)
{
  auto goal = make_valid_goal();
  goal.object_id = "";
  EXPECT_EQ(find_goal_problem(goal, Workspace{}), "object_id is empty");
}

TEST(GoalChecks, RejectsWrongFrame)
{
  auto goal = make_valid_goal();
  goal.pick_pose.header.frame_id = "camera";
  EXPECT_EQ(
    find_goal_problem(goal, Workspace{}), "pick_pose: frame must be 'world', got 'camera'");
}

TEST(GoalChecks, RejectsPositionOutOfReach)
{
  auto goal = make_valid_goal();
  goal.place_pose.pose.position.x = 2.0;
  EXPECT_EQ(find_goal_problem(goal, Workspace{}), "place_pose: position is out of reach");
}

TEST(GoalChecks, RejectsPositionBelowTable)
{
  auto goal = make_valid_goal();
  goal.pick_pose.pose.position.z = 0.1;
  EXPECT_EQ(find_goal_problem(goal, Workspace{}), "pick_pose: height is outside the workspace");
}

TEST(GoalChecks, RejectsNanPosition)
{
  auto goal = make_valid_goal();
  goal.pick_pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(find_goal_problem(goal, Workspace{}), "pick_pose: position is not a finite number");
}

TEST(GoalChecks, RejectsZeroQuaternion)
{
  auto goal = make_valid_goal();
  goal.pick_pose.pose.orientation.w = 0.0;
  EXPECT_EQ(
    find_goal_problem(goal, Workspace{}), "pick_pose: orientation is not a unit quaternion");
}

TEST(WorkspaceChecks, AcceptsDefaults)
{
  EXPECT_EQ(find_workspace_problem(Workspace{}), std::nullopt);
}

TEST(WorkspaceChecks, RejectsSwappedHeights)
{
  Workspace workspace;
  workspace.min_height = 0.9;
  EXPECT_EQ(find_workspace_problem(workspace), "min_height must be below max_height");
}
