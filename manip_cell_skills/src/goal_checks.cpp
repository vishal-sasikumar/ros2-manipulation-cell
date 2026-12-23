#include "manip_cell_skills/goal_checks.hpp"

#include <cmath>

namespace manip_cell_skills
{

namespace
{

constexpr double kQuaternionTolerance = 0.01;

std::optional<std::string> find_pose_problem(
  const geometry_msgs::msg::PoseStamped & stamped, const Workspace & workspace)
{
  if (stamped.header.frame_id != workspace.frame) {
    return "frame must be '" + workspace.frame + "', got '" + stamped.header.frame_id + "'";
  }

  const auto & p = stamped.pose.position;
  const auto & q = stamped.pose.orientation;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
    return "position is not a finite number";
  }

  // A rotation is only valid if its quaternion has length 1.
  const double length = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  // Written as !(a <= b) so that a NaN length is also caught.
  if (!(std::abs(length - 1.0) <= kQuaternionTolerance)) {
    return "orientation is not a unit quaternion";
  }

  const double reach = std::hypot(p.x, p.y);
  if (reach < workspace.min_reach || reach > workspace.max_reach) {
    return "position is out of reach";
  }
  if (p.z < workspace.min_height || p.z > workspace.max_height) {
    return "height is outside the workspace";
  }
  return std::nullopt;
}

}  // namespace

std::optional<std::string> find_workspace_problem(const Workspace & workspace)
{
  if (workspace.frame.empty()) {
    return "frame is empty";
  }
  if (!(workspace.min_reach >= 0.0 && workspace.min_reach < workspace.max_reach)) {
    return "min_reach must be at least 0 and below max_reach";
  }
  if (!(workspace.min_height < workspace.max_height)) {
    return "min_height must be below max_height";
  }
  return std::nullopt;
}

std::optional<std::string> find_goal_problem(
  const manip_cell_interfaces::action::PickPlace::Goal & goal,
  const Workspace & workspace)
{
  if (goal.object_id.empty()) {
    return "object_id is empty";
  }
  if (const auto problem = find_pose_problem(goal.pick_pose, workspace)) {
    return "pick_pose: " + *problem;
  }
  if (const auto problem = find_pose_problem(goal.place_pose, workspace)) {
    return "place_pose: " + *problem;
  }
  return std::nullopt;
}

}  // namespace manip_cell_skills
