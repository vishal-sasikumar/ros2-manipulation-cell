#include "manip_cell_skills/grasp_poses.hpp"

namespace manip_cell_skills
{

geometry_msgs::msg::Pose hand_pose_above_part(
  const geometry_msgs::msg::Pose & part, double height)
{
  geometry_msgs::msg::Pose hand;
  hand.position = part.position;
  hand.position.z += height + kHandToFingertips;

  // Turn the part's frame by 180 degrees around x, so that the hand points down.
  // This is the quaternion product q * (1, 0, 0, 0), written out.
  const auto & q = part.orientation;
  hand.orientation.x = q.w;
  hand.orientation.y = q.z;
  hand.orientation.z = -q.y;
  hand.orientation.w = -q.x;
  return hand;
}

}  // namespace manip_cell_skills
