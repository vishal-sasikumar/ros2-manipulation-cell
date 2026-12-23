#pragma once

#include "geometry_msgs/msg/pose.hpp"

namespace manip_cell_skills
{

/// Distance from the panda_hand frame to the point between the fingertips.
constexpr double kHandToFingertips = 0.1034;  // metres

/// Return the pose of the hand that puts the fingertips `height` metres above
/// the centre of an upright part, pointing down and turned like the part.
geometry_msgs::msg::Pose hand_pose_above_part(
  const geometry_msgs::msg::Pose & part, double height);

}  // namespace manip_cell_skills
