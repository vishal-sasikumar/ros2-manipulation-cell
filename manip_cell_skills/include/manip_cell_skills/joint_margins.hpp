#pragma once

#include <string>
#include <vector>

namespace manip_cell_skills
{

struct JointLimit
{
  std::string name;
  double lower;  // radians
  double upper;  // radians
};

struct JointMargin
{
  std::string name;
  double margin;  // radians to the nearest limit, negative if past it
};

/// Return the distance from a position to the nearest limit of the joint.
double joint_margin(double position, const JointLimit & limit);

/// Return the joint that is closest to one of its limits.
/// Throws std::invalid_argument if the inputs are empty, differ in size
/// or contain a position that is not a finite number.
JointMargin closest_to_limit(
  const std::vector<double> & positions, const std::vector<JointLimit> & limits);

}  // namespace manip_cell_skills
