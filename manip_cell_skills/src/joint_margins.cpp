#include "manip_cell_skills/joint_margins.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

namespace manip_cell_skills
{

double joint_margin(double position, const JointLimit & limit)
{
  return std::min(position - limit.lower, limit.upper - position);
}

JointMargin closest_to_limit(
  const std::vector<double> & positions, const std::vector<JointLimit> & limits)
{
  if (positions.empty() || positions.size() != limits.size()) {
    throw std::invalid_argument("need one position for each joint limit");
  }

  JointMargin closest{"", std::numeric_limits<double>::infinity()};
  for (std::size_t i = 0; i < positions.size(); ++i) {
    if (!std::isfinite(positions[i])) {
      throw std::invalid_argument("position of " + limits[i].name + " is not finite");
    }
    const double margin = joint_margin(positions[i], limits[i]);
    if (margin < closest.margin) {
      closest = {limits[i].name, margin};
    }
  }
  return closest;
}

}  // namespace manip_cell_skills
