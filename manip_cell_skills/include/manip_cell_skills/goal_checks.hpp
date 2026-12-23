#pragma once

#include <optional>
#include <string>

#include "manip_cell_interfaces/action/pick_place.hpp"

namespace manip_cell_skills
{

/// The space the arm may work in, measured from the robot base.
struct Workspace
{
  std::string frame{"world"};
  double min_reach{0.3};   // metres, horizontal distance from the base
  double max_reach{0.75};  // metres
  double min_height{0.2};  // metres, the table top
  double max_height{0.8};  // metres
};

/// Return why the workspace settings make no sense, or std::nullopt if they do.
std::optional<std::string> find_workspace_problem(const Workspace & workspace);

/// Return why a goal is invalid, or std::nullopt if the goal is fine.
std::optional<std::string> find_goal_problem(
  const manip_cell_interfaces::action::PickPlace::Goal & goal,
  const Workspace & workspace);

}  // namespace manip_cell_skills
