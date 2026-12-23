#include "manip_cell_skills/pick_place_node.hpp"

namespace manip_cell_skills
{

PickPlaceNode::PickPlaceNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("pick_place_node", options)
{
  // Declare every parameter once, using the defaults from the Workspace struct.
  const Workspace defaults;
  declare_parameter("workspace.frame", defaults.frame);
  declare_parameter("workspace.min_reach", defaults.min_reach);
  declare_parameter("workspace.max_reach", defaults.max_reach);
  declare_parameter("workspace.min_height", defaults.min_height);
  declare_parameter("workspace.max_height", defaults.max_height);
}

PickPlaceNode::CallbackReturn PickPlaceNode::on_configure(const rclcpp_lifecycle::State &)
{
  Workspace workspace;
  workspace.frame = get_parameter("workspace.frame").as_string();
  workspace.min_reach = get_parameter("workspace.min_reach").as_double();
  workspace.max_reach = get_parameter("workspace.max_reach").as_double();
  workspace.min_height = get_parameter("workspace.min_height").as_double();
  workspace.max_height = get_parameter("workspace.max_height").as_double();

  if (const auto problem = find_workspace_problem(workspace)) {
    RCLCPP_ERROR(get_logger(), "Bad workspace parameters: %s", problem->c_str());
    return CallbackReturn::FAILURE;  // The node stays unconfigured.
  }

  workspace_ = workspace;
  RCLCPP_INFO(
    get_logger(), "Configured: reach %.2f to %.2f m, height %.2f to %.2f m",
    workspace_.min_reach, workspace_.max_reach,
    workspace_.min_height, workspace_.max_height);
  return CallbackReturn::SUCCESS;
}

PickPlaceNode::CallbackReturn PickPlaceNode::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Active");
  return CallbackReturn::SUCCESS;
}

PickPlaceNode::CallbackReturn PickPlaceNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Inactive");
  return CallbackReturn::SUCCESS;
}

PickPlaceNode::CallbackReturn PickPlaceNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  workspace_ = Workspace{};
  RCLCPP_INFO(get_logger(), "Cleaned up");
  return CallbackReturn::SUCCESS;
}

}  // namespace manip_cell_skills
