#pragma once

#include "manip_cell_skills/goal_checks.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace manip_cell_skills
{

/// Runs the pick and place skill. It only accepts work while it is active.
class PickPlaceNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit PickPlaceNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// Read and check the parameters.
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;

  /// Start accepting work.
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;

  /// Stop accepting work.
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;

  /// Forget the settings, so the node can be configured again.
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

  const Workspace & workspace() const {return workspace_;}

private:
  Workspace workspace_;
};

}  // namespace manip_cell_skills
