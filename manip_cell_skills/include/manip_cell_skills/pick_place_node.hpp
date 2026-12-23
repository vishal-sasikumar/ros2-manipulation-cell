#pragma once

#include <atomic>
#include <memory>
#include <thread>

#include "manip_cell_interfaces/action/pick_place.hpp"
#include "manip_cell_skills/cell_diagnostics.hpp"
#include "manip_cell_skills/goal_checks.hpp"
#include "manip_cell_skills/phase_runner.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace manip_cell_skills
{

/// Runs the pick and place skill. It only accepts goals while it is active,
/// and only one goal at a time.
class PickPlaceNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using PickPlace = manip_cell_interfaces::action::PickPlace;
  using GoalHandle = rclcpp_action::ServerGoalHandle<PickPlace>;
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit PickPlaceNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~PickPlaceNode() override;

  /// Read and check the parameters, then create the action server.
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;

  /// Start accepting goals.
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;

  /// Stop accepting goals and stop the one that is running.
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;

  /// Remove the action server, so the node can be configured again.
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

  /// Stop the running goal before the node goes away.
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

  const Workspace & workspace() const {return workspace_;}

private:
  /// Create the MoveIt or dry-run version. Returns nullptr on failure.
  std::unique_ptr<PhaseRunner> make_phase_runner();

  rclcpp_action::GoalResponse handle_goal();
  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle);

  /// Run all phases of a goal and send its result. Runs in worker_.
  void execute(const std::shared_ptr<GoalHandle> goal_handle);
  PhaseResult run_phases(const std::shared_ptr<GoalHandle> goal_handle);

  /// Ask the running goal to stop and wait until it has.
  void stop_worker();

  std::unique_ptr<CellDiagnostics> diagnostics_;
  Workspace workspace_;
  std::unique_ptr<PhaseRunner> phase_runner_;
  rclcpp_action::Server<PickPlace>::SharedPtr server_;

  std::thread worker_;
  std::atomic<bool> busy_{false};  // a goal is running
  std::atomic<bool> stop_{false};  // the running goal must stop
};

}  // namespace manip_cell_skills
