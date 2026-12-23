#pragma once

#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "control_msgs/action/parallel_gripper_command.hpp"
#include "manip_cell_skills/phase_runner.hpp"
#include "moveit/move_group_interface/move_group_interface.hpp"
#include "moveit/planning_scene_interface/planning_scene_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace manip_cell_skills
{

struct ArmSettings
{
  double velocity_scaling{0.3};  // share of the maximum speed, 0 to 1
  double planning_time{5.0};     // seconds
  double approach_height{0.12};  // metres above the part
  std::vector<double> part_size{0.04, 0.04, 0.06};  // metres
};

/// Return why the settings make no sense, or std::nullopt if they do.
std::optional<std::string> find_settings_problem(const ArmSettings & settings);

/// Moves the arm with MoveIt and the fingers with the gripper controller.
class MoveItPhaseRunner : public PhaseRunner
{
public:
  /// Connect to MoveIt and the gripper. Throws std::runtime_error if one is missing.
  explicit MoveItPhaseRunner(const ArmSettings & settings);
  ~MoveItPhaseRunner() override;

  PhaseResult run(
    std::uint8_t phase, const Goal & goal, const std::function<bool()> & should_stop) override;

private:
  using StopCheck = std::function<bool()>;
  using GripperCommand = control_msgs::action::ParallelGripperCommand;
  using RobotTrajectory = moveit_msgs::msg::RobotTrajectory;

  PhaseResult approach(const Goal & goal, const StopCheck & should_stop);
  PhaseResult grasp(const Goal & goal, const StopCheck & should_stop);
  PhaseResult lift(const Goal & goal, const StopCheck & should_stop);
  PhaseResult place(const Goal & goal, const StopCheck & should_stop);

  /// Plan a path around obstacles to a hand pose and follow it.
  PhaseResult move_to(const geometry_msgs::msg::Pose & hand, const StopCheck & should_stop);
  /// Move the hand to a pose in a straight line.
  PhaseResult move_straight_to(
    const geometry_msgs::msg::Pose & hand, const StopCheck & should_stop);
  PhaseResult execute(const RobotTrajectory & trajectory, const StopCheck & should_stop);

  /// Move the fingers. Returns where they stopped, or std::nullopt on failure.
  std::optional<double> move_fingers(double position);
  /// Close the fingers and check that they stop at the width of the part.
  PhaseResult close_on_part();

  /// Tell MoveIt that the hand holds the part, or no longer does.
  bool attach_part(const Goal & goal);
  void forget_part();

  ArmSettings settings_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spinner_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> arm_;
  moveit::planning_interface::PlanningSceneInterface scene_;
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_;
};

}  // namespace manip_cell_skills
