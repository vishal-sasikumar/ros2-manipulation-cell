#pragma once

#include <chrono>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "diagnostic_updater/diagnostic_updater.hpp"
#include "manip_cell_skills/cycle_stats.hpp"
#include "manip_cell_skills/joint_margins.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace manip_cell_skills
{

/// Read the limits of all turning joints from a URDF. Empty if it is not valid.
std::vector<JointLimit> read_joint_limits(const std::string & urdf);

/// Publishes the health of the cell on /diagnostics, once per second.
class CellDiagnostics
{
public:
  /// The node must outlive this object.
  explicit CellDiagnostics(rclcpp_lifecycle::LifecycleNode & node);

  /// Count a finished goal. Can be called from any thread.
  void record_goal(std::uint8_t error_code, double cycle_time);

private:
  using Status = diagnostic_updater::DiagnosticStatusWrapper;
  using SteadyClock = std::chrono::steady_clock;

  void report_heartbeat(Status & status);
  void report_goals(Status & status);
  void report_joint_limits(Status & status);

  rclcpp_lifecycle::LifecycleNode & node_;
  CycleStats stats_;
  std::vector<JointLimit> limits_;
  double margin_warning_;  // radians

  std::map<std::string, double> positions_;  // latest position of each joint
  SteadyClock::time_point last_joint_state_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_;

  int beats_{0};
  diagnostic_updater::Updater updater_;
};

}  // namespace manip_cell_skills
