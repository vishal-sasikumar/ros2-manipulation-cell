#include "manip_cell_skills/cell_diagnostics.hpp"

#include <cstddef>

#include "lifecycle_msgs/msg/state.hpp"
#include "manip_cell_interfaces/action/pick_place.hpp"
#include "urdf/model.h"

namespace manip_cell_skills
{

using diagnostic_msgs::msg::DiagnosticStatus;
using Result = manip_cell_interfaces::action::PickPlace::Result;
using namespace std::chrono_literals;

std::vector<JointLimit> read_joint_limits(const std::string & urdf)
{
  std::vector<JointLimit> limits;
  urdf::Model model;
  if (urdf.empty() || !model.initString(urdf)) {
    return limits;
  }
  for (const auto & [name, joint] : model.joints_) {
    if (joint->type == urdf::Joint::REVOLUTE && joint->limits) {
      limits.push_back({name, joint->limits->lower, joint->limits->upper});
    }
  }
  return limits;
}

CellDiagnostics::CellDiagnostics(rclcpp_lifecycle::LifecycleNode & node)
: node_(node),
  limits_(read_joint_limits(node.declare_parameter("robot_description", ""))),
  margin_warning_(node.declare_parameter("joint_margin_warning", 0.1)),
  updater_(&node)
{
  joint_states_ = node.create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState & message) {
      for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i) {
        positions_[message.name[i]] = message.position[i];
      }
      last_joint_state_ = SteadyClock::now();
    });

  updater_.setHardwareID("manipulation_cell");
  updater_.add("Heartbeat", [this](Status & status) {report_heartbeat(status);});
  updater_.add("Goals", [this](Status & status) {report_goals(status);});
  updater_.add("Joint limits", [this](Status & status) {report_joint_limits(status);});
}

void CellDiagnostics::record_goal(std::uint8_t error_code, double cycle_time)
{
  stats_.record(error_code, cycle_time);
}

void CellDiagnostics::report_heartbeat(Status & status)
{
  // If the node hangs or crashes, this number stops going up.
  ++beats_;
  const auto & state = node_.get_current_state();
  if (state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    status.summary(DiagnosticStatus::OK, "Ready for goals");
  } else {
    status.summary(DiagnosticStatus::WARN, "Not accepting goals");
  }
  status.add("State", state.label());
  status.add("Beats", beats_);
}

void CellDiagnostics::report_goals(Status & status)
{
  const auto stats = stats_.snapshot();
  if (stats.goals == 0) {
    status.summary(DiagnosticStatus::OK, "No goals yet");
  } else if (stats.last_code == Result::SUCCESS || stats.last_code == Result::CANCELED) {
    status.summary(DiagnosticStatus::OK, "Last goal ended normally");
  } else {
    status.summary(DiagnosticStatus::WARN, "Last goal failed");
  }
  status.add("Goals", stats.goals);
  status.add("Succeeded", stats.count(Result::SUCCESS));
  status.add("Planning failures", stats.count(Result::PLANNING_FAILED));
  status.add("Execution failures", stats.count(Result::EXECUTION_FAILED));
  status.add("Grasp failures", stats.count(Result::GRASP_FAILED));
  status.add("Invalid goals", stats.count(Result::INVALID_GOAL));
  status.add("Canceled", stats.count(Result::CANCELED));
  status.addf("Last cycle time (s)", "%.2f", stats.last_cycle_time);
  status.addf("Average cycle time (s)", "%.2f", stats.average_cycle_time);
}

void CellDiagnostics::report_joint_limits(Status & status)
{
  if (limits_.empty()) {
    status.summary(DiagnosticStatus::WARN, "No robot model, so the limits are unknown");
    return;
  }
  // Old positions would look fine even if the robot had stopped reporting.
  if (SteadyClock::now() - last_joint_state_ > 2s) {
    status.summary(DiagnosticStatus::ERROR, "No joint positions received");
    return;
  }

  std::vector<double> positions;
  for (const auto & limit : limits_) {
    const auto found = positions_.find(limit.name);
    if (found == positions_.end()) {
      status.summary(DiagnosticStatus::ERROR, "No position for " + limit.name);
      return;
    }
    positions.push_back(found->second);
    status.addf(limit.name + " margin (rad)", "%.3f", joint_margin(found->second, limit));
  }

  const auto closest = closest_to_limit(positions, limits_);
  if (closest.margin < 0.0) {
    status.summary(DiagnosticStatus::ERROR, closest.name + " is past its limit");
  } else if (closest.margin < margin_warning_) {
    status.summary(DiagnosticStatus::WARN, closest.name + " is close to its limit");
  } else {
    status.summary(DiagnosticStatus::OK, "All joints are clear of their limits");
  }
}

}  // namespace manip_cell_skills
