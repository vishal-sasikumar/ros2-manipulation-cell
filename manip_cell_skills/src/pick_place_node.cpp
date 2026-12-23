#include "manip_cell_skills/pick_place_node.hpp"

#include <stdexcept>

#include "lifecycle_msgs/msg/state.hpp"
#include "manip_cell_skills/moveit_phase_runner.hpp"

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

  const ArmSettings arm;
  declare_parameter("arm.velocity_scaling", arm.velocity_scaling);
  declare_parameter("arm.planning_time", arm.planning_time);
  declare_parameter("arm.approach_height", arm.approach_height);
  declare_parameter("arm.part_size", arm.part_size);

  declare_parameter("dry_run", false);
  declare_parameter("dry_run_phase_time", 1.0);

  // Created here and not in on_configure(), so that problems before the node is
  // active are reported too.
  diagnostics_ = std::make_unique<CellDiagnostics>(*this);
}

PickPlaceNode::~PickPlaceNode()
{
  stop_worker();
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
  phase_runner_ = make_phase_runner();
  if (!phase_runner_) {
    return CallbackReturn::FAILURE;
  }

  server_ = rclcpp_action::create_server<PickPlace>(
    get_node_base_interface(), get_node_clock_interface(),
    get_node_logging_interface(), get_node_waitables_interface(),
    "pick_place",
    [this](const auto &, const auto &) {return handle_goal();},
    [](const auto &) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const auto goal_handle) {handle_accepted(goal_handle);});

  RCLCPP_INFO(
    get_logger(), "Configured: reach %.2f to %.2f m, height %.2f to %.2f m",
    workspace_.min_reach, workspace_.max_reach,
    workspace_.min_height, workspace_.max_height);
  return CallbackReturn::SUCCESS;
}

std::unique_ptr<PhaseRunner> PickPlaceNode::make_phase_runner()
{
  if (get_parameter("dry_run").as_bool()) {
    RCLCPP_WARN(get_logger(), "Dry run: the arm will not move");
    return std::make_unique<DryRunPhaseRunner>(
      std::chrono::duration<double>(get_parameter("dry_run_phase_time").as_double()));
  }

  ArmSettings arm;
  arm.velocity_scaling = get_parameter("arm.velocity_scaling").as_double();
  arm.planning_time = get_parameter("arm.planning_time").as_double();
  arm.approach_height = get_parameter("arm.approach_height").as_double();
  arm.part_size = get_parameter("arm.part_size").as_double_array();
  if (const auto problem = find_settings_problem(arm)) {
    RCLCPP_ERROR(get_logger(), "Bad arm parameters: %s", problem->c_str());
    return nullptr;
  }
  try {
    return std::make_unique<MoveItPhaseRunner>(arm);
  } catch (const std::runtime_error & error) {
    RCLCPP_ERROR(get_logger(), "Cannot connect to the arm: %s", error.what());
    return nullptr;
  }
}

PickPlaceNode::CallbackReturn PickPlaceNode::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Active");
  return CallbackReturn::SUCCESS;
}

PickPlaceNode::CallbackReturn PickPlaceNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  stop_worker();
  RCLCPP_INFO(get_logger(), "Inactive");
  return CallbackReturn::SUCCESS;
}

PickPlaceNode::CallbackReturn PickPlaceNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  server_.reset();
  phase_runner_.reset();
  workspace_ = Workspace{};
  RCLCPP_INFO(get_logger(), "Cleaned up");
  return CallbackReturn::SUCCESS;
}

PickPlaceNode::CallbackReturn PickPlaceNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  stop_worker();
  return CallbackReturn::SUCCESS;
}

rclcpp_action::GoalResponse PickPlaceNode::handle_goal()
{
  if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    RCLCPP_WARN(get_logger(), "Goal rejected: the node is not active");
    return rclcpp_action::GoalResponse::REJECT;
  }
  // exchange() sets busy_ and returns its old value in one step.
  if (busy_.exchange(true)) {
    RCLCPP_WARN(get_logger(), "Goal rejected: another goal is running");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void PickPlaceNode::handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
{
  // Work in another thread, so the node can still answer cancel requests.
  if (worker_.joinable()) {
    worker_.join();  // The previous goal has already finished.
  }
  stop_ = false;
  worker_ = std::thread([this, goal_handle]() {execute(goal_handle);});
}

void PickPlaceNode::execute(const std::shared_ptr<GoalHandle> goal_handle)
{
  const auto start = now();
  const PhaseResult outcome = run_phases(goal_handle);

  auto result = std::make_shared<PickPlace::Result>();
  result->error_code = outcome.error_code;
  result->message = outcome.message;
  result->cycle_time_s = (now() - start).seconds();

  diagnostics_->record_goal(result->error_code, result->cycle_time_s);

  busy_ = false;
  if (!rclcpp::ok()) {
    return;  // ROS is shutting down, so nobody is listening any more.
  }
  if (outcome.error_code == PickPlace::Result::SUCCESS) {
    RCLCPP_INFO(get_logger(), "Goal succeeded in %.1f s", result->cycle_time_s);
    goal_handle->succeed(result);
  } else if (goal_handle->is_canceling()) {
    RCLCPP_INFO(get_logger(), "Goal canceled");
    goal_handle->canceled(result);
  } else {
    RCLCPP_ERROR(get_logger(), "Goal failed: %s", outcome.message.c_str());
    goal_handle->abort(result);
  }
}

PhaseResult PickPlaceNode::run_phases(const std::shared_ptr<GoalHandle> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  // Checked here and not in handle_goal(), because a rejection cannot carry
  // a reason, while a result can.
  if (const auto problem = find_goal_problem(*goal, workspace_)) {
    return {PickPlace::Result::INVALID_GOAL, *problem};
  }

  const auto should_stop = [this, &goal_handle]() {
      return stop_ || goal_handle->is_canceling() || !rclcpp::ok();
    };

  for (const auto phase : {
      PickPlace::Feedback::APPROACH, PickPlace::Feedback::GRASP,
      PickPlace::Feedback::LIFT, PickPlace::Feedback::PLACE})
  {
    auto feedback = std::make_shared<PickPlace::Feedback>();
    feedback->phase = phase;
    goal_handle->publish_feedback(feedback);

    const PhaseResult outcome = phase_runner_->run(phase, *goal, should_stop);
    if (outcome.error_code != PickPlace::Result::SUCCESS) {
      return outcome;
    }
  }
  return {PickPlace::Result::SUCCESS, "part placed"};
}

void PickPlaceNode::stop_worker()
{
  stop_ = true;
  if (worker_.joinable()) {
    worker_.join();
  }
}

}  // namespace manip_cell_skills
