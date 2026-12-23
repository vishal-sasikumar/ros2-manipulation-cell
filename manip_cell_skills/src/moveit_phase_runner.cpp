#include "manip_cell_skills/moveit_phase_runner.hpp"

#include <chrono>
#include <cmath>
#include <future>
#include <stdexcept>

#include "manip_cell_skills/grasp_poses.hpp"

namespace manip_cell_skills
{

using namespace std::chrono_literals;
using Result = manip_cell_interfaces::action::PickPlace::Result;
using Feedback = manip_cell_interfaces::action::PickPlace::Feedback;

namespace
{

constexpr char kHandLink[] = "panda_hand";
constexpr char kPartId[] = "held_part";

// Finger positions in metres. Each finger moves half of the total gap.
constexpr double kOpen = 0.035;
constexpr double kClosed = 0.001;  // Not 0.0: the simulated fingers jam at their limit.
constexpr double kGripTolerance = 0.003;
constexpr double kSqueeze = 0.001;  // how far inside the part's surface to hold

// The planner is random. Keep the shortest of several paths, and plan again if
// MoveIt rejects the path.
constexpr int kPathsToCompare = 8;
constexpr int kMaxPlanningTries = 3;

const PhaseResult kSuccess{Result::SUCCESS, ""};

bool succeeded(const PhaseResult & result)
{
  return result.error_code == Result::SUCCESS;
}

}  // namespace

std::optional<std::string> find_settings_problem(const ArmSettings & settings)
{
  if (!(settings.velocity_scaling > 0.0 && settings.velocity_scaling <= 1.0)) {
    return "velocity_scaling must be above 0 and at most 1";
  }
  if (!(settings.planning_time > 0.0)) {
    return "planning_time must be above 0";
  }
  if (!(settings.approach_height > 0.0)) {
    return "approach_height must be above 0";
  }
  if (settings.part_size.size() != 3) {
    return "part_size must have three values";
  }
  for (const double side : settings.part_size) {
    if (!(side > 0.0)) {
      return "part_size values must be above 0";
    }
  }
  return std::nullopt;
}

MoveItPhaseRunner::MoveItPhaseRunner(const ArmSettings & settings)
: settings_(settings),
  // MoveIt's C++ interface needs a normal node, not a lifecycle node.
  node_(std::make_shared<rclcpp::Node>("pick_place_moveit"))
{
  arm_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
    node_, "panda_arm", nullptr, rclcpp::Duration(30s));
  gripper_ = rclcpp_action::create_client<GripperCommand>(
    node_, "/panda_hand_controller/gripper_cmd");
  if (!gripper_->wait_for_action_server(30s)) {
    throw std::runtime_error("the gripper controller is not running");
  }

  arm_->setPoseReferenceFrame("world");
  arm_->setEndEffectorLink(kHandLink);
  arm_->setPlanningTime(settings_.planning_time);
  arm_->setNumPlanningAttempts(kPathsToCompare);
  arm_->setMaxVelocityScalingFactor(settings_.velocity_scaling);
  arm_->setMaxAccelerationScalingFactor(settings_.velocity_scaling);

  executor_.add_node(node_);
  spinner_ = std::thread([this]() {executor_.spin();});
}

MoveItPhaseRunner::~MoveItPhaseRunner()
{
  executor_.cancel();
  if (spinner_.joinable()) {
    spinner_.join();
  }
}

PhaseResult MoveItPhaseRunner::run(
  std::uint8_t phase, const Goal & goal, const StopCheck & should_stop)
{
  switch (phase) {
    case Feedback::APPROACH:
      return approach(goal, should_stop);
    case Feedback::GRASP:
      return grasp(goal, should_stop);
    case Feedback::LIFT:
      return lift(goal, should_stop);
    case Feedback::PLACE:
      return place(goal, should_stop);
    default:
      return {Result::EXECUTION_FAILED, "unknown phase"};
  }
}

PhaseResult MoveItPhaseRunner::approach(const Goal & goal, const StopCheck & should_stop)
{
  forget_part();  // An earlier goal may have been stopped while holding a part.
  if (!move_fingers(kOpen)) {
    return {Result::EXECUTION_FAILED, "gripper did not open"};
  }
  return move_to(
    hand_pose_above_part(goal.pick_pose.pose, settings_.approach_height), should_stop);
}

PhaseResult MoveItPhaseRunner::grasp(const Goal & goal, const StopCheck & should_stop)
{
  const auto moved = move_straight_to(hand_pose_above_part(goal.pick_pose.pose, 0.0), should_stop);
  if (!succeeded(moved)) {
    return moved;
  }
  const auto gripped = close_on_part();
  if (!succeeded(gripped)) {
    return gripped;
  }
  if (!attach_part(goal)) {
    return {Result::EXECUTION_FAILED, "MoveIt did not attach the part"};
  }
  return kSuccess;
}

PhaseResult MoveItPhaseRunner::lift(const Goal & goal, const StopCheck & should_stop)
{
  const auto moved = move_straight_to(
    hand_pose_above_part(goal.pick_pose.pose, settings_.approach_height), should_stop);
  if (!succeeded(moved)) {
    return moved;
  }
  return close_on_part();  // Check that the part did not slip out on the way up.
}

PhaseResult MoveItPhaseRunner::place(const Goal & goal, const StopCheck & should_stop)
{
  const auto above = hand_pose_above_part(goal.place_pose.pose, settings_.approach_height);
  auto moved = move_to(above, should_stop);
  if (!succeeded(moved)) {
    return moved;
  }
  moved = move_straight_to(hand_pose_above_part(goal.place_pose.pose, 0.0), should_stop);
  if (!succeeded(moved)) {
    return moved;
  }
  if (!move_fingers(kOpen)) {
    return {Result::EXECUTION_FAILED, "gripper did not release the part"};
  }
  forget_part();
  return move_straight_to(above, should_stop);
}

PhaseResult MoveItPhaseRunner::move_to(
  const geometry_msgs::msg::Pose & hand, const StopCheck & should_stop)
{
  arm_->setPoseTarget(hand);
  for (int i = 0; i < kMaxPlanningTries; ++i) {
    if (should_stop()) {
      return {Result::CANCELED, "stopped"};
    }
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (arm_->plan(plan)) {
      return execute(plan.trajectory, should_stop);
    }
  }
  return {Result::PLANNING_FAILED, "no path found to the target"};
}

PhaseResult MoveItPhaseRunner::move_straight_to(
  const geometry_msgs::msg::Pose & hand, const StopCheck & should_stop)
{
  if (should_stop()) {
    return {Result::CANCELED, "stopped"};
  }
  RobotTrajectory trajectory;
  const double step = 0.01;  // metres between points on the line
  const double fraction = arm_->computeCartesianPath({hand}, step, trajectory);
  // The fraction is the part of the line MoveIt could follow, -1 on error.
  if (fraction < 0.99) {
    return {Result::PLANNING_FAILED, "no straight path to the target"};
  }
  return execute(trajectory, should_stop);
}

PhaseResult MoveItPhaseRunner::execute(
  const RobotTrajectory & trajectory, const StopCheck & should_stop)
{
  // execute() blocks until the arm stops, so run it aside and watch for a stop.
  auto done = std::async(
    std::launch::async, [this, &trajectory]() {return arm_->execute(trajectory);});
  bool stopping = false;
  while (done.wait_for(20ms) != std::future_status::ready) {
    if (should_stop()) {
      stopping = true;
      arm_->stop();
    }
  }
  if (stopping) {
    return {Result::CANCELED, "stopped"};
  }
  if (!done.get()) {
    return {Result::EXECUTION_FAILED, "the arm did not finish its motion"};
  }
  return kSuccess;
}

std::optional<double> MoveItPhaseRunner::move_fingers(double position)
{
  GripperCommand::Goal goal;
  goal.command.name = {"panda_finger_joint1"};
  goal.command.position = {position};

  // Ask for the result when sending, so that a fast answer cannot be missed.
  auto promise = std::make_shared<std::promise<std::optional<double>>>();
  auto future = promise->get_future();
  rclcpp_action::Client<GripperCommand>::SendGoalOptions options;
  options.goal_response_callback = [promise](const auto & handle) {
      if (!handle) {
        promise->set_value(std::nullopt);
      }
    };
  options.result_callback = [promise](const auto & wrapped) {
      const bool ok = wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
        !wrapped.result->state.position.empty();
      promise->set_value(
        ok ? std::make_optional(wrapped.result->state.position[0]) : std::nullopt);
    };
  gripper_->async_send_goal(goal, options);

  if (future.wait_for(10s) != std::future_status::ready) {
    return std::nullopt;
  }
  return future.get();
}

PhaseResult MoveItPhaseRunner::close_on_part()
{
  const auto finger = move_fingers(kClosed);
  if (!finger) {
    return {Result::EXECUTION_FAILED, "gripper did not close"};
  }
  // The fingers close along y, and each one covers half of the part.
  const double expected = settings_.part_size[1] / 2.0;
  if (std::abs(*finger - expected) > kGripTolerance) {
    return {
      Result::GRASP_FAILED,
      "finger stopped at " + std::to_string(*finger * 1000.0) + " mm, expected " +
      std::to_string(expected * 1000.0) + " mm"};
  }
  // Now hold just inside the part's surface. If both fingers kept pushing towards
  // fully closed, nothing would centre the part and it would drift sideways.
  if (!move_fingers(expected - kSqueeze)) {
    return {Result::EXECUTION_FAILED, "gripper did not hold the part"};
  }
  return kSuccess;
}

bool MoveItPhaseRunner::attach_part(const Goal & goal)
{
  moveit_msgs::msg::AttachedCollisionObject part;
  part.link_name = kHandLink;
  part.touch_links = {kHandLink, "panda_leftfinger", "panda_rightfinger"};
  part.object.id = kPartId;
  part.object.header.frame_id = "world";
  part.object.operation = moveit_msgs::msg::CollisionObject::ADD;

  shape_msgs::msg::SolidPrimitive box;
  box.type = shape_msgs::msg::SolidPrimitive::BOX;
  box.dimensions = {settings_.part_size[0], settings_.part_size[1], settings_.part_size[2]};
  // The part touches the table, which would count as a collision.
  // Make its box 1 cm shorter, so that 5 mm stay free at the bottom.
  box.dimensions[2] -= 0.01;
  part.object.primitives.push_back(box);
  part.object.primitive_poses.push_back(goal.pick_pose.pose);
  return scene_.applyAttachedCollisionObject(part);
}

void MoveItPhaseRunner::forget_part()
{
  if (scene_.getAttachedObjects({kPartId}).empty()) {
    return;
  }
  // Detaching turns the part into an obstacle, so remove that as well.
  moveit_msgs::msg::AttachedCollisionObject part;
  part.link_name = kHandLink;
  part.object.id = kPartId;
  part.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  scene_.applyAttachedCollisionObject(part);
  scene_.applyCollisionObject(part.object);
}

}  // namespace manip_cell_skills
