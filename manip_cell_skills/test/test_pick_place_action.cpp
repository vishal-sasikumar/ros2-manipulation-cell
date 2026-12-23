#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "manip_cell_skills/pick_place_node.hpp"

using manip_cell_skills::PickPlaceNode;
using PickPlace = manip_cell_interfaces::action::PickPlace;
using ClientGoalHandle = rclcpp_action::ClientGoalHandle<PickPlace>;
using namespace std::chrono_literals;

/// Runs the real node and a client that sends goals to it.
class PickPlaceActionTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    server_ = std::make_shared<PickPlaceNode>(
      rclcpp::NodeOptions().parameter_overrides(
        {{"dry_run", true}, {"dry_run_phase_time", 0.1}}));
    server_->configure();
    client_node_ = std::make_shared<rclcpp::Node>("test_client");
    client_ = rclcpp_action::create_client<PickPlace>(client_node_, "pick_place");
    executor_.add_node(server_->get_node_base_interface());
    executor_.add_node(client_node_);
    spinner_ = std::thread([this]() {executor_.spin();});
    ASSERT_TRUE(client_->wait_for_action_server(5s));
  }

  void TearDown() override
  {
    executor_.cancel();
    spinner_.join();
  }

  static PickPlace::Goal make_goal()
  {
    PickPlace::Goal goal;
    goal.object_id = "part_green";
    goal.pick_pose.header.frame_id = "world";
    goal.pick_pose.pose.position.x = 0.5;
    goal.pick_pose.pose.position.z = 0.23;
    goal.pick_pose.pose.orientation.w = 1.0;
    goal.place_pose = goal.pick_pose;
    goal.place_pose.pose.position.y = 0.3;
    return goal;
  }

  /// Send a goal. Returns nullptr if the node rejects it.
  ClientGoalHandle::SharedPtr send(const PickPlace::Goal & goal)
  {
    rclcpp_action::Client<PickPlace>::SendGoalOptions options;
    options.feedback_callback = [this](const auto &, const auto & feedback) {
        const std::lock_guard<std::mutex> lock(mutex_);
        phases_.push_back(feedback->phase);
      };
    // Ask for the result now. A fast goal could be over before we ask later.
    auto promise = std::make_shared<std::promise<ClientGoalHandle::WrappedResult>>();
    options.result_callback = [promise](const auto & result) {promise->set_value(result);};
    auto future = client_->async_send_goal(goal, options);
    if (future.wait_for(5s) != std::future_status::ready) {
      ADD_FAILURE() << "no answer to the goal";
      return nullptr;
    }
    const auto handle = future.get();
    if (handle) {
      result_ = promise->get_future();
    }
    return handle;
  }

  /// Wait for the result of the last goal that was accepted.
  ClientGoalHandle::WrappedResult wait_for_result()
  {
    if (result_.wait_for(5s) != std::future_status::ready) {
      ADD_FAILURE() << "no result";
      return {};
    }
    return result_.get();
  }

  std::shared_ptr<PickPlaceNode> server_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp_action::Client<PickPlace>::SharedPtr client_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spinner_;
  std::future<ClientGoalHandle::WrappedResult> result_;
  std::mutex mutex_;
  std::vector<std::uint8_t> phases_;
};

TEST_F(PickPlaceActionTest, RejectsGoalWhenNotActive)
{
  EXPECT_EQ(send(make_goal()), nullptr);
}

TEST_F(PickPlaceActionTest, RunsAllPhasesInOrder)
{
  server_->activate();
  const auto handle = send(make_goal());
  ASSERT_NE(handle, nullptr);
  const auto result = wait_for_result();

  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_NE(result.result, nullptr);
  EXPECT_EQ(result.result->error_code, PickPlace::Result::SUCCESS);
  EXPECT_GE(result.result->cycle_time_s, 0.4);  // four phases of 0.1 s

  // The first message can arrive before the client knows its goal was accepted,
  // and is then dropped. So only the last three phases are certain to arrive.
  const std::lock_guard<std::mutex> lock(mutex_);
  ASSERT_GE(phases_.size(), 3u);
  const std::vector<std::uint8_t> last_three(phases_.end() - 3, phases_.end());
  const std::vector<std::uint8_t> expected{
    PickPlace::Feedback::GRASP, PickPlace::Feedback::LIFT, PickPlace::Feedback::PLACE};
  EXPECT_EQ(last_three, expected);
}

TEST_F(PickPlaceActionTest, ReportsWhyAGoalIsInvalid)
{
  server_->activate();
  auto goal = make_goal();
  goal.object_id = "";
  const auto handle = send(goal);
  ASSERT_NE(handle, nullptr);
  const auto result = wait_for_result();

  EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(result.result, nullptr);
  EXPECT_EQ(result.result->error_code, PickPlace::Result::INVALID_GOAL);
  EXPECT_EQ(result.result->message, "object_id is empty");
}

TEST_F(PickPlaceActionTest, CanBeCanceled)
{
  server_->activate();
  const auto handle = send(make_goal());
  ASSERT_NE(handle, nullptr);
  client_->async_cancel_goal(handle);
  const auto result = wait_for_result();

  EXPECT_EQ(result.code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_NE(result.result, nullptr);
  EXPECT_EQ(result.result->error_code, PickPlace::Result::CANCELED);
}

TEST_F(PickPlaceActionTest, RejectsSecondGoalWhileBusy)
{
  server_->activate();
  const auto first = send(make_goal());
  ASSERT_NE(first, nullptr);
  EXPECT_EQ(send(make_goal()), nullptr);
  EXPECT_EQ(wait_for_result().code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(PickPlaceActionTest, DeactivatingStopsTheRunningGoal)
{
  server_->activate();
  const auto handle = send(make_goal());
  ASSERT_NE(handle, nullptr);
  server_->deactivate();
  const auto result = wait_for_result();

  EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(result.result, nullptr);
  EXPECT_EQ(result.result->error_code, PickPlace::Result::CANCELED);
}
