#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "manip_cell_skills/pick_place_node.hpp"

using lifecycle_msgs::msg::State;
using manip_cell_skills::PickPlaceNode;

class PickPlaceNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  static std::shared_ptr<PickPlaceNode> make_node(
    std::vector<rclcpp::Parameter> parameters = {})
  {
    parameters.emplace_back("dry_run", true);  // These tests run without MoveIt.
    return std::make_shared<PickPlaceNode>(
      rclcpp::NodeOptions().parameter_overrides(parameters));
  }
};

TEST_F(PickPlaceNodeTest, StartsUnconfigured)
{
  EXPECT_EQ(make_node()->get_current_state().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(PickPlaceNodeTest, GoesThroughTheWholeLifecycle)
{
  const auto node = make_node();
  EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(node->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(node->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(node->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(PickPlaceNodeTest, ReadsWorkspaceFromParameters)
{
  const auto node = make_node({{"workspace.max_reach", 0.6}});
  node->configure();
  EXPECT_DOUBLE_EQ(node->workspace().max_reach, 0.6);
  EXPECT_DOUBLE_EQ(node->workspace().min_reach, 0.3);
}

TEST_F(PickPlaceNodeTest, RefusesToConfigureWithBadParameters)
{
  const auto node = make_node({{"workspace.max_reach", 0.1}});
  EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(PickPlaceNodeTest, CanBeConfiguredAfterFixingAParameter)
{
  const auto node = make_node({{"workspace.max_reach", 0.1}});
  node->configure();
  node->set_parameter({"workspace.max_reach", 0.7});
  EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(PickPlaceNodeTest, RefusesBadArmParameters)
{
  const auto node = std::make_shared<PickPlaceNode>(
    rclcpp::NodeOptions().parameter_overrides({{"arm.velocity_scaling", 2.0}}));
  EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}
