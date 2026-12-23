#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "manip_cell_interfaces/action/pick_place.hpp"
#include "manip_cell_skills/cell_diagnostics.hpp"

using diagnostic_msgs::msg::DiagnosticStatus;
using manip_cell_skills::CellDiagnostics;
using manip_cell_skills::read_joint_limits;
using Result = manip_cell_interfaces::action::PickPlace::Result;
using namespace std::chrono_literals;

// A small robot with one turning joint, limited to -1 and 1 radians.
const char kUrdf[] =
  R"(<robot name="r"><link name="a"/><link name="b"/><link name="c"/>
  <joint name="elbow" type="revolute"><parent link="a"/><child link="b"/>
    <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
  <joint name="finger" type="prismatic"><parent link="b"/><child link="c"/>
    <axis xyz="0 0 1"/><limit lower="0" upper="0.04" effort="1" velocity="1"/></joint>
  </robot>)";

TEST(ReadJointLimits, ReadsOnlyTurningJoints)
{
  const auto limits = read_joint_limits(kUrdf);
  ASSERT_EQ(limits.size(), 1u);
  EXPECT_EQ(limits[0].name, "elbow");
  EXPECT_DOUBLE_EQ(limits[0].upper, 1.0);
}

TEST(ReadJointLimits, IsEmptyWithoutAModel)
{
  EXPECT_TRUE(read_joint_limits("").empty());
}

class CellDiagnosticsTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "cell", rclcpp::NodeOptions().parameter_overrides(
        {{"robot_description", kUrdf}, {"diagnostic_updater.period", 0.05}}));
    diagnostics_ = std::make_unique<CellDiagnostics>(*node_);
    listener_ = std::make_shared<rclcpp::Node>("listener");
    subscription_ = listener_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10, [this](const diagnostic_msgs::msg::DiagnosticArray & message) {
        for (const auto & status : message.status) {
          latest_[status.name] = status;
        }
      });
    joints_ = listener_->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    executor_.add_node(node_->get_node_base_interface());
    executor_.add_node(listener_);
  }

  /// Keep the nodes running until the condition is true, for at most 5 s.
  bool wait_until(const std::function<bool()> & condition)
  {
    const auto end = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(10ms);
      if (condition()) {
        return true;
      }
    }
    return false;
  }

  /// Publish a joint position until the joint report has the expected text.
  bool joint_report_becomes(double position, const std::string & expected)
  {
    sensor_msgs::msg::JointState message;
    message.name = {"elbow"};
    message.position = {position};
    return wait_until(
      [&]() {
        joints_->publish(message);
        return latest_["cell: Joint limits"].message == expected;
      });
  }

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  std::unique_ptr<CellDiagnostics> diagnostics_;
  rclcpp::Node::SharedPtr listener_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::map<std::string, DiagnosticStatus> latest_;
};

TEST_F(CellDiagnosticsTest, WarnsAfterAFailedGoal)
{
  diagnostics_->record_goal(Result::PLANNING_FAILED, 1.0);
  ASSERT_TRUE(
    wait_until([this]() {return latest_["cell: Goals"].message == "Last goal failed";}));
  EXPECT_EQ(latest_["cell: Goals"].level, DiagnosticStatus::WARN);
}

TEST_F(CellDiagnosticsTest, WarnsWhenTheNodeIsNotActive)
{
  ASSERT_TRUE(
    wait_until([this]() {return latest_["cell: Heartbeat"].message == "Not accepting goals";}));
}

TEST_F(CellDiagnosticsTest, ReportsJointsNearAndPastTheirLimit)
{
  EXPECT_TRUE(joint_report_becomes(0.0, "All joints are clear of their limits"));
  EXPECT_TRUE(joint_report_becomes(0.95, "elbow is close to its limit"));
  EXPECT_TRUE(joint_report_becomes(1.05, "elbow is past its limit"));
}

TEST_F(CellDiagnosticsTest, ReportsMissingJointPositions)
{
  ASSERT_TRUE(
    wait_until(
      [this]() {return latest_["cell: Joint limits"].message == "No joint positions received";}));
  EXPECT_EQ(latest_["cell: Joint limits"].level, DiagnosticStatus::ERROR);
}
