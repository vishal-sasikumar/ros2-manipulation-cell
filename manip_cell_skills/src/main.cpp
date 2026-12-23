#include <memory>

#include "manip_cell_skills/pick_place_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<manip_cell_skills::PickPlaceNode>();
  if (node->declare_parameter("autostart", false)) {
    node->configure();
    node->activate();  // Refused if configuring failed.
  }
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
