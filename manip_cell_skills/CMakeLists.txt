cmake_minimum_required(VERSION 3.22)
project(manip_cell_skills)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(manip_cell_interfaces REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(urdf REQUIRED)

# Plain C++ with no ROS node, so it can be tested without a robot.
add_library(skill_core STATIC
  src/cycle_stats.cpp
  src/goal_checks.cpp
  src/grasp_poses.cpp
  src/joint_margins.cpp
)
target_include_directories(skill_core PUBLIC include)
target_link_libraries(skill_core PUBLIC
  ${geometry_msgs_TARGETS}
  ${manip_cell_interfaces_TARGETS}
)

# The node class is a library too, so the tests can create it directly.
add_library(pick_place STATIC
  src/cell_diagnostics.cpp
  src/moveit_phase_runner.cpp
  src/phase_runner.cpp
  src/pick_place_node.cpp
)
target_link_libraries(pick_place PUBLIC
  skill_core
  ${control_msgs_TARGETS}
  ${diagnostic_msgs_TARGETS}
  ${diagnostic_updater_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${moveit_msgs_TARGETS}
  ${moveit_ros_planning_interface_TARGETS}
  ${sensor_msgs_TARGETS}
  ${shape_msgs_TARGETS}
  ${urdf_TARGETS}
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_lifecycle::rclcpp_lifecycle
)

add_executable(pick_place_node src/main.cpp)
target_link_libraries(pick_place_node pick_place)

install(TARGETS pick_place_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_cell_diagnostics test/test_cell_diagnostics.cpp)
  target_link_libraries(test_cell_diagnostics pick_place)

  ament_add_gtest(test_cycle_stats test/test_cycle_stats.cpp)
  target_link_libraries(test_cycle_stats skill_core)

  ament_add_gtest(test_goal_checks test/test_goal_checks.cpp)
  target_link_libraries(test_goal_checks skill_core)

  ament_add_gtest(test_grasp_poses test/test_grasp_poses.cpp)
  target_link_libraries(test_grasp_poses skill_core)

  ament_add_gtest(test_joint_margins test/test_joint_margins.cpp)
  target_link_libraries(test_joint_margins skill_core)

  ament_add_gtest(test_pick_place_node test/test_pick_place_node.cpp)
  target_link_libraries(test_pick_place_node pick_place)

  ament_add_gtest(test_pick_place_action test/test_pick_place_action.cpp)
  target_link_libraries(test_pick_place_action pick_place)
endif()

ament_package()
