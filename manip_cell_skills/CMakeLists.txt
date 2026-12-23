cmake_minimum_required(VERSION 3.22)
project(manip_cell_skills)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(manip_cell_interfaces REQUIRED)

# Plain C++ with no ROS node, so it can be tested without a robot.
add_library(skill_core STATIC
  src/goal_checks.cpp
  src/joint_margins.cpp
)
target_include_directories(skill_core PUBLIC include)
target_link_libraries(skill_core PUBLIC
  ${geometry_msgs_TARGETS}
  ${manip_cell_interfaces_TARGETS}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_goal_checks test/test_goal_checks.cpp)
  target_link_libraries(test_goal_checks skill_core)

  ament_add_gtest(test_joint_margins test/test_joint_margins.cpp)
  target_link_libraries(test_joint_margins skill_core)
endif()

ament_package()
