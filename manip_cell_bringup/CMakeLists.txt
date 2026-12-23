cmake_minimum_required(VERSION 3.22)
project(manip_cell_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/add_table.py
  scripts/grasp_check.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_description test/test_description.py)
  ament_add_pytest_test(test_moveit_config test/test_moveit_config.py)
  ament_add_pytest_test(test_world test/test_world.py)

  # Starts the whole cell, so it takes much longer than the other tests.
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_cell_launch.py TIMEOUT 300)
endif()

ament_package()
