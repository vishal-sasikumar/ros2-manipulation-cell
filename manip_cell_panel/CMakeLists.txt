cmake_minimum_required(VERSION 3.22)
project(manip_cell_panel)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch web
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
