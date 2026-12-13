cmake_minimum_required(VERSION 3.22)
project(sorting_cell_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch srdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
