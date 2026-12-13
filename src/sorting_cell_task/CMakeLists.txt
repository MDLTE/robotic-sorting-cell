cmake_minimum_required(VERSION 3.22)
project(sorting_cell_task)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sorting_cell_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(task_node
  src/arm.cpp
  src/bt_nodes.cpp
  src/cell.cpp
  src/task_node.cpp
)
target_include_directories(task_node PRIVATE include)
ament_target_dependencies(task_node
  ament_index_cpp
  behaviortree_cpp
  geometry_msgs
  moveit_msgs
  moveit_ros_planning_interface
  rclcpp
  sorting_cell_interfaces
  std_msgs
  tf2_eigen
  tf2_ros
)

install(TARGETS task_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config trees DESTINATION share/${PROJECT_NAME})

ament_package()
