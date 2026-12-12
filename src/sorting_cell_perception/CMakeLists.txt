cmake_minimum_required(VERSION 3.22)
project(sorting_cell_perception)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(PCL REQUIRED COMPONENTS common kdtree search segmentation)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(sorting_cell_interfaces REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

# Detection algorithm, free of ROS so it can be tested on its own.
add_library(object_detector STATIC src/object_detector.cpp)
target_include_directories(object_detector
  PUBLIC include
  SYSTEM PUBLIC ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(object_detector PUBLIC Eigen3::Eigen ${PCL_LIBRARIES} ${OpenCV_LIBS})

add_executable(perception_node src/perception_node.cpp)
target_link_libraries(perception_node object_detector)
ament_target_dependencies(perception_node
  pcl_conversions
  rclcpp
  sensor_msgs
  sorting_cell_interfaces
  tf2_eigen
  tf2_ros
  visualization_msgs
)

install(TARGETS perception_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_object_detector test/test_object_detector.cpp)
  target_link_libraries(test_object_detector object_detector)
endif()

ament_package()
