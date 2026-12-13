cmake_minimum_required(VERSION 3.22)
project(sorting_cell_gazebo)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)

add_library(SuctionGripper SHARED src/suction_gripper.cpp)
target_link_libraries(SuctionGripper PRIVATE gz-plugin::register gz-sim::gz-sim)

install(TARGETS SuctionGripper DESTINATION lib)

ament_package()
