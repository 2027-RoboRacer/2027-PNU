cmake_minimum_required(VERSION 3.8)
project(local_planning)

set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(f110_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(rviz_2d_overlay_msgs REQUIRED)

add_library(lattice_core STATIC src/lattice_core.cpp)
target_include_directories(lattice_core PUBLIC include)

add_executable(local_planning_node src/local_planning_node.cpp)
target_link_libraries(local_planning_node lattice_core)
ament_target_dependencies(local_planning_node
  rclcpp nav_msgs geometry_msgs f110_msgs std_msgs visualization_msgs
  interactive_markers rviz_2d_overlay_msgs)

install(TARGETS local_planning_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config docs launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lattice_core test/test_lattice_core.cpp)
  target_link_libraries(test_lattice_core lattice_core)
endif()

ament_package()
