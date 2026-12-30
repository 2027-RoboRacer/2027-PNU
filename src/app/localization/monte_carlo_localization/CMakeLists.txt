cmake_minimum_required(VERSION 3.8)
project(particle_filter_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(f110_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

set(RANGELIBC_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../../../third_party/range_libc)

add_library(particle_filter_cpp_core src/mcl_core.cpp)
target_compile_features(particle_filter_cpp_core PUBLIC cxx_std_17)
target_include_directories(particle_filter_cpp_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

add_executable(particle_filter_cpp_node src/particle_filter_node.cpp)
target_compile_features(particle_filter_cpp_node PUBLIC cxx_std_17)
target_compile_definitions(particle_filter_cpp_node PRIVATE USE_CUDA=0)
target_include_directories(particle_filter_cpp_node SYSTEM PRIVATE ${RANGELIBC_ROOT})
target_link_libraries(particle_filter_cpp_node particle_filter_cpp_core)
ament_target_dependencies(particle_filter_cpp_node
  f110_msgs
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)

install(TARGETS
  particle_filter_cpp_core
  particle_filter_cpp_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(
  DIRECTORY config docs launch rviz
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../../../../resources/maps/kinematic_localization/
  DESTINATION share/${PROJECT_NAME}/maps
  FILES_MATCHING PATTERN "*.yaml" PATTERN "*.png" PATTERN "*.pgm")
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mcl_core test/test_mcl_core.cpp)
  if(TARGET test_mcl_core)
    target_compile_features(test_mcl_core PUBLIC cxx_std_17)
    target_link_libraries(test_mcl_core particle_filter_cpp_core)
  endif()
  ament_add_gtest(test_scan_time test/test_scan_time.cpp)
  if(TARGET test_scan_time)
    target_compile_features(test_scan_time PUBLIC cxx_std_17)
    target_link_libraries(test_scan_time particle_filter_cpp_core)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(particle_filter_cpp_core)
ament_package()
