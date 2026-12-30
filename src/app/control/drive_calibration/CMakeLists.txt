cmake_minimum_required(VERSION 3.8)
project(drive_calibration)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(drive_calibration_node src/drive_calibration_node.cpp)
target_include_directories(drive_calibration_node PRIVATE include)
target_link_libraries(drive_calibration_node
  rclcpp::rclcpp
  ${ackermann_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

install(TARGETS drive_calibration_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/update_vesc.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch docs
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_calibration_math test/test_calibration_math.cpp)
  if(TARGET test_calibration_math)
    target_include_directories(test_calibration_math PRIVATE include)
  endif()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_update_vesc test/test_update_vesc.py)
  ament_add_pytest_test(test_virtual_car test/test_virtual_car.py
    TIMEOUT 180
    ENV NODE_BINARY=$<TARGET_FILE:drive_calibration_node>
  )
endif()

ament_package()
