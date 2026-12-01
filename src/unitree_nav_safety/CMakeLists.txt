cmake_minimum_required(VERSION 3.8)
project(unitree_nav_safety)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(unitree_navigation_msgs REQUIRED)

add_library(unitree_nav_safety_core SHARED
  src/directional_command_gate.cpp
  src/obstacle_cloud_health.cpp
  src/rotation_swept_roi.cpp
  src/safety_coordinator.cpp
  src/stopped_tf_drift_guard.cpp
  src/supervisor_gate.cpp
  src/types.cpp
)

target_include_directories(unitree_nav_safety_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(unitree_nav_safety_core PUBLIC cxx_std_17)

add_executable(nav_safety_supervisor
  src/nav_safety_supervisor.cpp
)

target_include_directories(nav_safety_supervisor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

ament_target_dependencies(nav_safety_supervisor
  geometry_msgs
  rclcpp
  unitree_navigation_msgs
)

target_link_libraries(nav_safety_supervisor unitree_nav_safety_core)

install(TARGETS unitree_nav_safety_core
  EXPORT export_unitree_nav_safety_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(TARGETS nav_safety_supervisor
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  ament_add_gtest(test_types
    test/test_types.cpp
  )
  target_link_libraries(test_types unitree_nav_safety_core)

  ament_add_gtest(test_stopped_tf_drift_guard
    test/test_stopped_tf_drift_guard.cpp
  )
  target_link_libraries(test_stopped_tf_drift_guard unitree_nav_safety_core)

  ament_add_gtest(test_obstacle_cloud_health
    test/test_obstacle_cloud_health.cpp
  )
  target_link_libraries(test_obstacle_cloud_health unitree_nav_safety_core)

  ament_add_gtest(test_rotation_swept_roi
    test/test_rotation_swept_roi.cpp
  )
  target_link_libraries(test_rotation_swept_roi unitree_nav_safety_core)

  ament_add_gtest(test_directional_command_gate
    test/test_directional_command_gate.cpp
  )
  target_link_libraries(test_directional_command_gate unitree_nav_safety_core)

  ament_add_gtest(test_safety_coordinator
    test/test_safety_coordinator.cpp
  )
  target_link_libraries(test_safety_coordinator unitree_nav_safety_core)

  ament_add_gtest(test_supervisor_gate
    test/test_supervisor_gate.cpp
  )
  target_link_libraries(test_supervisor_gate unitree_nav_safety_core)

  add_launch_test(
    test/test_nav_safety_supervisor_launch.py
    TARGET test_nav_safety_supervisor_launch
    TIMEOUT 60
  )
  set_tests_properties(
    test_nav_safety_supervisor_launch
    PROPERTIES
    ENVIRONMENT "ROS_LOG_DIR=/tmp/unitree_nav_safety_task12_test_logs;ROS_DOMAIN_ID=232"
  )
endif()

ament_export_include_directories(include)
ament_export_libraries(unitree_nav_safety_core)
ament_export_targets(export_unitree_nav_safety_core HAS_LIBRARY_TARGET)
ament_export_dependencies(
  geometry_msgs
  rclcpp
  unitree_navigation_msgs
)

ament_package()
