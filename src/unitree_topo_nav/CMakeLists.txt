cmake_minimum_required(VERSION 3.8)
project(unitree_topo_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(action_msgs REQUIRED)
find_package(unitree_nav_safety REQUIRED)
find_package(unitree_navigation_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(yaml-cpp REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/PlanPath.srv"
  "srv/RecordWaypoint.srv"
  "srv/SetTopologyFile.srv"
  DEPENDENCIES geometry_msgs std_msgs
)

add_library(unitree_topo_nav_core
  src/arrival_evaluator.cpp
  src/topology_store.cpp
  src/graph_planner.cpp
  src/obstacle_wait_policy.cpp
  src/segment_controller.cpp
  src/start_boost_controller.cpp
  src/topology_constraints.cpp
  src/transition_heading.cpp
  src/tf_jump_guard.cpp
  src/waypoint_verification.cpp
)

target_include_directories(unitree_topo_nav_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(unitree_topo_nav_core unitree_nav_safety)
target_link_libraries(unitree_topo_nav_core yaml-cpp)

add_library(unitree_topo_nav_obstacle_adapter
  src/obstacle_cloud_adapter.cpp
)

target_include_directories(unitree_topo_nav_obstacle_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(unitree_topo_nav_obstacle_adapter
  sensor_msgs
  unitree_nav_safety
)

add_library(unitree_topo_nav_localization_quality_adapter
  src/localization_quality_adapter.cpp
)

target_include_directories(unitree_topo_nav_localization_quality_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(unitree_topo_nav_localization_quality_adapter
  rclcpp
  unitree_nav_safety
  unitree_navigation_msgs
)

add_library(unitree_topo_nav_pose_provider
  src/pose_provider.cpp
)

target_include_directories(unitree_topo_nav_pose_provider PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(unitree_topo_nav_pose_provider
  geometry_msgs
  tf2
  tf2_ros
  unitree_nav_safety
)

add_library(unitree_topo_nav_navigation_session
  src/navigation_session.cpp
)

target_include_directories(unitree_topo_nav_navigation_session PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(unitree_topo_nav_navigation_session
  unitree_nav_safety
)

target_link_libraries(unitree_topo_nav_navigation_session unitree_topo_nav_core)

add_library(unitree_topo_nav_route_context_builder
  src/route_context_builder.cpp
)

target_include_directories(unitree_topo_nav_route_context_builder PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(unitree_topo_nav_route_context_builder
  unitree_navigation_msgs
)

target_link_libraries(unitree_topo_nav_route_context_builder unitree_topo_nav_core)

add_library(unitree_topo_nav_command_source_selector
  src/command_source_selector.cpp
)

target_include_directories(unitree_topo_nav_command_source_selector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(unitree_topo_nav_safety_runtime_adapter
  src/safety_runtime_adapter.cpp
)

target_include_directories(unitree_topo_nav_safety_runtime_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(unitree_topo_nav_safety_runtime_adapter
  rclcpp
  sensor_msgs
  unitree_nav_safety
  unitree_navigation_msgs
)

target_link_libraries(unitree_topo_nav_safety_runtime_adapter
  unitree_topo_nav_localization_quality_adapter
  unitree_topo_nav_navigation_session
)

add_executable(topo_nav_node
  src/topo_nav_node.cpp
)

target_include_directories(topo_nav_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

ament_target_dependencies(topo_nav_node
  rclcpp
  rclcpp_action
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
  unitree_nav_safety
  unitree_navigation_msgs
)

target_link_libraries(
  topo_nav_node
  unitree_topo_nav_core
  unitree_topo_nav_obstacle_adapter
  unitree_topo_nav_localization_quality_adapter
  unitree_topo_nav_pose_provider
  unitree_topo_nav_navigation_session
  unitree_topo_nav_safety_runtime_adapter
  unitree_topo_nav_route_context_builder
  unitree_topo_nav_command_source_selector
)

if(COMMAND rosidl_get_typesupport_target)
  rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
  target_link_libraries(topo_nav_node "${cpp_typesupport_target}")
else()
  rosidl_target_interfaces(topo_nav_node ${PROJECT_NAME} "rosidl_typesupport_cpp")
endif()

install(TARGETS
  unitree_topo_nav_core
  unitree_topo_nav_obstacle_adapter
  unitree_topo_nav_localization_quality_adapter
  unitree_topo_nav_pose_provider
  unitree_topo_nav_navigation_session
  unitree_topo_nav_safety_runtime_adapter
  unitree_topo_nav_route_context_builder
  unitree_topo_nav_command_source_selector
  topo_nav_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)

  add_test(
    NAME test_action_type_contract
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_action_type_contract.py
  )

  add_test(
    NAME test_cmd_vel_nav_contract
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_cmd_vel_nav_contract.py
  )

  add_test(
    NAME test_set_topology_active_goal_contract
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_set_topology_active_goal_contract.py
  )

  ament_add_gtest(test_topology_store
    test/test_topology_store.cpp
  )
  target_include_directories(test_topology_store PRIVATE include)
  target_link_libraries(test_topology_store unitree_topo_nav_core)

  ament_add_gtest(test_graph_planner
    test/test_graph_planner.cpp
  )
  target_include_directories(test_graph_planner PRIVATE include)
  target_link_libraries(test_graph_planner unitree_topo_nav_core)

  ament_add_gtest(test_obstacle_wait_policy
    test/test_obstacle_wait_policy.cpp
  )
  target_include_directories(test_obstacle_wait_policy PRIVATE include)
  target_link_libraries(test_obstacle_wait_policy unitree_topo_nav_core)

  ament_add_gtest(test_segment_controller
    test/test_segment_controller.cpp
  )
  target_include_directories(test_segment_controller PRIVATE include)
  target_link_libraries(test_segment_controller unitree_topo_nav_core)

  ament_add_gtest(test_arrival_evaluator
    test/test_arrival_evaluator.cpp
  )
  target_include_directories(test_arrival_evaluator PRIVATE include)
  target_link_libraries(test_arrival_evaluator unitree_topo_nav_core)

  ament_add_gtest(test_transition_heading
    test/test_transition_heading.cpp
  )
  target_include_directories(test_transition_heading PRIVATE include)
  target_link_libraries(test_transition_heading unitree_topo_nav_core)

  ament_add_gtest(test_tf_jump_guard
    test/test_tf_jump_guard.cpp
  )
  target_include_directories(test_tf_jump_guard PRIVATE include)
  target_link_libraries(test_tf_jump_guard unitree_topo_nav_core)

  ament_add_gtest(test_waypoint_verification
    test/test_waypoint_verification.cpp
  )
  target_include_directories(test_waypoint_verification PRIVATE include)
  ament_target_dependencies(test_waypoint_verification unitree_nav_safety)
  target_link_libraries(test_waypoint_verification unitree_topo_nav_core)

  ament_add_gtest(test_topology_constraints
    test/test_topology_constraints.cpp
  )
  target_include_directories(test_topology_constraints PRIVATE include)
  target_link_libraries(test_topology_constraints unitree_topo_nav_core)

  ament_add_gtest(test_start_boost_controller
    test/test_start_boost_controller.cpp
  )
  target_include_directories(test_start_boost_controller PRIVATE include)
  target_link_libraries(test_start_boost_controller unitree_topo_nav_core)

  ament_add_gtest(test_obstacle_cloud_adapter
    test/test_obstacle_cloud_adapter.cpp
  )
  target_include_directories(test_obstacle_cloud_adapter PRIVATE include)
  ament_target_dependencies(test_obstacle_cloud_adapter sensor_msgs unitree_nav_safety)
  target_link_libraries(test_obstacle_cloud_adapter unitree_topo_nav_obstacle_adapter)

  ament_add_gtest(test_localization_quality_adapter
    test/test_localization_quality_adapter.cpp
  )
  target_include_directories(test_localization_quality_adapter PRIVATE include)
  ament_target_dependencies(test_localization_quality_adapter
    rclcpp
    unitree_nav_safety
    unitree_navigation_msgs
  )
  target_link_libraries(
    test_localization_quality_adapter
    unitree_topo_nav_localization_quality_adapter
  )

  ament_add_gtest(test_pose_provider
    test/test_pose_provider.cpp
  )
  target_include_directories(test_pose_provider PRIVATE include)
  ament_target_dependencies(test_pose_provider
    geometry_msgs
    tf2
    tf2_ros
    unitree_nav_safety
  )
  target_link_libraries(test_pose_provider unitree_topo_nav_pose_provider)

  ament_add_gtest(test_navigation_session
    test/test_navigation_session.cpp
  )
  target_include_directories(test_navigation_session PRIVATE include)
  ament_target_dependencies(test_navigation_session unitree_nav_safety)
  target_link_libraries(test_navigation_session unitree_topo_nav_navigation_session)

  ament_add_gtest(test_safety_runtime_adapter
    test/test_safety_runtime_adapter.cpp
  )
  target_include_directories(test_safety_runtime_adapter PRIVATE include)
  ament_target_dependencies(test_safety_runtime_adapter
    rclcpp
    sensor_msgs
    unitree_nav_safety
    unitree_navigation_msgs
  )
  target_link_libraries(test_safety_runtime_adapter unitree_topo_nav_safety_runtime_adapter)

  ament_add_gtest(test_route_context_builder
    test/test_route_context_builder.cpp
  )
  target_include_directories(test_route_context_builder PRIVATE include)
  ament_target_dependencies(test_route_context_builder unitree_navigation_msgs)
  target_link_libraries(test_route_context_builder unitree_topo_nav_route_context_builder)

  ament_add_gtest(test_command_source_selector
    test/test_command_source_selector.cpp
  )
  target_include_directories(test_command_source_selector PRIVATE include)
  target_link_libraries(test_command_source_selector unitree_topo_nav_command_source_selector)

  add_launch_test(
    test/test_navigation_action_integration.py
    TARGET test_navigation_action_integration
    TIMEOUT 90
  )
  set_tests_properties(
    test_navigation_action_integration
    PROPERTIES
    ENVIRONMENT "ROS_LOG_DIR=/tmp/unitree_topo_nav_task6_test_logs;ROS_DOMAIN_ID=231"
  )

endif()

ament_export_include_directories(include)
ament_export_libraries(
  unitree_topo_nav_core
  unitree_topo_nav_obstacle_adapter
  unitree_topo_nav_localization_quality_adapter
  unitree_topo_nav_pose_provider
  unitree_topo_nav_navigation_session
  unitree_topo_nav_safety_runtime_adapter
  unitree_topo_nav_route_context_builder
  unitree_topo_nav_command_source_selector
)
ament_export_dependencies(
  rclcpp
  rclcpp_action
  action_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
  unitree_nav_safety
  unitree_navigation_msgs
  rosidl_default_runtime
)

ament_package()
