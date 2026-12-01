cmake_minimum_required(VERSION 3.8)
project(localizer)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fexceptions")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread -fexceptions")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3)
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(interface REQUIRED)
find_package(unitree_navigation_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(yaml-cpp REQUIRED)

# === 新增：寻找 nav2_msgs ===
find_package(nav2_msgs REQUIRED)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)

add_library(localizer_icp
  src/localizers/commons.cpp
  src/localizers/icp_localizer.cpp
  src/localizers/sliding_submap_manager.cpp
)
target_include_directories(localizer_icp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/localizers>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(localizer_icp ${PCL_LIBRARIES})

add_library(localizer_tracking_health
  src/alignment_execution_policy.cpp
  src/alignment_quality_policy.cpp
  src/alignment_report_adapter.cpp
  src/lio_readiness.cpp
  src/relocalization_request_state.cpp
  src/tracking_health.cpp
)
target_include_directories(localizer_tracking_health PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(localizer_quality_ros
  src/localization_quality_publisher.cpp
)
target_include_directories(localizer_quality_ros PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(localizer_quality_ros
  builtin_interfaces
  rclcpp
  unitree_navigation_msgs
)
target_link_libraries(localizer_quality_ros localizer_tracking_health)

add_executable(localizer_node src/localizer_node.cpp)

# === 修改：把 nav2_msgs 加入依赖列表 ===
ament_target_dependencies(localizer_node
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  message_filters
  pcl_conversions
  tf2_ros
  geometry_msgs
  interface
  unitree_navigation_msgs
  nav2_msgs
)

target_link_libraries(
  localizer_node
  localizer_quality_ros
  localizer_tracking_health
  localizer_icp
  ${PCL_LIBRARIES}
  yaml-cpp
)

install(TARGETS localizer_node DESTINATION lib/${PROJECT_NAME})
install(
  TARGETS localizer_tracking_health localizer_quality_ros localizer_icp
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(
    NAME test_async_runtime_contract
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_async_runtime_contract.py
  )
  ament_add_gtest(test_startup_policy
    test/test_startup_policy.cpp
  )
  target_include_directories(test_startup_policy PRIVATE include)

  ament_add_gtest(test_initial_pose_policy
    test/test_initial_pose_policy.cpp
  )
  target_include_directories(test_initial_pose_policy PRIVATE include)

  ament_add_gtest(test_candidate_search_policy
    test/test_candidate_search_policy.cpp
  )
  target_include_directories(test_candidate_search_policy PRIVATE include)

  ament_add_gtest(test_relocalization_request_state
    test/test_relocalization_request_state.cpp
  )
  target_include_directories(test_relocalization_request_state PRIVATE include)
  target_link_libraries(test_relocalization_request_state localizer_tracking_health)

  ament_add_gtest(test_sliding_submap_manager
    test/test_sliding_submap_manager.cpp
    src/localizers/sliding_submap_manager.cpp
  )
  target_include_directories(test_sliding_submap_manager PRIVATE
    include
    src/localizers
  )
  target_link_libraries(test_sliding_submap_manager ${PCL_LIBRARIES})

  ament_add_gtest(test_candidate_alignment_runner
    test/test_candidate_alignment_runner.cpp
  )
  target_include_directories(test_candidate_alignment_runner PRIVATE include)

  ament_add_gtest(test_lio_readiness
    test/test_lio_readiness.cpp
  )
  target_include_directories(test_lio_readiness PRIVATE include)
  target_link_libraries(test_lio_readiness localizer_tracking_health)

  ament_add_gtest(test_tracking_health
    test/test_tracking_health.cpp
  )
  target_link_libraries(test_tracking_health localizer_tracking_health)

  ament_add_gtest(test_alignment_quality_policy
    test/test_alignment_quality_policy.cpp
  )
  target_link_libraries(test_alignment_quality_policy localizer_tracking_health)

  ament_add_gtest(test_alignment_report_adapter
    test/test_alignment_report_adapter.cpp
  )
  target_link_libraries(test_alignment_report_adapter localizer_tracking_health)

  ament_add_gtest(test_localization_quality_publisher
    test/test_localization_quality_publisher.cpp
  )
  ament_target_dependencies(test_localization_quality_publisher
    builtin_interfaces
    rclcpp
    unitree_navigation_msgs
  )
  target_link_libraries(test_localization_quality_publisher localizer_quality_ros)

  ament_add_gtest(test_alignment_execution_policy
    test/test_alignment_execution_policy.cpp
  )
  ament_target_dependencies(test_alignment_execution_policy
    builtin_interfaces
    rclcpp
    unitree_navigation_msgs
  )
  target_link_libraries(
    test_alignment_execution_policy
    localizer_quality_ros
    localizer_tracking_health
  )

  ament_add_gtest(test_icp_map_cache
    test/test_icp_map_cache.cpp
  )
  target_include_directories(test_icp_map_cache PRIVATE include src/localizers)
  target_link_libraries(test_icp_map_cache localizer_icp ${PCL_LIBRARIES})

  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
