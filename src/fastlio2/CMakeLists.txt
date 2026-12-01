cmake_minimum_required(VERSION 3.8)
project(fastlio2)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fexceptions" )
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread -fexceptions")


if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3)
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_compile_definitions(SOPHUS_USE_BASIC_LOGGING)

add_definitions(-DMP_EN)
add_definitions(-DMP_PROC_NUM=4)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

find_package(OpenMP QUIET)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Sophus REQUIRED)
find_package(yaml-cpp REQUIRED)


set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}   ${OpenMP_C_FLAGS}")

set(SRC_LIST src/map_builder/adaptive_voxel_grid.cpp
             src/map_builder/commons.cpp
             src/map_builder/ieskf.cpp
             src/map_builder/imu_processor.cpp
             src/map_builder/ikd_Tree.cpp
             src/map_builder/lidar_processor.cpp
             src/map_builder/map_builder.cpp
             src/utils.cpp)

add_executable(lio_node src/lio_node.cpp src/mapping_trace.cpp ${SRC_LIST})
target_include_directories(lio_node PRIVATE
  include
  ${PCL_INCLUDE_DIRS}
)
ament_target_dependencies(lio_node rclcpp std_msgs tf2 tf2_ros nav_msgs sensor_msgs livox_ros_driver2 pcl_conversions geometry_msgs visualization_msgs)
target_link_libraries(lio_node
  Sophus::Sophus
  yaml-cpp
  ${PCL_LIBRARIES}
)


install(TARGETS lio_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})




if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)

  add_test(
    NAME test_frame_profile_contract
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_frame_profile_contract.py
      ${CMAKE_CURRENT_SOURCE_DIR}/config
      ${CMAKE_CURRENT_SOURCE_DIR}/src/lio_node.cpp
  )

  ament_add_gtest(test_qos_profiles
    test/test_qos_profiles.cpp
  )
  ament_target_dependencies(test_qos_profiles rclcpp)
  target_include_directories(test_qos_profiles PRIVATE include)

  ament_add_gtest(test_gravity_calibration
    test/test_gravity_calibration.cpp
    src/map_builder/ieskf.cpp
  )
  target_include_directories(test_gravity_calibration PRIVATE
    src
    ${PCL_INCLUDE_DIRS}
  )
  target_link_libraries(test_gravity_calibration
    Sophus::Sophus
    ${PCL_LIBRARIES}
  )

  ament_add_gtest(test_lidar_measurement_model
    test/test_lidar_measurement_model.cpp
  )
  target_include_directories(test_lidar_measurement_model PRIVATE
    src
    ${EIGEN3_INCLUDE_DIRS}
  )
  target_link_libraries(test_lidar_measurement_model Sophus::Sophus)

  ament_add_gtest(test_adaptive_voxel_and_pca_plane
    test/test_adaptive_voxel_and_pca_plane.cpp
    src/map_builder/adaptive_voxel_grid.cpp
    src/map_builder/commons.cpp
  )
  target_include_directories(test_adaptive_voxel_and_pca_plane PRIVATE
    src
    ${EIGEN3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
  )
  target_link_libraries(test_adaptive_voxel_and_pca_plane
    ${PCL_LIBRARIES}
  )

  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
