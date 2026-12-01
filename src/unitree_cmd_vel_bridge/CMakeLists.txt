cmake_minimum_required(VERSION 3.8)
project(unitree_cmd_vel_bridge)

# 强制使用 C++17，以支持 nlohmann JSON 库
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 寻找所有依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(unitree_api REQUIRED)

# 编译Unitree /cmd_vel桥接节点；Go2/G1差异集中在cmd_vel_bridge.cpp里，官方API定义来自include/common和include/g1。
add_executable(unitree_cmd_vel_bridge_node
  src/cmd_vel_bridge.cpp
)

target_include_directories(unitree_cmd_vel_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/common>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/nlohmann>
)

# 3. 链接系统库和宇树库
ament_target_dependencies(unitree_cmd_vel_bridge_node
  rclcpp
  geometry_msgs
  std_srvs
  unitree_api
)

# 安装可执行文件
install(TARGETS
  unitree_cmd_vel_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装启动和配置文件
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_command_watchdog
    test/test_command_watchdog.cpp
  )
  target_include_directories(test_command_watchdog PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  ament_add_gtest(test_motion_enable_gate
    test/test_motion_enable_gate.cpp
  )
  target_include_directories(test_motion_enable_gate PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
endif()

ament_package()
