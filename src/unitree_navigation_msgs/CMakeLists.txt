cmake_minimum_required(VERSION 3.8)
project(unitree_navigation_msgs)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LocalizationQuality.msg"
  "msg/NavigationSafetyStatus.msg"
  "msg/SafetyEvent.msg"
  "msg/RouteContext.msg"
  "msg/VelocityProposal.msg"
  "action/NavigateToNode.action"
  DEPENDENCIES
    builtin_interfaces
    geometry_msgs
    std_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_generated_interfaces
    test/test_generated_interfaces.cpp
  )

  add_test(
    NAME test_manifest_dependencies
    COMMAND ${CMAKE_COMMAND}
      -DPACKAGE_XML=${CMAKE_CURRENT_SOURCE_DIR}/package.xml
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/check_manifest_dependencies.cmake
  )

  if(TARGET test_generated_interfaces)
    if(COMMAND rosidl_get_typesupport_target)
      rosidl_get_typesupport_target(
        cpp_typesupport_target
        ${PROJECT_NAME}
        "rosidl_typesupport_cpp"
      )
      target_link_libraries(test_generated_interfaces "${cpp_typesupport_target}")
    else()
      rosidl_target_interfaces(
        test_generated_interfaces
        ${PROJECT_NAME}
        "rosidl_typesupport_cpp"
      )
    endif()
  endif()
endif()

ament_export_dependencies(
  builtin_interfaces
  geometry_msgs
  rosidl_default_runtime
  std_msgs
)

ament_package()
