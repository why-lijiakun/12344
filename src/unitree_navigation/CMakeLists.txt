cmake_minimum_required(VERSION 3.8)
project(unitree_navigation)

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)

  add_test(
    NAME test_metapackage_manifest
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_metapackage_manifest.py
  )
endif()

ament_package()
