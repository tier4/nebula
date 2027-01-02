cmake_minimum_required(VERSION 3.20)
project(nebula_velodyne_decoders)

find_package(autoware_cmake REQUIRED)
find_package(Boost REQUIRED)
autoware_package()

# Velodyne Decoder
add_library(
  nebula_velodyne_decoders SHARED
  src/velodyne_driver.cpp src/decoders/vls128_decoder.cpp
  src/decoders/vlp16_decoder.cpp src/decoders/vlp32_decoder.cpp)

target_include_directories(
  nebula_velodyne_decoders
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)

target_link_libraries(
  nebula_velodyne_decoders
  PUBLIC
  angles::angles
  nebula_core_common::nebula_core_common
  nebula_velodyne_common::nebula_velodyne_common
  nebula_core_decoders::nebula_core_decoders
  ${velodyne_msgs_TARGETS})

target_link_libraries(nebula_velodyne_decoders PUBLIC Boost::headers)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_velodyne_elevation test/test_velodyne_elevation.cpp)
  target_link_libraries(test_velodyne_elevation nebula_velodyne_decoders)
  target_compile_definitions(
    test_velodyne_elevation
    PRIVATE CALIBRATION_DIR="${CMAKE_CURRENT_SOURCE_DIR}/calibration")

  ament_add_gtest(test_velodyne_return_type test/test_velodyne_return_type.cpp)
  target_link_libraries(test_velodyne_return_type nebula_velodyne_decoders)
  target_compile_definitions(
    test_velodyne_return_type
    PRIVATE CALIBRATION_DIR="${CMAKE_CURRENT_SOURCE_DIR}/calibration")
endif()

install(TARGETS nebula_velodyne_decoders EXPORT export_nebula_velodyne_decoders)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})

install(DIRECTORY calibration DESTINATION share/${PROJECT_NAME})

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_targets(export_nebula_velodyne_decoders)

ament_export_dependencies(
  Boost
  angles
  nebula_core_common
  nebula_velodyne_common
  nebula_core_decoders
  velodyne_msgs)

ament_package()
