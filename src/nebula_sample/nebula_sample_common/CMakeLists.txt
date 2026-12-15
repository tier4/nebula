cmake_minimum_required(VERSION 3.20)
project(nebula_sample_common)

find_package(autoware_cmake REQUIRED)
autoware_package()

add_library(nebula_sample_common INTERFACE)

target_include_directories(
  nebula_sample_common
  INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:include>)
target_link_libraries(nebula_sample_common
                      INTERFACE nebula_core_common::nebula_core_common
                                nebula_core_decoders::nebula_core_decoders)

install(TARGETS nebula_sample_common EXPORT export_nebula_sample_common)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})

ament_export_targets(export_nebula_sample_common)
ament_export_dependencies(nebula_core_common nebula_core_decoders)

ament_package()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_sample_common test/test_sample_common.cpp)
  target_link_libraries(test_sample_common nebula_sample_common)
endif()
