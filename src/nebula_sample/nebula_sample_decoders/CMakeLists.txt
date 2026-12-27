cmake_minimum_required(VERSION 3.20)
project(nebula_sample_decoders)

find_package(autoware_cmake REQUIRED)
autoware_package()

# Sample Decoder
add_library(nebula_sample_decoders SHARED src/sample_decoder.cpp)

target_include_directories(
  nebula_sample_decoders
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)

target_link_libraries(
  nebula_sample_decoders
  PUBLIC nebula_core_common::nebula_core_common
         nebula_sample_common::nebula_sample_common
         nebula_core_decoders::nebula_core_decoders)

install(TARGETS nebula_sample_decoders EXPORT export_nebula_sample_decoders)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_targets(export_nebula_sample_decoders)

ament_export_dependencies(nebula_core_common nebula_sample_common nebula_core_decoders)

ament_package()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_sample_decoder test/test_sample_decoder.cpp)
  target_link_libraries(test_sample_decoder nebula_sample_decoders)
endif()
