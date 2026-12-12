cmake_minimum_required(VERSION 3.20)
project(nebula_seyond_decoders)

find_package(autoware_cmake REQUIRED)
find_package(nebula_core_common REQUIRED)
find_package(nebula_core_decoders REQUIRED)
find_package(nebula_seyond_common REQUIRED)
autoware_package()

add_library(nebula_seyond_decoders SHARED src/seyond_decoder.cpp)

target_include_directories(
  nebula_seyond_decoders
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)

target_link_libraries(
  nebula_seyond_decoders
  PUBLIC nebula_core_common::nebula_core_common
         nebula_seyond_common::nebula_seyond_common
         nebula_core_decoders::nebula_core_decoders)

install(TARGETS nebula_seyond_decoders EXPORT export_nebula_seyond_decoders)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})
install(FILES LICENSE.vendor VENDOR_PROVENANCE.md DESTINATION share/${PROJECT_NAME})

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_targets(export_nebula_seyond_decoders)
ament_export_dependencies(nebula_core_common nebula_seyond_common nebula_core_decoders)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_gtest(test_seyond_decoder tests/test_seyond_decoder.cpp tests/test_seyond_modes.cpp
                  tests/test_sdk_geometry.cpp tests/test_frame_assembly.cpp
                  tests/test_packet_checksum.cpp)
  target_link_libraries(test_seyond_decoder nebula_seyond_decoders)

endif()

ament_package()
