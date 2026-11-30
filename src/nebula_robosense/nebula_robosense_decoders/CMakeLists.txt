cmake_minimum_required(VERSION 3.20)
project(nebula_robosense_decoders)

find_package(autoware_cmake REQUIRED)
find_package(Boost REQUIRED)
find_package(sensor_msgs REQUIRED)
autoware_package()

# Robosense Decoder
add_library(nebula_robosense_decoders SHARED src/robosense_driver.cpp)

target_include_directories(
  nebula_robosense_decoders
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)

target_link_libraries(
  nebula_robosense_decoders
  PUBLIC nebula_core_common::nebula_core_common
         nebula_robosense_common::nebula_robosense_common
         nebula_core_decoders::nebula_core_decoders
         Boost::headers)

ament_target_dependencies(nebula_robosense_decoders PUBLIC sensor_msgs)

# Robosense Info Decoder
add_library(
  nebula_robosense_decoders_info SHARED
  src/robosense_info_driver.cpp)

target_include_directories(
  nebula_robosense_decoders_info
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)

target_link_libraries(
  nebula_robosense_decoders_info
  PUBLIC nebula_core_common::nebula_core_common
         nebula_robosense_common::nebula_robosense_common
         nebula_core_decoders::nebula_core_decoders
         Boost::headers)

ament_target_dependencies(nebula_robosense_decoders_info PUBLIC sensor_msgs)

install(TARGETS nebula_robosense_decoders
        EXPORT export_nebula_robosense_decoders)
install(TARGETS nebula_robosense_decoders_info
        EXPORT export_nebula_robosense_decoders_info)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})
install(FILES LICENSE.vendor DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_directional_decoders tests/test_directional_decoders.cpp
                  tests/test_directional_modes.cpp)
  target_link_libraries(test_directional_decoders nebula_robosense_decoders
                        nebula_robosense_decoders_info)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

endif()


ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_targets(export_nebula_robosense_decoders)
ament_export_targets(export_nebula_robosense_decoders_info)

ament_export_dependencies(Boost nebula_core_common nebula_robosense_common
                          nebula_core_decoders sensor_msgs)

ament_package()
