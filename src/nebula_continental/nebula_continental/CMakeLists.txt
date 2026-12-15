cmake_minimum_required(VERSION 3.20)
project(nebula_continental)

find_package(autoware_cmake REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)
autoware_package()

if("$ENV{ENABLE_AGNOCAST}" AND NOT agnocast_components_FOUND)
  message(FATAL_ERROR "agnocast_components is required when Agnocast is enabled")
endif()

# # Continental

# ARS548
add_library(
  continental_ars548_ros_wrapper SHARED
  src/continental_ars548_ros_wrapper.cpp
  src/continental_ars548_decoder_wrapper.cpp
  src/continental_ars548_hw_interface_wrapper.cpp)

target_include_directories(
  continental_ars548_ros_wrapper
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)

target_link_libraries(
  continental_ars548_ros_wrapper
  PUBLIC diagnostic_updater::diagnostic_updater
         nebula_continental_decoders::nebula_continental_decoders
         nebula_continental_hw_interfaces::nebula_continental_hw_interfaces
         nebula_core_ros::nebula_core_ros)
ament_target_dependencies(
  continental_ars548_ros_wrapper
  PUBLIC
  autoware_sensing_msgs
  continental_msgs
  continental_srvs
  diagnostic_msgs
  geometry_msgs
  nebula_msgs
  radar_msgs
  sensor_msgs
  visualization_msgs
  sync_tooling_msgs
  rclcpp_components
  tf2_ros)

nebula_agnocast_wrapper_register_node(
  continental_ars548_ros_wrapper PLUGIN "ContinentalARS548RosWrapper"
  EXECUTABLE continental_ars548_ros_wrapper_node
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor)

# SRR520
add_library(
  continental_srr520_ros_wrapper SHARED
  src/continental_srr520_ros_wrapper.cpp
  src/continental_srr520_decoder_wrapper.cpp
  src/continental_srr520_hw_interface_wrapper.cpp)

target_include_directories(
  continental_srr520_ros_wrapper
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)

target_link_libraries(
  continental_srr520_ros_wrapper
  PUBLIC nebula_continental_decoders::nebula_continental_decoders
         nebula_continental_hw_interfaces::nebula_continental_hw_interfaces
         nebula_core_ros::nebula_core_ros)

ament_target_dependencies(
  continental_srr520_ros_wrapper
  PUBLIC
  continental_msgs
  continental_srvs
  diagnostic_msgs
  geometry_msgs
  nebula_msgs
  radar_msgs
  sensor_msgs
  visualization_msgs
  rclcpp_components
  message_filters
  tf2_ros)

nebula_agnocast_wrapper_register_node(
  continental_srr520_ros_wrapper PLUGIN "ContinentalSRR520RosWrapper"
  EXECUTABLE continental_srr520_ros_wrapper_node)

install(
  TARGETS continental_ars548_ros_wrapper
  EXPORT export_continental_ars548_ros_wrapper
  LIBRARY DESTINATION lib)
install(
  TARGETS continental_srr520_ros_wrapper
  EXPORT export_continental_srr520_ros_wrapper
  LIBRARY DESTINATION lib)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rosbag2_cpp REQUIRED)

  ament_lint_auto_find_test_dependencies()

  add_definitions(
    -D_SRC_RESOURCES_DIR_PATH="${PROJECT_SOURCE_DIR}/test_resources/")

  # ARS548 tests
  add_library(
    continental_ros_decoder_test_ars548 SHARED
    tests/continental_ros_decoder_test_ars548.cpp
    tests/parameter_descriptors.cpp)
  target_include_directories(continental_ros_decoder_test_ars548
                             PRIVATE tests include)
  target_link_libraries(
    continental_ros_decoder_test_ars548
    PRIVATE nebula_core_common::nebula_core_common
            rosbag2_cpp::rosbag2_cpp diagnostic_updater::diagnostic_updater
            nebula_continental_decoders::nebula_continental_decoders
            nebula_core_ros::nebula_core_ros)

  ament_add_gtest(continental_ros_decoder_test_main_ars548
                  tests/continental_ros_decoder_test_main_ars548.cpp)
  target_include_directories(continental_ros_decoder_test_main_ars548
                             PRIVATE tests)
  target_link_libraries(
    continental_ros_decoder_test_main_ars548
    continental_ros_decoder_test_ars548
    nebula_core_common::nebula_core_common
    nebula_continental_decoders::nebula_continental_decoders
    diagnostic_updater::diagnostic_updater)

  # SRR520 tests
  add_library(
    continental_ros_decoder_test_srr520 SHARED
    tests/continental_ros_decoder_test_srr520.cpp
    tests/parameter_descriptors.cpp)
  target_include_directories(continental_ros_decoder_test_srr520
                             PRIVATE tests include)
  target_link_libraries(
    continental_ros_decoder_test_srr520 nebula_core_common::nebula_core_common
    rosbag2_cpp::rosbag2_cpp diagnostic_updater::diagnostic_updater
    nebula_continental_decoders::nebula_continental_decoders
    nebula_core_ros::nebula_core_ros)

  ament_add_gtest(continental_ros_decoder_test_main_srr520
                  tests/continental_ros_decoder_test_main_srr520.cpp)
  target_include_directories(continental_ros_decoder_test_main_srr520
                             PRIVATE tests)
  target_link_libraries(
    continental_ros_decoder_test_main_srr520
    continental_ros_decoder_test_srr520
    nebula_core_common::nebula_core_common
    nebula_continental_decoders::nebula_continental_decoders
    diagnostic_updater::diagnostic_updater)

  # ROS wrapper tests
  ament_add_gtest(test_ars548_ros_wrapper tests/test_ars548_ros_wrapper.cpp)
  target_include_directories(test_ars548_ros_wrapper PRIVATE include)
  target_link_libraries(test_ars548_ros_wrapper continental_ars548_ros_wrapper)

  ament_add_gtest(test_ars548_hw_wrapper tests/test_ars548_hw_wrapper.cpp)
  target_include_directories(test_ars548_hw_wrapper PRIVATE include)
  target_link_libraries(test_ars548_hw_wrapper continental_ars548_ros_wrapper)

  ament_add_gtest(test_srr520_ros_wrapper tests/test_srr520_ros_wrapper.cpp)
  target_include_directories(test_srr520_ros_wrapper PRIVATE include)
  target_link_libraries(test_srr520_ros_wrapper continental_srr520_ros_wrapper)

  install(DIRECTORY test_resources DESTINATION share/${PROJECT_NAME})
endif()

install(DIRECTORY config launch schema DESTINATION share/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_targets(export_continental_ars548_ros_wrapper)
ament_export_targets(export_continental_srr520_ros_wrapper)

ament_export_dependencies(
  autoware_sensing_msgs
  continental_msgs
  continental_srvs
  diagnostic_msgs
  diagnostic_updater
  geometry_msgs
  message_filters
  nebula_core_common
  nebula_continental_common
  nebula_continental_decoders
  nebula_continental_hw_interfaces
  nebula_msgs
  nebula_core_ros
  radar_msgs
  rclcpp_components
  sensor_msgs
  sync_tooling_msgs
  tf2_ros
  visualization_msgs
  yaml-cpp)

if("$ENV{ENABLE_AGNOCAST}")
  ament_export_dependencies(agnocast_components)
endif()

ament_package()
