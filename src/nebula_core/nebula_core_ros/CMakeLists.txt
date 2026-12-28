cmake_minimum_required(VERSION 3.20)
project(nebula_core_ros)

find_package(autoware_cmake REQUIRED)
find_package(Boost REQUIRED)
autoware_package()

# Common library for parameter descriptors
add_library(nebula_core_ros SHARED src/parameter_descriptors.cpp)

target_sources(
  nebula_core_ros PRIVATE src/agnocast_wrapper/node.cpp
                          src/agnocast_wrapper/runtime.cpp)

if(DEFINED ENV{ENABLE_AGNOCAST} AND "$ENV{ENABLE_AGNOCAST}" STREQUAL "1")
  find_package(agnocastlib REQUIRED)
  find_package(glog REQUIRED)
  # USE_AGNOCAST_ENABLED is PUBLIC because it picks which Node class this library compiles into
  # itself, and consumers must see the same one.
  target_compile_definitions(nebula_core_ros PUBLIC USE_AGNOCAST_ENABLED)
  # glog is only for the executables nebula_agnocast_wrapper_register_node() generates, which
  # install a failure signal handler, so the macro links it into them. It is not linked here, where
  # it would reach every consumer: glog's target also links libunwind (glog 0.4, Ubuntu 22.04), and
  # a consumer's calls to _Unwind_Resume can then bind to it while exceptions are raised through
  # libgcc_s. Mixing the two aborts the process.
  target_link_libraries(
    nebula_core_ros
    PUBLIC agnocastlib::agnocast
           agnocast_cie_thread_configurator::agnocast_thread_configurator)
endif()

target_include_directories(
  nebula_core_ros PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                         $<INSTALL_INTERFACE:include>)

# Everything the public headers include is linked PUBLIC, so that a consumer linking only
# nebula_core_ros can compile against any of them.
target_link_libraries(
  nebula_core_ros
  PUBLIC Boost::headers
         ${diagnostic_msgs_TARGETS}
         diagnostic_updater::diagnostic_updater
         ${geometry_msgs_TARGETS}
         message_filters::message_filters
         nebula_core_common::nebula_core_common
         rclcpp::rclcpp
         rcpputils::rcpputils
         rosbag2_storage::rosbag2_storage
         ${sensor_msgs_TARGETS}
         ${std_msgs_TARGETS}
         sync_tooling_msgs::sync_tooling_msgs
         tf2::tf2
         tf2_ros::tf2_ros)

install(
  TARGETS nebula_core_ros
  EXPORT export_nebula_core_ros
  LIBRARY DESTINATION lib)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)

  ament_lint_auto_find_test_dependencies()

  # Unit tests
  ament_add_gtest(test_single_consumer_processor
                  test/test_single_consumer_processor.cpp)
  target_include_directories(test_single_consumer_processor PRIVATE include)
  target_link_libraries(test_single_consumer_processor
                        nebula_core_common::nebula_core_common rcpputils::rcpputils)

  ament_add_gtest(test_severity_latch test/test_severity_latch.cpp)
  target_link_libraries(test_severity_latch nebula_core_ros)
endif()

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_targets(export_nebula_core_ros)

install(DIRECTORY schema DESTINATION share/${PROJECT_NAME})

# The register_node macro reaches consumers through CONFIG_EXTRAS.
list(APPEND ${PROJECT_NAME}_CONFIG_EXTRAS
  "cmake/agnocast_wrapper_config_extras.cmake")

install(
  FILES cmake/agnocast_wrapper_config_extras.cmake
        cmake/nebula_agnocast_wrapper_register_node.cmake
  DESTINATION share/${PROJECT_NAME}/cmake)

install(DIRECTORY templates DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(
  Boost
  diagnostic_msgs
  diagnostic_updater
  geometry_msgs
  message_filters
  nebula_core_common
  rclcpp
  rcpputils
  rosbag2_storage
  sensor_msgs
  std_msgs
  sync_tooling_msgs
  tf2
  tf2_ros)

if(DEFINED ENV{ENABLE_AGNOCAST} AND "$ENV{ENABLE_AGNOCAST}" STREQUAL "1")
  ament_export_dependencies(agnocastlib agnocast_cie_thread_configurator glog)
endif()

ament_package()
