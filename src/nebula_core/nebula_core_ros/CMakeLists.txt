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
  target_link_libraries(nebula_core_ros PUBLIC agnocastlib::agnocast)
endif()

target_include_directories(
  nebula_core_ros PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                         $<INSTALL_INTERFACE:include>)

target_link_libraries(
  nebula_core_ros PUBLIC rclcpp::rclcpp nebula_core_common::nebula_core_common
                         rosbag2_storage::rosbag2_storage Boost::headers)

ament_target_dependencies(nebula_core_ros PUBLIC sensor_msgs)

install(
  TARGETS nebula_core_ros
  EXPORT export_nebula_core_ros
  LIBRARY DESTINATION lib)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rcpputils REQUIRED)

  ament_lint_auto_find_test_dependencies()

  # Unit tests
  ament_add_gtest(test_single_consumer_processor
                  test/test_single_consumer_processor.cpp)
  target_include_directories(test_single_consumer_processor PRIVATE include)
  target_link_libraries(test_single_consumer_processor
                        nebula_core_common::nebula_core_common rcpputils::rcpputils)

  ament_add_gtest(test_severity_latch test/test_severity_latch.cpp)
  target_link_libraries(test_severity_latch nebula_core_ros
                        diagnostic_updater::diagnostic_updater)

  ament_add_gtest(test_ros_utilities test/test_ros_utilities.cpp)
  target_link_libraries(test_ros_utilities nebula_core_ros)

  ament_add_gtest(test_agnocast_runtime test/test_agnocast_runtime.cpp)
  target_link_libraries(test_agnocast_runtime nebula_core_ros)

  find_package(sync_tooling_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  ament_add_gtest(test_sync_tooling_worker test/test_sync_tooling_worker.cpp)
  target_link_libraries(test_sync_tooling_worker nebula_core_ros)
  ament_target_dependencies(test_sync_tooling_worker sync_tooling_msgs std_msgs)

  ament_add_gtest(test_diagnostic_tasks test/test_diagnostic_tasks.cpp)
  target_link_libraries(test_diagnostic_tasks nebula_core_ros
                        diagnostic_updater::diagnostic_updater)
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

ament_export_dependencies(Boost diagnostic_msgs diagnostic_updater
                          nebula_core_common rclcpp rosbag2_storage sensor_msgs)

if(DEFINED ENV{ENABLE_AGNOCAST} AND "$ENV{ENABLE_AGNOCAST}" STREQUAL "1")
  ament_export_dependencies(agnocastlib glog)
endif()

ament_package()
