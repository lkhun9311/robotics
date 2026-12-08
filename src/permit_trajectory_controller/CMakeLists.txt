# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.22)
project(permit_trajectory_controller LANGUAGES CXX)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/robotics_flags.cmake)
find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(runtime_core REQUIRED)
find_package(hal_contract REQUIRED)
find_package(manager_ipc REQUIRED)
find_package(trajectory_core REQUIRED)

# The plugin library.
# The pure libraries are linked in statically and their symbols kept local (--exclude-libs), so
# nothing in a host process binds to them.
file(GLOB PTC_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)
add_library(permit_trajectory_controller SHARED ${PTC_SOURCES})
robotics_apply_flags(permit_trajectory_controller)
target_compile_features(permit_trajectory_controller PUBLIC cxx_std_20)
target_include_directories(permit_trajectory_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(permit_trajectory_controller PUBLIC
  controller_interface::controller_interface hardware_interface::hardware_interface
  pluginlib::pluginlib rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle
  runtime_core::runtime_core hal_contract::hal_contract manager_ipc::manager_ipc
  trajectory_core::trajectory_core ${CMAKE_DL_LIBS})
target_link_options(permit_trajectory_controller PRIVATE -Wl,--exclude-libs,ALL -Wl,--no-undefined)

pluginlib_export_plugin_description_file(controller_interface
  permit_trajectory_controller_plugins.xml)

install(TARGETS permit_trajectory_controller LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  find_package(Threads REQUIRED)
  find_package(direct_backend REQUIRED)
  find_package(class_loader REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(canopen_backend REQUIRED)
  find_package(arm_hw REQUIRED)
  include(GoogleTest)
  set(PTC_TEST_URDF ${CMAKE_CURRENT_SOURCE_DIR}/test/arm_direct.urdf)

  # The controller over loaned handles, a real manager link, and a real Hal for the seal.
  add_executable(permit_trajectory_controller_tests test/test_controller.cpp test/main.cpp)
  robotics_apply_flags(permit_trajectory_controller_tests)
  target_link_libraries(permit_trajectory_controller_tests PRIVATE
    permit_trajectory_controller direct_backend::direct_backend GTest::gtest Threads::Threads)
  target_compile_definitions(permit_trajectory_controller_tests PRIVATE
    PTC_TEST_URDF="${PTC_TEST_URDF}")
  gtest_discover_tests(permit_trajectory_controller_tests DISCOVERY_TIMEOUT 30)

  # The unload test does not link the plugin library: it loads it through class_loader, as
  # pluginlib does.
  add_executable(permit_trajectory_controller_unload_tests test/test_unload.cpp test/main.cpp)
  robotics_apply_flags(permit_trajectory_controller_unload_tests)
  target_link_libraries(permit_trajectory_controller_unload_tests PRIVATE
    controller_interface::controller_interface class_loader::class_loader pluginlib::pluginlib
    rclcpp::rclcpp GTest::gtest Threads::Threads ${CMAKE_DL_LIBS})
  target_compile_definitions(permit_trajectory_controller_unload_tests PRIVATE
    PTC_LIBRARY="$<TARGET_FILE:permit_trajectory_controller>")
  add_dependencies(permit_trajectory_controller_unload_tests permit_trajectory_controller)
  # test/lsan.supp: a ROS type support cache reported at exit, nothing of this package.
  gtest_discover_tests(permit_trajectory_controller_unload_tests DISCOVERY_TIMEOUT 30
    PROPERTIES ENVIRONMENT "LSAN_OPTIONS=suppressions=${CMAKE_CURRENT_SOURCE_DIR}/test/lsan.supp")

  # The controller in an in-process ControllerManager with arm_hw/DirectArmHw.
  # The test links the installed arm_hw plugin library, the very file pluginlib loads, so its
  # clock seam (arm_hw::testing::set_clock) is the one the loaded hardware reads.
  get_filename_component(ARM_HW_PREFIX "${arm_hw_DIR}/../../.." ABSOLUTE)
  find_library(ARM_HW_PLUGIN_LIBRARY arm_hw PATHS "${ARM_HW_PREFIX}/lib" NO_DEFAULT_PATH REQUIRED)
  add_executable(permit_trajectory_controller_cm_tests test/test_with_direct_arm_hw.cpp
    test/main.cpp)
  robotics_apply_flags(permit_trajectory_controller_cm_tests)
  target_include_directories(permit_trajectory_controller_cm_tests PRIVATE
    "${ARM_HW_PREFIX}/include")
  target_link_libraries(permit_trajectory_controller_cm_tests PRIVATE
    permit_trajectory_controller ${ARM_HW_PLUGIN_LIBRARY} controller_manager::controller_manager
    canopen_backend::canopen_backend direct_backend::direct_backend GTest::gtest
    Threads::Threads)
  # The B-path controller configuration, read from robot_bringup's source tree.
  target_compile_definitions(permit_trajectory_controller_cm_tests PRIVATE
    PTC_TEST_URDF="${PTC_TEST_URDF}"
    PTC_BPATH_CONTROLLERS_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../robot_bringup/config/bpath_controllers.yaml")
  gtest_discover_tests(permit_trajectory_controller_cm_tests DISCOVERY_TIMEOUT 30)
endif()

ament_package()
