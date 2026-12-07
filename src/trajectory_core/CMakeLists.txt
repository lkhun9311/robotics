# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.22)
project(trajectory_core LANGUAGES CXX)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/robotics_flags.cmake)
find_package(runtime_core REQUIRED)
find_package(hal_contract REQUIRED)
find_package(manager_ipc REQUIRED)

file(GLOB TRAJECTORY_CORE_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)
add_library(trajectory_core ${TRAJECTORY_CORE_SOURCES})
add_library(trajectory_core::trajectory_core ALIAS trajectory_core)
robotics_apply_flags(trajectory_core)
# The public headers need C++20; an outside consumer of the exported target gets it from here.
target_compile_features(trajectory_core PUBLIC cxx_std_20)
target_include_directories(trajectory_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(trajectory_core PUBLIC
  runtime_core::runtime_core hal_contract::hal_contract manager_ipc::manager_ipc)

# Consumable package: find_package(trajectory_core REQUIRED) -> trajectory_core::trajectory_core.
install(TARGETS trajectory_core EXPORT trajectory_coreTargets ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT trajectory_coreTargets NAMESPACE trajectory_core::
  DESTINATION share/trajectory_core/cmake)
install(FILES cmake/trajectory_coreConfig.cmake DESTINATION share/trajectory_core/cmake)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  find_package(Threads REQUIRED)
  # The tests that need a real HAL drive hal_contract::Hal over the in-process DirectBackend.
  find_package(direct_backend REQUIRED)
  file(GLOB TRAJECTORY_CORE_TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/*.cpp)
  add_executable(trajectory_core_tests ${TRAJECTORY_CORE_TESTS})
  robotics_apply_flags(trajectory_core_tests)
  target_link_libraries(trajectory_core_tests PRIVATE
    trajectory_core direct_backend::direct_backend GTest::gtest_main Threads::Threads)
  include(GoogleTest)
  gtest_discover_tests(trajectory_core_tests DISCOVERY_TIMEOUT 60)
endif()
