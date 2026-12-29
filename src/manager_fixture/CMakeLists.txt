# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.22)
project(manager_fixture LANGUAGES CXX)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/robotics_flags.cmake)
find_package(runtime_core REQUIRED)
find_package(manager_ipc REQUIRED)

# The library manager_core: the pure manager, its plans and its trace writer.
# main.cpp is the executable's socket loop and is not part of it.
add_library(manager_core
  src/json_trace.cpp
  src/manager_core.cpp
  src/plan.cpp
  src/scenario_checks.cpp)
add_library(manager_fixture::manager_fixture ALIAS manager_core)
# Exported as manager_fixture::manager_fixture, the name every consumable package uses.
set_target_properties(manager_core PROPERTIES EXPORT_NAME manager_fixture)
robotics_apply_flags(manager_core)
# The public headers need C++20; an outside consumer of the exported target gets it from here.
target_compile_features(manager_core PUBLIC cxx_std_20)
target_include_directories(manager_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(manager_core PUBLIC runtime_core::runtime_core manager_ipc::manager_ipc)

add_executable(manager_fixture src/main.cpp)
robotics_apply_flags(manager_fixture)
target_link_libraries(manager_fixture PRIVATE manager_core)

# Consumable package: find_package(manager_fixture REQUIRED) -> manager_fixture::manager_fixture.
install(TARGETS manager_core EXPORT manager_fixtureTargets ARCHIVE DESTINATION lib)
install(TARGETS manager_fixture RUNTIME DESTINATION lib/manager_fixture)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT manager_fixtureTargets NAMESPACE manager_fixture::
  DESTINATION share/manager_fixture/cmake)
install(FILES cmake/manager_fixtureConfig.cmake DESTINATION share/manager_fixture/cmake)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  file(GLOB MANAGER_FIXTURE_TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/*.cpp)
  add_executable(manager_fixture_tests ${MANAGER_FIXTURE_TESTS})
  robotics_apply_flags(manager_fixture_tests)
  target_link_libraries(manager_fixture_tests PRIVATE manager_core GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(manager_fixture_tests)
endif()
