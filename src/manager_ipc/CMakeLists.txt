# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.22)
project(manager_ipc LANGUAGES CXX)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/robotics_flags.cmake)
find_package(hal_contract REQUIRED)

file(GLOB MANAGER_IPC_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)
add_library(manager_ipc ${MANAGER_IPC_SOURCES})
add_library(manager_ipc::manager_ipc ALIAS manager_ipc)
robotics_apply_flags(manager_ipc)
# The public headers need C++20; an outside consumer of the exported target gets it from here.
target_compile_features(manager_ipc PUBLIC cxx_std_20)
target_include_directories(manager_ipc PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
# AuthorityId comes from hal_contract's records.
target_link_libraries(manager_ipc PUBLIC hal_contract::hal_contract)

# Consumable package: find_package(manager_ipc REQUIRED) -> manager_ipc::manager_ipc.
install(TARGETS manager_ipc EXPORT manager_ipcTargets ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT manager_ipcTargets NAMESPACE manager_ipc:: DESTINATION share/manager_ipc/cmake)
install(FILES cmake/manager_ipcConfig.cmake DESTINATION share/manager_ipc/cmake)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  file(GLOB MANAGER_IPC_TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/*.cpp)
  add_executable(manager_ipc_tests ${MANAGER_IPC_TESTS})
  robotics_apply_flags(manager_ipc_tests)
  target_link_libraries(manager_ipc_tests PRIVATE manager_ipc GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(manager_ipc_tests)
endif()
