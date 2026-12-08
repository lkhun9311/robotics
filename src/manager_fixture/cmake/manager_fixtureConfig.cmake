# SPDX-License-Identifier: Apache-2.0
# find_package(manager_fixture REQUIRED) provides the imported target manager_fixture::manager_fixture
# (the manager_core library).
include(CMakeFindDependencyMacro)
find_dependency(runtime_core)
find_dependency(manager_ipc)
include("${CMAKE_CURRENT_LIST_DIR}/manager_fixtureTargets.cmake")
