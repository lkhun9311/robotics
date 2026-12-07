# SPDX-License-Identifier: Apache-2.0
# find_package(trajectory_core REQUIRED) provides the imported target trajectory_core::trajectory_core.
include(CMakeFindDependencyMacro)
find_dependency(runtime_core)
find_dependency(hal_contract)
find_dependency(manager_ipc)
include("${CMAKE_CURRENT_LIST_DIR}/trajectory_coreTargets.cmake")
