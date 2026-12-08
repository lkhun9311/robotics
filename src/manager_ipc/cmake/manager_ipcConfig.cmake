# SPDX-License-Identifier: Apache-2.0
# find_package(manager_ipc REQUIRED) provides the imported target manager_ipc::manager_ipc.
include(CMakeFindDependencyMacro)
find_dependency(hal_contract)
include("${CMAKE_CURRENT_LIST_DIR}/manager_ipcTargets.cmake")
