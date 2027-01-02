#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Every repository check.
# CI and local runs use this same script inside the dev image.
set -eo pipefail
cd "$(dirname "$0")/../.."
# ROS setup scripts read unset variables, so `set -u` comes only after sourcing.
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
export UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
mkdir -p artifacts
# A value that cannot be read is written as "unknown" together with the reason, never dropped.
python3 - > artifacts/run-manifest.json <<'EOF'
import datetime, json, os, subprocess

manifest, errors = {}, {}
for key, cmd in {
    "git_sha": ["git", "-c", f"safe.directory={os.getcwd()}", "rev-parse", "HEAD"],
    "kernel": ["uname", "-r"],
    "gcc": ["g++", "-dumpfullversion"],
}.items():
    try:
        p = subprocess.run(cmd, capture_output=True, text=True)
        ok, reason = p.returncode == 0, (p.stderr or p.stdout).strip() or f"exit {p.returncode}"
    except OSError as e:
        ok, reason = False, str(e)
    manifest[key] = p.stdout.strip() if ok else "unknown"
    if not ok:
        errors[key] = reason
manifest["date_utc"] = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
if errors:
    manifest["errors"] = errors
print(json.dumps(manifest, indent=2))
EOF

echo "== format =="
find src -name '*.hpp' -o -name '*.cpp' | xargs --no-run-if-empty clang-format --dry-run --Werror

REL=(--build-base build/release --install-base install/release)
ASAN=(--build-base build/asan --install-base install/asan)

# Minimum discovered test counts.
# A run that finds fewer tests than this is red: tests went missing (discovery, a filter, a skipped
# file), and green would only mean "nothing failed".
# Raise these when adding tests.
GTEST_FLOOR=728
PYTEST_FLOOR=354
INTEGRATION_FLOOR=11
# As `pytest --collect-only tools/sim_checks` counts them: 295 cases before the pour task and 241 of its own.
# Of those 241, 58 come from the one list of test_each_fault_fails_its_own_check.
SIM_FLOOR=536
VCAN_FLOOR=569
TSAN_FLOOR=33
TSAN_HAL_FLOOR=178
TSAN_CONTROLLER_FLOOR=123

require_at_least() {
  local label=$1 found=$2 floor=$3
  if ! [[ $found =~ ^[0-9]+$ ]]; then
    echo "FAIL: $label: could not read a test count (got '$found')" >&2
    exit 1
  fi
  if [ "$found" -lt "$floor" ]; then
    echo "FAIL: $label ran $found tests, floor is $floor" >&2
    exit 1
  fi
  echo "$label: $found tests (floor $floor)"
}

# Pure C++ packages: every directory under src/ whose src/ holds .cpp files.
# Computed here, apart from the loops below, so a loop that silently skips a package is caught by
# its count.
mapfile -t CPP_PACKAGES < <(find src -path 'src/*/src/*' -name '*.cpp' | cut -d/ -f2 | sort -u)
if [ "${#CPP_PACKAGES[@]}" -eq 0 ]; then
  echo "FAIL: found no C++ package under src/ (expected at least runtime_core)" >&2
  exit 1
fi
echo "C++ packages: ${CPP_PACKAGES[*]}"

require_all_packages() {
  local label=$1 checked=$2
  if [ "$checked" -eq 0 ] || [ "$checked" -ne "${#CPP_PACKAGES[@]}" ]; then
    echo "FAIL: $label checked $checked packages, expected ${#CPP_PACKAGES[@]} (${CPP_PACKAGES[*]})" >&2
    exit 1
  fi
  echo "$label: $checked packages"
}

# Tests that ran and were not skipped, from a pytest JUnit XML file.
junit_count() {
  python3 -c '
import sys, xml.etree.ElementTree as ET
root = ET.parse(sys.argv[1]).getroot()
suites = [root] if root.tag == "testsuite" else root.iter("testsuite")
print(sum(int(s.get("tests", 0)) - int(s.get("skipped", 0)) for s in suites))' "$1"
}

# Every production source of a package (its src/ directory) must be compiled with the sanitizer
# flags: one sanitized test file must not stand in for an unsanitized library.
# Fails naming each file without them, and fails when the database has no entry under the directory
# at all.
# Third argument: the flag (default the ASan + UBSan one).
require_sanitized() {
  python3 - "$1" "$2" "${3:--fsanitize=address,undefined}" <<'EOF'
import json, os, shlex, sys

src_dir, db = os.path.realpath(sys.argv[1]), sys.argv[2]
flag = sys.argv[3]
try:
    with open(db) as f:
        entries = json.load(f)
except (OSError, ValueError) as e:
    sys.exit(f"FAIL: sanitizer flags: cannot read {db}: {e}")
checked, missing = 0, []
for entry in entries:
    path = os.path.realpath(os.path.join(entry.get("directory", ""), entry["file"]))
    if os.path.commonpath([path, src_dir]) != src_dir:
        continue
    checked += 1
    args = entry["arguments"] if "arguments" in entry else shlex.split(entry["command"])
    if flag not in args:
        missing.append(path)
for path in missing:
    print(f"FAIL: ASan build compiles {path} without {flag}", file=sys.stderr)
if checked == 0:
    sys.exit(f"FAIL: sanitizer flags: {db} has no entry under {src_dir}")
if missing:
    sys.exit(1)
print(f"sanitizer flags: {checked} sources under {sys.argv[1]}")
EOF
}

# Runs the tests, prints per-test results, then fails.
# Printing first matters: under `set -e` a failing `colcon test` would end the script before the
# failing test is named.
run_tests() {
  local base=$1
  local rc=0 found
  # Result files of an earlier run in the same build volume would otherwise count toward the floor.
  colcon test-result --test-result-base "$base" --delete-yes > /dev/null
  colcon test --base-paths src --build-base "$base" --install-base "install/${base#build/}" \
    --return-code-on-test-failure || rc=$?
  colcon test-result --test-result-base "$base" --verbose | tee "$base/test-result.txt"
  [ "$rc" -eq 0 ] || return "$rc"
  # "Summary: N tests, E errors, F failures, S skipped".
  # A skipped test did not run: any skip is a failure, and the floor counts only the tests that ran.
  local summary total skipped
  summary=$(grep '^Summary: ' "$base/test-result.txt" | tail -1)
  total=$(sed -n 's/^Summary: \([0-9]*\) tests.*/\1/p' <<<"$summary")
  skipped=$(sed -n 's/.* \([0-9]*\) skipped.*/\1/p' <<<"$summary")
  if ! [[ $total =~ ^[0-9]+$ && $skipped =~ ^[0-9]+$ ]]; then
    echo "FAIL: gtest ($base): could not read the summary (got '$summary')" >&2
    exit 1
  fi
  if [ "$skipped" -ne 0 ]; then
    echo "FAIL: gtest ($base): $skipped tests skipped; a skipped test did not run" >&2
    exit 1
  fi
  found=$((total - skipped))
  require_at_least "gtest ($base)" "$found" "$GTEST_FLOOR"
}

echo "== build (release) =="
colcon build --base-paths src "${REL[@]}" \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
echo "== build (the runtime image's configuration) =="
# The runtime image builds Release with BUILD_TESTING=OFF, which inlines differently from the
# RelWithDebInfo build above, so a warning there failed only the image build in CI (#54).
# The same colcon command runs here, and it must still match the Dockerfile's.
IMAGE_BUILD_ARGS='--packages-skip lely_peer --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF'
if ! grep -qE -- "[[:space:]]${IMAGE_BUILD_ARGS}[[:space:]]*$" docker/Dockerfile; then
  echo "FAIL: runtime image build: docker/Dockerfile no longer runs colcon with '$IMAGE_BUILD_ARGS'" >&2
  exit 1
fi
# shellcheck disable=SC2086
colcon build --base-paths src --build-base build/image --install-base install/image $IMAGE_BUILD_ARGS

echo "== exported targets (an outside consumer at the compiler's default C++ standard) =="
# The consumer sets no standard of its own: whatever its headers need must come from the
# imported targets (INTERFACE_COMPILE_FEATURES).
# One CMake project per package includes every installed public header of that package and links
# only that package's target.
# A separate project matters: in a shared one, an earlier find_package would already have found the
# dependency a later package's Config forgot to find_dependency, and the omission would pass.
# Test utilities are not library headers and are not included: hal_contract/testing/ (the gtest
# contract suite) and canopen_master/testing/ (the in-memory drive bus, which needs drive_core,
# a test dependency of canopen_master only).
consumer=build/release/export_consumer
rm -rf "$consumer"
mkdir -p "$consumer"
CONSUMED=(runtime_core canopen_codec drive_core socketcan_io vdrive_bank bus_fault_proxy hal_contract
  direct_backend canopen_master canopen_backend manager_ipc trajectory_core manager_fixture)
for pkg in "${CONSUMED[@]}"; do
  mkdir -p "$consumer/$pkg"
  {
    echo 'cmake_minimum_required(VERSION 3.22)'
    echo "project(consumer_$pkg LANGUAGES CXX)"
    echo "find_package($pkg REQUIRED)"
    echo "add_executable(consumer_$pkg main.cpp)"
    echo "target_link_libraries(consumer_$pkg PRIVATE $pkg::$pkg)"
  } > "$consumer/$pkg/CMakeLists.txt"
  {
    (cd "install/release/$pkg/include" &&
      find . -name '*.hpp' -not -path './hal_contract/testing/*' -not -path './canopen_master/testing/*' |
      sort | sed 's|^\./\(.*\)|#include "\1"|')
    echo 'int main() { return 0; }'
  } > "$consumer/$pkg/main.cpp"
  if ! grep -q '^#include' "$consumer/$pkg/main.cpp"; then
    echo "FAIL: exported targets: no installed header of $pkg" >&2
    exit 1
  fi
done
(
  set +u
  # shellcheck disable=SC1091
  source install/release/setup.bash
  set -u
  for pkg in "${CONSUMED[@]}"; do
    cmake -S "$consumer/$pkg" -B "$consumer/$pkg/build" -DCMAKE_BUILD_TYPE=Release \
      > "$consumer/$pkg/configure.log"
    cmake --build "$consumer/$pkg/build"
  done
)
echo "exported targets: ${#CONSUMED[@]} packages, each linking only its own target"

echo "== unit tests (release) =="
run_tests build/release

echo "== simulation checks (release install, headless) =="
# The colcon setup script reads unset variables (COLCON_TRACE), so it cannot be sourced
# under `set -u` (reproduced 2026-11-14).
# Run the stage in a subshell with nounset off.
(
  set +u
  # shellcheck disable=SC1091
  source install/release/setup.bash
  set -u
  # -rP: a passing check's printed measurements (stamp gap, executor lag) stay in the CI log.
  python3 -m pytest -p no:cacheprovider -q -rP --junitxml=artifacts/pytest-sim.xml tools/sim_checks
)
require_at_least "simulation checks" "$(junit_count artifacts/pytest-sim.xml)" "$SIM_FLOOR"

echo "== clang-tidy (every package's src and harness; tests are not linted) =="
# A package with sources but no compile database cannot be checked, which is a failure, not a skip.
tidied=0
for pkg_dir in src/*/; do
  pkg=$(basename "$pkg_dir")
  for sub in src harness; do
    [ -d "$pkg_dir$sub" ] || continue
    if [ ! -f "build/release/$pkg/compile_commands.json" ]; then
      echo "FAIL: clang-tidy: no compile_commands.json for $pkg in build/release/$pkg" >&2
      exit 1
    fi
    find "$pkg_dir$sub" -name '*.cpp' -print0 | xargs -0 --no-run-if-empty \
      clang-tidy -p "build/release/$pkg" --quiet
    if [ "$sub" = src ] && [ -n "$(find "${pkg_dir}src" -name '*.cpp' -print -quit)" ]; then
      tidied=$((tidied + 1))
    fi
  done
done
require_all_packages "clang-tidy" "$tidied"

echo "== sanitizers (ASan + UBSan, with coverage) =="
colcon build --base-paths src "${ASAN[@]}" \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug "-DROBOTICS_SANITIZE=address,undefined" \
  -DROBOTICS_COVERAGE=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
# The ASan build is only worth running if the flags reached the compile line of every package
# that has sources; a misspelt option would otherwise build clean, unsanitized, and pass.
sanitized=0
for pkg_dir in src/*/; do
  pkg=$(basename "$pkg_dir")
  [ -d "${pkg_dir}src" ] || continue
  require_sanitized "${pkg_dir}src" "build/asan/$pkg/compile_commands.json"
  sanitized=$((sanitized + 1))
done
require_all_packages "sanitizer flags" "$sanitized"
# Counters from an earlier run no longer match a rebuilt object (gcov "stamp mismatch"),
# and logic_sim only runs after the report, so nothing would refresh its counters.
find build/asan -name '*.gcda' -delete
run_tests build/asan

echo "== coverage report (reported, not gated) =="
# Every C++ package's own sources (src, include, harness); tests and generated headers excluded.
gcovr_args=()
for pkg in "${CPP_PACKAGES[@]}"; do
  gcovr_args+=(--filter "src/$pkg/" --exclude "src/$pkg/test/")
done
gcovr --root . "${gcovr_args[@]}" --txt artifacts/coverage.txt --xml artifacts/coverage.xml \
  "${CPP_PACKAGES[@]/#/build/asan/}"
cat artifacts/coverage.txt
for pkg in "${CPP_PACKAGES[@]}"; do
  if ! grep -q "^src/$pkg/" artifacts/coverage.txt; then
    echo "FAIL: coverage report has no file of $pkg" >&2
    exit 1
  fi
done

echo "== python tests (release harness; traces kept in artifacts/traces/release) =="
# tools/interop needs vcan and NET_ADMIN; it is not collected here (B13).
# launch_testing's pytest plugin answers pytest_ignore_collect with False ahead of pytest's own
# hook, which silently defeats --ignore (seen 2026-11-14).
# No test here is a launch test, and launch_ros (launch_testing_ros) only registers hooks that
# launch_testing declares, so both go.
LOGIC_SIM_BIN="$PWD/install/release/runtime_core/lib/runtime_core/logic_sim" \
MANAGER_FIXTURE_BIN="$PWD/install/release/manager_fixture/lib/manager_fixture/manager_fixture" \
ORACLE_TRACE_DIR="$PWD/artifacts/traces/release" \
  python3 -m pytest -p no:cacheprovider -p no:launch_testing -p no:launch_ros -q \
  --junitxml=artifacts/pytest.xml --ignore=tools/sim_checks --ignore=tools/interop tools
require_at_least "pytest (tools)" "$(junit_count artifacts/pytest.xml)" "$PYTEST_FLOOR"

echo "== oracle x harness (ASan + UBSan harness; traces in artifacts/traces/asan) =="
LOGIC_SIM_BIN="$PWD/install/asan/runtime_core/lib/runtime_core/logic_sim" \
ORACLE_TRACE_DIR="$PWD/artifacts/traces/asan" \
  python3 -m pytest -p no:cacheprovider -q --junitxml=artifacts/pytest-asan.xml \
  tools/oracle/tests/test_logic_sim_integration.py
require_at_least "oracle x harness" "$(junit_count artifacts/pytest-asan.xml)" "$INTEGRATION_FLOOR"

echo "== vcan integration (tools/interop: processes on vcan_host/vcan_device) =="
# Needs NET_ADMIN (and the vcan module on the host).
# The status file is written by a trap that covers the whole stage: OK, NOT_RUN: <reason> (the stage
# could not run, which fails the check;
# never a skip), or FAIL: <what>.
# The subshell keeps the trap to this stage.
(
  verdict="FAIL: the vcan stage ended before a verdict"
  trap 'echo "$verdict" > artifacts/vcan-status.txt; echo "vcan status: $verdict"' EXIT
  rc=0
  out=$(tools/bus/vcan_up.sh) || rc=$?
  if [ "$rc" -eq 3 ]; then
    verdict=$out
    exit 1
  elif [ "$rc" -ne 0 ]; then
    verdict="FAIL: vcan_up.sh exited $rc: $out"
    exit 1
  fi
  verdict="FAIL: interop tests"
  set +u
  # shellcheck disable=SC1091
  source install/release/setup.bash
  set -u
  # Every judged observation (passed or failed) is kept under artifacts/interop, one gzipped
  # JSON per row (about 30 kB each), so a CI failure can be judged again from its artifact.
  rm -rf artifacts/interop
  INTEROP_RECORD_DIR=artifacts/interop \
    python3 -m pytest -p no:cacheprovider -p no:launch_testing -p no:launch_ros -q -rP \
    --junitxml=artifacts/pytest-vcan.xml tools/interop
  verdict="FAIL: interop test count"
  require_at_least "vcan integration" "$(junit_count artifacts/pytest-vcan.xml)" "$VCAN_FLOOR"
  verdict="OK"
)

echo "== thread sanitizer (vdrive_bank threads; the HAL: worker, boxes, op epochs, teardown; the controller's I/O thread) =="
# vdrive_bank: control thread, trace ring and writer thread. hal_contract, direct_backend,
# canopen_backend and arm_hw: the I/O worker and the control thread sharing the C10 boxes, the
# op epochs, and worker teardown in the plugin.
# trajectory_core and permit_trajectory_controller: the RX ring, the status slot (LatestSlot) and
# the trace ring between the controller's I/O thread and its update().
# Every package the stage builds must have its production sources compiled with -fsanitize=thread
# (the worker runs canopen_master code).
# GCC's TSan does not model std::atomic_thread_fence and rejects it (-Werror=tsan), which stays an
# error: a fence TSan cannot see would leave the ordering it provides unchecked.
TSAN=(--build-base build/tsan --install-base install/tsan)
TSAN_TESTED=(vdrive_bank hal_contract direct_backend canopen_backend arm_hw trajectory_core
  permit_trajectory_controller)
colcon build --base-paths src "${TSAN[@]}" --packages-up-to "${TSAN_TESTED[@]}" \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug -DROBOTICS_SANITIZE=thread -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
tsan_built=0
for pkg_dir in build/tsan/*/; do
  pkg=$(basename "$pkg_dir")
  [ -d "src/$pkg/src" ] || continue
  require_sanitized "src/$pkg/src" "build/tsan/$pkg/compile_commands.json" -fsanitize=thread
  # A cached CMAKE_CXX_FLAGS from an earlier configure would outlive its removal from this line.
  if grep -q -e '-Wno-error=tsan' -e '-Wno-tsan' "build/tsan/$pkg/compile_commands.json"; then
    echo "FAIL: tsan: $pkg is compiled with the TSan fence warning turned off" >&2
    exit 1
  fi
  tsan_built=$((tsan_built + 1))
done
# vdrive_bank, the four HAL packages and the two controller packages, plus what they build on:
# at least these twelve.
if [ "$tsan_built" -lt 12 ]; then
  echo "FAIL: tsan: checked the flags of $tsan_built packages, expected at least 12" >&2
  exit 1
fi
(
  export TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1
  rc=0
  for pkg in "${TSAN_TESTED[@]}"; do
    colcon test-result --test-result-base "build/tsan/$pkg" --delete-yes > /dev/null
  done
  colcon test --base-paths src "${TSAN[@]}" --packages-select "${TSAN_TESTED[@]}" \
    --return-code-on-test-failure || rc=$?
  hal_total=0
  controller_total=0
  for pkg in "${TSAN_TESTED[@]}"; do
    colcon test-result --test-result-base "build/tsan/$pkg" --verbose | tee "build/tsan/test-result-$pkg.txt"
  done
  [ "$rc" -eq 0 ] || exit "$rc"
  for pkg in "${TSAN_TESTED[@]}"; do
    summary=$(grep '^Summary: ' "build/tsan/test-result-$pkg.txt" | tail -1)
    total=$(sed -n 's/^Summary: \([0-9]*\) tests.*/\1/p' <<<"$summary")
    skipped=$(sed -n 's/.* \([0-9]*\) skipped.*/\1/p' <<<"$summary")
    if [ "${skipped:-x}" != 0 ] || ! [[ $total =~ ^[0-9]+$ ]] || [ "$total" -eq 0 ]; then
      echo "FAIL: tsan ($pkg): no tests, skipped tests or unreadable summary ('$summary')" >&2
      exit 1
    fi
    if [ "$pkg" = vdrive_bank ]; then
      require_at_least "tsan (vdrive_bank)" "$total" "$TSAN_FLOOR"
    elif [ "$pkg" = trajectory_core ] || [ "$pkg" = permit_trajectory_controller ]; then
      controller_total=$((controller_total + total))
    else
      hal_total=$((hal_total + total))
    fi
  done
  require_at_least "tsan (hal_contract, direct_backend, canopen_backend, arm_hw)" "$hal_total" \
    "$TSAN_HAL_FLOOR"
  require_at_least "tsan (trajectory_core, permit_trajectory_controller)" "$controller_total" \
    "$TSAN_CONTROLLER_FLOOR"
)

echo "== all checks passed =="
