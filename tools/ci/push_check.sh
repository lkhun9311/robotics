#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Push gate: format check, release build, unit tests and the tools python tests, inside the dev image.
# It copies the source tree, without build outputs or .git, into an output directory and builds there.
# The work tree is never written, so it runs from a read-only mount of a fresh worktree.
# Sanitizers, clang-tidy, coverage, the simulation checks and vcan stay in run_checks.sh and CI.
set -eo pipefail
cd "$(dirname "$0")/../.."
# ROS setup scripts read unset variables, so `set -u` comes only after sourcing.
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u

# A missing tool fails the gate; it is never a skip.
for tool in clang-format colcon cmake g++ python3 tar; do
  command -v "$tool" >/dev/null || { echo "FAIL: $tool is not installed" >&2; exit 1; }
done
python3 -c 'import pytest' 2>/dev/null || { echo "FAIL: pytest is not installed" >&2; exit 1; }

out=${PUSH_CHECK_OUT:-$(mktemp -d)}
# Both paths are resolved through symlinks before they are compared, and before anything is created,
# so neither a relative path nor a symlink can put the output back inside the tree.
tree=$(pwd -P)
out=$(realpath -m -- "$out")
# An output inside the tree would be copied into itself.
case "$out/" in
  "$tree"/*) echo "FAIL: PUSH_CHECK_OUT=$out is inside the work tree" >&2; exit 1 ;;
esac
mkdir -p "$out"
# A copy left by an earlier run would keep files deleted since, and they could count toward a floor.
if [ -e "$out/src" ]; then
  echo "FAIL: $out/src exists from an earlier run; give PUSH_CHECK_OUT a fresh directory" >&2
  exit 1
fi
mkdir "$out/src"
# A worktree's .git points outside the mount, so the copy does not use git.
tar --exclude=./.git --exclude=./build --exclude=./install --exclude=./log --exclude=./artifacts -cf - . |
  tar -xf - -C "$out/src"
cd "$out/src"
floor() { sed -n "s/^$1=//p" tools/ci/run_checks.sh; }
COL=(--build-base build/release --install-base install/release)

echo "== format (check only) =="
find src \( -name '*.hpp' -o -name '*.cpp' \) -print0 | xargs -0 --no-run-if-empty clang-format --dry-run --Werror

echo "== build (release) =="
colcon --log-base "$out/log" build --base-paths src "${COL[@]}" --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo

echo "== unit tests (release) =="
rc=0
colcon --log-base "$out/log" test --base-paths src "${COL[@]}" --return-code-on-test-failure || rc=$?
results=$(colcon --log-base "$out/log" test-result --test-result-base build/release) || true
summary=$(grep '^Summary: ' <<<"$results" | tail -1) || true
[ -n "$summary" ] || { echo "FAIL: colcon test-result gave no summary" >&2; echo "$results" >&2; exit 1; }
echo "$summary"
[ "$rc" -eq 0 ] || exit "$rc"
# The whole line must have colcon's wording, so a changed format fails instead of reading as zero skips.
re='^Summary: ([0-9]+) tests?, ([0-9]+) errors?, ([0-9]+) failures?, ([0-9]+) skipped$'
[[ $summary =~ $re ]] || { echo "FAIL: unexpected colcon summary format: $summary" >&2; exit 1; }
total=${BASH_REMATCH[1]} errors=${BASH_REMATCH[2]} failures=${BASH_REMATCH[3]} skipped=${BASH_REMATCH[4]}
# A skipped test did not run, so any skip fails, as in run_checks.sh.
# colcon test can exit 0 while the results hold errors, so the summary is read as well.
[ "${errors:-x}" = 0 ] && [ "${failures:-x}" = 0 ] || { echo "FAIL: unit test summary: $summary" >&2; exit 1; }
[ "${skipped:-0}" -eq 0 ] || { echo "FAIL: $skipped unit tests skipped" >&2; exit 1; }
[ "${total:-0}" -ge "$(floor GTEST_FLOOR)" ] || { echo "FAIL: ${total:-0} unit tests ran, floor $(floor GTEST_FLOOR)" >&2; exit 1; }

echo "== python tests (release harness) =="
# tools/interop needs vcan and tools/sim_checks needs the simulation install; both stay in run_checks.sh.
LOGIC_SIM_BIN="$PWD/install/release/runtime_core/lib/runtime_core/logic_sim" \
MANAGER_FIXTURE_BIN="$PWD/install/release/manager_fixture/lib/manager_fixture/manager_fixture" \
ORACLE_TRACE_DIR="$out/traces" \
  python3 -m pytest -p no:cacheprovider -p no:launch_testing -p no:launch_ros -q -rs \
  --junitxml="$out/pytest.xml" --ignore=tools/sim_checks --ignore=tools/interop tools
ran=$(python3 -c '
import sys, xml.etree.ElementTree as ET
r = ET.parse(sys.argv[1]).getroot()
s = r if r.tag == "testsuite" else r.find("testsuite")
print(int(s.get("tests")) - int(s.get("skipped", 0)))' "$out/pytest.xml")
[ "$ran" -ge "$(floor PYTEST_FLOOR)" ] || { echo "FAIL: $ran python tests ran, floor $(floor PYTEST_FLOOR)" >&2; exit 1; }

echo "== push check passed =="
