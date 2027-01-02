#!/usr/bin/env bash
# Decides which parts of the Check workflow run, and prints them as outputs:
#   lint, linux, windows, suites, screenshots   true or false
#   scripts       true to test the workflow's own scripts (test-plan-checks.sh)
#                 and that the Python files are valid, also for Python 3.8
#   platforms     true to check that the code builds for macOS and Windows
#   robots        robots of catalog/ by name, "all", or nothing
#   connections   tests in dev/tests by name, or nothing
# Started by hand, it takes what was ticked. After a push, it looks at the
# files that changed since the last passed check: documentation alone runs
# nothing.
#
# Environment: EVENT (the GitHub event), LAST (the commit of the last passed
# check, if known), BEFORE (the commit before the push), and for a start by
# hand LINT, LINUX, WINDOWS, SUITES, SCREENSHOTS, PLATFORMS, ROBOTS and
# CONNECTIONS as ticked.
# FILES, one per line, stands in for the changed files when testing this:
# .github/scripts/test-plan-checks.sh does.
set -euo pipefail

every_test() {
  for test in dev/tests/*/run.sh; do
    basename "$(dirname "$test")"
  done | xargs
}

if [[ "$EVENT" == workflow_dispatch ]]; then
  echo "lint=$LINT"
  echo "linux=$LINUX"
  echo "windows=$WINDOWS"
  echo "suites=$SUITES"
  echo "screenshots=$SCREENSHOTS"
  # Quick, and about the workflow itself: with formatting and Clippy.
  echo "scripts=$LINT"
  echo "platforms=${PLATFORMS:-false}"
  # Names may be separated by spaces or commas.
  echo "robots=$(tr ',' ' ' <<< "$ROBOTS" | xargs)"
  case $CONNECTIONS in
    none) echo "connections=" ;;
    all) echo "connections=$(every_test)" ;;
    *) echo "connections=$CONNECTIONS" ;;
  esac
  exit 0
fi

# Without anything to compare with, the main checks run, rather than too few.
main_checks=false
if [[ -n "${FILES:-}" ]]; then
  changed=$FILES
elif [[ -n "${LAST:-}" ]] && git merge-base --is-ancestor "$LAST" HEAD 2> /dev/null; then
  changed=$(git diff --name-only "$LAST" HEAD)
elif [[ -n "${LAST:-}" ]] && base=$(git merge-base "$LAST" HEAD 2> /dev/null); then
  # History was rewritten since the last passed check, such as by a rebase:
  # everything since where the two part.
  changed=$(git diff --name-only "$base" HEAD)
elif [[ -n "${BEFORE//0/}" ]] && git cat-file -e "$BEFORE^{commit}" 2> /dev/null; then
  changed=$(git diff --name-only "$BEFORE" HEAD)
else
  # A new branch, or history that was rewritten and nothing left to compare
  # with: the last commit, for the connection tests and robots it needs.
  changed=$(git diff --name-only HEAD^ HEAD 2> /dev/null || true)
  main_checks=true
fi

lint=false linux=false windows=false suites=false scripts=false platforms=false
if [[ "$main_checks" == true ]]; then
  lint=true linux=true suites=true
fi
robots=() tests=()
add_test() {
  local name
  for name in "$@"; do
    [[ -f "dev/tests/$name/run.sh" && " ${tests[*]} " != *" $name "* ]] && tests+=("$name")
  done
  return 0
}
while IFS= read -r file; do
  [[ -n "$file" ]] || continue
  case $file in
    # The test suites run robo-test, which is made of these crates only.
    crates/robo-sim/* | crates/robo-brain/* | crates/robo-msgs/* | Cargo.toml | Cargo.lock)
      lint=true linux=true suites=true
      ;;
    crates/*)
      lint=true linux=true
      ;;
    robots/* | scenes/* | suites/*)
      linux=true suites=true
      ;;
    # Built into robo-models, and its tests read every file.
    catalog/*)
      linux=true
      ;;
    # Built into the app: a file that is gone or renamed breaks the build.
    # Python files are also checked for Python 3.8, with the scripts.
    python/* | examples/*)
      lint=true scripts=true
      ;;
    assets/*)
      lint=true
      ;;
    # Settings for the compiler, some for Windows only.
    .cargo/*)
      lint=true linux=true windows=true
      ;;
    # How the tests run: cargo-nextest.
    .config/*)
      linux=true
      ;;
    # The workflow may have changed how formatting and Clippy run, so run
    # them. Its scripts have a test of their own, which is enough when only
    # they changed.
    .github/workflows/check.yml)
      lint=true scripts=true
      ;;
    .github/scripts/*)
      scripts=true
      ;;
  esac
  case $file in
    # New or other libraries may build differently on Windows.
    Cargo.toml | Cargo.lock) windows=true && add_test ros2 ;;
    crates/robo-link/src/ur.rs) add_test ur ;;
    crates/robo-link/src/unitree.rs) add_test unitree ;;
    crates/robo-link/src/mav.rs) add_test px4 ;;
    crates/robo-link/src/json.rs) add_test json serial ;;
    # What every connection goes through.
    crates/robo-link/src/driver.rs | crates/robo-link/src/lib.rs) add_test json serial ur unitree px4 ros2 ;;
    crates/robo-link/* | crates/robo-msgs/*) add_test ros2 ;;
    # The brain and the simulation that programs drive.
    crates/robo-sim/* | crates/robo-brain/*) add_test python ;;
    crates/robo-models/src/export/*) add_test simulators ;;
    crates/robo-models/src/serve.rs) add_test python ;;
    # How robots are read and converted.
    crates/robo-models/src/import/* | crates/robo-models/src/library.rs) robots=(all) ;;
    catalog/*.toml) [[ -f "$file" && "${robots[*]}" != all ]] && robots+=("$(basename "$file" .toml)") ;;
    dev/tests/*) add_test "$(cut -d/ -f3 <<< "$file")" ;;
    dev/compose.yaml | dev/Dockerfile) add_test ros2 ;;
    # serial_robot.py runs adapter.py too.
    examples/adapter.py) add_test json serial ;;
    examples/serial_robot.py | examples/arduino_robot/*) add_test serial ;;
    examples/wander.py | examples/fetch.py | examples/patrol.py | examples/follow.py) add_test python ;;
    examples/map_room.py | examples/pick_place.py | examples/voice.py | python/*) add_test python ;;
  esac
  case $file in
    # The app and the connections, which have code for each system, and the
    # libraries and compiler settings: do they build for macOS and Windows?
    crates/robo-app/* | crates/robo-link/* | Cargo.toml | Cargo.lock | .cargo/*) platforms=true ;;
  esac
done <<< "$changed"

echo "lint=$lint"
echo "linux=$linux"
echo "windows=$windows"
echo "suites=$suites"
echo "screenshots=false"
echo "scripts=$scripts"
echo "platforms=$platforms"
echo "robots=${robots[*]}"
echo "connections=${tests[*]}"
