#!/usr/bin/env bash
# Tests the Check workflow's own scripts: that every one is valid Bash, and
# that plan-checks.sh picks the right checks for some changed files. Run from
# the repository's root:
#   bash .github/scripts/test-plan-checks.sh
set -euo pipefail
cd "$(dirname "$0")/../.."

failed=0
for script in .github/scripts/*.sh dev/*.sh dev/tests/*/run.sh; do
  bash -n "$script" || { echo "Not valid Bash: $script"; failed=1; }
done

# plan "the changed files" "what must be in its outputs", one per line.
plan() {
  local files=$1 want=$2 got line
  got=$(env -u LAST -u BEFORE EVENT=push FILES="$files" bash .github/scripts/plan-checks.sh)
  while IFS= read -r line; do
    [[ -n "$line" ]] || continue
    if ! grep -qxF -- "$line" <<< "$got"; then
      echo "For: $(tr '\n' ' ' <<< "$files")"
      echo "  expected: $line"
      echo "  got: $(tr '\n' ' ' <<< "$got")"
      failed=1
    fi
  done <<< "$want"
}

plan "docs/guide.md
README.md" "lint=false
linux=false
windows=false
suites=false
scripts=false
robots=
connections="
plan "crates/robo-sim/src/lib.rs" "lint=true
linux=true
suites=true
windows=false"
plan "crates/robo-app/src/main.rs" "lint=true
linux=true
suites=false
connections="
plan "Cargo.lock" "windows=true
connections=ros2"
plan "crates/robo-link/src/json.rs" "connections=json serial"
plan "crates/robo-models/src/serve.rs" "connections=python"
plan "catalog/abb_irb120.toml" "linux=true
robots=abb_irb120"
plan "crates/robo-models/src/import/urdf.rs
catalog/abb_irb120.toml" "robots=all"
plan "python/robosim.py" "lint=true
linux=false
connections=python"
plan "examples/adapter.py" "connections=json serial"
plan "examples/arduino_robot/arduino_robot.ino" "connections=serial"
plan "examples/wander.py" "connections=python"
plan "dev/tests/ur/run.sh" "connections=ur"
plan "dev/Dockerfile" "connections=ros2"
plan ".github/scripts/plan-checks.sh" "lint=false
scripts=true
connections="
plan ".github/workflows/check.yml" "lint=true
scripts=true"

# By hand: what was ticked.
got=$(EVENT=workflow_dispatch LINT=true LINUX=false WINDOWS=false SUITES=true \
  SCREENSHOTS=false ROBOTS="unitree_go2, abb_irb120" CONNECTIONS=python \
  bash .github/scripts/plan-checks.sh)
for line in lint=true linux=false scripts=true "robots=unitree_go2 abb_irb120" connections=python; do
  grep -qxF -- "$line" <<< "$got" || { echo "By hand: expected $line, got: $got"; failed=1; }
done

if (( failed )); then
  echo "::error title=CI scripts::A script of the Check workflow does not work as expected: see above."
  exit 1
fi
echo "The Check workflow's scripts work as expected."
