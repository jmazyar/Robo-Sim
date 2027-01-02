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
platforms=false
robots=
connections="
plan "crates/robo-sim/src/lib.rs" "lint=true
linux=true
suites=true
windows=false
platforms=false"
plan "crates/robo-app/src/main.rs" "lint=true
linux=true
suites=false
platforms=true
connections="
plan "crates/robo-link/src/ros.rs" "platforms=true
connections=ros2"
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
scripts=true
platforms=false
connections=python"
plan "python/helpers/bag.py" "scripts=true"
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
  SCREENSHOTS=false PLATFORMS=true ROBOTS="unitree_go2, abb_irb120" CONNECTIONS=python \
  bash .github/scripts/plan-checks.sh)
for line in lint=true linux=false scripts=true platforms=true "robots=unitree_go2 abb_irb120" connections=python; do
  grep -qxF -- "$line" <<< "$got" || { echo "By hand: expected $line, got: $got"; failed=1; }
done

# History rewritten, with neither the last passed check nor the commit before
# the push to compare with: the main checks run, rather than too few.
got=$(env -u FILES EVENT=push LAST=0123456789abcdef0123456789abcdef01234567 \
  BEFORE=0000000000000000000000000000000000000000 bash .github/scripts/plan-checks.sh)
for line in lint=true linux=true suites=true; do
  grep -qxF -- "$line" <<< "$got" || { echo "Nothing to compare with: expected $line, got: $got"; failed=1; }
done

# show-failures.sh: one note per failed test, also from logs with Windows line
# ends, whose carriage returns would break the notes.
notes() { # what, expected note title, show-failures.sh's arguments...
  local what=$1 want=$2 got
  shift 2
  got=$(bash .github/scripts/show-failures.sh "$@")
  if [[ "$got" == *$'\r'* ]] || ! grep -qF -- "::error title=$want::" <<< "$got"; then
    echo "Notes for $what: expected a note titled $want, got: $got"
    failed=1
  fi
}
scratch=$(mktemp -d)
printf -- '---- tests::moves stdout ----\r\nwrong pose\r\nfailures:\r\n' > "$scratch/cargo.log"
notes "cargo, Windows line ends" "Failed%3A tests%3A%3Amoves" cargo "$scratch/cargo.log"
printf 'the end\r\n' > "$scratch/tail.log"
notes "a title with a carriage return" "Robots" tail "$scratch/tail.log" $'Robots\r'
cat > "$scratch/junit.xml" << 'EOF'
<?xml version="1.0" encoding="UTF-8"?>
<testsuites><testsuite name="robo-sim::arm">
<testcase classname="robo-sim::arm" name="reaches"><failure message="failed">panicked at 90° → 45°</failure><system-out>tried&#13;
</system-out></testcase>
<testcase classname="robo-sim::arm" name="passes"/>
</testsuite></testsuites>
EOF
printf '  FAIL [ 0.1s] robo-sim::arm reaches\r\n' > "$scratch/tests.log"
notes "nextest" "Failed%3A robo-sim%3A%3Aarm reaches" nextest "$scratch/tests.log" "$scratch/junit.xml"

# The release's version goes into CHANGES.md once, above what was Unreleased.
printf '# What is new\n\n## Unreleased\n\n- New\n\n## v1.0.0\n\n- Old\n' > "$scratch/CHANGES.md"
want=$'# What is new\n\n## Unreleased\n\n## v1.1.0\n\n- New\n\n## v1.0.0\n\n- Old'
bash .github/scripts/changes-version.sh v1.1.0 "$scratch/CHANGES.md" > /dev/null
bash .github/scripts/changes-version.sh v1.1.0 "$scratch/CHANGES.md" > /dev/null
if [[ "$(cat "$scratch/CHANGES.md")" != "$want" ]]; then
  echo "CHANGES.md after v1.1.0 is not as expected:"
  cat "$scratch/CHANGES.md"
  failed=1
fi
rm -rf "$scratch"

if (( failed )); then
  echo "::error title=CI scripts::A script of the Check workflow does not work as expected: see above."
  exit 1
fi
echo "The Check workflow's scripts work as expected."
