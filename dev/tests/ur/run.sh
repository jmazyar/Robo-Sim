#!/usr/bin/env bash
# Moves the Universal Robots simulator, which runs the real controller
# software, with the brain.
# Build first: docker compose -f dev/compose.yaml run --rm build
set -euo pipefail
cd "$(dirname "$0")/../../.."
clean() { docker rm -f robo-ursim >/dev/null 2>&1 || true; }
trap clean EXIT
clean
work=$PWD/.cache/robots
# As this user, who owns the project folder and its .cache.
env UID="$(id -u)" GID="$(id -g)" docker compose -f dev/compose.yaml run --rm build target/release/robo-check install --to .cache/robots universal_robots_ur5e universal_robots_ur10e
for test in "UR5 universal_robots_ur5e" "UR10 universal_robots_ur10e"; do
  read -r model robot <<< "$test"
  echo "== $model"
  docker run -d --name robo-ursim -e ROBOT_MODEL="$model" universalrobots/ursim_e-series:5.26 >/dev/null
  py() { docker run --rm --network container:robo-ursim -v "$PWD/dev/tests/ur:/test:ro" ros:jazzy-ros-base python3 /test/robot.py "$@"; }
  py on
  for goal in 0.4,0.3,0.4 0.5,-0.3,0.3; do
    timeout 60 docker run --rm --network container:robo-ursim -v "$work:/robots:ro" -v "$PWD:/work:ro" -w /work \
      robo-sim-dev target/release/robo-brain-node "/robots/$robot/robot.toml" --connect localhost --goal "$goal" --once --speed 0.5
    sleep 1
    py tool "$goal"
  done
  clean
done
