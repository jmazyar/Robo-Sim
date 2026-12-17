#!/usr/bin/env bash
# Drives the example adapter around a wall.
# Build first: docker compose -f dev/compose.yaml run --rm build
set -euo pipefail
cd "$(dirname "$0")/../../.."
clean() { docker rm -f robo-adapter >/dev/null 2>&1 || true; }
trap clean EXIT
clean
docker run -d --name robo-adapter -v "$PWD/examples:/examples:ro" ros:jazzy-ros-base python3 -u /examples/adapter.py >/dev/null
sleep 2
timeout 60 docker run --rm --network container:robo-adapter -v "$PWD:/work:ro" -w /work robo-sim-dev \
  target/release/robo-brain-node dev/tests/json/robot.toml --scene dev/tests/px4/scene.toml --connect localhost:9000 --goal 8,0 --once
