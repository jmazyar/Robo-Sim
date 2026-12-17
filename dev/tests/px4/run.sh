#!/usr/bin/env bash
# Flies PX4's own simulator with the brain, over MAVLink. The wall in
# scene.toml exists only in the brain's scene file, so the flight also shows
# that a drone without a laser scanner goes around it.
# Build first: docker compose -f dev/compose.yaml run --rm build
set -euo pipefail
cd "$(dirname "$0")/../../.."
clean() { docker rm -f robo-px4 >/dev/null 2>&1 || true; }
trap clean EXIT
clean
docker run -d --name robo-px4 px4io/px4-sitl:latest >/dev/null
sleep 12
# The drone talks to port 14540 on its own computer, so the brain shares it.
timeout 150 docker run --rm --network container:robo-px4 -v "$PWD:/work:ro" -w /work robo-sim-dev \
  target/release/robo-brain-node catalog/holybro_x500.toml --scene dev/tests/px4/scene.toml \
  --connect udpin:0.0.0.0:14540 --goal 8,0,2.5 --once \
  || { docker logs robo-px4 2>&1 | tail -30; exit 1; }
