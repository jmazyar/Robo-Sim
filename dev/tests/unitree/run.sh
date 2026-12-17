#!/usr/bin/env bash
# Walks stand-ins for Unitree's robots, with Unitree's own ROS 2 messages and
# the official Zenoh bridge. Unitree offers no simulator of its walking
# commands, so this only shows that the messages are right.
# Build first: docker compose -f dev/compose.yaml run --rm build
set -euo pipefail
cd "$(dirname "$0")/../../.."
net=robo-sim-unitree
clean() { docker rm -f robo-bridge robo-brain >/dev/null 2>&1 || true; docker network rm $net >/dev/null 2>&1 || true; }
trap clean EXIT
clean
docker build -q -t robo-sim-unitree dev/tests/unitree >/dev/null
docker network create $net >/dev/null
for test in "go2 unitree_go2" "g1 unitree_g1" "h1 unitree_h1"; do
  read -r model robot <<< "$test"
  docker run -d --name robo-bridge --network $net -e ROS_DISTRO=jazzy \
    eclipse/zenoh-bridge-ros2dds:latest -l tcp/0.0.0.0:7447 >/dev/null
  docker run -d --name robo-brain --network $net -v "$PWD:/work:ro" -w /work robo-sim-dev \
    target/release/robo-brain-node "catalog/$robot.toml" --connect tcp/robo-bridge:7447 --goal 3,1 >/dev/null
  docker run --rm --network $net -v "$PWD/dev/tests/unitree:/test:ro" robo-sim-unitree \
    bash -c ". /unitree/setup.sh && python3 -u /test/robot.py $model" \
    || { docker logs robo-brain | tail; docker logs robo-bridge 2>&1 | tail -20; exit 1; }
  docker rm -f robo-bridge robo-brain >/dev/null
done
