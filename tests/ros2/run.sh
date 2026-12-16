#!/usr/bin/env bash
# Drives ordinary ROS 2 robots with the brain, through the official Zenoh
# bridge. Everything runs in Docker on a network of its own.
# Build first: docker compose run --rm build
set -euo pipefail
cd "$(dirname "$0")/../.."
net=robo-sim-ros2
clean() { docker rm -f robo-bridge robo-brain >/dev/null 2>&1 || true; docker network rm $net >/dev/null 2>&1 || true; }
trap clean EXIT
clean
docker network create $net >/dev/null
for test in "wheels amr" "arm arm6"; do
  read -r robot file <<< "$test"
  echo "== $robot"
  docker run -d --name robo-bridge --network $net -e ROS_DISTRO=jazzy \
    eclipse/zenoh-bridge-ros2dds:latest -l tcp/0.0.0.0:7447 >/dev/null
  docker run -d --name robo-brain --network $net -v "$PWD:/work:ro" -w /work robo-sim-dev \
    target/release/robo-brain-node "robots/$file.toml" --connect tcp/robo-bridge:7447 >/dev/null
  docker run --rm --network $net -v "$PWD/tests/ros2:/test:ro" ros:jazzy-ros-base \
    python3 -u /test/robot.py "$robot" || { docker logs robo-brain; docker logs robo-bridge | tail -20; exit 1; }
  docker logs robo-brain
  docker rm -f robo-bridge robo-brain >/dev/null
done
