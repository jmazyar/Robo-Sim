#!/usr/bin/env bash
# Drives ordinary ROS 2 robots with the brain, through the official Zenoh
# bridge. Everything runs in Docker on a network of its own.
# Build first: docker compose -f dev/compose.yaml run --rm build
set -euo pipefail
cd "$(dirname "$0")/../../.."
net=robo-sim-ros2
clean() { docker rm -f robo-bridge robo-brain robo-names >/dev/null 2>&1 || true; docker network rm $net >/dev/null 2>&1 || true; }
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
  docker run --rm --network $net -v "$PWD/dev/tests/ros2:/test:ro" ros:jazzy-ros-base \
    python3 -u /test/robot.py "$robot" || { docker logs robo-brain; docker logs robo-bridge | tail -20; exit 1; }
  docker logs robo-brain
  docker rm -f robo-bridge robo-brain >/dev/null
done

echo "== topics with other names"
docker run -d --name robo-bridge --network $net -e ROS_DISTRO=jazzy \
  eclipse/zenoh-bridge-ros2dds:latest -l tcp/0.0.0.0:7447 >/dev/null
docker run -d --name robo-names --network $net -v "$PWD/dev/tests/ros2:/test:ro" ros:jazzy-ros-base \
  python3 -u /test/names.py >/dev/null
sleep 5
found=$(docker run --rm --network $net -v "$PWD:/work:ro" -w /work robo-sim-dev \
  target/release/robo-brain-node robots/amr.toml --connect tcp/robo-bridge:7447 --topics)
echo "$found"
for line in "sends     odometry/filtered (nav_msgs/msg/Odometry)" \
  "sends     front/scan (sensor_msgs/msg/LaserScan)" \
  "receives  base/cmd_vel (geometry_msgs/msg/TwistStamped)"; do
  grep -qxF "$line" <<< "$found" || { echo "missing: $line"; exit 1; }
done

echo "== a map that was sent once, before the brain started"
docker rm -f robo-bridge robo-names >/dev/null
docker run -d --name robo-bridge --network $net -e ROS_DISTRO=jazzy \
  eclipse/zenoh-bridge-ros2dds:latest -l tcp/0.0.0.0:7447 >/dev/null
docker run -d --name robo-names --network $net -v "$PWD/dev/tests/ros2:/test:ro" ros:jazzy-ros-base \
  python3 -u /test/map.py >/dev/null
sleep 5
robot=$(mktemp -d)
cp robots/amr.toml "$robot/"
printf '\n[topics]\nmap = "map"\npose = "amcl_pose"\n' >> "$robot/amr.toml"
heard=$(docker run --rm --network $net -v "$PWD:/work:ro" -v "$robot:/robot:ro" -w /work robo-sim-dev \
  timeout 20 target/release/robo-brain-node /robot/amr.toml --connect tcp/robo-bridge:7447 || true)
rm -rf "$robot"
echo "$heard"
grep -qF "The robot's map arrived: 40 x 30 cells" <<< "$heard" || { echo "the map did not arrive"; exit 1; }
