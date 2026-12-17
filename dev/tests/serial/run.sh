#!/usr/bin/env bash
# Drives a fake Roomba and the Arduino sketch around a table, through
# examples/serial_robot.py and a serial port.
# Build first: docker compose -f dev/compose.yaml run --rm build
set -euo pipefail
cd "$(dirname "$0")/../../.."
clean() { docker rm -f robo-serial >/dev/null 2>&1 || true; }
trap clean EXIT

drive() { # robot file, kind, how to start the fake
  clean
  docker run -d --name robo-serial -v "$PWD/examples:/examples:ro" -v "$PWD/dev/tests/serial:/tests:ro" \
    ros:jazzy-ros-base bash -c "$3 & sleep 4; exec python3 -u /examples/serial_robot.py $2 /tmp/tty" >/dev/null
  sleep 6
  timeout 90 docker run --rm --network container:robo-serial -v "$PWD:/work:ro" -w /work robo-sim-dev \
    target/release/robo-brain-node "$1" --scene dev/tests/serial/scene.toml --connect localhost:9000 --goal 3,0 --once
}

drive catalog/irobot_roomba.toml roomba "python3 -u /tests/fake/roomba.py /tmp/tty"
sleep 1
# When Robo-Sim has gone, the last thing the robot hears must be a stop.
docker logs robo-serial 2>&1 | grep speeds | tail -n 1 | grep -x "speeds 0 0"
drive catalog/homemade_two_wheels.toml arduino \
  "g++ -I/tests/fake -I/examples/arduino_robot -o /tmp/robot /tests/fake/main.cpp && python3 /tests/fake/arduino.py /tmp/robot /tmp/tty"
echo "ok: both went around the table"
