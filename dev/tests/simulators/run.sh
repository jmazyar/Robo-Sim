#!/usr/bin/env bash
# Opens exported files in MuJoCo and Gazebo, checks the Isaac Sim files with
# USD, and lets the brain drive a robot inside Gazebo, through ROS 2.
# Everything runs in Docker.
# Build first: docker compose -f dev/compose.yaml run --rm build
set -euo pipefail
cd "$(dirname "$0")/../../.."
net=robo-sim-simulators
out=.cache/simulators
clean() { docker rm -f sims-gazebo sims-bridge sims-brain >/dev/null 2>&1 || true; docker network rm $net >/dev/null 2>&1 || true; }
trap clean EXIT
clean
docker build -q -t robo-sim-simulators dev/tests/simulators >/dev/null
rm -rf $out && mkdir -p $out
for job in "amr warehouse" "agv_omni warehouse" "quadcopter warehouse" "arm6 workcell"; do
  read -r robot scene <<< "$job"
  for format in gazebo mujoco isaac urdf; do
    docker run --rm -u "$(id -u):$(id -g)" -v "$PWD:/work" -w /work robo-sim-dev target/release/robo-check \
      export "robots/$robot.toml" "scenes/$scene.toml" --for $format --to "$out/$robot-$format"
  done
done
sims() { docker run --rm --cpus 4 --memory 6g -v "$PWD:/work:ro" -w /work robo-sim-simulators bash -c "source /opt/ros/jazzy/setup.bash; $1"; }

echo "== MuJoCo"
sims "/opt/sims/bin/python dev/tests/simulators/check_mujoco.py $out/*-mujoco/scene.xml"
echo "== Isaac Sim files"
sims "/opt/sims/bin/python dev/tests/simulators/check_usd.py $out/*-isaac/scene.usda"
echo "== URDF"
sims "for f in $out/*-urdf/*.urdf; do check_urdf \$f >/dev/null && echo \"ok      \$f\"; done"
echo "== Gazebo"
sims "for f in $out/*-gazebo/world.sdf; do gz sdf -k \$f && echo \"ok      \$f\"; done"

echo "== The brain drives a robot in Gazebo"
docker network create $net >/dev/null
docker run -d --name sims-gazebo --cpus 4 --memory 4g --network $net -v "$PWD:/work:ro" -w "/work/$out/amr-gazebo" robo-sim-simulators bash -c '
  source /opt/ros/jazzy/setup.bash
  ros2 run ros_gz_bridge parameter_bridge \
    /cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist \
    /odom@nav_msgs/msg/Odometry[gz.msgs.Odometry \
    /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan &
  gz sim -s -r --headless-rendering world.sdf' >/dev/null
docker run -d --name sims-bridge --network $net -e ROS_DISTRO=jazzy \
  eclipse/zenoh-bridge-ros2dds:latest -l tcp/0.0.0.0:7447 >/dev/null
docker run -d --name sims-brain --network $net -v "$PWD:/work:ro" -w /work robo-sim-dev \
  target/release/robo-brain-node robots/amr.toml --connect tcp/sims-bridge:7447 >/dev/null
docker run --rm --network $net -v "$PWD/dev/tests/simulators:/test:ro" robo-sim-simulators bash -c \
  'source /opt/ros/jazzy/setup.bash; python3 -u /test/mission.py 10,6 180' ||
  { docker logs sims-brain | tail -20; docker logs sims-gazebo 2>&1 | tail -20; exit 1; }
