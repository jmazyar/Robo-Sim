#!/usr/bin/env bash
# Renders the README pictures on a virtual screen, without a graphics card.
set -euo pipefail
cargo build --release --locked -p robo-app -p robo-models
target/release/robo-check install --to /tmp/data/robots unitree_go2 unitree_g1 abb_irb120
mkdir -p docs/screenshots
shot() {
  local file=$1
  shift
  rm -f "docs/screenshots/$file.png"
  timeout 180 xvfb-run -a -s "-screen 0 1280x800x24" \
    target/release/robo-sim --data /tmp/data "$@" --screenshot "docs/screenshots/$file.png"
  test -s "docs/screenshots/$file.png"
  echo "docs/screenshots/$file.png"
}
shot amr --robot amr --scene warehouse --goal 10,6,0 --skip 14
shot drone --robot quadcopter --scene warehouse --goal 10,6,1.5 --skip 12
shot arm --robot arm6 --scene workcell --goal 0.5,-0.3,0.25 --skip 1.1
shot hospital --robot amr --scene hospital --goal 7.5,2.6,0 --skip 15
shot drone-course --robot quadcopter --scene drone_course --goal 3,0,1.5 --skip 10
shot walking --robot unitree_go2 --scene warehouse --goal 10,6,0 --skip 4.2 --close-up
shot market-arm --robot abb_irb120 --scene empty --goal 0.35,-0.25,0.35 --skip 1.1
shot editor --robot amr --scene warehouse --edit
shot graphs --robot amr --scene warehouse --goal 10,6,0 --skip 25 --graphs
shot real --robot amr --scene warehouse --goal 10,6,0 --skip 5 --real
shot library --library
shot humanoid --robot unitree_g1 --scene warehouse --goal 10,6,0 --skip 4.2 --close-up
shot sensors --robot amr --scene warehouse --goal 10,6,0 --skip 8 --sensors
shot faults --suite suites/bad-sensors.toml --skip 10 --faults
shot light --robot agv_omni --scene warehouse --goal=-10,2,0 --skip 12 --light
shot welcome --robot amr --scene empty --welcome
