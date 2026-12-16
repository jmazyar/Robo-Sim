#!/usr/bin/env bash
# Renders the README pictures on a virtual screen, without a graphics card.
set -euo pipefail
cargo build --release --locked -p robo-app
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
