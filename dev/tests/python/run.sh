#!/usr/bin/env bash
# Tests python/robosim.py and the Python example in Docker.
# Build first: docker compose -f dev/compose.yaml run --rm build
set -euo pipefail
cd "$(dirname "$0")/../../.."
python() { docker run --rm -v "$PWD:/work:ro" -w /work -e PYTHONPATH=python -e PYTHONDONTWRITEBYTECODE=1 ros:jazzy-ros-base python3 "$@"; }
python dev/tests/python/test_robosim.py
python examples/wander.py
python examples/fetch.py
