#!/usr/bin/env bash
# Tests python/robosim.py and the Python example in Docker.
# Build first: docker compose -f dev/compose.yaml run --rm build
set -euo pipefail
cd "$(dirname "$0")/../../.."
python() { docker run --rm -v "$PWD:/work:ro" -w /work -e PYTHONPATH=python -e PYTHONDONTWRITEBYTECODE=1 ros:jazzy-ros-base python3 "$@"; }
# The examples run there too, one of them on its own as `python fetch.py` does.
python dev/tests/python/test_robosim.py
python dev/tests/python/test_missions.py
python dev/tests/python/test_mcp_real.py
