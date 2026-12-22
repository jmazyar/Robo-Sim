# Gazebo Harmonic with its ROS 2 bridge, MuJoCo, and USD for the Isaac Sim files.
FROM ros:jazzy-ros-base
RUN apt-get update \
 && apt-get install -y --no-install-recommends ros-jazzy-ros-gz python3-venv \
 && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv /opt/sims && /opt/sims/bin/pip install --no-cache-dir mujoco numpy usd-core
