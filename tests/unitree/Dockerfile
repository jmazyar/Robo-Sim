# ROS 2 with Unitree's own message definitions.
FROM ros:jazzy-ros-base
RUN apt-get update -q && apt-get install -qy ros-jazzy-rosidl-generator-dds-idl >/dev/null
RUN git clone -q https://github.com/unitreerobotics/unitree_ros2 /src \
 && git -C /src checkout -q 668d1ec5a05d1c38d3306bdca7d59f2ba3581a88 \
 && cd /src/cyclonedds_ws && . /opt/ros/jazzy/setup.sh \
 && colcon build --install-base /unitree --packages-select unitree_api unitree_go
