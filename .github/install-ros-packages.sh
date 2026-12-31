#!/bin/sh
# Installs what the build and the tests need on Ubuntu 22.04. Usage: install-ros-packages.sh ros1|ros2-humble
set -e
sudo apt-get update
case "$1" in
ros1)
  sudo apt-get install -y \
    ros-geometry-msgs ros-visualization-msgs ros-sensor-msgs ros-nav-msgs ros-tf2-msgs \
    python3-roslaunch python3-rostopic rosbash tf2-tools \
    python3-geometry-msgs python3-nav-msgs python3-sensor-msgs python3-tf2-msgs python3-visualization-msgs
  ;;
ros2-humble)
  sudo apt-get install -y \
    libclang-dev \
    ros-humble-geometry-msgs ros-humble-nav-msgs ros-humble-sensor-msgs \
    ros-humble-tf2-msgs ros-humble-tf2-ros ros-humble-visualization-msgs \
    ros-humble-ros2run ros-humble-ros2topic ros-humble-rclpy
  ;;
*)
  echo "unknown backend: $1" >&2
  exit 1
  ;;
esac
