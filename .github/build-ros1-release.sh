#!/bin/sh
# Builds the ROS 1 binary in an `ubuntu:20.04` container, with the repository as the working directory.
# A binary from a newer Ubuntu does not start on 20.04, the platform of ROS Noetic, because glibc is older there.
set -e
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y --no-install-recommends build-essential ca-certificates curl git \
  ros-geometry-msgs ros-visualization-msgs ros-sensor-msgs ros-nav-msgs ros-tf2-msgs
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal
. "$HOME/.cargo/env"
ROSRUST_MSG_PATH=/usr/share/ cargo build --locked --release --features ros1
