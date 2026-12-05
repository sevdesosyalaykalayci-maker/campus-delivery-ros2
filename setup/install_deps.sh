#!/usr/bin/env bash
# Install the ROS 2 Jazzy packages this project needs (run once, asks for sudo).
set -euo pipefail
sudo apt update
sudo apt install -y \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
  ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-teleop-twist-keyboard \
  python3-pytest
