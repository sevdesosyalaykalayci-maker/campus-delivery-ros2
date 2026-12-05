#!/usr/bin/env bash
# Install the apt packages this project needs (run once, asks for sudo). See docs/SETUP.md.
set -euo pipefail
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
  ros-jazzy-teleop-twist-keyboard \
  python3-numpy python3-yaml python3-pytest
