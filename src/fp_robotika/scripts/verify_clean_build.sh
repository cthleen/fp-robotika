#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$WS_DIR"

echo "[1/4] Sourcing ROS 2 Jazzy..."
source /opt/ros/jazzy/setup.bash

echo "[2/4] Cleaning previous build artifacts..."
rm -rf build install log

echo "[3/4] Checking rosdep dependencies..."
rosdep install --from-paths src --ignore-src -r -y || true

echo "[4/4] Running colcon build & pytest..."
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select fp_robotika
colcon test-result --verbose

echo "Clean build verification succeeded!"
