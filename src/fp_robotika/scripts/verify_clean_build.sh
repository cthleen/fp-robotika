#!/usr/bin/env bash
set -euo pipefail

SKIP_ROSDEP=0
for arg in "$@"; do
  case "$arg" in
    --skip-rosdep)
      SKIP_ROSDEP=1
      ;;
    -h|--help)
      echo "Usage: $0 [--skip-rosdep]"
      exit 0
      ;;
    *)
      echo "Unknown option: $arg" >&2
      echo "Usage: $0 [--skip-rosdep]" >&2
      exit 2
      ;;
  esac
done

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$WS_DIR"

echo "[1/6] Sourcing ROS 2 Jazzy..."
# ROS setup scripts may reference unset variables when set -u is active.
set +u
source /opt/ros/jazzy/setup.bash
set -u

echo "[2/6] Cleaning previous build artifacts..."
rm -rf build install log

echo "[3/6] Checking rosdep dependencies..."
if [[ "$SKIP_ROSDEP" -eq 1 ]]; then
  echo "  -> Skipping rosdep install (--skip-rosdep)."
else
  if ! rosdep install --from-paths src --ignore-src -r -y; then
    echo "ERROR: rosdep install failed. Re-run with sudo/network access or pass --skip-rosdep if deps are already installed." >&2
    exit 1
  fi
fi

echo "[4/6] Running colcon build..."
colcon build --symlink-install

set +u
source install/setup.bash
set -u

echo "[5/6] Verifying installed package share assets..."
SHARE_DIR="$WS_DIR/install/fp_robotika/share/fp_robotika"
REQUIRED_PATHS=(
  "launch/warehouse_bringup.launch.py"
  "launch/slam.launch.py"
  "worlds/warehouse_mezzanine.sdf"
  "urdf/warehouse_scout_fallback.sdf"
  "config/gz_bridge.yaml"
  "config/reactive_params.yaml"
  "config/mission_waypoints.yaml"
  "config/slam_params.yaml"
  "config/nav2_params.yaml"
  "rviz/warehouse.rviz"
  "models"
)
for rel_path in "${REQUIRED_PATHS[@]}"; do
  if [[ ! -e "$SHARE_DIR/$rel_path" ]]; then
    echo "ERROR: Missing installed asset: $SHARE_DIR/$rel_path" >&2
    exit 1
  fi
done
echo "  -> All required share assets present in $SHARE_DIR"

echo "[6/6] Running unit tests and ament linters..."
colcon test --packages-select fp_robotika --return-code-on-test-failure
colcon test-result --verbose

if command -v ament_flake8 >/dev/null 2>&1; then
  ament_flake8 src/fp_robotika
fi
if command -v ament_pep257 >/dev/null 2>&1; then
  ament_pep257 src/fp_robotika
fi

echo "Clean build verification succeeded!"
