#!/usr/bin/env bash
set -euo pipefail

SKIP_ROSDEP=0
B2W_WORKSPACE="${B2W_WORKSPACE:-}"
ROBOT_MODE=b2w
usage() {
  echo "Usage: $0 [--skip-rosdep] [--b2w-workspace PATH | --go2]"
}
while [[ $# -gt 0 ]]; do
  case "$1" in
    --skip-rosdep)
      SKIP_ROSDEP=1
      ;;
    --b2w-workspace)
      if [[ $# -lt 2 || ! -d "$2" ]]; then
        echo "Provide an existing B2-W workspace directory after --b2w-workspace." >&2
        exit 2
      fi
      B2W_WORKSPACE="$(cd -- "$2" && pwd)"
      ROBOT_MODE=b2w
      shift
      ;;
    --go2)
      ROBOT_MODE=go2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
  shift
done

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$WS_DIR"

if [[ "$ROBOT_MODE" == b2w && -n "$B2W_WORKSPACE" ]]; then
  if [[ ! -d "$B2W_WORKSPACE" ]]; then
    echo "B2-W workspace not found: $B2W_WORKSPACE. Set B2W_WORKSPACE or pass --b2w-workspace PATH." >&2
    exit 2
  fi
  B2W_WORKSPACE="$(cd -- "$B2W_WORKSPACE" && pwd)"
fi

echo "[1/6] Sourcing ROS 2 Jazzy..."
# ROS setup scripts may reference unset variables when set -u is active.
set +u
source /opt/ros/jazzy/setup.bash
set -u

QA_DIR="$(mktemp -d "${TMPDIR:-/tmp}/fp-robotika-qa.XXXXXXXX")"
LAUNCH_PID=""
cleanup() {
  local result=$?
  if [[ -n "$LAUNCH_PID" ]]; then
    kill -TERM "$LAUNCH_PID" 2>/dev/null || true
    wait "$LAUNCH_PID" 2>/dev/null || true
  fi
  if [[ "$result" -eq 0 ]]; then
    rm -rf -- "$QA_DIR"
  else
    echo "QA output retained at $QA_DIR" >&2
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
echo "[2/6] Using fresh build, install, and log directories under $QA_DIR"

SOURCE_PATHS=(src)
BUILD_ARGS=()
if [[ "$ROBOT_MODE" == b2w ]]; then
  SOURCE_PATHS=(src/fp_robotika src/fp_robotika_b2w)
  BUILD_ARGS=(--packages-up-to fp_robotika)
fi

echo "[3/6] Checking rosdep dependencies..."
if [[ "$SKIP_ROSDEP" -eq 1 ]]; then
  echo "  -> Skipping rosdep install (--skip-rosdep)."
else
  if ! rosdep install --from-paths "${SOURCE_PATHS[@]}" --ignore-src -r -y; then
    echo "ERROR: rosdep install failed. Re-run with sudo/network access or pass --skip-rosdep if deps are already installed." >&2
    exit 1
  fi
fi

echo "[4/6] Running colcon build..."
colcon --log-base "$QA_DIR/log" build --base-paths "${SOURCE_PATHS[@]}" \
  --build-base "$QA_DIR/build" --install-base "$QA_DIR/install" "${BUILD_ARGS[@]}"

set +u
source "$QA_DIR/install/local_setup.bash"
set -u

echo "[5/6] Verifying installed package share assets..."
SHARE_DIR="$(ros2 pkg prefix --share fp_robotika)"
REQUIRED_PATHS=(
  "launch/warehouse_bringup.launch.py"
  "launch/slam.launch.py"
  "worlds/warehouse_mezzanine.sdf"
  "urdf/warehouse_scout_fallback.sdf"
  "config/gz_bridge.yaml"
  "config/reactive_params.yaml"
  "config/mission_waypoints.yaml"
  "config/b2w_patrol.yaml"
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
colcon --log-base "$QA_DIR/log" test --base-paths "${SOURCE_PATHS[@]}" \
  --build-base "$QA_DIR/build" --install-base "$QA_DIR/install" \
  --packages-select fp_robotika --return-code-on-test-failure
colcon test-result --test-result-base "$QA_DIR/build" --verbose

if command -v ament_flake8 >/dev/null 2>&1; then
  ament_flake8 src/fp_robotika
fi
if command -v ament_pep257 >/dev/null 2>&1; then
  ament_pep257 src/fp_robotika
fi

if [[ "$ROBOT_MODE" == b2w ]]; then
  echo "[B2-W] Checking headless mezzanine bring-up and the ground map topic..."
  export ROS_DOMAIN_ID="$((100 + RANDOM % 100))"
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  export ROS_LOG_DIR="$QA_DIR/ros"
  B2W_ARGS=()
  if [[ -n "$B2W_WORKSPACE" ]]; then
    B2W_ARGS=(b2w_workspace:="$B2W_WORKSPACE")
  fi
  ros2 launch fp_robotika warehouse_bringup.launch.py \
    robot_mode:=b2w b2w_mezzanine:=map "${B2W_ARGS[@]}" \
    b2w_gui:=false rviz:=false b2w_maps_dir:="$QA_DIR/maps" \
    > "$QA_DIR/b2w.log" 2>&1 &
  LAUNCH_PID=$!
  if ! timeout 45s ros2 topic echo --no-daemon --once --field info \
      /map_ground nav_msgs/msg/OccupancyGrid; then
    tail -n 40 "$QA_DIR/b2w.log" >&2
    exit 1
  fi
fi

echo "Clean build verification succeeded!"
