#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="${MERCURY_ROS_WORKSPACE:-/workspace/mercury_ws}"
VENDOR_ROOT="${MERCURY_ROS_VENDOR_ROOT:-/workspace/mercury_ros2}"
SIM_ROOT="${MERCURY_SIM_ROOT:-/workspace/mercury_sim_ros2}"
RUN_ROOT="${MERCURY_RUN_ROOT:-/workspace/runs/mercury_ros2_local}"
RUN_ID="$(date -u +%Y%m%dT%H%M%SZ)"
LOG_DIR="${RUN_ROOT}/${RUN_ID}"

mkdir -p "${WORKSPACE}/src" "${LOG_DIR}"

if [[ ! -d "${VENDOR_ROOT}/mercury_description" || ! -d "${VENDOR_ROOT}/mercury_b1" ]]; then
  echo "Missing Mercury ROS2 vendor packages at ${VENDOR_ROOT}" >&2
  exit 2
fi

rm -rf "${WORKSPACE}/src/mercury_description" "${WORKSPACE}/src/mercury_b1" "${WORKSPACE}/src/mercury_b1_moveit_config"
cp -R "${VENDOR_ROOT}/mercury_description" "${WORKSPACE}/src/mercury_description"
cp -R "${VENDOR_ROOT}/mercury_b1" "${WORKSPACE}/src/mercury_b1"
if [[ -d "${SIM_ROOT}/mercury_b1_moveit_config" ]]; then
  cp -R "${SIM_ROOT}/mercury_b1_moveit_config" "${WORKSPACE}/src/mercury_b1_moveit_config"
fi

set +u
source /opt/ros/humble/setup.bash
set -u
cd "${WORKSPACE}"

colcon build \
  --symlink-install \
  --packages-select mercury_description mercury_b1 mercury_b1_moveit_config \
  2>&1 | tee "${LOG_DIR}/colcon_build.log"

cat > "${LOG_DIR}/manifest.json" <<EOF
{
  "run_id": "${RUN_ID}",
  "workspace": "${WORKSPACE}",
  "vendor_root": "${VENDOR_ROOT}",
  "packages": ["mercury_description", "mercury_b1", "mercury_b1_moveit_config"],
  "safe_visual_only": true,
  "hardware_launch_files_excluded": [
    "mercury_b1/launch/slider_control.launch.py",
    "mercury_b1/launch/mercury_follow.launch.py"
  ]
}
EOF

echo "Built Mercury ROS2 workspace at ${WORKSPACE}"
echo "Build log: ${LOG_DIR}/colcon_build.log"
