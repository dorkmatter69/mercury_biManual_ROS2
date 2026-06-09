#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="${MERCURY_ROS_WORKSPACE:-/workspace/mercury_ws}"
REPORT_OR_TRAJECTORY="${1:-}"

if [[ -z "${REPORT_OR_TRAJECTORY}" ]]; then
  echo "Usage: run_b1_trajectory_replay.sh /workspace/runs/mercury_verification/<run_id>/verification_report.json" >&2
  exit 2
fi

if [[ ! -f "${REPORT_OR_TRAJECTORY}" ]]; then
  echo "Missing trajectory JSON: ${REPORT_OR_TRAJECTORY}" >&2
  exit 2
fi

if [[ ! -f "${WORKSPACE}/install/setup.bash" ]]; then
  /workspace/mercury_sim_ros2/setup_workspace.sh
fi

set +u
source /opt/ros/humble/setup.bash
source "${WORKSPACE}/install/setup.bash"
set -u

exec python3 /workspace/mercury_sim_ros2/run_b1_joint_state_demo.py \
  --trajectory-json "${REPORT_OR_TRAJECTORY}" \
  --rate-hz "${MERCURY_REPLAY_RATE_HZ:-30}" \
  --loop
