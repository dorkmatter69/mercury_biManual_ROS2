#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 ]]; then
  echo "Usage: run_moveit_trajectory_replay.sh /workspace/runs/planning_mercury/<run_id>/pose_plan_report.json" >&2
  exit 2
fi

REPORT="${1}"
if [[ ! -f "${REPORT}" ]]; then
  echo "Missing trajectory JSON: ${REPORT}" >&2
  exit 2
fi

WORKSPACE="${MERCURY_ROS_WORKSPACE:-/workspace/mercury_ws}"
if [[ ! -f "${WORKSPACE}/install/setup.bash" ]]; then
  /workspace/mercury_sim_ros2/setup_workspace.sh
fi

set +u
source /opt/ros/humble/setup.bash
source "${WORKSPACE}/install/setup.bash"
set -u

exec python3 /workspace/mercury_sim_ros2/run_b1_joint_state_demo.py \
  --trajectory-json "${REPORT}" \
  --rate-hz 30 \
  --loop
