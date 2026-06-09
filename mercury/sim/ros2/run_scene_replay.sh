#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="${MERCURY_ROS_WORKSPACE:-/workspace/mercury_ws}"
REPORT="${1:-}"

if [[ -z "${REPORT}" ]]; then
  echo "Usage: run_scene_replay.sh /workspace/runs/planning_mercury/<run_id>/scene_plan_report.json" >&2
  exit 2
fi

if [[ ! -f "${REPORT}" ]]; then
  echo "Missing scene plan report: ${REPORT}" >&2
  exit 2
fi

if [[ ! -f "${WORKSPACE}/install/setup.bash" ]]; then
  /workspace/mercury_sim_ros2/setup_workspace.sh
fi

set +u
source /opt/ros/humble/setup.bash
source "${WORKSPACE}/install/setup.bash"
set -u

python3 /workspace/mercury_sim_ros2/run_scene_marker_publisher.py "${REPORT}" &
MARKER_PID="$!"

cleanup() {
  kill "${MARKER_PID}" >/dev/null 2>&1 || true
}
trap cleanup EXIT

exec python3 /workspace/mercury_sim_ros2/run_b1_joint_state_demo.py \
  --trajectory-json "${REPORT}" \
  --rate-hz "${MERCURY_REPLAY_RATE_HZ:-30}" \
  --loop
