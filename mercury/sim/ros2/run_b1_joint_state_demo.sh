#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="${MERCURY_ROS_WORKSPACE:-/workspace/mercury_ws}"

if [[ ! -f "${WORKSPACE}/install/setup.bash" ]]; then
  /workspace/mercury_sim_ros2/setup_workspace.sh
fi

set +u
source /opt/ros/humble/setup.bash
source "${WORKSPACE}/install/setup.bash"
set -u

exec python3 /workspace/mercury_sim_ros2/run_b1_joint_state_demo.py
