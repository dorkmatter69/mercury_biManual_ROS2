#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="${MERCURY_ROS_WORKSPACE:-/workspace/mercury_ws}"
export DISPLAY="${DISPLAY:-:1}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export QT_X11_NO_MITSHM="${QT_X11_NO_MITSHM:-1}"

if [[ ! -f "${WORKSPACE}/install/setup.bash" ]]; then
  /workspace/mercury_sim_ros2/setup_workspace.sh
fi

set +u
source /opt/ros/humble/setup.bash
source "${WORKSPACE}/install/setup.bash"
set -u

if ! ros2 pkg prefix moveit_ros_move_group >/dev/null 2>&1; then
  echo "MoveIt is not installed in this ROS image. Rebuild mercury-ros2-desktop with MoveIt packages." >&2
  exit 2
fi

exec ros2 launch mercury_b1_moveit_config moveit_rviz.launch.py
