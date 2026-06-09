#!/usr/bin/env bash
set -euo pipefail

WORLD="${MERCURY_GAZEBO_WORLD:-/workspace/gazebo/worlds/mercury_pick_place.sdf}"
export DISPLAY="${DISPLAY:-:1}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export QT_X11_NO_MITSHM="${QT_X11_NO_MITSHM:-1}"
export GZ_SIM_RESOURCE_PATH="/workspace/gazebo/models:${GZ_SIM_RESOURCE_PATH:-}"
export IGN_GAZEBO_RESOURCE_PATH="/workspace/gazebo/models:${IGN_GAZEBO_RESOURCE_PATH:-}"

if [[ ! -f "${WORLD}" ]]; then
  echo "Missing Gazebo world: ${WORLD}" >&2
  exit 2
fi

set +u
source /opt/ros/humble/setup.bash
set -u

if command -v ign >/dev/null 2>&1; then
  exec ign gazebo "${WORLD}"
fi

if command -v gz >/dev/null 2>&1; then
  exec gz sim "${WORLD}"
fi

echo "Neither 'gz' nor 'ign' Gazebo launcher is available in this container." >&2
exit 127
