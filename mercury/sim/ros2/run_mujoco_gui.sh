#!/usr/bin/env bash
set -euo pipefail

MODEL="${MERCURY_MUJOCO_MODEL:-/workspace/mercury_mujoco/mercury_b1_simplified.xml}"

export DISPLAY="${DISPLAY:-:1}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export QT_X11_NO_MITSHM="${QT_X11_NO_MITSHM:-1}"

if [[ ! -f "${MODEL}" ]]; then
  echo "Missing MuJoCo model: ${MODEL}" >&2
  exit 1
fi

python3 - <<'PY' "${MODEL}"
import sys

model_path = sys.argv[1]

try:
    import mujoco
    import mujoco.viewer
except ModuleNotFoundError as exc:
    raise SystemExit(
        "Python package 'mujoco' is not installed in this container. "
        "Rebuild with: make mercury-ros-start"
    ) from exc

model = mujoco.MjModel.from_xml_path(model_path)
data = mujoco.MjData(model)
mujoco.viewer.launch(model, data)
PY
