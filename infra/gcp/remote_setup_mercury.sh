#!/usr/bin/env bash
set -euo pipefail

ROOT="${MERCURY_REPO_ROOT:-$HOME/physical-ai-vps-sandbox}"
PYTHON="${ROOT}/apps/api/.venv/bin/python"
SETUP_ROOT="${ROOT}/runs/cloud_worker/setup"
STAMP="$(date -u +%Y%m%dT%H%M%SZ)"
LOG_DIR="${SETUP_ROOT}/${STAMP}"

mkdir -p "$LOG_DIR"
cd "$ROOT"

wait_for_apt() {
  local waited=0
  while sudo fuser /var/lib/dpkg/lock-frontend /var/lib/dpkg/lock /var/cache/apt/archives/lock >/dev/null 2>&1; do
    if [[ "$waited" -ge 600 ]]; then
      echo "Timed out waiting for apt/dpkg locks" >&2
      return 1
    fi
    sleep 5
    waited=$((waited + 5))
  done
}

if ! command -v python3 >/dev/null 2>&1; then
  echo "python3 is required on the worker" >&2
  exit 2
fi

if [[ ! -x "$PYTHON" ]]; then
  wait_for_apt
  sudo apt-get update
  wait_for_apt
  sudo DEBIAN_FRONTEND=noninteractive apt-get install -y python3.10-venv python3-pip
  rm -rf apps/api/.venv
  python3 -m venv apps/api/.venv
fi

"$PYTHON" -m pip install --upgrade pip 2>&1 | tee "${LOG_DIR}/pip_upgrade.log"
"$PYTHON" -m pip install -r apps/api/requirements.txt 2>&1 | tee "${LOG_DIR}/api_requirements.log"

if ! "$PYTHON" -c 'import mujoco' >/dev/null 2>&1; then
  "$PYTHON" -m pip install mujoco 2>&1 | tee "${LOG_DIR}/mujoco_install.log"
fi

"$PYTHON" -m py_compile \
  apps/api/main.py \
  mercury/api/planning/*.py \
  mercury/api/control/*.py \
  mercury/sim/mujoco/run_smoke.py

GPU_SUMMARY="unavailable"
if command -v nvidia-smi >/dev/null 2>&1; then
  GPU_SUMMARY="$(nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader | head -1)"
fi

cat > "${LOG_DIR}/worker_setup.json" <<EOF
{
  "status": "ready",
  "repo_root": "${ROOT}",
  "python": "${PYTHON}",
  "gpu": "${GPU_SUMMARY}",
  "setup_log_dir": "${LOG_DIR}"
}
EOF

cat "${LOG_DIR}/worker_setup.json"
