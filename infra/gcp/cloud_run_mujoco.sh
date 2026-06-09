#!/usr/bin/env bash
set -euo pipefail

INSTANCE_NAME="${1:?Usage: cloud_run_mujoco.sh INSTANCE_NAME [ZONE] [TASK] [RUN_ID]}"
ZONE="${2:-${GCP_ZONE:-us-west1-b}}"
TASK="${3:-smoke}"
RUN_ID="${4:-$(date -u +%Y%m%dT%H%M%SZ)}"

PROJECT_ID="${GCP_PROJECT_ID:-project-da693f7a-9b8c-40dd-a1d}"
BUCKET="${GCS_ARTIFACT_BUCKET:-dm-dev-physical-ai-artifacts}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
LOCAL_RUN_DIR="${ROOT}/runs/cloud_mujoco/${RUN_ID}"
REMOTE_REPO="~/physical-ai-vps-sandbox"
REMOTE_RUN_DIR="~/physical-ai-vps-sandbox/runs/cloud_mujoco/${RUN_ID}"
REMOTE_TARBALL="~/cloud_mujoco_${RUN_ID}.tgz"
GCS_URI="gs://${BUCKET}/cloud_mujoco/${INSTANCE_NAME}/${RUN_ID}"

if [[ "$TASK" != "smoke" && "$TASK" != "policy_smoke" ]]; then
  echo "Unsupported cloud MuJoCo task: ${TASK}. Supported tasks: smoke, policy_smoke" >&2
  exit 2
fi

if [[ "${CLOUD_STAGE_REPO:-true}" == "true" ]]; then
  "${ROOT}/infra/gcp/stage_repo.sh" "$INSTANCE_NAME" "$ZONE"
fi

gcloud compute ssh "$INSTANCE_NAME" \
  --project="$PROJECT_ID" \
  --zone="$ZONE" \
  --command="cd ${REMOTE_REPO} && bash infra/gcp/remote_setup_mercury.sh >/tmp/mercury_remote_setup_${RUN_ID}.log && mkdir -p ${REMOTE_RUN_DIR} && apps/api/.venv/bin/python mercury/sim/mujoco/run_smoke.py --output ${REMOTE_RUN_DIR} && tar -czf ${REMOTE_TARBALL} -C ~/physical-ai-vps-sandbox/runs/cloud_mujoco ${RUN_ID}"

mkdir -p "$LOCAL_RUN_DIR"
gcloud compute scp "${INSTANCE_NAME}:~/cloud_mujoco_${RUN_ID}.tgz" "${LOCAL_RUN_DIR}/cloud_mujoco_${RUN_ID}.tgz" \
  --project="$PROJECT_ID" \
  --zone="$ZONE"

tar -xzf "${LOCAL_RUN_DIR}/cloud_mujoco_${RUN_ID}.tgz" -C "$(dirname "$LOCAL_RUN_DIR")"
gcloud storage cp --recursive "$LOCAL_RUN_DIR" "$GCS_URI"

python3 - <<EOF
import json
from pathlib import Path

metrics_path = Path("${LOCAL_RUN_DIR}") / "metrics.json"
metrics = json.loads(metrics_path.read_text()) if metrics_path.exists() else {}
recording_path = Path("${LOCAL_RUN_DIR}") / "recording.rrd"
recording_url = f"http://localhost:8000/files/runs/cloud_mujoco/${RUN_ID}/recording.rrd" if recording_path.exists() else None
summary = {
    "status": "complete",
    "worker_id": "${INSTANCE_NAME}",
    "zone": "${ZONE}",
    "task": "${TASK}",
    "run_id": "${RUN_ID}",
    "local_run_dir": "${LOCAL_RUN_DIR}",
    "gcs_uri": "${GCS_URI}",
    "gcs_recording_uri": "${GCS_URI}/recording.rrd" if recording_path.exists() else None,
    "recording_url": recording_url,
    "metrics": metrics,
}
print(json.dumps(summary, indent=2, sort_keys=True))
EOF
