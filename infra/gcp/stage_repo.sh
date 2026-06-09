#!/usr/bin/env bash
set -euo pipefail

INSTANCE_NAME="${1:?Usage: stage_repo.sh INSTANCE_NAME [ZONE]}"
ZONE="${2:-${GCP_ZONE:-us-west1-b}}"
PROJECT_ID="${GCP_PROJECT_ID:-project-da693f7a-9b8c-40dd-a1d}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ARCHIVE="${TMPDIR:-/tmp}/physical-ai-vps-sandbox-cloud.tgz"

export COPYFILE_DISABLE=1
export LC_ALL="${LC_ALL:-C}"

tar \
  --exclude='apps/frontend/node_modules' \
  --exclude='apps/frontend/dist' \
  --exclude='apps/api/.venv' \
  --exclude='artifacts/docker' \
  --exclude='**/__pycache__' \
  --exclude='.DS_Store' \
  --exclude='._*' \
  --exclude='.git' \
  --exclude='runs' \
  -czf "$ARCHIVE" \
  -C "$(dirname "$ROOT")" \
  "$(basename "$ROOT")"

gcloud compute scp "$ARCHIVE" "${INSTANCE_NAME}:~/physical-ai-vps-sandbox-cloud.tgz" \
  --project="$PROJECT_ID" \
  --zone="$ZONE"

gcloud compute ssh "$INSTANCE_NAME" \
  --project="$PROJECT_ID" \
  --zone="$ZONE" \
  --command='sudo rm -rf ~/physical-ai-vps-sandbox && tar -xzf ~/physical-ai-vps-sandbox-cloud.tgz -C ~ && bash ~/physical-ai-vps-sandbox/infra/gcp/remote_setup_mercury.sh'
