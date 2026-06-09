#!/usr/bin/env bash
set -euo pipefail

INSTANCE_NAME="${1:?Usage: stop_worker.sh INSTANCE_NAME [dry_run]}"
DRY_RUN="${2:-false}"
PROJECT_ID="${GCP_PROJECT_ID:-project-da693f7a-9b8c-40dd-a1d}"
ZONE="${GCP_ZONE:-us-west1-b}"

if [[ "$DRY_RUN" == "true" || "$DRY_RUN" == "--dry-run" ]]; then
  cat <<EOF
{
  "worker_id": "$INSTANCE_NAME",
  "instance_name": "$INSTANCE_NAME",
  "project_id": "$PROJECT_ID",
  "zone": "$ZONE",
  "status": "stop_planned",
  "dry_run": true
}
EOF
  exit 0
fi

gcloud compute instances delete "$INSTANCE_NAME" --project="$PROJECT_ID" --zone="$ZONE" --quiet
cat <<EOF
{
  "worker_id": "$INSTANCE_NAME",
  "instance_name": "$INSTANCE_NAME",
  "project_id": "$PROJECT_ID",
  "zone": "$ZONE",
  "status": "stopped",
  "dry_run": false
}
EOF
