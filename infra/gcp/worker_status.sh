#!/usr/bin/env bash
set -euo pipefail

INSTANCE_NAME="${1:?Usage: worker_status.sh INSTANCE_NAME [ZONE]}"
ZONE="${2:-${GCP_ZONE:-us-west1-b}}"
PROJECT_ID="${GCP_PROJECT_ID:-project-da693f7a-9b8c-40dd-a1d}"

gcloud compute ssh "$INSTANCE_NAME" \
  --project="$PROJECT_ID" \
  --zone="$ZONE" \
  --command='cat /var/tmp/dm-worker-health.json 2>/dev/null || true; echo ---GPU---; nvidia-smi || true; echo ---DOCKER---; sudo docker ps -a --format "table {{.Names}}\t{{.Status}}\t{{.Ports}}" || true; echo ---SHUTDOWN---; sudo cat /run/systemd/shutdown/scheduled 2>/dev/null || true'
