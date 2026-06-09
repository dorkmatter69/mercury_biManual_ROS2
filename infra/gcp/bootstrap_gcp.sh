#!/usr/bin/env bash
set -euo pipefail

DRY_RUN="${1:-false}"
PROJECT_ID="${GCP_PROJECT_ID:-project-da693f7a-9b8c-40dd-a1d}"
ZONE="${GCP_ZONE:-us-west1-b}"
BUCKET="${GCS_ARTIFACT_BUCKET:-dm-dev-physical-ai-artifacts}"

run() {
  if [[ "$DRY_RUN" == "true" || "$DRY_RUN" == "--dry-run" ]]; then
    printf '[dry-run] %q ' "$@"
    printf '\n'
  else
    "$@"
  fi
}

run gcloud config set project "$PROJECT_ID"
run gcloud config set compute/zone "$ZONE"
run gcloud services enable compute.googleapis.com storage.googleapis.com artifactregistry.googleapis.com
if [[ "$DRY_RUN" == "true" || "$DRY_RUN" == "--dry-run" ]]; then
  printf '[dry-run] gcloud compute firewall-rules describe dm-dev-sim-worker-6080 --project %s\n' "$PROJECT_ID"
  printf '[dry-run] gcloud compute firewall-rules create dm-dev-sim-worker-6080 --project %s --allow tcp:6080 --target-tags dm-sim-worker --source-ranges 0.0.0.0/0 --description "dorkmatters playground noVNC simulator workers"\n' "$PROJECT_ID"
else
  if ! gcloud compute firewall-rules describe dm-dev-sim-worker-6080 --project "$PROJECT_ID" >/dev/null 2>&1; then
    gcloud compute firewall-rules create dm-dev-sim-worker-6080 \
      --project "$PROJECT_ID" \
      --allow tcp:6080 \
      --target-tags dm-sim-worker \
      --source-ranges 0.0.0.0/0 \
      --description "dorkmatters playground noVNC simulator workers"
  fi
fi

if [[ "$DRY_RUN" == "true" || "$DRY_RUN" == "--dry-run" ]]; then
  printf '[dry-run] gcloud storage buckets describe gs://%s || gcloud storage buckets create gs://%s --location=US --uniform-bucket-level-access\n' "$BUCKET" "$BUCKET"
else
  if ! gcloud storage buckets describe "gs://$BUCKET" >/dev/null 2>&1; then
    gcloud storage buckets create "gs://$BUCKET" --location=US --uniform-bucket-level-access
  fi
fi

cat <<EOF
{
  "project_id": "$PROJECT_ID",
  "zone": "$ZONE",
  "bucket": "$BUCKET",
  "dry_run": $([[ "$DRY_RUN" == "true" || "$DRY_RUN" == "--dry-run" ]] && echo true || echo false),
  "status": "bootstrap_ready"
}
EOF
