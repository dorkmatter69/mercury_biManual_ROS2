#!/usr/bin/env bash
set -euo pipefail

KIND="${1:-gazebo_rviz}"
REQUESTED_ID="${2:-}"
TTL_MINUTES="${3:-${GCP_WORKER_TTL_MINUTES:-30}}"
DRY_RUN="${4:-false}"

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PROJECT_ID="${GCP_PROJECT_ID:-project-da693f7a-9b8c-40dd-a1d}"
ZONE="${GCP_ZONE:-us-west1-b}"
FALLBACK_ZONES="${GCP_FALLBACK_ZONES:-us-west1-a us-west1-c us-central1-a us-central1-c}"
ENV_NAME="${GCP_ENV:-dev}"
BUCKET="${GCS_ARTIFACT_BUCKET:-dm-dev-physical-ai-artifacts}"
GAZEBO_MACHINE="${GCP_GAZEBO_MACHINE_TYPE:-n2-standard-4}"
ISAAC_MACHINE="${GCP_ISAAC_MACHINE_TYPE:-g2-standard-8}"
ISAAC_IMAGE="${GCP_ISAAC_IMAGE:-projects/deeplearning-platform-release/global/images/pytorch-2-7-cu128-ubuntu-2204-nvidia-570-v20250922}"
SIM_IMAGE="${MERCURY_SIM_IMAGE:-}"

if [[ "$KIND" != "gazebo_rviz" && "$KIND" != "isaac_lab" ]]; then
  echo "Unsupported worker kind: $KIND" >&2
  exit 2
fi

SHORT_ID="${REQUESTED_ID:-$(date +%Y%m%d%H%M%S)-$(uuidgen | tr '[:upper:]' '[:lower:]' | cut -c1-6)}"
SAFE_KIND="${KIND//_/-}"
if [[ "$KIND" == "gazebo_rviz" ]]; then
  PREFIX="dm-${ENV_NAME}-gazebo"
  MACHINE_TYPE="$GAZEBO_MACHINE"
  STARTUP_SCRIPT="$ROOT/infra/gcp/startup_gazebo_rviz.sh"
  IMAGE_FAMILY="ubuntu-2204-lts"
  IMAGE_PROJECT="ubuntu-os-cloud"
else
  PREFIX="dm-${ENV_NAME}-isaac"
  MACHINE_TYPE="$ISAAC_MACHINE"
  STARTUP_SCRIPT="$ROOT/infra/gcp/startup_isaac_lab.sh"
  IMAGE_FAMILY=""
  IMAGE_PROJECT=""
fi

INSTANCE_NAME="${PREFIX}-${SHORT_ID}"
LABELS="env=${ENV_NAME},app=dorkmatters-playground,worker-kind=${SAFE_KIND},ttl-minutes=${TTL_MINUTES}"
METADATA="worker-kind=${KIND},artifact-bucket=${BUCKET},ttl-minutes=${TTL_MINUTES},env=${ENV_NAME},sim-image=${SIM_IMAGE}"

create_command() {
  local zone="$1"
  COMMAND=(
    gcloud compute instances create "$INSTANCE_NAME"
    --project="$PROJECT_ID"
    --zone="$zone"
    --machine-type="$MACHINE_TYPE"
    --boot-disk-size="$([[ "$KIND" == "isaac_lab" ]] && echo 200GB || echo 80GB)"
    --tags=dm-sim-worker
    --labels="$LABELS"
    --metadata="$METADATA"
    --metadata-from-file=startup-script="$STARTUP_SCRIPT"
  )

  if [[ "$KIND" == "isaac_lab" ]]; then
    COMMAND+=(--image="$ISAAC_IMAGE")
    COMMAND+=(--accelerator=type=nvidia-l4,count=1 --maintenance-policy=TERMINATE)
  else
    COMMAND+=(--image-family="$IMAGE_FAMILY" --image-project="$IMAGE_PROJECT")
  fi
}

candidate_zones() {
  printf '%s\n' "$ZONE"
  for fallback_zone in $FALLBACK_ZONES; do
    if [[ "$fallback_zone" != "$ZONE" ]]; then
      printf '%s\n' "$fallback_zone"
    fi
  done
}

json_string_array() {
  python3 -c 'import json,sys; print(json.dumps([line.strip() for line in sys.stdin if line.strip()]))'
}

json_command() {
  printf '%s\n' "${COMMAND[@]}" | python3 -c 'import json,sys; print(json.dumps(" ".join(line.strip() for line in sys.stdin if line.strip())))'
}

create_command "$ZONE"

if [[ "$DRY_RUN" == "true" || "$DRY_RUN" == "--dry-run" ]]; then
  printf '{\n'
  printf '  "worker_id": "%s",\n' "$INSTANCE_NAME"
  printf '  "instance_name": "%s",\n' "$INSTANCE_NAME"
  printf '  "kind": "%s",\n' "$KIND"
  printf '  "project_id": "%s",\n' "$PROJECT_ID"
  printf '  "zone": "%s",\n' "$ZONE"
  printf '  "candidate_zones": %s,\n' "$(candidate_zones | json_string_array)"
  printf '  "bucket": "%s",\n' "$BUCKET"
  printf '  "machine_type": "%s",\n' "$MACHINE_TYPE"
  if [[ "$KIND" == "isaac_lab" ]]; then
    printf '  "image": "%s",\n' "$ISAAC_IMAGE"
  else
    printf '  "image_family": "%s",\n' "$IMAGE_FAMILY"
    printf '  "sim_image": "%s",\n' "$SIM_IMAGE"
  fi
  printf '  "status": "planned",\n'
  printf '  "dry_run": true,\n'
  printf '  "viewer_url": "http://<external-ip>:6080/vnc.html?autoconnect=true",\n'
  printf '  "gcloud_command": %s\n' "$(json_command)"
  printf '}\n'
  exit 0
fi

CREATED_ZONE=""
LAST_LOG="$(mktemp)"
for candidate_zone in $(candidate_zones); do
  create_command "$candidate_zone"
  if "${COMMAND[@]}" 2>"$LAST_LOG"; then
    CREATED_ZONE="$candidate_zone"
    break
  fi

  if grep -Eq "ZONE_RESOURCE_POOL_EXHAUSTED|resource_availability|does not have enough resources" "$LAST_LOG"; then
    printf 'Zone %s lacks capacity for %s; trying next candidate.\n' "$candidate_zone" "$MACHINE_TYPE" >&2
    continue
  fi

  cat "$LAST_LOG" >&2
  rm -f "$LAST_LOG"
  exit 1
done

if [[ -z "$CREATED_ZONE" ]]; then
  cat "$LAST_LOG" >&2
  rm -f "$LAST_LOG"
  echo "Unable to create $KIND worker in candidate zones." >&2
  exit 1
fi
rm -f "$LAST_LOG"

EXTERNAL_IP="$(gcloud compute instances describe "$INSTANCE_NAME" --project="$PROJECT_ID" --zone="$CREATED_ZONE" --format='value(networkInterfaces[0].accessConfigs[0].natIP)')"

cat <<EOF
{
  "worker_id": "$INSTANCE_NAME",
  "instance_name": "$INSTANCE_NAME",
  "kind": "$KIND",
  "project_id": "$PROJECT_ID",
  "zone": "$CREATED_ZONE",
  "bucket": "$BUCKET",
  "machine_type": "$MACHINE_TYPE",
  "status": "provisioning",
  "dry_run": false,
  "viewer_url": "http://$EXTERNAL_IP:6080/vnc.html?autoconnect=true",
  "external_ip": "$EXTERNAL_IP"
}
EOF
