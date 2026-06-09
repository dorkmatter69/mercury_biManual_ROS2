#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PROJECT_ID="${GCP_PROJECT_ID:-project-da693f7a-9b8c-40dd-a1d}"
REGION="${GCP_ARTIFACT_REGION:-us-west1}"
REPOSITORY="${GCP_ARTIFACT_REPOSITORY:-dm-sim}"
IMAGE_NAME="${MERCURY_SIM_IMAGE_NAME:-mercury-ros2-mujoco}"
IMAGE_TAG="${MERCURY_SIM_IMAGE_TAG:-$(date -u +%Y%m%d)}"
PLATFORM="${MERCURY_SIM_IMAGE_PLATFORM:-linux/amd64}"
LOCAL_TAG="${IMAGE_NAME}:${IMAGE_TAG}"
REMOTE_TAG="${REGION}-docker.pkg.dev/${PROJECT_ID}/${REPOSITORY}/${IMAGE_NAME}:${IMAGE_TAG}"
SAVE_IMAGE="${SAVE_IMAGE:-true}"
PUSH_IMAGE="${PUSH_IMAGE:-false}"
ARTIFACT_DIR="${ROOT}/artifacts/docker"
TARBALL="${ARTIFACT_DIR}/${IMAGE_NAME}-${IMAGE_TAG}.tar"

mkdir -p "$ARTIFACT_DIR"

docker build \
  --platform "$PLATFORM" \
  -f "$ROOT/mercury/sim/ros2/Dockerfile" \
  -t "$LOCAL_TAG" \
  "$ROOT"

if [[ "$SAVE_IMAGE" == "true" ]]; then
  docker save "$LOCAL_TAG" -o "$TARBALL"
fi

if [[ "$PUSH_IMAGE" == "true" ]]; then
  if ! gcloud artifacts repositories describe "$REPOSITORY" \
    --project="$PROJECT_ID" \
    --location="$REGION" >/dev/null 2>&1; then
    gcloud artifacts repositories create "$REPOSITORY" \
      --project="$PROJECT_ID" \
      --location="$REGION" \
      --repository-format=docker \
      --description="Mercury simulation images"
  fi
  gcloud auth configure-docker "${REGION}-docker.pkg.dev" --quiet
  docker tag "$LOCAL_TAG" "$REMOTE_TAG"
  docker push "$REMOTE_TAG"
fi

cat <<EOF
{
  "status": "complete",
  "local_tag": "$LOCAL_TAG",
  "remote_tag": "$REMOTE_TAG",
  "platform": "$PLATFORM",
  "tarball": "$([[ "$SAVE_IMAGE" == "true" ]] && printf '%s' "$TARBALL" || true)",
  "pushed": $([[ "$PUSH_IMAGE" == "true" ]] && echo true || echo false)
}
EOF
