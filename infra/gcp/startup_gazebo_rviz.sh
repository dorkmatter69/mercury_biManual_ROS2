#!/usr/bin/env bash
set -euxo pipefail

apt-get update
DEBIAN_FRONTEND=noninteractive apt-get install -y docker.io curl jq
systemctl enable --now docker

WORKER_KIND="$(curl -fsS -H 'Metadata-Flavor: Google' 'http://metadata.google.internal/computeMetadata/v1/instance/attributes/worker-kind' || echo gazebo_rviz)"
BUCKET="$(curl -fsS -H 'Metadata-Flavor: Google' 'http://metadata.google.internal/computeMetadata/v1/instance/attributes/artifact-bucket' || echo dm-dev-physical-ai-artifacts)"
TTL_MINUTES="$(curl -fsS -H 'Metadata-Flavor: Google' 'http://metadata.google.internal/computeMetadata/v1/instance/attributes/ttl-minutes' || echo 30)"
SIM_IMAGE="$(curl -fsS -H 'Metadata-Flavor: Google' 'http://metadata.google.internal/computeMetadata/v1/instance/attributes/sim-image' || true)"
if [[ -z "$SIM_IMAGE" ]]; then
  SIM_IMAGE="tiryoh/ros2-desktop-vnc:humble"
fi

if [[ "$TTL_MINUTES" =~ ^[0-9]+$ && "$TTL_MINUTES" -gt 0 ]]; then
  shutdown -h +"$TTL_MINUTES" "Stopping temporary Mercury Gazebo/RViz worker" || true
fi

if [[ "$SIM_IMAGE" == *-docker.pkg.dev/* ]]; then
  REGISTRY_HOST="${SIM_IMAGE%%/*}"
  ACCESS_TOKEN="$(curl -fsS -H 'Metadata-Flavor: Google' 'http://metadata.google.internal/computeMetadata/v1/instance/service-accounts/default/token' | jq -r '.access_token')"
  printf '%s' "$ACCESS_TOKEN" | docker login -u oauth2accesstoken --password-stdin "https://${REGISTRY_HOST}"
fi

docker rm -f dm-gazebo-rviz || true
docker run -d \
  --name dm-gazebo-rviz \
  --restart unless-stopped \
  -p 6080:80 \
  -e RESOLUTION=1280x800 \
  "$SIM_IMAGE"

cat >/var/tmp/dm-worker-health.json <<EOF
{
  "status": "running",
  "worker_kind": "$WORKER_KIND",
  "artifact_bucket": "$BUCKET",
  "ttl_minutes": "$TTL_MINUTES",
  "viewer_port": 6080,
  "container": "dm-gazebo-rviz",
  "sim_image": "$SIM_IMAGE"
}
EOF
