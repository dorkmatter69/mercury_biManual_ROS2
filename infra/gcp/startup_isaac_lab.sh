#!/usr/bin/env bash
set -euxo pipefail

apt-get update
DEBIAN_FRONTEND=noninteractive apt-get install -y docker.io curl jq
systemctl enable --now docker

WORKER_KIND="$(curl -fsS -H 'Metadata-Flavor: Google' 'http://metadata.google.internal/computeMetadata/v1/instance/attributes/worker-kind' || echo isaac_lab)"
BUCKET="$(curl -fsS -H 'Metadata-Flavor: Google' 'http://metadata.google.internal/computeMetadata/v1/instance/attributes/artifact-bucket' || echo dm-dev-physical-ai-artifacts)"
TTL_MINUTES="$(curl -fsS -H 'Metadata-Flavor: Google' 'http://metadata.google.internal/computeMetadata/v1/instance/attributes/ttl-minutes' || echo 30)"

if [[ "$TTL_MINUTES" =~ ^[0-9]+$ && "$TTL_MINUTES" -gt 0 ]]; then
  shutdown -h +"$TTL_MINUTES" "Stopping temporary Mercury L4 worker" || true
fi

docker rm -f dm-isaac-health || true
docker run -d \
  --name dm-isaac-health \
  --restart unless-stopped \
  -p 6080:80 \
  nginx:alpine

docker rm -f dm-cuda-smoke || true
docker run --gpus all --name dm-cuda-smoke nvidia/cuda:12.4.1-base-ubuntu22.04 nvidia-smi || true

cat >/var/tmp/dm-worker-health.json <<EOF
{
  "status": "running",
  "worker_kind": "$WORKER_KIND",
  "artifact_bucket": "$BUCKET",
  "ttl_minutes": "$TTL_MINUTES",
  "viewer_port": 6080,
  "container": "dm-isaac-health",
  "gpu_smoke_container": "dm-cuda-smoke",
  "note": "Isaac Lab container wiring is staged here; replace nginx with the NVIDIA Isaac Lab image on GPU hosts."
}
EOF
