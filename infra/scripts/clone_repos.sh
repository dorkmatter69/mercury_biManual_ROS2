#!/usr/bin/env bash
set -euo pipefail
mkdir -p repos
cd repos
clone_or_pull() {
  local url=$1
  local dir=$2
  if [ -d "$dir/.git" ]; then
    echo "Updating $dir"
    git -C "$dir" pull --ff-only || true
  else
    echo "Cloning $url"
    git clone "$url" "$dir"
  fi
}
clone_or_pull https://github.com/rerun-io/rerun rerun
clone_or_pull https://github.com/huggingface/lerobot lerobot
clone_or_pull https://github.com/intrinsic-dev/aic intrinsic-aic
clone_or_pull https://github.com/dusty-nv/jetson-containers jetson-containers
clone_or_pull https://github.com/tylerlum/simtoolreal simtoolreal
