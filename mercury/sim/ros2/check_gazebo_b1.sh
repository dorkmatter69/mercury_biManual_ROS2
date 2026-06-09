#!/usr/bin/env bash
set -euo pipefail

WORLD="${MERCURY_GAZEBO_WORLD:-/workspace/gazebo/worlds/mercury_pick_place.sdf}"
MODEL="${MERCURY_GAZEBO_B1_MODEL:-/workspace/gazebo/models/mercury_b1_static/model.sdf}"

if [[ ! -f "$WORLD" ]]; then
  echo "Missing Gazebo world: $WORLD" >&2
  exit 2
fi

if [[ ! -f "$MODEL" ]]; then
  echo "Missing Mercury B1 Gazebo model: $MODEL" >&2
  exit 2
fi

python3 - "$WORLD" "$MODEL" <<'PY'
import sys
import xml.etree.ElementTree as ET

world_path, model_path = sys.argv[1], sys.argv[2]
world = ET.parse(world_path).getroot()
model = ET.parse(model_path).getroot()

include_names = [
    item.findtext("name")
    for item in world.findall(".//include")
]
world_models = [
    item.attrib.get("name")
    for item in world.findall(".//model")
]
model_names = [
    item.attrib.get("name")
    for item in model.findall(".//model")
]

required = {"work_table", "red_cube", "blue_cylinder", "green_box", "yellow_handle"}
missing_world = sorted(required - set(world_models))

if "mercury_b1" not in include_names:
    raise SystemExit("mercury_b1 include is missing from the Gazebo world")
if "mercury_b1_static" not in model_names:
    raise SystemExit("mercury_b1_static model name is missing from model.sdf")
if missing_world:
    raise SystemExit(f"Gazebo world is missing tabletop models: {missing_world}")

print(
    {
        "status": "accepted",
        "world": world_path,
        "model": model_path,
        "includes": include_names,
        "models": sorted(world_models),
    }
)
PY

if command -v ign >/dev/null 2>&1; then
  ign service -l 2>/dev/null | grep -q "/world/mercury_pick_place" && {
    echo "Gazebo server appears to be running for mercury_pick_place."
  } || true
fi
