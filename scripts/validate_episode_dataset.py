#!/usr/bin/env python3
import argparse
import json
from pathlib import Path


REQUIRED_FILES = [
    "metadata.json",
    "commands.jsonl",
    "events.jsonl",
    "training_samples.jsonl",
    "dataset_schema.json",
    "labels.json",
    "metrics.json",
    "recording.mcap",
    "recording.rrd",
    "manifest.json",
]

REQUIRED_SAMPLE_KEYS = {"schema_version", "t", "observation", "action", "labels"}
REQUIRED_OBSERVATION_KEYS = {"camera", "tcp_pose", "joint_state", "selected_object", "gripper_state", "target_goal"}
REQUIRED_ACTION_KEYS = {"source", "key", "delta_pose", "gripper_toggle"}


def load_json(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def load_jsonl(path: Path) -> list[dict]:
    with path.open("r", encoding="utf-8") as f:
        return [json.loads(line) for line in f.read().splitlines() if line.strip()]


def validate_run(run_dir: Path) -> dict:
    missing = [name for name in REQUIRED_FILES if not (run_dir / name).exists()]
    if missing:
        raise SystemExit(f"Missing required episode files: {', '.join(missing)}")

    metadata = load_json(run_dir / "metadata.json")
    metrics = load_json(run_dir / "metrics.json")
    labels = load_json(run_dir / "labels.json")
    samples = load_jsonl(run_dir / "training_samples.jsonl")

    if metadata.get("schema_version") != "sim_episode_v1":
        raise SystemExit("metadata.json must declare schema_version=sim_episode_v1")
    if labels.get("schema_version") != "sim_episode_v1":
        raise SystemExit("labels.json must declare schema_version=sim_episode_v1")
    if not samples:
        raise SystemExit("training_samples.jsonl must contain at least one sample")

    for index, sample in enumerate(samples):
        missing_sample_keys = REQUIRED_SAMPLE_KEYS - sample.keys()
        if missing_sample_keys:
            raise SystemExit(f"Sample {index} missing keys: {sorted(missing_sample_keys)}")
        missing_obs = REQUIRED_OBSERVATION_KEYS - sample["observation"].keys()
        if missing_obs:
            raise SystemExit(f"Sample {index} observation missing keys: {sorted(missing_obs)}")
        missing_action = REQUIRED_ACTION_KEYS - sample["action"].keys()
        if missing_action:
            raise SystemExit(f"Sample {index} action missing keys: {sorted(missing_action)}")

    return {
        "status": "valid",
        "run_dir": str(run_dir),
        "schema_version": metadata["schema_version"],
        "sample_count": len(samples),
        "command_count": metrics.get("command_count"),
        "success": metrics.get("success"),
        "selected_object_id": metrics.get("selected_object_id") or labels.get("selected_object_id"),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Validate a dorkmatters playground episode dataset.")
    parser.add_argument("run_dir", type=Path)
    args = parser.parse_args()
    print(json.dumps(validate_run(args.run_dir), indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
