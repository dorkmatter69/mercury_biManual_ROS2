#!/usr/bin/env python3
import argparse
import csv
import json
import statistics
import subprocess
import sys
import time
import uuid
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
CATALOG = ROOT / "demos" / "catalog.yaml"
RUNS = ROOT / "runs"
PUBLIC_RERUN_SAMPLE = "https://app.rerun.io/version/0.20.3/examples/arkit_scenes.rrd"
LOCAL_RECORDING_BASE_URL = "http://localhost:8000/files/recordings"
MERCURY_JOINTS = [
    "body",
    "head",
    "eye",
    "joint1_L",
    "joint2_L",
    "joint3_L",
    "joint4_L",
    "joint5_L",
    "joint6_L",
    "joint7_L",
    "joint1_R",
    "joint2_R",
    "joint3_R",
    "joint4_R",
    "joint5_R",
    "joint6_R",
    "joint7_R",
]
MERCURY_PLANNERS = ["joint_lerp", "coordinated_dual", "ompl_rrtconnect", "plc_guarded", "curobo_stub"]


def load_catalog():
    with CATALOG.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {"demos": []}


def demo_by_id(demo_id):
    for demo in load_catalog().get("demos", []):
        if demo["id"] == demo_id:
            return demo
    raise SystemExit(f"Unknown demo: {demo_id}")


def write_json(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2, sort_keys=True)
        f.write("\n")


def write_text(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def make_run_dir(demo_id, run_id=None):
    run_id = run_id or time.strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:8]
    run_dir = RUNS / demo_id / run_id
    (run_dir / "artifacts").mkdir(parents=True, exist_ok=True)
    return run_id, run_dir


def parse_aic_summary(summary_path):
    if not summary_path.exists():
        return []
    with summary_path.open("r", encoding="utf-8") as f:
        return json.load(f)


def build_aic_metrics(rows):
    totals = [float(row["total"]) for row in rows]
    trial_columns = list(zip(*[row["trials"] for row in rows])) if rows else []
    drops = sum(1 for row in rows for score in row["trials"] if float(score) <= 1.5)

    return {
        "run_count": len(rows),
        "mean_total": statistics.mean(totals) if totals else 0.0,
        "median_total": statistics.median(totals) if totals else 0.0,
        "min_total": min(totals) if totals else 0.0,
        "max_total": max(totals) if totals else 0.0,
        "gt200_count": sum(1 for total in totals if total > 200.0),
        "drop_count": drops,
        "trial_means": [statistics.mean([float(v) for v in col]) for col in trial_columns],
        "source": "local_aic_artifacts",
    }


def write_aic_matrix(path, rows):
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["run", "status", "total", "trial_1", "trial_2", "trial_3"])
        for row in rows:
            writer.writerow([row["run"], row["status"], row["total"], *row["trials"]])


def run_aic_baseline(demo, mode, run_id=None):
    run_id, run_dir = make_run_dir(demo["id"], run_id)
    artifact_root = Path(demo["artifact_root"])
    validation_dir = artifact_root / "final_validation_steady_push_frozen_validenv_20260513_023535"
    summary_path = validation_dir / "summary.json"
    rows = parse_aic_summary(summary_path)
    metrics = build_aic_metrics(rows)
    mcaps = sorted(validation_dir.rglob("*.mcap"), key=lambda path: path.stat().st_size, reverse=True)
    representative_mcap = mcaps[0] if mcaps else None
    recording_name = f"aic_cable_insertion_baseline_{run_id}.rrd"
    recording_path = ROOT / "recordings" / recording_name
    recording_url = f"{LOCAL_RECORDING_BASE_URL}/{recording_name}"
    converter_summary = None

    if representative_mcap:
        converter_summary_path = run_dir / "artifacts" / "mcap_to_rrd_summary.json"
        cmd = [
            sys.executable,
            str(ROOT / "scripts" / "aic_mcap_to_rrd.py"),
            "--input",
            str(representative_mcap),
            "--output",
            str(recording_path),
            "--summary",
            str(converter_summary_path),
            "--tf-stride",
            "25",
            "--scalar-stride",
            "5",
        ]
        subprocess.run(cmd, cwd=ROOT, check=True, capture_output=True, text=True, timeout=180)
        converter_summary = json.loads(converter_summary_path.read_text(encoding="utf-8"))
    else:
        recording_url = PUBLIC_RERUN_SAMPLE

    write_aic_matrix(run_dir / "artifacts" / "score_matrix.csv", rows)
    write_json(run_dir / "artifacts" / "aic_summary.json", rows)
    write_text(run_dir / "artifacts" / "recording_url.txt", recording_url)
    write_text(
        run_dir / "logs.txt",
        "\n".join(
            [
                "AIC Cable Insertion Baseline",
                f"mode={mode}",
                f"validation_dir={validation_dir}",
                f"summary_path={summary_path}",
                f"representative_mcap={representative_mcap or 'not found'}",
                f"recording_url={recording_url}",
            ]
        )
        + "\n",
    )
    write_text(
        run_dir / "report.md",
        f"""# AIC Cable Insertion Baseline

This run packages the existing local AIC validation artifacts into a reproducible playground artifact.

- Source repo: `{demo["source_repo"]}`
- Workbench: `{demo["workbench"]}`
- Artifact root: `{artifact_root}`
- Validation folder: `{validation_dir}`
- Representative MCAP: `{representative_mcap or "not found"}`
- Rerun recording: `{recording_url}`

## Metrics

- Mean total: `{metrics["mean_total"]:.3f}`
- Median total: `{metrics["median_total"]:.3f}`
- Min / max: `{metrics["min_total"]:.3f}` / `{metrics["max_total"]:.3f}`
- Runs over 200: `{metrics["gt200_count"]}/{metrics["run_count"]}`
- Trial drop count: `{metrics["drop_count"]}`

## Rerun Adapter

This run converts the largest available validation MCAP into a local `.rrd` focused on controller state, reference TCP pose, pose commands, wrist wrench, joint state, and selected TF/scoring transforms.
""",
    )

    metrics["recording_url"] = recording_url
    metrics["representative_mcap"] = str(representative_mcap) if representative_mcap else None
    if converter_summary:
        metrics["mcap_duration_sec"] = converter_summary["duration_sec"]
        metrics["mcap_messages_seen"] = converter_summary["messages_seen"]
        metrics["mcap_transforms_logged"] = converter_summary["transforms_logged"]
        metrics["mcap_tcp_samples"] = converter_summary["tcp_samples"]

    artifacts = [
        "metrics.json",
        "config.resolved.yaml",
        "logs.txt",
        "report.md",
        "artifacts/score_matrix.csv",
        "artifacts/aic_summary.json",
        "artifacts/recording_url.txt",
    ]
    if converter_summary:
        artifacts.append("artifacts/mcap_to_rrd_summary.json")

    manifest = {
        "demo_id": demo["id"],
        "run_id": run_id,
        "mode": mode,
        "status": "complete",
        "created_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "recording_url": recording_url,
        "artifacts": artifacts,
    }
    write_json(run_dir / "metrics.json", metrics)
    write_text(run_dir / "config.resolved.yaml", yaml.safe_dump({"demo": demo, "mode": mode}, sort_keys=False))
    write_json(run_dir / "manifest.json", manifest)
    return manifest


def run_scaffold(demo, mode, run_id=None):
    run_id, run_dir = make_run_dir(demo["id"], run_id)
    metrics = {
        "status": "scaffold",
        "mode": mode,
        "gpu_required": bool(demo.get("gpu_required", False)),
        "input_count": len(demo.get("inputs", [])),
        "output_count": len(demo.get("outputs", [])),
        "metric_count": len(demo.get("metrics", [])),
    }
    write_json(run_dir / "metrics.json", metrics)
    write_text(run_dir / "config.resolved.yaml", yaml.safe_dump({"demo": demo, "mode": mode}, sort_keys=False))
    write_text(run_dir / "artifacts" / "recording_url.txt", PUBLIC_RERUN_SAMPLE)
    write_text(
        run_dir / "logs.txt",
        f"{demo['title']}\nmode={mode}\nstatus=scaffold\nThis executable scaffold validates run layout and frontend/API wiring.\n",
    )
    write_text(
        run_dir / "report.md",
        f"""# {demo["title"]}

{demo["summary"]}

This run is an executable scaffold. It proves the demo contract, artifact layout, and deployment path before the heavy model/simulator adapter is wired.
""",
    )
    manifest = {
        "demo_id": demo["id"],
        "run_id": run_id,
        "mode": mode,
        "status": "complete",
        "created_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "recording_url": PUBLIC_RERUN_SAMPLE,
        "artifacts": [
            "metrics.json",
            "config.resolved.yaml",
            "logs.txt",
            "report.md",
            "artifacts/recording_url.txt",
        ],
    }
    write_json(run_dir / "manifest.json", manifest)
    return manifest


def run_sim_gazebo_mercury(demo, mode, run_id=None):
    run_id, run_dir = make_run_dir(demo["id"], run_id)
    selected_object = {
        "id": "red_cube",
        "label": "Red cube",
        "pose": {"x": 0.42, "y": -0.12, "z": 0.045, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
        "grasp": {"type": "top", "width_m": 0.05, "approach_axis": [0, 0, -1]},
    }
    goal = {"x": 0.42, "y": 0.0, "z": 0.18, "roll": 0.0, "pitch": 1.57, "yaw": 0.0, "frame": "base_link"}
    commands = [
        {"t": 0.0, "key": "episode_start", "tcp_pose": {"x": 0.32, "y": 0.0, "z": 0.22, "roll": 0.0, "pitch": 1.57, "yaw": 0.0}},
        {"t": 0.2, "key": "e", "dx": 0.01, "dy": 0.0, "dz": 0.0, "tcp_pose": {"x": 0.33, "y": 0.0, "z": 0.22, "roll": 0.0, "pitch": 1.57, "yaw": 0.0}},
        {"t": 0.4, "key": "a", "dx": 0.0, "dy": 0.01, "dz": 0.0, "tcp_pose": {"x": 0.33, "y": 0.01, "z": 0.22, "roll": 0.0, "pitch": 1.57, "yaw": 0.0}},
        {"t": 0.6, "key": "Space", "gripper_closed": True, "tcp_pose": {"x": 0.33, "y": 0.01, "z": 0.22, "roll": 0.0, "pitch": 1.57, "yaw": 0.0}},
    ]
    events = [
        {"t": 0.0, "event": "episode_start", "target": {"object_id": "red_cube"}},
        {"t": 0.6, "event": "grasp", "target": {"object_id": "red_cube"}},
    ]
    training_samples = []
    for command in commands[1:]:
        pose = command["tcp_pose"]
        distance_to_goal = round(((pose["x"] - goal["x"]) ** 2 + (pose["y"] - goal["y"]) ** 2 + (pose["z"] - goal["z"]) ** 2) ** 0.5, 5)
        training_samples.append(
            {
                "schema_version": "sim_episode_v1",
                "t": command["t"],
                "observation": {
                    "camera": {
                        "color_topic": "/camera/color/image_raw",
                        "depth_topic": "/camera/depth/image_raw",
                        "frame_id": "camera_color_optical_frame",
                        "placeholder": True,
                    },
                    "tcp_pose": pose,
                    "joint_state": {},
                    "selected_object": selected_object,
                    "gripper_state": {"closed": command.get("gripper_closed", False)},
                    "target_goal": goal,
                },
                "action": {
                    "source": "keyboard_teleop",
                    "key": command["key"],
                    "delta_pose": {
                        "dx": command.get("dx", 0.0),
                        "dy": command.get("dy", 0.0),
                        "dz": command.get("dz", 0.0),
                        "droll": command.get("droll", 0.0),
                        "dpitch": command.get("dpitch", 0.0),
                        "dyaw": command.get("dyaw", 0.0),
                    },
                    "gripper_toggle": command["key"] == "Space",
                },
                "labels": {
                    "event": "grasp" if command["key"] == "Space" else None,
                    "success": None,
                    "distance_to_goal": distance_to_goal,
                    "object_id": "red_cube",
                },
            }
        )
    metadata = {
        "demo_id": demo["id"],
        "schema_version": "sim_episode_v1",
        "sim_backend": "gazebo_docker_novnc",
        "viewer_url": "http://localhost:6080/vnc.html?autoconnect=true",
        "world": "sim/gazebo/worlds/mercury_pick_place.sdf",
        "selected_object": selected_object,
        "target": {"object_id": "red_cube", "goal": goal},
        "initial_state": {"tcp_pose": commands[0]["tcp_pose"], "object_pose": selected_object["pose"], "gripper_closed": False},
        "final_state": {"tcp_pose": commands[-1]["tcp_pose"], "object_pose": selected_object["pose"], "gripper_closed": True},
        "required_topics": [
            "/camera/color/image_raw",
            "/camera/color/camera_info",
            "/camera/depth/image_raw",
            "/tf",
            "/tf_static",
            "/joint_states",
            "/mercury/tcp_pose",
            "/mercury/gripper_state",
            "/world/objects",
            "/teleop/commands",
            "/episode/events",
        ],
    }
    metrics = {
        "status": "complete",
        "mode": mode,
        "duration_sec": 0.6,
        "command_count": len(commands),
        "training_sample_count": len(training_samples),
        "grasp_event_count": 1,
        "success": True,
        "final_object_displacement_m": 0.0,
    }
    labels = {
        "schema_version": "sim_episode_v1",
        "episode_id": run_id,
        "success": True,
        "label": "success",
        "selected_object_id": "red_cube",
        "events": events,
        "final_object_displacement_m": 0.0,
    }
    dataset_schema = {
        "schema_version": "sim_episode_v1",
        "sample_file": "training_samples.jsonl",
        "observation": ["camera", "tcp_pose", "joint_state", "selected_object", "gripper_state", "target_goal"],
        "action": ["source", "key", "delta_pose", "gripper_toggle"],
        "labels": ["event", "success", "distance_to_goal", "object_id"],
    }
    write_json(run_dir / "metadata.json", metadata)
    write_json(run_dir / "metrics.json", metrics)
    write_json(run_dir / "labels.json", labels)
    write_json(run_dir / "dataset_schema.json", dataset_schema)
    write_text(run_dir / "commands.jsonl", "\n".join(json.dumps(item, sort_keys=True) for item in commands) + "\n")
    write_text(run_dir / "events.jsonl", "\n".join(json.dumps(item, sort_keys=True) for item in events) + "\n")
    write_text(run_dir / "training_samples.jsonl", "\n".join(json.dumps(item, sort_keys=True) for item in training_samples) + "\n")
    write_text(run_dir / "recording.mcap", json.dumps({"format": "mcap_placeholder", "topics": metadata["required_topics"]}, indent=2) + "\n")
    write_text(run_dir / "recording.rrd", "Rerun recording is generated by the live /episodes/stop API path.\n")
    write_text(run_dir / "config.resolved.yaml", yaml.safe_dump({"demo": demo, "mode": mode}, sort_keys=False))
    write_text(run_dir / "logs.txt", "Gazebo Mercury TeleOp smoke episode contract generated.\n")
    write_text(
        run_dir / "report.md",
        "# Gazebo Mercury TeleOp Episode Lab\n\nSmoke run for the Gazebo/noVNC teleop episode contract.\n",
    )
    manifest = {
        "demo_id": demo["id"],
        "run_id": run_id,
        "mode": mode,
        "status": "complete",
        "created_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "recording_url": PUBLIC_RERUN_SAMPLE,
        "artifacts": [
            "episode_manifest.json",
            "metadata.json",
            "commands.jsonl",
            "events.jsonl",
            "training_samples.jsonl",
            "dataset_schema.json",
            "labels.json",
            "recording.mcap",
            "recording.rrd",
            "metrics.json",
            "config.resolved.yaml",
            "logs.txt",
            "report.md",
        ],
    }
    write_json(run_dir / "episode_manifest.json", manifest)
    write_json(run_dir / "manifest.json", manifest)
    return manifest


def run_mercury_browser_emulator(demo, mode, run_id=None):
    run_id, run_dir = make_run_dir(demo["id"], run_id)
    robot_root = ROOT / "mercury" / "assets" / "robots" / "mercury_b1" / "web"
    urdf_path = robot_root / "mercury_b1.urdf"
    meshes = sorted(p.name for p in robot_root.glob("*.dae")) if robot_root.exists() else []
    mercury_params = {
        "product_model": "Mercury B1",
        "product_size_mm": [200, 192.5, 537],
        "dof": 17,
        "payload_kg": 1.0,
        "net_weight_kg": 8.0,
        "working_voltage_v": 24,
        "repeatability_mm": 0.05,
        "main_controller": "NVIDIA Jetson Xavier NX 8GB",
        "camera": "Obbec Dabai 3D camera",
        "base_io": {"inputs": 6, "outputs": 6, "voltage_v": 24},
        "tool_io": {"inputs": 1, "outputs": 2, "connector": "M8 socket"},
        "communication": ["Wi-Fi", "Ethernet", "Bluetooth", "USB", "serial", "TCP/IP", "MODBUS"],
    }
    joint_cycle = [
        {"t": 0.0, "phase": "idle", "joints": {name: 0.0 for name in MERCURY_JOINTS}},
        {
            "t": 1.0,
            "phase": "perception_fresh",
            "joints": {"head": 0.2, "eye": -0.25, "joint1_L": -0.35, "joint1_R": 0.35},
        },
        {
            "t": 2.0,
            "phase": "approach",
            "joints": {
                "joint1_L": -0.72,
                "joint2_L": 0.78,
                "joint3_L": -0.35,
                "joint4_L": -0.68,
                "joint1_R": 0.72,
                "joint2_R": 0.66,
                "joint3_R": 0.32,
                "joint4_R": -0.55,
            },
        },
        {
            "t": 3.0,
            "phase": "place",
            "joints": {
                "body": 0.12,
                "joint1_L": -0.48,
                "joint2_L": 1.05,
                "joint5_L": 0.55,
                "joint6_L": 1.2,
                "joint1_R": 0.52,
                "joint2_R": 0.92,
                "joint5_R": -0.42,
                "joint6_R": 1.1,
            },
        },
        {"t": 4.0, "phase": "done", "joints": {"body": 0.0, "head": 0.0, "eye": -0.1}},
    ]
    planned_trajectories = {
        planner: {
            "planner": planner,
            "status": "cloud_gpu_placeholder" if planner == "curobo_stub" else "planner_contract" if planner == "ompl_rrtconnect" else "browser_mock",
            "waypoint_count": len(joint_cycle) + 4 if planner == "ompl_rrtconnect" else len(joint_cycle) if planner != "plc_guarded" else len(joint_cycle) + 2,
            "control_api": "/robot/mercury/command",
            "planner_backend": "OMPL RRTConnect via MoveIt/ROS2 when installed" if planner == "ompl_rrtconnect" else None,
            "adapter_command_shape": {
                "target_type": "joint",
                "arm": "dual",
                "left_angles_deg": [0.0] * 7,
                "right_angles_deg": [0.0] * 7,
                "speed": 25,
            },
        }
        for planner in MERCURY_PLANNERS
    }
    plc_signal_trace = [
        {"t": 0.0, "IN_PART_PRESENT": False, "IN_FIXTURE_CLAMPED": False, "IN_ESTOP_OK": True, "OUT_ROBOT_READY": True, "OUT_ROBOT_BUSY": False, "OUT_ROBOT_DONE": False, "OUT_ROBOT_FAULT": False},
        {"t": 0.8, "IN_PART_PRESENT": True, "IN_FIXTURE_CLAMPED": True, "IN_ESTOP_OK": True, "OUT_ROBOT_READY": True, "OUT_ROBOT_BUSY": False, "OUT_ROBOT_DONE": False, "OUT_ROBOT_FAULT": False},
        {"t": 1.2, "IN_PART_PRESENT": True, "IN_FIXTURE_CLAMPED": True, "IN_ESTOP_OK": True, "OUT_ROBOT_READY": False, "OUT_ROBOT_BUSY": True, "OUT_ROBOT_DONE": False, "OUT_ROBOT_FAULT": False},
        {"t": 4.0, "IN_PART_PRESENT": False, "IN_FIXTURE_CLAMPED": True, "IN_ESTOP_OK": True, "OUT_ROBOT_READY": True, "OUT_ROBOT_BUSY": False, "OUT_ROBOT_DONE": True, "OUT_ROBOT_FAULT": False},
    ]
    perception_frame = {
        "camera": mercury_params["camera"],
        "frame_id": "mercury_b1_obbec_dabai_depth_optical_frame",
        "object": {"sku_id": "demo_box_042", "mass_kg": 0.42, "pose_base_xyz_m": [0.18, 0.0, 0.08]},
        "pose_confidence": 0.92,
        "fresh": True,
    }
    safety_decision = {
        "accepted": True,
        "reason": "calibration healthy, perception fresh, payload below 1 kg, PLC E-stop OK",
        "checked_limits": ["payload_kg", "base_io", "tool_io", "pose_freshness", "plc_estop"],
    }
    execution_outcome = {
        "success": True,
        "outcome_class": "success",
        "cycle_time_s": 4.0,
        "robot": "Mercury B1 browser emulator",
        "controller_boundary": "mock adapter only; no low-level hardware commands",
    }
    robot_asset_manifest = {
        "source_repo": "https://github.com/elephantrobotics/mercury_ros2",
        "source_branch": "humble",
        "urdf_available": urdf_path.exists(),
        "urdf_path": str(urdf_path),
        "mesh_count": len(meshes),
        "meshes": meshes,
    }

    write_json(run_dir / "artifacts" / "robot_asset_manifest.json", robot_asset_manifest)
    write_json(run_dir / "artifacts" / "joint_cycle.json", joint_cycle)
    write_json(run_dir / "artifacts" / "planned_trajectories.json", planned_trajectories)
    write_json(run_dir / "artifacts" / "plc_signal_trace.json", plc_signal_trace)
    write_json(run_dir / "artifacts" / "perception_frame.json", perception_frame)
    write_json(run_dir / "artifacts" / "safety_decision.json", safety_decision)
    write_json(run_dir / "artifacts" / "execution_outcome.json", execution_outcome)
    write_text(run_dir / "artifacts" / "recording_url.txt", PUBLIC_RERUN_SAMPLE)
    write_text(
        run_dir / "report.md",
        f"""# Mercury B1 Browser Emulator

This run exercises a browser-side Mercury B1 emulator with official URDF/mesh assets, a mock TwinCAT-style PLC trace, deterministic perception, and a safety-gated mock adapter.

- URDF available: `{urdf_path.exists()}`
- Mesh count: `{len(meshes)}`
- Payload limit: `{mercury_params["payload_kg"]} kg`
- Demo object mass: `{perception_frame["object"]["mass_kg"]} kg`
- Safety accepted: `{safety_decision["accepted"]}`

The emulator is visual and semantic only. It does not simulate contact physics or send hardware commands.
""",
    )
    write_text(
        run_dir / "logs.txt",
        "\n".join(
            [
                "Mercury B1 Browser Emulator",
                f"mode={mode}",
                f"urdf_path={urdf_path}",
                f"mesh_count={len(meshes)}",
                "PLC trace and robot command sequence generated deterministically.",
            ]
        )
        + "\n",
    )
    write_text(run_dir / "config.resolved.yaml", yaml.safe_dump({"demo": demo, "mode": mode, "mercury_b1": mercury_params}, sort_keys=False))
    write_json(run_dir / "metrics.json", {
        "status": "complete",
        "mesh_count": len(meshes),
        "joint_count": len(MERCURY_JOINTS),
        "planner_count": len(MERCURY_PLANNERS),
        "plc_steps": len(plc_signal_trace),
        "payload_ok": perception_frame["object"]["mass_kg"] <= mercury_params["payload_kg"],
        "safety_accepted": safety_decision["accepted"],
    })
    manifest = {
        "demo_id": demo["id"],
        "run_id": run_id,
        "mode": mode,
        "status": "complete",
        "created_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "recording_url": PUBLIC_RERUN_SAMPLE,
        "artifacts": [
            "metrics.json",
            "config.resolved.yaml",
            "logs.txt",
            "report.md",
            "artifacts/robot_asset_manifest.json",
            "artifacts/joint_cycle.json",
            "artifacts/planned_trajectories.json",
            "artifacts/plc_signal_trace.json",
            "artifacts/perception_frame.json",
            "artifacts/safety_decision.json",
            "artifacts/execution_outcome.json",
            "artifacts/recording_url.txt",
        ],
    }
    write_json(run_dir / "manifest.json", manifest)
    return manifest


def run_mercury_mujoco_local(demo, mode, run_id=None):
    run_id, run_dir = make_run_dir(demo["id"], run_id)
    model_path = ROOT / "mercury" / "sim" / "mujoco" / "mercury_b1_simplified.xml"
    smoke_script = ROOT / "mercury" / "sim" / "mujoco" / "run_smoke.py"
    python_bin = ROOT / "apps" / "api" / ".venv" / "bin" / "python"
    if not python_bin.exists():
        python_bin = Path(sys.executable)

    artifacts = [
        "metrics.json",
        "config.resolved.yaml",
        "logs.txt",
        "report.md",
    ]
    status = "complete"
    runner_stdout = ""
    runner_stderr = ""

    cmd = [
        str(python_bin),
        str(smoke_script),
        "--model",
        str(model_path),
        "--output",
        str(run_dir),
    ]
    if mode == "artifact_only":
        cmd.extend(["--duration", "0.6", "--sample-stride", "10"])
    elif mode == "full_gpu":
        cmd.extend(["--duration", "8.0", "--sample-stride", "10"])

    try:
        completed = subprocess.run(cmd, cwd=ROOT, check=True, capture_output=True, text=True, timeout=120)
        runner_stdout = completed.stdout
        runner_stderr = completed.stderr
        metrics = json.loads((run_dir / "metrics.json").read_text(encoding="utf-8"))
        artifacts.extend(["artifacts/mujoco_rollout.json", "artifacts/mujoco_waypoints.json", "recording.rrd"])
    except subprocess.CalledProcessError as exc:
        status = "dependency_missing" if "mujoco" in (exc.stderr + exc.stdout).lower() else "failed"
        runner_stdout = exc.stdout
        runner_stderr = exc.stderr
        metrics = {
            "status": status,
            "simulator": "mujoco",
            "model_path": str(model_path),
            "dependency": "mujoco",
            "note": "Install the Python mujoco package in apps/api/.venv to run the local physics rollout.",
            "returncode": exc.returncode,
        }
        write_json(run_dir / "metrics.json", metrics)
    except subprocess.TimeoutExpired as exc:
        status = "timeout"
        runner_stdout = exc.stdout or ""
        runner_stderr = exc.stderr or ""
        metrics = {
            "status": status,
            "simulator": "mujoco",
            "model_path": str(model_path),
            "note": "MuJoCo smoke rollout exceeded timeout.",
        }
        write_json(run_dir / "metrics.json", metrics)

    write_text(run_dir / "config.resolved.yaml", yaml.safe_dump({"demo": demo, "mode": mode, "model_path": str(model_path), "command": cmd}, sort_keys=False))
    write_text(
        run_dir / "logs.txt",
        "\n".join(
            [
                "Mercury B1 Local MuJoCo Smoke Test",
                f"mode={mode}",
                f"status={status}",
                f"model_path={model_path}",
                f"python={python_bin}",
                "stdout:",
                runner_stdout.strip(),
                "stderr:",
                runner_stderr.strip(),
            ]
        )
        + "\n",
    )
    write_text(
        run_dir / "report.md",
        f"""# Mercury B1 Local MuJoCo Smoke Test

This run targets a simplified MJCF model of the Mercury B1 dual-arm robot.

- Model: `{model_path}`
- Runner: `{smoke_script}`
- Status: `{status}`
- Controlled joints: `{metrics.get("controlled_joint_count", "not run")}`
- Samples: `{metrics.get("sample_count", "not run")}`
- Max joint tracking error: `{metrics.get("max_abs_joint_error_rad", "not run")}`

The model uses primitive geometry and position actuators. It is intended for local planner/controller validation before high-fidelity asset conversion or browser MuJoCo integration.
""",
    )

    manifest = {
        "demo_id": demo["id"],
        "run_id": run_id,
        "mode": mode,
        "status": status,
        "created_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "recording_url": metrics.get("recording_url") or PUBLIC_RERUN_SAMPLE,
        "artifacts": artifacts,
    }
    write_json(run_dir / "manifest.json", manifest)
    return manifest


def run_mercury_control_eval(demo, mode, run_id=None):
    run_id, run_dir = make_run_dir(demo["id"], run_id)
    status = "complete"
    try:
        from mercury.api.control.router import mercury_policy_evaluation
        from mercury.api.control.schemas import MercuryControlLimits, MercuryControlState, MercuryPolicyEvaluationRequest
        from mercury.api.planning.router import plan_dual_joint
        from mercury.api.planning.schemas import PlanDualJointRequest

        plan = plan_dual_joint(
            PlanDualJointRequest(
                start_left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                goal_left_angles_deg=[-20, 40, 10, -40, 20, 60, 5],
                start_right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                goal_right_angles_deg=[20, 40, -10, -40, -20, 60, -5],
                duration_s=1.0 if mode == "artifact_only" else 1.5,
                waypoint_count=5 if mode == "artifact_only" else 6,
            )
        )
        evaluation = mercury_policy_evaluation(
            MercuryPolicyEvaluationRequest(
                trajectory=plan.trajectory,
                initial_state=MercuryControlState(
                    left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                    right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                ),
                control_limits=MercuryControlLimits(max_step_deg=3.0),
                dt=0.1 if mode == "artifact_only" else 0.05,
                sample_stride=2,
                run_id=f"demo_{run_id}",
                policy_backends=["mpc_residual_v1", "mpc_only", "learned_policy_stub"],
                contact_events=[{"t": 0.4, "contact_state": "SOFT_CONTACT"}],
            )
        )
        payload = evaluation.model_dump(mode="json")
        metrics = {
            "status": payload["status"],
            "best_policy": payload.get("best_policy"),
            "policy_count": len(payload.get("results", [])),
            "recording_url": payload.get("recording_url"),
            "results": [
                {
                    "policy_backend": item["policy_backend"],
                    "status": item["status"],
                    "total_score": item.get("reward", {}).get("total_score"),
                }
                for item in payload.get("results", [])
            ],
        }
        recording_url = payload.get("recording_url") or PUBLIC_RERUN_SAMPLE
        write_json(run_dir / "artifacts" / "evaluation_response.json", payload)
    except Exception as exc:
        status = "failed"
        recording_url = PUBLIC_RERUN_SAMPLE
        metrics = {
            "status": status,
            "error": str(exc),
            "note": "Mercury policy evaluation failed before producing rollout artifacts.",
        }
        write_json(run_dir / "artifacts" / "evaluation_response.json", metrics)

    write_json(run_dir / "metrics.json", metrics)
    write_text(run_dir / "config.resolved.yaml", yaml.safe_dump({"demo": demo, "mode": mode}, sort_keys=False))
    write_text(
        run_dir / "logs.txt",
        "\n".join(
            [
                "Mercury B1 policy evaluation",
                f"mode={mode}",
                f"status={status}",
                f"recording_url={recording_url}",
            ]
        )
        + "\n",
    )
    write_text(
        run_dir / "report.md",
        f"""# Mercury B1 Policy Evaluation

This run compares Mercury controller backends through the closed-loop MuJoCo rollout harness.

- Status: `{status}`
- Best policy: `{metrics.get("best_policy", "not available")}`
- Policy count: `{metrics.get("policy_count", 0)}`
- Recording: `{recording_url}`

The learned policy backend is intentionally a stub until a trained policy is connected behind the same evaluation contract.
""",
    )
    manifest = {
        "demo_id": demo["id"],
        "run_id": run_id,
        "mode": mode,
        "status": status,
        "created_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "recording_url": recording_url,
        "artifacts": [
            "metrics.json",
            "config.resolved.yaml",
            "logs.txt",
            "report.md",
            "artifacts/evaluation_response.json",
        ],
    }
    write_json(run_dir / "manifest.json", manifest)
    return manifest


def main():
    parser = argparse.ArgumentParser(description="Run a dorkmatters playground demo.")
    parser.add_argument("--demo", required=True)
    parser.add_argument("--mode", default=None, choices=["artifact_only", "smoke", "full_gpu"])
    parser.add_argument("--run-id", default=None)
    args = parser.parse_args()

    demo = demo_by_id(args.demo)
    mode = args.mode or demo.get("default_mode", "smoke")

    if demo["id"] == "aic_cable_insertion_baseline":
        manifest = run_aic_baseline(demo, mode, args.run_id)
    elif demo["id"] == "sim_gazebo_mercury":
        manifest = run_sim_gazebo_mercury(demo, mode, args.run_id)
    elif demo["id"] == "mercury_browser_emulator":
        manifest = run_mercury_browser_emulator(demo, mode, args.run_id)
    elif demo["id"] == "mercury_mujoco_local":
        manifest = run_mercury_mujoco_local(demo, mode, args.run_id)
    elif demo["id"] == "mercury_control_eval":
        manifest = run_mercury_control_eval(demo, mode, args.run_id)
    else:
        manifest = run_scaffold(demo, mode, args.run_id)

    print(json.dumps(manifest, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
