#!/usr/bin/env python3
import argparse
import json
import math
import sys
import time
from pathlib import Path

try:
    from .rerun_export import write_mujoco_rerun_recording
except ImportError:
    from rerun_export import write_mujoco_rerun_recording


ROOT = Path(__file__).resolve().parents[3]
DEFAULT_MODEL = Path(__file__).resolve().parent / "mercury_b1_simplified.xml"
DEFAULT_OUTPUT = ROOT / "runs" / "mercury_mujoco_local" / "manual"

CONTROLLED_JOINTS = [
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


def write_json(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2, sort_keys=True)
        f.write("\n")


def rad(deg):
    return deg * math.pi / 180.0


def build_waypoints():
    return [
        {"t": 0.0, "phase": "home", "q": {}},
        {
            "t": 0.8,
            "phase": "observe",
            "q": {
                "head": rad(8),
                "eye": rad(-10),
                "joint1_L": rad(-12),
                "joint1_R": rad(12),
            },
        },
        {
            "t": 1.8,
            "phase": "dual_approach",
            "q": {
                "body": rad(4),
                "joint1_L": rad(-35),
                "joint2_L": rad(42),
                "joint3_L": rad(-18),
                "joint4_L": rad(-35),
                "joint5_L": rad(16),
                "joint6_L": rad(45),
                "joint1_R": rad(35),
                "joint2_R": rad(38),
                "joint3_R": rad(18),
                "joint4_R": rad(-33),
                "joint5_R": rad(-14),
                "joint6_R": rad(42),
            },
        },
        {
            "t": 2.8,
            "phase": "place",
            "q": {
                "body": rad(-3),
                "joint1_L": rad(-24),
                "joint2_L": rad(58),
                "joint4_L": rad(-46),
                "joint5_L": rad(32),
                "joint6_L": rad(68),
                "joint7_L": rad(18),
                "joint1_R": rad(28),
                "joint2_R": rad(52),
                "joint4_R": rad(-42),
                "joint5_R": rad(-24),
                "joint6_R": rad(64),
                "joint7_R": rad(-18),
            },
        },
        {"t": 3.8, "phase": "return_home", "q": {"head": 0.0, "eye": rad(-4), "body": 0.0}},
    ]


def interpolate_command(waypoints, t):
    if t <= waypoints[0]["t"]:
        return {joint: waypoints[0]["q"].get(joint, 0.0) for joint in CONTROLLED_JOINTS}

    previous = waypoints[0]
    for current in waypoints[1:]:
        if t <= current["t"]:
            span = max(current["t"] - previous["t"], 1e-9)
            alpha = (t - previous["t"]) / span
            command = {}
            for joint in CONTROLLED_JOINTS:
                start = previous["q"].get(joint, 0.0)
                end = current["q"].get(joint, 0.0)
                command[joint] = start + (end - start) * alpha
            return command
        previous = current

    return {joint: waypoints[-1]["q"].get(joint, 0.0) for joint in CONTROLLED_JOINTS}


def require_mujoco():
    try:
        import mujoco  # type: ignore
    except ModuleNotFoundError as exc:
        raise SystemExit(
            "Python package 'mujoco' is not installed in this environment. "
            "Install it in apps/api/.venv, then rerun this smoke test."
        ) from exc
    return mujoco


def named_id(model, mujoco, object_type, name):
    value = mujoco.mj_name2id(model, object_type, name)
    if value < 0:
        raise RuntimeError(f"Missing MuJoCo object: {name}")
    return value


def run_rollout(model_path, output_dir, duration, sample_stride):
    mujoco = require_mujoco()
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    waypoints = build_waypoints()

    actuator_ids = {
        joint: named_id(model, mujoco, mujoco.mjtObj.mjOBJ_ACTUATOR, f"act_{joint}")
        for joint in CONTROLLED_JOINTS
    }
    joint_ids = {
        joint: named_id(model, mujoco, mujoco.mjtObj.mjOBJ_JOINT, joint)
        for joint in CONTROLLED_JOINTS
    }
    left_site = named_id(model, mujoco, mujoco.mjtObj.mjOBJ_SITE, "left_tcp")
    right_site = named_id(model, mujoco, mujoco.mjtObj.mjOBJ_SITE, "right_tcp")

    samples = []
    max_abs_error = 0.0
    steps = int(duration / model.opt.timestep)

    for step in range(steps + 1):
        t = step * model.opt.timestep
        command = interpolate_command(waypoints, min(t, waypoints[-1]["t"]))

        for joint, value in command.items():
            data.ctrl[actuator_ids[joint]] = value

        mujoco.mj_step(model, data)

        if step % sample_stride == 0 or step == steps:
            qpos = {}
            error = {}
            for joint, jid in joint_ids.items():
                qadr = model.jnt_qposadr[jid]
                actual = float(data.qpos[qadr])
                target = float(command[joint])
                qpos[joint] = actual
                error[joint] = target - actual
                max_abs_error = max(max_abs_error, abs(error[joint]))

            samples.append(
                {
                    "t": round(float(data.time), 4),
                    "command_rad": command,
                    "qpos_rad": qpos,
                    "joint_error_rad": error,
                    "left_tcp_xyz_m": [float(v) for v in data.site_xpos[left_site]],
                    "right_tcp_xyz_m": [float(v) for v in data.site_xpos[right_site]],
                    "max_joint_error_rad": max(abs(v) for v in error.values()),
                }
            )

    rollout = {
        "model": str(model_path),
        "mujoco_version": mujoco.__version__,
        "duration_s": duration,
        "timestep_s": model.opt.timestep,
        "controlled_joint_count": len(CONTROLLED_JOINTS),
        "sample_count": len(samples),
        "max_abs_joint_error_rad": max_abs_error,
        "waypoints": waypoints,
        "samples": samples,
    }
    metrics = {
        "status": "complete",
        "simulator": "mujoco",
        "mujoco_version": mujoco.__version__,
        "duration_s": duration,
        "controlled_joint_count": len(CONTROLLED_JOINTS),
        "sample_count": len(samples),
        "max_abs_joint_error_rad": max_abs_error,
        "left_tcp_final_xyz_m": samples[-1]["left_tcp_xyz_m"],
        "right_tcp_final_xyz_m": samples[-1]["right_tcp_xyz_m"],
    }
    recording_path = output_dir / "recording.rrd"
    write_mujoco_rerun_recording(rollout, recording_path, metrics, recording_id=f"mercury_mujoco_{output_dir.name}")
    metrics["recording"] = str(recording_path)
    metrics["recording_url"] = public_run_recording_url(recording_path)

    write_json(output_dir / "artifacts" / "mujoco_rollout.json", rollout)
    write_json(output_dir / "artifacts" / "mujoco_waypoints.json", waypoints)
    write_json(output_dir / "metrics.json", metrics)
    (output_dir / "logs.txt").write_text(
        "\n".join(
            [
                "Mercury B1 MuJoCo local smoke rollout",
                f"model={model_path}",
                f"mujoco_version={mujoco.__version__}",
                f"duration_s={duration}",
                f"sample_count={len(samples)}",
                f"max_abs_joint_error_rad={max_abs_error:.6f}",
                f"recording={recording_path}",
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    return metrics


def public_run_recording_url(path):
    try:
        rel = path.resolve().relative_to((ROOT / "runs").resolve())
    except ValueError:
        return str(path)
    return f"http://localhost:8000/files/runs/{rel.as_posix()}"


def main():
    parser = argparse.ArgumentParser(description="Run a local headless MuJoCo smoke test for Mercury B1.")
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--duration", type=float, default=4.2)
    parser.add_argument("--sample-stride", type=int, default=20)
    args = parser.parse_args()

    started = time.time()
    args.output.mkdir(parents=True, exist_ok=True)
    metrics = run_rollout(args.model, args.output, args.duration, args.sample_stride)
    metrics["wall_time_s"] = round(time.time() - started, 4)
    write_json(args.output / "metrics.json", metrics)
    print(json.dumps(metrics, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
