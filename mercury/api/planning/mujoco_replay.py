import json
import math
import time
import uuid
from pathlib import Path

from mercury.sim.mujoco.rerun_export import write_mujoco_rerun_recording

from .scenes import DEFAULT_MODEL_PATH, materialize_scene_model, scene_role_maps
from .schemas import DualJointWaypoint, JointWaypoint, PlannedTrajectory


ROOT = Path(__file__).resolve().parents[3]
MODEL_PATH = DEFAULT_MODEL_PATH
RUNS_DIR = ROOT / "runs" / "planning_mercury"
ARM_JOINTS = [f"joint{index}" for index in range(1, 8)]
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


def replay_trajectory(
    trajectory: PlannedTrajectory,
    run_id: str | None = None,
    sample_stride: int = 20,
    scene_id: str | None = None,
) -> dict:
    mujoco = _require_mujoco()
    output_dir = RUNS_DIR / (run_id or f"{time.strftime('%Y%m%d_%H%M%S')}_{uuid.uuid4().hex[:8]}")
    artifacts_dir = output_dir / "artifacts"
    artifacts_dir.mkdir(parents=True, exist_ok=True)

    model_path = materialize_scene_model(scene_id, output_dir)
    geom_roles, _ = scene_role_maps(scene_id)
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    actuator_ids = {
        joint: _named_id(model, mujoco, mujoco.mjtObj.mjOBJ_ACTUATOR, f"act_{joint}")
        for joint in CONTROLLED_JOINTS
    }
    joint_ids = {
        joint: _named_id(model, mujoco, mujoco.mjtObj.mjOBJ_JOINT, joint)
        for joint in CONTROLLED_JOINTS
    }
    left_site = _named_id(model, mujoco, mujoco.mjtObj.mjOBJ_SITE, "left_tcp")
    right_site = _named_id(model, mujoco, mujoco.mjtObj.mjOBJ_SITE, "right_tcp")
    object_body = _named_id(model, mujoco, mujoco.mjtObj.mjOBJ_BODY, "demo_object")

    samples = []
    max_abs_error = 0.0
    contact_summary = {
        "contact_count": 0,
        "contact_pairs": {},
        "max_contact_force": 0.0,
        "table_collision_count": 0,
        "object_collision_count": 0,
        "obstacle_collision_count": 0,
        "forbidden_zone_collision_count": 0,
        "self_collision_count": 0,
    }
    min_left_tcp_object_distance_m = None
    min_right_tcp_object_distance_m = None
    duration = trajectory.duration_s
    steps = int(duration / model.opt.timestep)

    for step in range(steps + 1):
        target_t = min(step * model.opt.timestep, duration)
        command = _interpolate_trajectory(trajectory, target_t)
        for joint, value in command.items():
            data.ctrl[actuator_ids[joint]] = value
        mujoco.mj_step(model, data)
        _update_contact_summary(model, data, mujoco, contact_summary, geom_roles)

        object_xyz = data.xpos[object_body]
        left_distance = _distance(data.site_xpos[left_site], object_xyz)
        right_distance = _distance(data.site_xpos[right_site], object_xyz)
        min_left_tcp_object_distance_m = (
            left_distance
            if min_left_tcp_object_distance_m is None
            else min(min_left_tcp_object_distance_m, left_distance)
        )
        min_right_tcp_object_distance_m = (
            right_distance
            if min_right_tcp_object_distance_m is None
            else min(min_right_tcp_object_distance_m, right_distance)
        )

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
                    "object_xyz_m": [float(v) for v in object_xyz],
                    "left_tcp_object_distance_m": left_distance,
                    "right_tcp_object_distance_m": right_distance,
                    "max_joint_error_rad": max(abs(v) for v in error.values()),
                }
            )

    rollout = {
        "artifact_type": "MuJoCoReplayReport",
        "schema_version": "mercury_planning_v1",
        "model": str(model_path),
        "scene_id": scene_id or "tabletop_clear_v0",
        "trajectory_id": trajectory.trajectory_id,
        "planner": trajectory.planner,
        "mujoco_version": mujoco.__version__,
        "duration_s": duration,
        "timestep_s": model.opt.timestep,
        "controlled_joint_count": len(CONTROLLED_JOINTS),
        "sample_count": len(samples),
        "max_abs_joint_error_rad": max_abs_error,
        "contacts": _finalize_contact_summary(contact_summary),
        "min_left_tcp_object_distance_m": min_left_tcp_object_distance_m,
        "min_right_tcp_object_distance_m": min_right_tcp_object_distance_m,
        "trajectory": _dump_model(trajectory),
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
        "contact_count": contact_summary["contact_count"],
        "contact_pairs": sorted(contact_summary["contact_pairs"].keys()),
        "max_contact_force": contact_summary["max_contact_force"],
        "table_collision_count": contact_summary["table_collision_count"],
        "object_collision_count": contact_summary["object_collision_count"],
        "obstacle_collision_count": contact_summary["obstacle_collision_count"],
        "forbidden_zone_collision_count": contact_summary["forbidden_zone_collision_count"],
        "self_collision_count": contact_summary["self_collision_count"],
        "left_tcp_final_xyz_m": samples[-1]["left_tcp_xyz_m"],
        "right_tcp_final_xyz_m": samples[-1]["right_tcp_xyz_m"],
        "object_final_xyz_m": samples[-1]["object_xyz_m"],
        "min_left_tcp_object_distance_m": min_left_tcp_object_distance_m,
        "min_right_tcp_object_distance_m": min_right_tcp_object_distance_m,
        "run_dir": str(output_dir),
        "artifacts": {
            "rollout": str(artifacts_dir / "mujoco_rollout.json"),
            "trajectory": str(artifacts_dir / "planned_trajectory.json"),
            "metrics": str(output_dir / "metrics.json"),
            "recording": str(output_dir / "recording.rrd"),
            "scene_model": str(model_path) if model_path != MODEL_PATH else str(MODEL_PATH),
        },
    }
    recording_path = output_dir / "recording.rrd"
    write_mujoco_rerun_recording(rollout, recording_path, metrics, recording_id=f"mercury_planning_{output_dir.name}")
    metrics["recording"] = str(recording_path)
    metrics["recording_url"] = _public_run_recording_url(recording_path)

    _write_json(artifacts_dir / "mujoco_rollout.json", rollout)
    _write_json(artifacts_dir / "planned_trajectory.json", _trajectory_artifact(trajectory))
    _write_json(output_dir / "metrics.json", metrics)
    (output_dir / "logs.txt").write_text(
        "\n".join(
            [
                "Mercury B1 planning MuJoCo replay",
                f"model={MODEL_PATH}",
                f"scene_id={scene_id or 'tabletop_clear_v0'}",
                f"trajectory_id={trajectory.trajectory_id}",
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


def _interpolate_trajectory(trajectory: PlannedTrajectory, t: float) -> dict[str, float]:
    if t <= trajectory.waypoints[0].t:
        return _waypoint_to_command(trajectory.waypoints[0], trajectory.arm)

    previous = trajectory.waypoints[0]
    for current in trajectory.waypoints[1:]:
        if t <= current.t:
            span = max(current.t - previous.t, 1e-9)
            alpha = (t - previous.t) / span
            start = _waypoint_to_command(previous, trajectory.arm)
            goal = _waypoint_to_command(current, trajectory.arm)
            return {
                joint: start[joint] + (goal[joint] - start[joint]) * alpha
                for joint in CONTROLLED_JOINTS
            }
        previous = current
    return _waypoint_to_command(trajectory.waypoints[-1], trajectory.arm)


def _waypoint_to_command(waypoint: JointWaypoint | DualJointWaypoint, arm: str) -> dict[str, float]:
    command = {joint: 0.0 for joint in CONTROLLED_JOINTS}
    if arm == "dual":
        if isinstance(waypoint, DualJointWaypoint):
            _apply_arm(command, "L", waypoint.left_angles_deg)
            _apply_arm(command, "R", waypoint.right_angles_deg)
        return command
    if isinstance(waypoint, JointWaypoint):
        suffix = "L" if waypoint.arm == "left" else "R"
        _apply_arm(command, suffix, waypoint.angles_deg)
    return command


def _apply_arm(command: dict[str, float], suffix: str, angles_deg: list[float]) -> None:
    for index, angle in enumerate(angles_deg, start=1):
        command[f"joint{index}_{suffix}"] = math.radians(float(angle))


def _update_contact_summary(model, data, mujoco, summary: dict, geom_roles: dict[str, str] | None = None) -> None:
    geom_roles = geom_roles or {}
    for index in range(data.ncon):
        contact = data.contact[index]
        geom1 = _object_name(model, mujoco, mujoco.mjtObj.mjOBJ_GEOM, contact.geom1)
        geom2 = _object_name(model, mujoco, mujoco.mjtObj.mjOBJ_GEOM, contact.geom2)
        pair = tuple(sorted((geom1, geom2)))
        pair_key = f"{pair[0]}::{pair[1]}"
        if pair_key not in summary["contact_pairs"]:
            summary["contact_pairs"][pair_key] = 0
        summary["contact_pairs"][pair_key] += 1
        summary["contact_count"] += 1
        summary["max_contact_force"] = max(summary["max_contact_force"], _contact_force(model, data, mujoco, index))
        if any("table" in name or "fixture" in name for name in pair):
            summary["table_collision_count"] += 1
        if any("demo_box" in name for name in pair):
            summary["object_collision_count"] += 1
        roles = {geom_roles.get(name) for name in pair}
        if "obstacle" in roles:
            summary["obstacle_collision_count"] += 1
        if "forbidden_zone" in roles:
            summary["forbidden_zone_collision_count"] += 1
        if _is_arm_self_contact(pair):
            summary["self_collision_count"] += 1


def _contact_force(model, data, mujoco, index: int) -> float:
    try:
        import numpy as np

        force = np.zeros(6, dtype=float)
        mujoco.mj_contactForce(model, data, index, force)
        return float(np.linalg.norm(force[:3]))
    except Exception:
        return 0.0


def _finalize_contact_summary(summary: dict) -> dict:
    return {
        **summary,
        "contact_pairs": [
            {"pair": pair, "count": count}
            for pair, count in sorted(summary["contact_pairs"].items())
        ],
    }


def _is_arm_self_contact(pair: tuple[str, str]) -> bool:
    left = [name.startswith("left_") for name in pair]
    right = [name.startswith("right_") for name in pair]
    return all(left) or all(right) or any(left) and any(right)


def _distance(a, b) -> float:
    return math.sqrt(sum((float(x) - float(y)) ** 2 for x, y in zip(a, b, strict=True)))


def _require_mujoco():
    try:
        import mujoco  # type: ignore
    except ModuleNotFoundError as exc:
        raise RuntimeError(
            "Python package 'mujoco' is not installed in this environment. "
            "Install it in apps/api/.venv before using MuJoCo replay."
        ) from exc
    return mujoco


def _named_id(model, mujoco, object_type, name: str) -> int:
    value = mujoco.mj_name2id(model, object_type, name)
    if value < 0:
        raise RuntimeError(f"Missing MuJoCo object: {name}")
    return value


def _object_name(model, mujoco, object_type, object_id: int) -> str:
    name = mujoco.mj_id2name(model, object_type, int(object_id))
    return name or f"{object_type}_{object_id}"


def _write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        json.dump(payload, handle, indent=2, sort_keys=True)
        handle.write("\n")


def _public_run_recording_url(path: Path) -> str:
    try:
        rel = path.resolve().relative_to((ROOT / "runs").resolve())
    except ValueError:
        return str(path)
    return f"http://localhost:8000/files/runs/{rel.as_posix()}"


def _dump_model(model) -> dict:
    if hasattr(model, "model_dump"):
        return model.model_dump(mode="json")
    return model.dict()


def _trajectory_artifact(trajectory: PlannedTrajectory) -> dict:
    return {
        "artifact_type": "TrajectoryPlan",
        "schema_version": "mercury_planning_v1",
        "trajectory": _dump_model(trajectory),
    }
