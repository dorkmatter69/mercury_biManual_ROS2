import json
from pathlib import Path


def write_mujoco_rerun_recording(
    rollout: dict,
    output_path: Path,
    metrics: dict | None = None,
    recording_id: str = "mercury_mujoco_rollout",
) -> Path:
    try:
        import rerun as rr
    except ModuleNotFoundError as exc:
        raise RuntimeError("Python package 'rerun-sdk' is required to write MuJoCo .rrd recordings.") from exc

    samples = rollout.get("samples") or []
    waypoints = rollout.get("waypoints") or []
    output_path.parent.mkdir(parents=True, exist_ok=True)

    rr.init(recording_id, spawn=False)
    rr.save(str(output_path))
    rr.log("world/table", rr.Boxes3D(centers=[[0.42, 0.0, 0.0]], half_sizes=[[0.35, 0.28, 0.015]]))

    left_path = [sample["left_tcp_xyz_m"] for sample in samples if sample.get("left_tcp_xyz_m")]
    right_path = [sample["right_tcp_xyz_m"] for sample in samples if sample.get("right_tcp_xyz_m")]
    if left_path:
        rr.log("mercury/left_tcp/path", rr.LineStrips3D([left_path], colors=[[0, 153, 255]]))
    if right_path:
        rr.log("mercury/right_tcp/path", rr.LineStrips3D([right_path], colors=[[255, 128, 0]]))

    waypoint_left_points = []
    waypoint_right_points = []
    waypoint_labels = []
    for waypoint in waypoints:
        nearest = _nearest_sample(samples, float(waypoint.get("t", 0.0)))
        if not nearest:
            continue
        label = str(waypoint.get("phase") or f"t={waypoint.get('t', 0.0)}")
        if nearest.get("left_tcp_xyz_m"):
            waypoint_left_points.append(nearest["left_tcp_xyz_m"])
        if nearest.get("right_tcp_xyz_m"):
            waypoint_right_points.append(nearest["right_tcp_xyz_m"])
        waypoint_labels.append(label)
    if waypoint_left_points:
        rr.log("mercury/left_tcp/waypoints", rr.Points3D(waypoint_left_points, labels=waypoint_labels))
    if waypoint_right_points:
        rr.log("mercury/right_tcp/waypoints", rr.Points3D(waypoint_right_points, labels=waypoint_labels))

    for sample in samples:
        t = float(sample.get("t", 0.0))
        rr.set_time("sim_time", timestamp=t)
        if sample.get("left_tcp_xyz_m"):
            rr.log("mercury/left_tcp/position", rr.Points3D([sample["left_tcp_xyz_m"]], colors=[[0, 153, 255]]))
        if sample.get("right_tcp_xyz_m"):
            rr.log("mercury/right_tcp/position", rr.Points3D([sample["right_tcp_xyz_m"]], colors=[[255, 128, 0]]))
        if sample.get("object_xyz_m"):
            rr.log("world/object", rr.Points3D([sample["object_xyz_m"]], labels=["demo_object"]))
        rr.log("tracking/max_joint_error_rad", rr.Scalars(float(sample.get("max_joint_error_rad", 0.0))))

        qpos = sample.get("qpos_rad") or {}
        command = sample.get("command_rad") or {}
        joint_error = sample.get("joint_error_rad") or {}
        for joint, actual in qpos.items():
            rr.log(f"joints/{joint}/actual_rad", rr.Scalars(float(actual)))
            if joint in command:
                rr.log(f"joints/{joint}/command_rad", rr.Scalars(float(command[joint])))
            if joint in joint_error:
                rr.log(f"joints/{joint}/error_rad", rr.Scalars(float(joint_error[joint])))

    summary = {
        "status": (metrics or {}).get("status", "complete"),
        "simulator": (metrics or {}).get("simulator", "mujoco"),
        "duration_s": rollout.get("duration_s"),
        "sample_count": rollout.get("sample_count"),
        "max_abs_joint_error_rad": rollout.get("max_abs_joint_error_rad"),
        "mujoco_version": rollout.get("mujoco_version"),
    }
    if metrics:
        summary.update({key: metrics[key] for key in ("contact_count", "max_contact_force") if key in metrics})
    rr.set_time("sim_time", timestamp=float(samples[-1].get("t", 0.0)) if samples else 0.0)
    rr.log("rollout/status", rr.TextLog(json.dumps(summary, indent=2, sort_keys=True)))
    rr.disconnect()
    return output_path


def _nearest_sample(samples: list[dict], t: float) -> dict | None:
    if not samples:
        return None
    return min(samples, key=lambda sample: abs(float(sample.get("t", 0.0)) - t))
