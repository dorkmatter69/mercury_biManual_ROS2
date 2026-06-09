import json
import math
import time
import uuid
from pathlib import Path

from mercury.api.planning.mujoco_replay import CONTROLLED_JOINTS, MODEL_PATH
from mercury.api.planning.validators import validate_trajectory
from mercury.sim.mujoco.rerun_export import write_mujoco_rerun_recording

from .controller import control_step
from .schemas import (
    ContactState,
    MercuryControlRolloutRequest,
    MercuryControlRolloutResponse,
    MercuryControlState,
    MercuryControlStepRequest,
)


ROOT = Path(__file__).resolve().parents[3]
RUNS_DIR = ROOT / "runs" / "control_mercury"
ARM_JOINTS = [f"joint{index}" for index in range(1, 8)]


def rollout_control_episode(request: MercuryControlRolloutRequest) -> MercuryControlRolloutResponse:
    validation = validate_trajectory(
        request.trajectory,
        safety=request.safety,
        speed=request.speed,
        motion_limits=request.motion_limits,
    )
    if not validation["accepted"]:
        return MercuryControlRolloutResponse(
            status="rejected",
            validation=validation,
            reason=validation["reason"],
            violations=validation["violations"],
        )

    try:
        return _rollout_mujoco(request, validation)
    except RuntimeError as exc:
        return MercuryControlRolloutResponse(
            status="rejected",
            validation=validation,
            reason=str(exc),
            violations=[str(exc)],
        )


def _rollout_mujoco(request: MercuryControlRolloutRequest, validation: dict) -> MercuryControlRolloutResponse:
    mujoco = _require_mujoco()
    run_id = request.run_id or f"{time.strftime('%Y%m%d_%H%M%S')}_{uuid.uuid4().hex[:8]}"
    output_dir = RUNS_DIR / run_id
    artifacts_dir = output_dir / "artifacts"
    artifacts_dir.mkdir(parents=True, exist_ok=True)

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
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

    _seed_initial_state(model, data, joint_ids, request.initial_state)
    mujoco.mj_forward(model, data)

    events = sorted(request.contact_events, key=lambda item: item.t)
    event_index = 0
    contact_state: ContactState = request.initial_state.contact_state
    phase = request.initial_state.phase
    samples: list[dict] = []
    observations: list[dict] = []
    commands: list[dict] = []
    phase_history: list[str] = []
    safety_modes: list[str] = []
    violations: list[str] = []
    max_abs_error = 0.0
    contact_summary = {
        "contact_count": 0,
        "contact_pairs": {},
        "max_contact_force": 0.0,
        "table_collision_count": 0,
        "object_collision_count": 0,
        "self_collision_count": 0,
    }

    duration = request.trajectory.duration_s
    steps = int(math.ceil(duration / request.dt))
    sim_steps_per_control = max(1, int(round(request.dt / model.opt.timestep)))

    for index in range(steps + 1):
        t = min(index * request.dt, duration)
        while event_index < len(events) and events[event_index].t <= t + 1e-9:
            contact_state = events[event_index].contact_state
            event_index += 1

        left_actual = _arm_qpos_deg(model, data, joint_ids, "L")
        right_actual = _arm_qpos_deg(model, data, joint_ids, "R")
        state = MercuryControlState(
            left_angles_deg=left_actual,
            right_angles_deg=right_actual,
            t=t,
            phase=phase,
            contact_state=contact_state,
        )
        step_response = control_step(
            MercuryControlStepRequest(
                robot_id=request.robot_id,
                trajectory=request.trajectory,
                state=state,
                dt=request.dt,
                speed=request.speed,
                safety=request.safety,
                motion_limits=request.motion_limits,
                control_limits=request.control_limits,
                residual_enabled=request.residual_enabled,
            )
        )
        phase = step_response.phase
        phase_history.append(step_response.phase)
        safety_modes.append(step_response.safety_mode)

        if step_response.status != "accepted" or not step_response.command:
            violations = step_response.violations
            _write_rejected_artifacts(output_dir, validation, step_response.model_dump(mode="json"))
            return MercuryControlRolloutResponse(
                status="rejected",
                run_id=run_id,
                validation=validation,
                reason=step_response.reason or "control step rejected",
                violations=violations,
            )

        command_deg = {
            "left": list(step_response.command["left_angles_deg"]),
            "right": list(step_response.command["right_angles_deg"]),
        }
        command_rad = _command_rad(command_deg)
        for joint, value in command_rad.items():
            data.ctrl[actuator_ids[joint]] = value

        for _ in range(sim_steps_per_control):
            mujoco.mj_step(model, data)
            _update_contact_summary(model, data, mujoco, contact_summary)

        qpos = _qpos_rad(model, data, joint_ids)
        joint_error = {
            joint: float(command_rad.get(joint, 0.0) - actual)
            for joint, actual in qpos.items()
        }
        max_joint_error = max(abs(value) for value in joint_error.values())
        max_abs_error = max(max_abs_error, max_joint_error)
        observation = {
            "t": round(t, 6),
            "phase": step_response.phase,
            "contact_state": step_response.contact_state,
            "safety_mode": step_response.safety_mode,
            "left_angles_deg": _arm_qpos_deg(model, data, joint_ids, "L"),
            "right_angles_deg": _arm_qpos_deg(model, data, joint_ids, "R"),
            "left_tcp_xyz_m": [float(v) for v in data.site_xpos[left_site]],
            "right_tcp_xyz_m": [float(v) for v in data.site_xpos[right_site]],
            "object_xyz_m": [float(v) for v in data.xpos[object_body]],
            "max_joint_error_rad": max_joint_error,
        }
        command_record = {
            "t": round(t, 6),
            "phase": step_response.phase,
            "contact_state": step_response.contact_state,
            "safety_mode": step_response.safety_mode,
            "command_deg": command_deg,
            "nominal_delta_deg": step_response.nominal_delta_deg,
            "residual_delta_deg": step_response.residual_delta_deg,
            "applied_delta_deg": step_response.applied_delta_deg,
        }
        observations.append(observation)
        commands.append(command_record)

        if index % request.sample_stride == 0 or index == steps:
            samples.append(
                {
                    **observation,
                    "command_rad": command_rad,
                    "qpos_rad": qpos,
                    "joint_error_rad": joint_error,
                }
            )

    metrics = {
        "status": "complete",
        "simulator": "mujoco",
        "mujoco_version": mujoco.__version__,
        "controller": "aic_inspired_joint_mpc_v1",
        "trajectory_id": request.trajectory.trajectory_id,
        "duration_s": duration,
        "dt_s": request.dt,
        "controlled_joint_count": len(CONTROLLED_JOINTS),
        "sample_count": len(samples),
        "command_count": len(commands),
        "max_abs_joint_error_rad": max_abs_error,
        "contact_count": contact_summary["contact_count"],
        "contact_pairs": sorted(contact_summary["contact_pairs"].keys()),
        "max_contact_force": contact_summary["max_contact_force"],
        "table_collision_count": contact_summary["table_collision_count"],
        "object_collision_count": contact_summary["object_collision_count"],
        "self_collision_count": contact_summary["self_collision_count"],
        "left_tcp_final_xyz_m": samples[-1]["left_tcp_xyz_m"],
        "right_tcp_final_xyz_m": samples[-1]["right_tcp_xyz_m"],
        "object_final_xyz_m": samples[-1]["object_xyz_m"],
        "phase_history": sorted(set(phase_history), key=phase_history.index),
        "safety_modes": sorted(set(safety_modes), key=safety_modes.index),
    }
    rollout = {
        "artifact_type": "ExecutionOutcome",
        "schema_version": "mercury_control_v1",
        "model": str(MODEL_PATH),
        "trajectory": _dump_model(request.trajectory),
        "validation": validation,
        "metrics": metrics,
        "contacts": _finalize_contact_summary(contact_summary),
        "samples": samples,
        "waypoints": [
            {"t": item["t"], "phase": item["phase"]}
            for item in observations
        ],
    }
    artifacts = {
        "episode": str(output_dir / "episode.json"),
        "metrics": str(output_dir / "metrics.json"),
        "commands": str(artifacts_dir / "commands.json"),
        "observations": str(artifacts_dir / "observations.json"),
        "recording": str(output_dir / "recording.rrd"),
        "logs": str(output_dir / "logs.txt"),
    }
    recording_path = output_dir / "recording.rrd"
    write_mujoco_rerun_recording(rollout, recording_path, metrics, recording_id=f"mercury_control_{run_id}")
    metrics["recording"] = str(recording_path)
    metrics["recording_url"] = _public_run_recording_url(recording_path)

    _write_json(output_dir / "episode.json", rollout)
    _write_json(output_dir / "metrics.json", metrics)
    _write_json(artifacts_dir / "commands.json", {"commands": commands})
    _write_json(artifacts_dir / "observations.json", {"observations": observations})
    (output_dir / "logs.txt").write_text(
        "\n".join(
            [
                "Mercury B1 closed-loop control rollout",
                f"model={MODEL_PATH}",
                f"trajectory_id={request.trajectory.trajectory_id}",
                f"controller=aic_inspired_joint_mpc_v1",
                f"mujoco_version={mujoco.__version__}",
                f"duration_s={duration}",
                f"dt_s={request.dt}",
                f"sample_count={len(samples)}",
                f"max_abs_joint_error_rad={max_abs_error:.6f}",
                f"recording={recording_path}",
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    return MercuryControlRolloutResponse(
        status="complete",
        run_id=run_id,
        metrics=metrics,
        artifacts=artifacts,
        recording_url=metrics["recording_url"],
        validation=validation,
    )


def _seed_initial_state(model, data, joint_ids: dict[str, int], state: MercuryControlState) -> None:
    for suffix, angles in (("L", state.left_angles_deg), ("R", state.right_angles_deg)):
        for index, angle in enumerate(angles, start=1):
            joint = f"joint{index}_{suffix}"
            qadr = model.jnt_qposadr[joint_ids[joint]]
            data.qpos[qadr] = math.radians(float(angle))


def _arm_qpos_deg(model, data, joint_ids: dict[str, int], suffix: str) -> list[float]:
    values = []
    for index in range(1, 8):
        joint = f"joint{index}_{suffix}"
        qadr = model.jnt_qposadr[joint_ids[joint]]
        values.append(round(math.degrees(float(data.qpos[qadr])), 6))
    return values


def _qpos_rad(model, data, joint_ids: dict[str, int]) -> dict[str, float]:
    qpos = {}
    for joint, jid in joint_ids.items():
        qadr = model.jnt_qposadr[jid]
        qpos[joint] = float(data.qpos[qadr])
    return qpos


def _command_rad(command_deg: dict[str, list[float]]) -> dict[str, float]:
    command = {joint: 0.0 for joint in CONTROLLED_JOINTS}
    for suffix, arm in (("L", "left"), ("R", "right")):
        for index, angle in enumerate(command_deg[arm], start=1):
            command[f"joint{index}_{suffix}"] = math.radians(float(angle))
    return command


def _update_contact_summary(model, data, mujoco, summary: dict) -> None:
    for index in range(data.ncon):
        contact = data.contact[index]
        geom1 = _object_name(model, mujoco, mujoco.mjtObj.mjOBJ_GEOM, contact.geom1)
        geom2 = _object_name(model, mujoco, mujoco.mjtObj.mjOBJ_GEOM, contact.geom2)
        pair = tuple(sorted((geom1, geom2)))
        pair_key = f"{pair[0]}::{pair[1]}"
        summary["contact_pairs"][pair_key] = summary["contact_pairs"].get(pair_key, 0) + 1
        summary["contact_count"] += 1
        summary["max_contact_force"] = max(summary["max_contact_force"], _contact_force(model, data, mujoco, index))
        if any("table" in name or "fixture" in name for name in pair):
            summary["table_collision_count"] += 1
        if any("demo_box" in name for name in pair):
            summary["object_collision_count"] += 1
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


def _require_mujoco():
    try:
        import mujoco  # type: ignore
    except ModuleNotFoundError as exc:
        raise RuntimeError(
            "Python package 'mujoco' is not installed in this environment. "
            "Install it in apps/api/.venv before using Mercury control rollouts."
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


def _public_run_recording_url(path: Path) -> str:
    try:
        rel = path.resolve().relative_to((ROOT / "runs").resolve())
    except ValueError:
        return str(path)
    return f"http://localhost:8000/files/runs/{rel.as_posix()}"


def _write_rejected_artifacts(output_dir: Path, validation: dict, step_response: dict) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    _write_json(
        output_dir / "episode.json",
        {
            "artifact_type": "ExecutionOutcome",
            "schema_version": "mercury_control_v1",
            "status": "rejected",
            "validation": validation,
            "step_response": step_response,
        },
    )


def _write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        json.dump(payload, handle, indent=2, sort_keys=True)
        handle.write("\n")


def _dump_model(model) -> dict:
    if hasattr(model, "model_dump"):
        return model.model_dump(mode="json")
    return model.dict()
