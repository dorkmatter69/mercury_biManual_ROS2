import json
import time
import uuid
from pathlib import Path

from .rollout import rollout_control_episode
from .schemas import (
    MercuryControlRolloutRequest,
    MercuryPolicyBackend,
    MercuryPolicyEvaluationRequest,
    MercuryPolicyEvaluationResponse,
)


ROOT = Path(__file__).resolve().parents[3]
RUNS_DIR = ROOT / "runs" / "control_mercury"
IMPLEMENTED_POLICIES = {"mpc_residual_v1", "mpc_only"}


def policy_backends() -> dict:
    return {
        "status": "accepted",
        "robot_id": "mercury_b1",
        "policies": [
            {
                "id": "mpc_residual_v1",
                "available": True,
                "type": "controller",
                "description": "Joint MPC with residual contact response enabled.",
            },
            {
                "id": "mpc_only",
                "available": True,
                "type": "controller",
                "description": "Joint MPC baseline with residual policy disabled.",
            },
            {
                "id": "scripted_contact_recovery_stub",
                "available": False,
                "type": "policy_stub",
                "description": "Reserved backend for scripted recovery policy comparisons.",
            },
            {
                "id": "learned_policy_stub",
                "available": False,
                "type": "policy_stub",
                "description": "Reserved backend for learned RL/IMLE policies behind this evaluation contract.",
                "expected_contract": {
                    "inputs": [
                        "trajectory_id",
                        "time_s",
                        "phase",
                        "contact_state",
                        "left_angles_deg",
                        "right_angles_deg",
                        "target_left_angles_deg",
                        "target_right_angles_deg",
                        "left_tcp_xyz_m",
                        "right_tcp_xyz_m",
                        "object_xyz_m",
                    ],
                    "output": "residual_delta_deg for left/right 7-DOF arms, clipped by MercuryControlLimits",
                    "safety_boundary": "MPC remains nominal controller; learned policy can only propose residual corrections that pass validation.",
                },
            },
        ],
    }


def evaluate_policies(request: MercuryPolicyEvaluationRequest) -> MercuryPolicyEvaluationResponse:
    run_id = request.run_id or f"eval_{time.strftime('%Y%m%d_%H%M%S')}_{uuid.uuid4().hex[:8]}"
    output_dir = RUNS_DIR / run_id
    output_dir.mkdir(parents=True, exist_ok=True)

    results = []
    for backend in request.policy_backends:
        if backend not in IMPLEMENTED_POLICIES:
            results.append(
                {
                    "policy_backend": backend,
                    "status": "not_implemented",
                    "reason": f"{backend} is reserved behind the policy evaluation API contract",
                    "reward": _zero_reward(),
                    "artifacts": {},
                }
            )
            continue

        rollout_run_id = run_id if len(request.policy_backends) == 1 else f"{run_id}_{backend}"
        rollout = rollout_control_episode(
            MercuryControlRolloutRequest(
                robot_id=request.robot_id,
                trajectory=request.trajectory,
                initial_state=request.initial_state,
                dt=request.dt,
                speed=request.speed,
                safety=request.safety,
                motion_limits=request.motion_limits,
                control_limits=request.control_limits,
                residual_enabled=backend == "mpc_residual_v1",
                contact_events=request.contact_events,
                run_id=rollout_run_id,
                sample_stride=request.sample_stride,
            )
        )
        if rollout.status != "complete" or not rollout.metrics:
            results.append(
                {
                    "policy_backend": backend,
                    "status": "rejected",
                    "reason": rollout.reason or "rollout rejected",
                    "violations": rollout.violations,
                    "reward": _zero_reward(),
                    "artifacts": rollout.artifacts,
                }
            )
            continue

        reward = score_rollout(rollout.metrics)
        results.append(
            {
                "policy_backend": backend,
                "status": "complete",
                "reward": reward,
                "metrics": rollout.metrics,
                "artifacts": rollout.artifacts,
                "recording_url": rollout.recording_url,
            }
        )

    complete = [item for item in results if item["status"] == "complete"]
    best = max(complete, key=lambda item: item["reward"]["total_score"]) if complete else None
    report = {
        "artifact_type": "EvaluationReport",
        "schema_version": "mercury_policy_eval_v1",
        "status": "complete" if results else "rejected",
        "run_id": run_id,
        "trajectory_id": request.trajectory.trajectory_id,
        "policy_count": len(results),
        "best_policy": best["policy_backend"] if best else None,
        "results": results,
    }
    artifacts = {
        "evaluation_report": str(output_dir / "artifacts" / "evaluation_report.json"),
        "rewards": str(output_dir / "rewards.json"),
    }
    _write_json(Path(artifacts["evaluation_report"]), report)
    _write_json(output_dir / "rewards.json", {"run_id": run_id, "results": [_reward_summary(item) for item in results]})

    if best:
        recording_url = best.get("recording_url")
        status = "complete"
        reason = None
        violations = []
    else:
        recording_url = None
        status = "rejected"
        reason = "no policy backend completed"
        violations = [item.get("reason", "policy failed") for item in results]

    return MercuryPolicyEvaluationResponse(
        status=status,
        run_id=run_id,
        results=results,
        best_policy=best["policy_backend"] if best else None,
        artifacts=artifacts,
        recording_url=recording_url,
        reason=reason,
        violations=violations,
    )


def score_rollout(metrics: dict) -> dict:
    tracking_error = float(metrics.get("max_abs_joint_error_rad") or 0.0)
    contact_count = int(metrics.get("contact_count") or 0)
    table_collisions = int(metrics.get("table_collision_count") or 0)
    object_collisions = int(metrics.get("object_collision_count") or 0)
    self_collisions = int(metrics.get("self_collision_count") or 0)
    command_count = max(1, int(metrics.get("command_count") or 1))
    sample_count = max(1, int(metrics.get("sample_count") or 1))
    phase_history = metrics.get("phase_history") or []
    safety_modes = metrics.get("safety_modes") or []

    tracking_error_score = _clamp01(1.0 - tracking_error / 0.25)
    smoothness_score = _clamp01(1.0 - abs(command_count - sample_count) / max(command_count, sample_count, 1))
    safety_score = 0.0 if "EMERGENCY_STOP" in safety_modes else 1.0
    contact_penalty = min(0.25, contact_count / 10000.0)
    collision_penalty = min(0.35, (table_collisions + object_collisions + self_collisions) / 10000.0)
    phase_completion_score = 1.0 if "VERIFY" in phase_history else 0.7 if "PULL" in phase_history else 0.4
    final_tcp_error_score = tracking_error_score
    total_score = _clamp01(
        0.30 * tracking_error_score
        + 0.15 * smoothness_score
        + 0.20 * safety_score
        + 0.15 * phase_completion_score
        + 0.20 * final_tcp_error_score
        - contact_penalty
        - collision_penalty
    )
    return {
        "tracking_error_score": round(tracking_error_score, 6),
        "smoothness_score": round(smoothness_score, 6),
        "safety_score": round(safety_score, 6),
        "contact_penalty": round(contact_penalty, 6),
        "collision_penalty": round(collision_penalty, 6),
        "phase_completion_score": round(phase_completion_score, 6),
        "final_tcp_error_score": round(final_tcp_error_score, 6),
        "total_score": round(total_score, 6),
    }


def _reward_summary(result: dict) -> dict:
    return {
        "policy_backend": result["policy_backend"],
        "status": result["status"],
        "reward": result.get("reward", _zero_reward()),
    }


def _zero_reward() -> dict:
    return {
        "tracking_error_score": 0.0,
        "smoothness_score": 0.0,
        "safety_score": 0.0,
        "contact_penalty": 0.0,
        "collision_penalty": 0.0,
        "phase_completion_score": 0.0,
        "final_tcp_error_score": 0.0,
        "total_score": 0.0,
    }


def _clamp01(value: float) -> float:
    return max(0.0, min(1.0, value))


def _write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        json.dump(payload, handle, indent=2, sort_keys=True)
        handle.write("\n")
