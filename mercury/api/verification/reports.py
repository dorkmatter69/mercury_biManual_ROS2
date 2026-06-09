from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class VerificationThresholds:
    max_replay_tracking_error_rad: float = 0.75
    max_control_tracking_error_rad: float = 0.10
    max_table_collision_count: int = 5000
    max_object_collision_count: int = 5000
    max_self_collision_count: int = 0
    max_contact_force: float | None = None
    min_best_policy_score: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def evaluate_verification_report(report: dict, thresholds: VerificationThresholds | None = None) -> dict:
    thresholds = thresholds or VerificationThresholds()
    checks = []

    plan = report.get("steps", {}).get("plan_dual_joint", {})
    _add_status_check(checks, "planner", plan.get("status") == "accepted", plan.get("reason", "planner did not accept"))
    trajectory = plan.get("trajectory") or {}
    _add_status_check(
        checks,
        "trajectory_shape",
        trajectory.get("arm") == "dual" and int(trajectory.get("waypoint_count") or 0) >= 2,
        "trajectory must be dual-arm with at least two waypoints",
    )

    benchmark = report.get("steps", {}).get("planner_benchmark", {})
    accepted_backends = [item for item in benchmark.get("results", []) if item.get("status") == "accepted"]
    _add_status_check(
        checks,
        "planner_benchmark",
        bool(accepted_backends),
        "benchmark must include at least one accepted deterministic backend",
    )

    skip_mujoco = bool(report.get("mode", {}).get("skip_mujoco"))
    replay = report.get("steps", {}).get("mujoco_replay")
    if replay is not None:
        _add_status_check(checks, "mujoco_replay", replay.get("status") == "accepted", replay.get("reason", "MuJoCo replay failed"))
        replay_metrics = replay.get("mujoco", {})
        _add_metric_max(
            checks,
            "mujoco_tracking_error",
            replay_metrics.get("max_abs_joint_error_rad"),
            thresholds.max_replay_tracking_error_rad,
        )
        _add_collision_checks(checks, replay_metrics, thresholds, prefix="mujoco")
        _add_required_metric(checks, "mujoco_left_tcp_final", replay_metrics.get("left_tcp_final_xyz_m"))
        _add_required_metric(checks, "mujoco_right_tcp_final", replay_metrics.get("right_tcp_final_xyz_m"))
    elif skip_mujoco:
        checks.append({"name": "mujoco_replay", "status": "skipped", "reason": "MuJoCo replay skipped by request"})
    else:
        _add_status_check(checks, "mujoco_replay", False, "MuJoCo replay step is missing")

    rollout = report.get("steps", {}).get("mpc_rollout")
    if rollout is not None:
        _add_status_check(checks, "mpc_rollout", rollout.get("status") == "complete", rollout.get("reason", "MPC rollout failed"))
        rollout_metrics = rollout.get("metrics", {})
        _add_metric_max(
            checks,
            "mpc_tracking_error",
            rollout_metrics.get("max_abs_joint_error_rad"),
            thresholds.max_control_tracking_error_rad,
        )
        _add_collision_checks(checks, rollout_metrics, thresholds, prefix="mpc")
        _add_required_metric(checks, "mpc_left_tcp_final", rollout_metrics.get("left_tcp_final_xyz_m"))
        _add_required_metric(checks, "mpc_right_tcp_final", rollout_metrics.get("right_tcp_final_xyz_m"))
    elif skip_mujoco:
        checks.append({"name": "mpc_rollout", "status": "skipped", "reason": "MPC rollout skipped by request"})
    else:
        _add_status_check(checks, "mpc_rollout", False, "MPC rollout step is missing")

    evaluation = report.get("steps", {}).get("policy_evaluation")
    if evaluation is not None:
        _add_status_check(
            checks,
            "policy_evaluation",
            evaluation.get("status") == "complete",
            evaluation.get("reason", "policy evaluation failed"),
        )
        best_policy = evaluation.get("best_policy")
        best_result = _best_policy_result(evaluation)
        best_score = ((best_result or {}).get("reward") or {}).get("total_score")
        _add_required_metric(checks, "best_policy", best_policy)
        _add_metric_min(checks, "best_policy_score", best_score, thresholds.min_best_policy_score)
    elif skip_mujoco:
        checks.append({"name": "policy_evaluation", "status": "skipped", "reason": "policy evaluation skipped by request"})
    else:
        _add_status_check(checks, "policy_evaluation", False, "policy evaluation step is missing")

    missing_artifacts = [item["path"] for item in report.get("artifact_checks", []) if not item.get("exists")]
    _add_status_check(checks, "artifacts_exist", not missing_artifacts, f"missing artifacts: {missing_artifacts}")

    failures = [item for item in checks if item["status"] == "failed"]
    return {
        "artifact_type": "TrajectoryVerificationSummary",
        "schema_version": "mercury_verification_summary_v1",
        "status": "passed" if not failures else "failed",
        "thresholds": thresholds.to_dict(),
        "check_count": len(checks),
        "failure_count": len(failures),
        "checks": checks,
        "failure_reasons": [item["reason"] for item in failures],
        "summary": _compact_summary(report),
        "rviz_replay_command": rviz_replay_command(report),
    }


def summarize_verification_report(report: dict, evaluation: dict | None = None) -> str:
    evaluation = evaluation or evaluate_verification_report(report)
    lines = [
        f"Mercury trajectory verification: {evaluation['status']}",
        f"run_id: {report.get('run_id', 'unknown')}",
    ]
    compact = evaluation.get("summary", {})
    for label, key in [
        ("planner", "planner_status"),
        ("MuJoCo replay", "mujoco_status"),
        ("MPC rollout", "mpc_status"),
        ("best policy", "best_policy"),
    ]:
        value = compact.get(key)
        if value is not None:
            lines.append(f"{label}: {value}")
    if compact.get("mujoco_tracking_error_rad") is not None:
        lines.append(f"MuJoCo tracking error rad: {compact['mujoco_tracking_error_rad']:.6f}")
    if compact.get("mpc_tracking_error_rad") is not None:
        lines.append(f"MPC tracking error rad: {compact['mpc_tracking_error_rad']:.6f}")
    if compact.get("best_policy_score") is not None:
        lines.append(f"best policy score: {compact['best_policy_score']:.6f}")

    if evaluation["status"] == "failed":
        lines.append("failures:")
        for reason in evaluation["failure_reasons"]:
            lines.append(f"- {reason}")

    command = evaluation.get("rviz_replay_command")
    if command:
        lines.append(f"RViz replay: {command}")
    return "\n".join(lines)


def rviz_replay_command(report: dict) -> str | None:
    report_path = report.get("artifacts", {}).get("verification_report")
    if not report_path:
        return None
    try:
        relative = Path(report_path).resolve().relative_to(Path.cwd().resolve())
        path = str(relative)
    except ValueError:
        path = report_path
    return f"make mercury-gazebo-b1-replay REPORT={path}"


def _compact_summary(report: dict) -> dict:
    replay_metrics = (report.get("steps", {}).get("mujoco_replay") or {}).get("mujoco", {})
    rollout_metrics = (report.get("steps", {}).get("mpc_rollout") or {}).get("metrics", {})
    evaluation = report.get("steps", {}).get("policy_evaluation") or {}
    best_result = _best_policy_result(evaluation)
    return {
        "planner_status": (report.get("steps", {}).get("plan_dual_joint") or {}).get("status"),
        "mujoco_status": (report.get("steps", {}).get("mujoco_replay") or {}).get("status"),
        "mpc_status": (report.get("steps", {}).get("mpc_rollout") or {}).get("status"),
        "mujoco_tracking_error_rad": replay_metrics.get("max_abs_joint_error_rad"),
        "mpc_tracking_error_rad": rollout_metrics.get("max_abs_joint_error_rad"),
        "mujoco_contact_count": replay_metrics.get("contact_count"),
        "mpc_contact_count": rollout_metrics.get("contact_count"),
        "left_tcp_final_xyz_m": rollout_metrics.get("left_tcp_final_xyz_m") or replay_metrics.get("left_tcp_final_xyz_m"),
        "right_tcp_final_xyz_m": rollout_metrics.get("right_tcp_final_xyz_m") or replay_metrics.get("right_tcp_final_xyz_m"),
        "best_policy": evaluation.get("best_policy"),
        "best_policy_score": ((best_result or {}).get("reward") or {}).get("total_score"),
    }


def _best_policy_result(evaluation: dict) -> dict | None:
    best_policy = evaluation.get("best_policy")
    for result in evaluation.get("results", []):
        if result.get("policy_backend") == best_policy:
            return result
    return None


def _add_status_check(checks: list[dict], name: str, passed: bool, reason: str) -> None:
    checks.append({"name": name, "status": "passed" if passed else "failed", "reason": "ok" if passed else reason})


def _add_required_metric(checks: list[dict], name: str, value: Any) -> None:
    passed = value is not None and value != []
    checks.append({"name": name, "status": "passed" if passed else "failed", "value": value, "reason": "ok" if passed else f"{name} is missing"})


def _add_metric_max(checks: list[dict], name: str, value: Any, maximum: float | int | None) -> None:
    if maximum is None:
        checks.append({"name": name, "status": "skipped", "value": value, "reason": "threshold disabled"})
        return
    try:
        numeric = float(value)
    except (TypeError, ValueError):
        checks.append({"name": name, "status": "failed", "value": value, "reason": f"{name} is missing"})
        return
    passed = numeric <= float(maximum)
    checks.append(
        {
            "name": name,
            "status": "passed" if passed else "failed",
            "value": numeric,
            "limit": maximum,
            "reason": "ok" if passed else f"{name} {numeric:.6f} exceeds {maximum}",
        }
    )


def _add_metric_min(checks: list[dict], name: str, value: Any, minimum: float | int) -> None:
    try:
        numeric = float(value)
    except (TypeError, ValueError):
        checks.append({"name": name, "status": "failed", "value": value, "reason": f"{name} is missing"})
        return
    passed = numeric >= float(minimum)
    checks.append(
        {
            "name": name,
            "status": "passed" if passed else "failed",
            "value": numeric,
            "limit": minimum,
            "reason": "ok" if passed else f"{name} {numeric:.6f} below {minimum}",
        }
    )


def _add_collision_checks(checks: list[dict], metrics: dict, thresholds: VerificationThresholds, prefix: str) -> None:
    _add_metric_max(checks, f"{prefix}_table_collision_count", metrics.get("table_collision_count"), thresholds.max_table_collision_count)
    _add_metric_max(checks, f"{prefix}_object_collision_count", metrics.get("object_collision_count"), thresholds.max_object_collision_count)
    _add_metric_max(checks, f"{prefix}_self_collision_count", metrics.get("self_collision_count"), thresholds.max_self_collision_count)
    _add_metric_max(checks, f"{prefix}_max_contact_force", metrics.get("max_contact_force"), thresholds.max_contact_force)
