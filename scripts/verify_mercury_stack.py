#!/usr/bin/env python3
import argparse
import json
import sys
import time
import uuid
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from mercury.api.control.router import mercury_control_rollout, mercury_policy_evaluation
from mercury.api.control.schemas import (
    MercuryControlLimits,
    MercuryControlRolloutRequest,
    MercuryControlState,
    MercuryPolicyEvaluationRequest,
)
from mercury.api.planning.router import benchmark_planners, plan_dual_joint, replay_command
from mercury.api.planning.schemas import BenchmarkRequest, PlanDualJointRequest, ReplayCommandRequest
from mercury.api.verification.reports import (
    VerificationThresholds,
    evaluate_verification_report,
    summarize_verification_report,
)


DEFAULT_LEFT_START = [0, 20, 0, -20, 0, 30, 0]
DEFAULT_LEFT_GOAL = [-20, 40, 10, -40, 20, 60, 5]
DEFAULT_RIGHT_START = [0, 20, 0, -20, 0, 30, 0]
DEFAULT_RIGHT_GOAL = [20, 40, -10, -40, -20, 60, -5]


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify Mercury planner, MuJoCo replay, MPC, and residual policy stack.")
    parser.add_argument("--run-id", default=None)
    parser.add_argument("--output-root", default=str(ROOT / "runs" / "mercury_verification"))
    parser.add_argument("--skip-mujoco", action="store_true", help="Only run schema/planner checks; skip MuJoCo replay and control rollouts.")
    parser.add_argument("--sample-stride", type=int, default=25)
    parser.add_argument("--max-replay-tracking-error-rad", type=float, default=VerificationThresholds.max_replay_tracking_error_rad)
    parser.add_argument("--max-control-tracking-error-rad", type=float, default=VerificationThresholds.max_control_tracking_error_rad)
    parser.add_argument("--max-table-collision-count", type=int, default=VerificationThresholds.max_table_collision_count)
    parser.add_argument("--max-object-collision-count", type=int, default=VerificationThresholds.max_object_collision_count)
    parser.add_argument("--max-self-collision-count", type=int, default=VerificationThresholds.max_self_collision_count)
    parser.add_argument("--max-contact-force", type=float, default=None)
    parser.add_argument("--min-best-policy-score", type=float, default=VerificationThresholds.min_best_policy_score)
    args = parser.parse_args()
    thresholds = VerificationThresholds(
        max_replay_tracking_error_rad=args.max_replay_tracking_error_rad,
        max_control_tracking_error_rad=args.max_control_tracking_error_rad,
        max_table_collision_count=args.max_table_collision_count,
        max_object_collision_count=args.max_object_collision_count,
        max_self_collision_count=args.max_self_collision_count,
        max_contact_force=args.max_contact_force,
        min_best_policy_score=args.min_best_policy_score,
    )

    run_id = args.run_id or f"verify_{time.strftime('%Y%m%d_%H%M%S')}_{uuid.uuid4().hex[:8]}"
    output_dir = Path(args.output_root) / run_id
    output_dir.mkdir(parents=True, exist_ok=True)

    plan_request = PlanDualJointRequest(
        start_left_angles_deg=DEFAULT_LEFT_START,
        goal_left_angles_deg=DEFAULT_LEFT_GOAL,
        start_right_angles_deg=DEFAULT_RIGHT_START,
        goal_right_angles_deg=DEFAULT_RIGHT_GOAL,
        duration_s=1.5,
        waypoint_count=6,
    )

    report = {
        "artifact_type": "MercuryVerificationReport",
        "schema_version": "mercury_verification_v1",
        "status": "running",
        "run_id": run_id,
        "mode": {"skip_mujoco": args.skip_mujoco},
        "steps": {},
        "artifacts": {},
    }

    plan_response = plan_dual_joint(plan_request)
    report["steps"]["plan_dual_joint"] = _model_dump(plan_response)
    if plan_response.status != "accepted" or plan_response.trajectory is None:
        report["status"] = "rejected"
        report["reason"] = plan_response.reason or "planner did not return a trajectory"
        return _finish(report, output_dir, thresholds, 1)

    trajectory = plan_response.trajectory

    benchmark_request = BenchmarkRequest(
        **{
            **plan_request.model_dump(),
            "run_id": f"{run_id}_benchmark",
            "run_mujoco": not args.skip_mujoco,
            "sample_stride": args.sample_stride,
            "backends": ["joint_lerp", "dual_joint_lerp", "ompl_rrtconnect", "moveit_rrtconnect"],
        }
    )
    benchmark = benchmark_planners(benchmark_request)
    report["steps"]["planner_benchmark"] = benchmark

    if not args.skip_mujoco:
        replay = replay_command(
            ReplayCommandRequest(
                trajectory=trajectory,
                run_id=f"{run_id}_replay",
                sample_stride=args.sample_stride,
            )
        )
        report["steps"]["mujoco_replay"] = replay
        if replay.get("status") != "accepted":
            report["status"] = "rejected"
            report["reason"] = replay.get("reason", "MuJoCo replay failed")
            return _finish(report, output_dir, thresholds, 1)

        rollout = mercury_control_rollout(
            MercuryControlRolloutRequest(
                trajectory=trajectory,
                initial_state=MercuryControlState(
                    left_angles_deg=DEFAULT_LEFT_START,
                    right_angles_deg=DEFAULT_RIGHT_START,
                ),
                control_limits=MercuryControlLimits(max_step_deg=3.0),
                dt=0.1,
                sample_stride=2,
                run_id=f"{run_id}_mpc_rollout",
                contact_events=[
                    {"t": 0.4, "contact_state": "SOFT_CONTACT"},
                    {"t": 0.9, "contact_state": "JAMMED"},
                ],
            )
        )
        report["steps"]["mpc_rollout"] = _model_dump(rollout)
        if rollout.status != "complete":
            report["status"] = "rejected"
            report["reason"] = rollout.reason or "MPC rollout failed"
            return _finish(report, output_dir, thresholds, 1)

        evaluation = mercury_policy_evaluation(
            MercuryPolicyEvaluationRequest(
                trajectory=trajectory,
                initial_state=MercuryControlState(
                    left_angles_deg=DEFAULT_LEFT_START,
                    right_angles_deg=DEFAULT_RIGHT_START,
                ),
                control_limits=MercuryControlLimits(max_step_deg=3.0),
                dt=0.1,
                sample_stride=2,
                run_id=f"{run_id}_policy_eval",
                policy_backends=["mpc_residual_v1", "mpc_only", "learned_policy_stub"],
                contact_events=[
                    {"t": 0.4, "contact_state": "SOFT_CONTACT"},
                    {"t": 0.9, "contact_state": "JAMMED"},
                ],
            )
        )
        report["steps"]["policy_evaluation"] = _model_dump(evaluation)
        if evaluation.status != "complete":
            report["status"] = "rejected"
            report["reason"] = evaluation.reason or "policy evaluation failed"
            return _finish(report, output_dir, thresholds, 1)

    report["status"] = "complete"
    return _finish(report, output_dir, thresholds, 0)


def _finish(report: dict, output_dir: Path, thresholds: VerificationThresholds, exit_code: int) -> int:
    artifact_paths = _collect_artifact_paths(report)
    report["artifact_checks"] = [
        {"path": path, "exists": Path(path).exists()}
        for path in sorted(artifact_paths)
        if path
    ]
    report_path = output_dir / "verification_report.json"
    summary_path = output_dir / "verification_summary.json"
    summary_text_path = output_dir / "verification_summary.txt"
    report["artifacts"]["verification_report"] = str(report_path)
    report["artifacts"]["verification_summary"] = str(summary_path)
    report["artifacts"]["verification_summary_text"] = str(summary_text_path)
    verification = evaluate_verification_report(report, thresholds)
    if exit_code == 0 and verification["status"] != "passed":
        report["status"] = "rejected"
        report["reason"] = "; ".join(verification["failure_reasons"])
        exit_code = 1
        verification = evaluate_verification_report(report, thresholds)
    report["verification"] = verification
    summary_text = summarize_verification_report(report, verification)
    _write_json(summary_path, verification)
    summary_text_path.write_text(summary_text + "\n", encoding="utf-8")
    _write_json(report_path, report)
    print(summary_text)
    print(json.dumps({"status": report["status"], "run_id": report["run_id"], "report": str(report_path), "summary": str(summary_path)}, indent=2))
    return exit_code


def _collect_artifact_paths(value) -> set[str]:
    paths: set[str] = set()
    if isinstance(value, dict):
        for key, item in value.items():
            if key in {"artifacts", "artifact_paths"}:
                paths.update(str(path) for path in _flatten_paths(item))
            else:
                paths.update(_collect_artifact_paths(item))
    elif isinstance(value, list):
        for item in value:
            paths.update(_collect_artifact_paths(item))
    return paths


def _flatten_paths(value):
    if isinstance(value, dict):
        for item in value.values():
            yield from _flatten_paths(item)
    elif isinstance(value, list):
        for item in value:
            yield from _flatten_paths(item)
    elif isinstance(value, str):
        yield value


def _model_dump(value):
    if hasattr(value, "model_dump"):
        return value.model_dump(mode="json")
    return value


def _write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2, sort_keys=True)
        f.write("\n")


if __name__ == "__main__":
    raise SystemExit(main())
