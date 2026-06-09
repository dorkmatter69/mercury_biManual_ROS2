import importlib.util
import json
import time
import uuid
from pathlib import Path

from fastapi import APIRouter

from .ik import solve_arm_ik
from .moveit_backend import moveit_available, moveit_unavailable_result
from .mujoco_replay import replay_trajectory
from .ompl_backend import ompl_available, plan_dual_joint_ompl_rrtconnect
from .planner import plan_dual_joint_lerp, plan_joint_lerp, plan_scene_candidate_lerp, scene_candidate_names
from .scenes import SCENES, scene
from .schemas import (
    BenchmarkRequest,
    DualJointWaypoint,
    PlanDualPoseRequest,
    PlanDualJointRequest,
    PlanJointRequest,
    PlanResponse,
    PlannedTrajectory,
    PosePlanRequest,
    ReplayCommandRequest,
    SceneAwarePlanRequest,
    ValidateTrajectoryRequest,
)
from .validators import validate_trajectory


router = APIRouter(prefix="/planning/mercury", tags=["Mercury planning"])
ROOT = Path(__file__).resolve().parents[3]
RUNS_DIR = ROOT / "runs" / "planning_mercury"
@router.get("/backends")
def planning_backends() -> dict:
    ompl_ok, ompl_reason = ompl_available()
    moveit_ok, moveit_reason = moveit_available()
    return {
        "robot_id": "mercury_b1",
        "backends": [
            {
                "id": "joint_lerp",
                "available": True,
                "type": "planner",
                "description": "Deterministic single-arm linear interpolation in 7-DOF joint space.",
            },
            {
                "id": "dual_joint_lerp",
                "available": True,
                "type": "planner",
                "description": "Deterministic synchronized dual-arm linear interpolation in joint space.",
            },
            {
                "id": "scene_candidate_lerp",
                "available": True,
                "type": "planner",
                "description": "Deterministic scene-aware candidate planner scored by MuJoCo contact metrics.",
            },
            {
                "id": "mujoco_validate",
                "available": importlib.util.find_spec("mujoco") is not None,
                "type": "validator_replay",
                "model": "mercury/sim/mujoco/mercury_b1_simplified.xml",
            },
            {
                "id": "ompl_rrtconnect",
                "available": ompl_ok,
                "type": "planner",
                "description": "Feature-detected OMPL RRTConnect planner in synchronized 14-DOF dual-arm joint space.",
                "reason": ompl_reason,
            },
            {
                "id": "moveit_rrtconnect",
                "available": moveit_ok,
                "type": "planner_ros2",
                "description": "Feature-detected ROS2 MoveIt RRTConnect path for RViz visual execution.",
                "reason": moveit_reason,
            },
        ],
    }


@router.get("/scenes")
def planning_scenes() -> dict:
    return {"status": "accepted", "scenes": list(SCENES.values())}


@router.post("/plan-joint", response_model=PlanResponse)
def plan_joint(request: PlanJointRequest) -> PlanResponse:
    trajectory = plan_joint_lerp(request)
    validation = validate_trajectory(
        trajectory,
        safety=request.safety,
        speed=request.speed,
        motion_limits=request.motion_limits,
    )
    if not validation["accepted"]:
        return PlanResponse(
            status="rejected",
            planner="joint_lerp",
            robot_id=request.robot_id,
            trajectory=None,
            validation=validation,
            reason=validation["reason"],
            violations=validation["violations"],
        )
    return PlanResponse(status="accepted", planner="joint_lerp", robot_id=request.robot_id, trajectory=trajectory, validation=validation)


@router.post("/plan-dual-joint", response_model=PlanResponse)
def plan_dual_joint(request: PlanDualJointRequest) -> PlanResponse:
    if request.backend == "ompl_rrtconnect":
        trajectory, planner_info = plan_dual_joint_ompl_rrtconnect(request)
        if trajectory is None:
            return PlanResponse(
                status="rejected",
                planner="ompl_rrtconnect",
                robot_id=request.robot_id,
                trajectory=None,
                validation=planner_info,
                reason=planner_info["reason"],
                violations=[planner_info["reason"]],
            )
    elif request.backend == "moveit_rrtconnect":
        planner_info = moveit_unavailable_result()
        return PlanResponse(
            status="rejected",
            planner="moveit_rrtconnect",
            robot_id=request.robot_id,
            trajectory=None,
            validation=planner_info,
            reason=planner_info["reason"],
            violations=[planner_info["reason"]],
        )
    else:
        trajectory = plan_dual_joint_lerp(request)
        planner_info = {"planner": "dual_joint_lerp"}
    validation = validate_trajectory(
        trajectory,
        safety=request.safety,
        speed=request.speed,
        motion_limits=request.motion_limits,
    )
    if not validation["accepted"]:
        return PlanResponse(
            status="rejected",
            planner="dual_joint_lerp",
            robot_id=request.robot_id,
            trajectory=None,
            validation=validation,
            reason=validation["reason"],
            violations=validation["violations"],
        )
    return PlanResponse(
        status="accepted",
        planner=trajectory.planner,
        robot_id=request.robot_id,
        trajectory=trajectory,
        validation={**validation, "planner_backend": planner_info},
    )


@router.post("/plan-pose", response_model=PlanResponse)
def plan_pose(request: PosePlanRequest) -> PlanResponse:
    ik = solve_arm_ik(request.arm, request.target_pose, seeds=[request.start_angles_deg] if request.start_angles_deg else None)
    if ik["status"] != "accepted":
        return PlanResponse(
            status="rejected",
            planner="pose_numeric_ik_v1",
            robot_id=request.robot_id,
            reason=ik["reason"],
            violations=[ik["reason"]],
            validation={"ik": ik},
        )

    trajectory = plan_joint_lerp(
        PlanJointRequest(
            robot_id=request.robot_id,
            arm=request.arm,
            start_angles_deg=request.start_angles_deg or [0.0] * 7,
            goal_angles_deg=ik["solutions"][0]["angles_deg"],
            duration_s=request.duration_s,
            waypoint_count=request.waypoint_count,
            speed=request.speed,
            safety=request.safety,
            motion_limits=request.motion_limits,
            scene_id=request.scene_id,
        )
    )
    validation = validate_trajectory(
        trajectory,
        safety=request.safety,
        speed=request.speed,
        motion_limits=request.motion_limits,
    )
    validation["ik"] = ik
    if not validation["accepted"]:
        return PlanResponse(
            status="rejected",
            planner="pose_numeric_ik_v1",
            robot_id=request.robot_id,
            trajectory=None,
            validation=validation,
            reason=validation["reason"],
            violations=validation["violations"],
        )
    return PlanResponse(
        status="accepted",
        planner="pose_numeric_ik_v1",
        robot_id=request.robot_id,
        trajectory=trajectory,
        validation=validation,
    )


@router.post("/plan-dual-pose")
def plan_dual_pose(request: PlanDualPoseRequest) -> dict:
    left_ik = solve_arm_ik("left", request.left_target_pose, seeds=[request.start_left_angles_deg])
    right_ik = solve_arm_ik("right", request.right_target_pose, seeds=[request.start_right_angles_deg])
    if left_ik["status"] != "accepted" or right_ik["status"] != "accepted":
        return {
            "artifact_type": "PosePlannerReport",
            "schema_version": "mercury_pose_planning_v1",
            "status": "rejected",
            "planner": "dual_pose_numeric_ik_v1",
            "robot_id": request.robot_id,
            "scene_id": request.scene_id,
            "ik": {"left": left_ik, "right": right_ik},
            "reason": "one or more target poses are unreachable",
            "violations": [item["reason"] for item in (left_ik, right_ik) if item["status"] != "accepted"],
        }

    scene_request = SceneAwarePlanRequest(
        robot_id=request.robot_id,
        start_left_angles_deg=request.start_left_angles_deg,
        goal_left_angles_deg=left_ik["solutions"][0]["angles_deg"],
        start_right_angles_deg=request.start_right_angles_deg,
        goal_right_angles_deg=right_ik["solutions"][0]["angles_deg"],
        duration_s=request.duration_s,
        waypoint_count=request.waypoint_count,
        speed=request.speed,
        safety=request.safety,
        motion_limits=request.motion_limits,
        scene_id=request.scene_id,
        candidate_count=request.candidate_count,
        run_mujoco=request.run_mujoco,
        sample_stride=request.sample_stride,
        run_id=request.run_id or f"pose_plan_{time.strftime('%Y%m%d_%H%M%S')}_{uuid.uuid4().hex[:8]}",
    )
    scene_report = plan_scene_aware(scene_request)
    report = {
        **scene_report,
        "artifact_type": "PosePlannerReport",
        "schema_version": "mercury_pose_planning_v1",
        "planner": "dual_pose_numeric_ik_v1",
        "target_poses": {
            "left": request.left_target_pose,
            "right": request.right_target_pose,
        },
        "ik": {
            "left": left_ik,
            "right": right_ik,
        },
    }
    if scene_report.get("artifacts", {}).get("scene_plan_report"):
        pose_report_path = Path(scene_report["artifacts"]["scene_plan_report"]).with_name("pose_plan_report.json")
        _write_json(pose_report_path, report)
        report["artifacts"] = {**scene_report.get("artifacts", {}), "pose_plan_report": str(pose_report_path)}
        report["rviz_replay_command"] = (
            f"make mercury-rviz-scene-replay REPORT=runs/planning_mercury/{scene_request.run_id}/pose_plan_report.json"
        )
        _write_json(pose_report_path, report)
    return report


@router.post("/validate-trajectory")
def validate_planned_trajectory(request: ValidateTrajectoryRequest) -> dict:
    validation = validate_trajectory(
        request.trajectory,
        safety=request.safety,
        speed=request.speed,
        motion_limits=request.motion_limits,
    )
    if request.run_mujoco and validation["accepted"]:
        try:
            validation["mujoco"] = replay_trajectory(request.trajectory, scene_id=request.scene_id)
        except RuntimeError as exc:
            validation["status"] = "rejected"
            validation["accepted"] = False
            validation["violations"].append(str(exc))
            validation["reason"] = "; ".join(validation["violations"])
    return validation


@router.post("/replay-command")
def replay_command(request: ReplayCommandRequest) -> dict:
    validation = validate_trajectory(request.trajectory, motion_limits=request.motion_limits)
    if not validation["accepted"]:
        return {
            "status": "rejected",
            "validation": validation,
            "reason": validation["reason"],
        }
    try:
        metrics = replay_trajectory(
            request.trajectory,
            run_id=request.run_id,
            sample_stride=request.sample_stride,
            scene_id=request.scene_id,
        )
    except RuntimeError as exc:
        return {
            "status": "rejected",
            "validation": validation,
            "reason": str(exc),
            "violations": [str(exc)],
        }
    return {"status": "accepted", "validation": validation, "mujoco": metrics}


@router.post("/plan-scene-aware")
def plan_scene_aware(request: SceneAwarePlanRequest) -> dict:
    try:
        scene_info = scene(request.scene_id)
    except KeyError:
        return {
            "status": "rejected",
            "planner": request.backend,
            "reason": f"unknown scene_id: {request.scene_id}",
            "violations": [f"unknown scene_id: {request.scene_id}"],
        }

    run_id = request.run_id or f"scene_plan_{time.strftime('%Y%m%d_%H%M%S')}_{uuid.uuid4().hex[:8]}"
    output_dir = RUNS_DIR / run_id
    output_dir.mkdir(parents=True, exist_ok=True)
    candidate_results = []

    for candidate in scene_candidate_names()[: request.candidate_count]:
        started = time.perf_counter()
        result = {
            "candidate": candidate,
            "status": "rejected",
            "planning_time_ms": 0.0,
            "collision_cost": None,
            "tracking_error_rad": None,
        }
        try:
            trajectory = plan_scene_candidate_lerp(request, candidate)
        except ValueError as exc:
            result["reason"] = str(exc)
            candidate_results.append(result)
            continue

        result["planning_time_ms"] = round((time.perf_counter() - started) * 1000.0, 4)
        validation = validate_trajectory(
            trajectory,
            safety=request.safety,
            speed=request.speed,
            motion_limits=request.motion_limits,
        )
        result.update(
            {
                "trajectory_id": trajectory.trajectory_id,
                "trajectory_duration_s": trajectory.duration_s,
                "waypoint_count": trajectory.waypoint_count,
                "validation_status": validation["status"],
                "violations": validation.get("violations", []),
            }
        )
        if not validation["accepted"]:
            result["reason"] = validation["reason"]
            candidate_results.append(result)
            continue

        result["status"] = "accepted"
        result["trajectory"] = _dump_model(trajectory)
        if request.run_mujoco:
            replay = replay_trajectory(
                trajectory,
                run_id=f"{run_id}_{candidate}",
                sample_stride=request.sample_stride,
                scene_id=request.scene_id,
            )
            cost = _scene_collision_cost(replay)
            result.update(
                {
                    "mujoco_replay_status": replay["status"],
                    "collision_cost": cost,
                    "tracking_error_rad": replay["max_abs_joint_error_rad"],
                    "contact_count": replay["contact_count"],
                    "contact_pairs": replay["contact_pairs"],
                    "table_collision_count": replay["table_collision_count"],
                    "object_collision_count": replay["object_collision_count"],
                    "obstacle_collision_count": replay["obstacle_collision_count"],
                    "forbidden_zone_collision_count": replay["forbidden_zone_collision_count"],
                    "self_collision_count": replay["self_collision_count"],
                    "artifacts": replay["artifacts"],
                }
            )
        else:
            result["collision_cost"] = 0.0
        candidate_results.append(result)

    accepted = [item for item in candidate_results if item.get("status") == "accepted"]
    selected = min(
        accepted,
        key=lambda item: (
            float(item.get("collision_cost") or 0.0),
            float(item.get("tracking_error_rad") or 0.0),
        ),
        default=None,
    )
    report = {
        "artifact_type": "ScenePlannerReport",
        "schema_version": "mercury_scene_planning_v1",
        "status": "accepted" if selected else "rejected",
        "planner": request.backend,
        "robot_id": request.robot_id,
        "scene": scene_info,
        "scene_id": request.scene_id,
        "run_id": run_id,
        "candidate_count": len(candidate_results),
        "selected_candidate": selected.get("candidate") if selected else None,
        "selection_policy": request.selection_policy,
        "candidate_results": candidate_results,
        "trajectory": selected.get("trajectory") if selected else None,
        "selected_trajectory": selected.get("trajectory") if selected else None,
        "reason": None if selected else "no scene-aware candidate passed validation and replay",
    }
    artifacts_dir = output_dir / "artifacts"
    selected_path = artifacts_dir / "selected_trajectory.json"
    report_path = output_dir / "scene_plan_report.json"
    if selected:
        _write_json(selected_path, {"artifact_type": "TrajectoryPlan", "trajectory": selected["trajectory"]})
    _write_json(report_path, report)
    report["artifacts"] = {
        "scene_plan_report": str(report_path),
        "selected_trajectory": str(selected_path) if selected else None,
    }
    report["rviz_replay_command"] = f"make mercury-gazebo-b1-replay REPORT=runs/planning_mercury/{run_id}/scene_plan_report.json"
    _write_json(report_path, report)
    return report


@router.post("/benchmark")
def benchmark_planners(request: BenchmarkRequest) -> dict:
    started = time.perf_counter()
    run_id = request.run_id or f"benchmark_{time.strftime('%Y%m%d_%H%M%S')}_{uuid.uuid4().hex[:8]}"
    results = []

    for backend in request.backends:
        backend_started = time.perf_counter()
        result = {
            "planner_backend": backend,
            "status": "not_implemented",
            "planning_time_ms": 0.0,
            "trajectory_duration_s": None,
            "waypoint_count": 0,
            "validation_status": "not_run",
            "mujoco_replay_status": "not_run",
            "max_tracking_error_rad": None,
            "collision_count": None,
        }
        trajectory = None
        if backend == "dual_joint_lerp":
            trajectory = plan_dual_joint_lerp(request)
        elif backend == "joint_lerp":
            trajectory = _compose_dual_from_single_lerp(request)
        elif backend == "ompl_rrtconnect":
            trajectory, planner_info = plan_dual_joint_ompl_rrtconnect(request)
            result["planner_info"] = planner_info
            if trajectory is None:
                result["status"] = planner_info.get("status", "unavailable")
                result["reason"] = planner_info["reason"]
        elif backend == "moveit_rrtconnect":
            planner_info = moveit_unavailable_result()
            result["planner_info"] = planner_info
            result["status"] = planner_info["status"]
            result["reason"] = planner_info["reason"]
        elif backend in {"ompl_rrtconnect_stub", "future_moveit", "future_imle"}:
            result["reason"] = f"{backend} is reserved behind the stable planner API contract"
        else:
            result["status"] = "rejected"
            result["reason"] = f"unknown benchmark backend: {backend}"

        result["planning_time_ms"] = round((time.perf_counter() - backend_started) * 1000.0, 4)
        if trajectory is None:
            results.append(result)
            continue

        validation = validate_trajectory(
            trajectory,
            safety=request.safety,
            speed=request.speed,
            motion_limits=request.motion_limits,
        )
        result.update(
            {
                "status": "accepted" if validation["accepted"] else "rejected",
                "trajectory_id": trajectory.trajectory_id,
                "trajectory_duration_s": trajectory.duration_s,
                "waypoint_count": trajectory.waypoint_count,
                "validation_status": validation["status"],
                "motion_metrics": validation.get("motion_metrics"),
                "violations": validation.get("violations", []),
            }
        )
        if request.run_mujoco and validation["accepted"]:
            replay = replay_trajectory(
                trajectory,
                run_id=f"{run_id}_{backend}",
                sample_stride=request.sample_stride,
            )
            result.update(
                {
                    "mujoco_replay_status": replay["status"],
                    "max_tracking_error_rad": replay["max_abs_joint_error_rad"],
                "collision_count": replay["contact_count"],
                "contact_pairs": replay["contact_pairs"],
                "table_collision_count": replay["table_collision_count"],
                "object_collision_count": replay["object_collision_count"],
                "obstacle_collision_count": replay.get("obstacle_collision_count", 0),
                "forbidden_zone_collision_count": replay.get("forbidden_zone_collision_count", 0),
                "self_collision_count": replay["self_collision_count"],
                "artifacts": replay["artifacts"],
                }
            )
        results.append(result)

    report = {
        "artifact_type": "PlannerBenchmarkReport",
        "schema_version": "mercury_planning_v1",
        "status": "complete",
        "robot_id": request.robot_id,
        "scene_id": request.scene_id,
        "run_id": run_id,
        "backend_count": len(results),
        "wall_time_ms": round((time.perf_counter() - started) * 1000.0, 4),
        "results": results,
    }
    report_path = RUNS_DIR / run_id / "benchmark_report.json"
    _write_json(report_path, report)
    report["artifacts"] = {"benchmark_report": str(report_path)}
    return report


def _compose_dual_from_single_lerp(request: BenchmarkRequest) -> PlannedTrajectory:
    left = plan_joint_lerp(
        PlanJointRequest(
            robot_id=request.robot_id,
            arm="left",
            start_angles_deg=request.start_left_angles_deg,
            goal_angles_deg=request.goal_left_angles_deg,
            duration_s=request.duration_s,
            waypoint_count=request.waypoint_count,
            speed=request.speed,
            safety=request.safety,
            motion_limits=request.motion_limits,
            scene_id=request.scene_id,
        )
    )
    right = plan_joint_lerp(
        PlanJointRequest(
            robot_id=request.robot_id,
            arm="right",
            start_angles_deg=request.start_right_angles_deg,
            goal_angles_deg=request.goal_right_angles_deg,
            duration_s=request.duration_s,
            waypoint_count=request.waypoint_count,
            speed=request.speed,
            safety=request.safety,
            motion_limits=request.motion_limits,
            scene_id=request.scene_id,
        )
    )
    waypoints = [
        DualJointWaypoint(
            index=index,
            t=left_waypoint.t,
            left_angles_deg=left_waypoint.angles_deg,
            right_angles_deg=right_waypoint.angles_deg,
        )
        for index, (left_waypoint, right_waypoint) in enumerate(zip(left.waypoints, right.waypoints, strict=True))
    ]
    return PlannedTrajectory(
        trajectory_id=f"traj_{uuid.uuid4().hex}",
        robot_id=request.robot_id,
        planner="joint_lerp",
        arm="dual",
        duration_s=request.duration_s,
        waypoint_count=len(waypoints),
        waypoints=waypoints,
    )


def _write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        json.dump(payload, handle, indent=2, sort_keys=True)
        handle.write("\n")


def _scene_collision_cost(metrics: dict) -> float:
    return float(
        1000 * int(metrics.get("self_collision_count") or 0)
        + 100 * int(metrics.get("forbidden_zone_collision_count") or 0)
        + 40 * int(metrics.get("obstacle_collision_count") or 0)
        + 5 * int(metrics.get("object_collision_count") or 0)
        + int(metrics.get("table_collision_count") or 0)
        + 10 * float(metrics.get("max_abs_joint_error_rad") or 0.0)
    )


def _dump_model(model) -> dict:
    if hasattr(model, "model_dump"):
        return model.model_dump(mode="json")
    return model.dict()
