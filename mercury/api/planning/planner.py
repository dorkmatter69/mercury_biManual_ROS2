import uuid

from .schemas import (
    DualJointWaypoint,
    JointWaypoint,
    PlanDualJointRequest,
    PlanJointRequest,
    PlannedTrajectory,
    SceneAwarePlanRequest,
)


def lerp_list(start: list[float], goal: list[float], alpha: float) -> list[float]:
    return [round(float(a) + (float(b) - float(a)) * alpha, 5) for a, b in zip(start, goal, strict=True)]


def plan_joint_lerp(request: PlanJointRequest) -> PlannedTrajectory:
    waypoints = []
    for index in range(request.waypoint_count):
        alpha = index / (request.waypoint_count - 1)
        t = round(request.duration_s * alpha, 5)
        waypoints.append(
            JointWaypoint(
                index=index,
                t=t,
                arm=request.arm,
                angles_deg=lerp_list(request.start_angles_deg, request.goal_angles_deg, alpha),
            )
        )
    return PlannedTrajectory(
        trajectory_id=f"traj_{uuid.uuid4().hex}",
        robot_id=request.robot_id,
        planner="joint_lerp",
        arm=request.arm,
        duration_s=request.duration_s,
        waypoint_count=len(waypoints),
        waypoints=waypoints,
    )


def plan_dual_joint_lerp(request: PlanDualJointRequest) -> PlannedTrajectory:
    waypoints = []
    for index in range(request.waypoint_count):
        alpha = index / (request.waypoint_count - 1)
        t = round(request.duration_s * alpha, 5)
        waypoints.append(
            DualJointWaypoint(
                index=index,
                t=t,
                left_angles_deg=lerp_list(request.start_left_angles_deg, request.goal_left_angles_deg, alpha),
                right_angles_deg=lerp_list(request.start_right_angles_deg, request.goal_right_angles_deg, alpha),
            )
        )
    return PlannedTrajectory(
        trajectory_id=f"traj_{uuid.uuid4().hex}",
        robot_id=request.robot_id,
        planner="dual_joint_lerp",
        arm="dual",
        duration_s=request.duration_s,
        waypoint_count=len(waypoints),
        waypoints=waypoints,
    )


def scene_candidate_names() -> list[str]:
    return [
        "straight",
        "left_elbow_up",
        "right_elbow_up",
        "dual_elbow_up",
        "wide_left_arc",
        "wide_right_arc",
    ]


def plan_scene_candidate_lerp(request: SceneAwarePlanRequest, candidate: str) -> PlannedTrajectory:
    if candidate == "straight":
        base = plan_dual_joint_lerp(request)
        return PlannedTrajectory(
            trajectory_id=base.trajectory_id,
            robot_id=base.robot_id,
            planner="scene_candidate_lerp",
            arm=base.arm,
            duration_s=base.duration_s,
            waypoint_count=base.waypoint_count,
            waypoints=base.waypoints,
        )

    left_mid = lerp_list(request.start_left_angles_deg, request.goal_left_angles_deg, 0.5)
    right_mid = lerp_list(request.start_right_angles_deg, request.goal_right_angles_deg, 0.5)
    left_mid, right_mid = _apply_candidate_bias(candidate, left_mid, right_mid)
    return _piecewise_dual_lerp(
        request,
        left_knots=[request.start_left_angles_deg, left_mid, request.goal_left_angles_deg],
        right_knots=[request.start_right_angles_deg, right_mid, request.goal_right_angles_deg],
    )


def _piecewise_dual_lerp(
    request: SceneAwarePlanRequest,
    left_knots: list[list[float]],
    right_knots: list[list[float]],
) -> PlannedTrajectory:
    waypoints = []
    for index in range(request.waypoint_count):
        alpha = index / (request.waypoint_count - 1)
        t = round(request.duration_s * alpha, 5)
        if alpha <= 0.5:
            segment_alpha = alpha / 0.5
            left = lerp_list(left_knots[0], left_knots[1], segment_alpha)
            right = lerp_list(right_knots[0], right_knots[1], segment_alpha)
        else:
            segment_alpha = (alpha - 0.5) / 0.5
            left = lerp_list(left_knots[1], left_knots[2], segment_alpha)
            right = lerp_list(right_knots[1], right_knots[2], segment_alpha)
        waypoints.append(DualJointWaypoint(index=index, t=t, left_angles_deg=left, right_angles_deg=right))
    return PlannedTrajectory(
        trajectory_id=f"traj_{uuid.uuid4().hex}",
        robot_id=request.robot_id,
        planner="scene_candidate_lerp",
        arm="dual",
        duration_s=request.duration_s,
        waypoint_count=len(waypoints),
        waypoints=waypoints,
    )


def _apply_candidate_bias(candidate: str, left: list[float], right: list[float]) -> tuple[list[float], list[float]]:
    left = list(left)
    right = list(right)
    if candidate == "left_elbow_up":
        left[1] += 18.0
        left[3] -= 18.0
        left[5] += 12.0
    elif candidate == "right_elbow_up":
        right[1] += 18.0
        right[3] -= 18.0
        right[5] += 12.0
    elif candidate == "dual_elbow_up":
        left[1] += 16.0
        left[3] -= 14.0
        right[1] += 16.0
        right[3] -= 14.0
    elif candidate == "wide_left_arc":
        left[0] -= 24.0
        left[2] += 16.0
        left[4] += 12.0
        right[0] += 8.0
    elif candidate == "wide_right_arc":
        right[0] += 24.0
        right[2] -= 16.0
        right[4] -= 12.0
        left[0] -= 8.0
    else:
        raise ValueError(f"unknown scene candidate: {candidate}")
    return left, right
