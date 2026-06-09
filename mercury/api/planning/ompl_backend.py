from __future__ import annotations

import math
import time
import uuid

from mercury.api.robotics.schemas import MERCURY_JOINT_LIMITS_DEG

from .schemas import DualJointWaypoint, PlanDualJointRequest, PlannedTrajectory


def ompl_available() -> tuple[bool, str | None]:
    try:
        from ompl import base, geometric  # noqa: F401
    except Exception as exc:
        return False, f"Python OMPL bindings unavailable: {exc}"
    return True, None


def plan_dual_joint_ompl_rrtconnect(request: PlanDualJointRequest) -> tuple[PlannedTrajectory | None, dict]:
    available, reason = ompl_available()
    if not available:
        return None, {
            "status": "unavailable",
            "reason": reason,
            "planner": "ompl_rrtconnect",
        }

    from ompl import base as ob
    from ompl import geometric as og

    started = time.perf_counter()
    start = _dual_angles(request.start_left_angles_deg, request.start_right_angles_deg)
    goal = _dual_angles(request.goal_left_angles_deg, request.goal_right_angles_deg)

    space = ob.RealVectorStateSpace(14)
    bounds = ob.RealVectorBounds(14)
    for index, (lower, upper) in enumerate(_dual_limits_rad()):
        bounds.setLow(index, lower)
        bounds.setHigh(index, upper)
    space.setBounds(bounds)

    setup = og.SimpleSetup(space)
    setup.setStateValidityChecker(ob.StateValidityCheckerFn(lambda state: _state_is_valid(state)))

    start_state = ob.State(space)
    goal_state = ob.State(space)
    for index, value in enumerate(start):
        start_state[index] = value
    for index, value in enumerate(goal):
        goal_state[index] = value
    setup.setStartAndGoalStates(start_state, goal_state)

    planner = og.RRTConnect(setup.getSpaceInformation())
    setup.setPlanner(planner)
    solved = setup.solve(2.0)
    if not solved:
        return None, {
            "status": "rejected",
            "reason": "OMPL RRTConnect did not find a path within 2.0 seconds",
            "planner": "ompl_rrtconnect",
            "planning_time_ms": round((time.perf_counter() - started) * 1000.0, 4),
        }

    path = setup.getSolutionPath()
    path.interpolate(max(int(request.waypoint_count), 2))
    states = path.getStates()
    waypoints = []
    state_count = len(states)
    for waypoint_index, state in enumerate(states):
        alpha = waypoint_index / max(state_count - 1, 1)
        values = [math.degrees(float(state[joint_index])) for joint_index in range(14)]
        waypoints.append(
            DualJointWaypoint(
                index=waypoint_index,
                t=round(request.duration_s * alpha, 5),
                left_angles_deg=[round(value, 5) for value in values[:7]],
                right_angles_deg=[round(value, 5) for value in values[7:]],
            )
        )

    trajectory = PlannedTrajectory(
        trajectory_id=f"traj_{uuid.uuid4().hex}",
        robot_id=request.robot_id,
        planner="ompl_rrtconnect",
        arm="dual",
        duration_s=request.duration_s,
        waypoint_count=len(waypoints),
        waypoints=waypoints,
    )
    return trajectory, {
        "status": "accepted",
        "reason": "OMPL RRTConnect solution found",
        "planner": "ompl_rrtconnect",
        "planning_time_ms": round((time.perf_counter() - started) * 1000.0, 4),
        "raw_state_count": state_count,
    }


def _dual_angles(left: list[float], right: list[float]) -> list[float]:
    return [math.radians(float(value)) for value in [*left, *right]]


def _dual_limits_rad() -> list[tuple[float, float]]:
    limits = [MERCURY_JOINT_LIMITS_DEG[index] for index in range(1, 8)]
    return [(math.radians(lower), math.radians(upper)) for lower, upper in [*limits, *limits]]


def _state_is_valid(state) -> bool:
    for index, (lower, upper) in enumerate(_dual_limits_rad()):
        value = float(state[index])
        if value < lower or value > upper or not math.isfinite(value):
            return False
    return True
