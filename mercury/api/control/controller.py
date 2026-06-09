from mercury.api.planning.schemas import DualJointWaypoint, JointWaypoint, PlannedTrajectory
from mercury.api.planning.validators import validate_trajectory
from mercury.api.robotics.safety import MercurySafetyGate
from mercury.api.robotics.schemas import RobotAdapterCommand

from .schemas import (
    ContactState,
    MercuryControlLimits,
    MercuryControlPhase,
    MercuryControlState,
    MercuryControlStepRequest,
    MercuryControlStepResponse,
)


PHASES: list[MercuryControlPhase] = [
    "PICK_TOOL",
    "HOLD_OBJECT",
    "ENGAGE_TARGET",
    "PULL",
    "VERIFY",
    "RECOVER",
    "ABORT",
]


class MercurySkillExecutor:
    def next_phase(self, phase: MercuryControlPhase, contact_state: ContactState, progress: float) -> MercuryControlPhase:
        if contact_state == "EMERGENCY_STOP":
            return "ABORT"
        if contact_state == "JAMMED":
            return "RECOVER"
        if phase == "RECOVER" and contact_state == "FREE_SPACE":
            return "ENGAGE_TARGET"
        if phase == "PICK_TOOL" and progress >= 0.25:
            return "HOLD_OBJECT"
        if phase == "HOLD_OBJECT" and progress >= 0.45:
            return "ENGAGE_TARGET"
        if phase == "ENGAGE_TARGET" and progress >= 0.70:
            return "PULL"
        if phase == "PULL" and progress >= 0.95:
            return "VERIFY"
        return phase


class MercuryJointMPC:
    def compute_delta(self, state: MercuryControlState, trajectory: PlannedTrajectory, limits: MercuryControlLimits) -> dict:
        target = interpolate_trajectory(trajectory, state.t + 0.05)
        current = {"left": state.left_angles_deg, "right": state.right_angles_deg}
        return {
            "left": _bounded_delta(current["left"], target["left"], limits.max_step_deg),
            "right": _bounded_delta(current["right"], target["right"], limits.max_step_deg),
        }


class MercuryResidualPolicy:
    def compute(self, contact_state: ContactState, nominal_delta: dict, limits: MercuryControlLimits) -> dict:
        zero = {"left": [0.0] * 7, "right": [0.0] * 7}
        if contact_state in {"FREE_SPACE", "EMERGENCY_STOP"}:
            return zero
        scale = limits.residual_scale
        if contact_state == "SOFT_CONTACT":
            return {
                "left": [-value * scale for value in nominal_delta["left"]],
                "right": [-value * scale for value in nominal_delta["right"]],
            }
        if contact_state in {"JAMMED", "HIGH_FORCE"}:
            return {
                "left": [-value for value in nominal_delta["left"]],
                "right": [-value for value in nominal_delta["right"]],
            }
        return zero


class MercurySafetyProjection:
    def project(self, nominal_delta: dict, residual_delta: dict, contact_state: ContactState, limits: MercuryControlLimits) -> tuple[dict, str]:
        if contact_state == "EMERGENCY_STOP":
            return {"left": [0.0] * 7, "right": [0.0] * 7}, "EMERGENCY_STOP"

        safety_mode = "NORMAL"
        scale = 1.0
        if contact_state == "SOFT_CONTACT":
            safety_mode = "CONTACT"
            scale = limits.contact_scale
        elif contact_state in {"JAMMED", "HIGH_FORCE"}:
            safety_mode = "HIGH_FORCE"
            scale = limits.high_force_scale

        applied = {}
        for arm in ("left", "right"):
            values = []
            for nominal, residual in zip(nominal_delta[arm], residual_delta[arm], strict=True):
                value = (nominal + residual) * scale
                values.append(round(max(-limits.max_step_deg, min(limits.max_step_deg, value)), 6))
            applied[arm] = values
        return applied, safety_mode


def control_step(request: MercuryControlStepRequest) -> MercuryControlStepResponse:
    trajectory_validation = validate_trajectory(
        request.trajectory,
        safety=request.safety,
        speed=request.speed,
        motion_limits=request.motion_limits,
    )
    if not trajectory_validation["accepted"]:
        return MercuryControlStepResponse(
            status="rejected",
            phase=request.state.phase,
            safety_mode="VALIDATION_REJECTED",
            contact_state=request.state.contact_state,
            command=None,
            nominal_delta_deg={"left": [], "right": []},
            residual_delta_deg={"left": [], "right": []},
            applied_delta_deg={"left": [], "right": []},
            validation=trajectory_validation,
            reason=trajectory_validation["reason"],
            violations=trajectory_validation["violations"],
        )

    skill = MercurySkillExecutor()
    progress = min(max(request.state.t / max(request.trajectory.duration_s, 1e-9), 0.0), 1.0)
    phase = skill.next_phase(request.state.phase, request.state.contact_state, progress)
    nominal_delta = MercuryJointMPC().compute_delta(request.state, request.trajectory, request.control_limits)
    residual_delta = (
        MercuryResidualPolicy().compute(request.state.contact_state, nominal_delta, request.control_limits)
        if request.residual_enabled
        else {"left": [0.0] * 7, "right": [0.0] * 7}
    )
    applied_delta, safety_mode = MercurySafetyProjection().project(
        nominal_delta,
        residual_delta,
        request.state.contact_state,
        request.control_limits,
    )
    target = _apply_delta(request.state, applied_delta)
    command = RobotAdapterCommand(
        robot_id=request.robot_id,
        arm="dual",
        target_type="joint",
        left_angles_deg=target["left"],
        right_angles_deg=target["right"],
        speed=request.speed,
        source="mercury_control_mpc_dry_run",
        safety=request.safety,
    )
    decision = MercurySafetyGate().validate(command)
    validation = {
        **trajectory_validation,
        "command_safety": decision.model_dump(mode="json") if hasattr(decision, "model_dump") else decision.dict(),
    }
    if not decision.accepted:
        return MercuryControlStepResponse(
            status="rejected",
            phase=phase,
            safety_mode=safety_mode,
            contact_state=request.state.contact_state,
            command=None,
            nominal_delta_deg=nominal_delta,
            residual_delta_deg=residual_delta,
            applied_delta_deg=applied_delta,
            validation=validation,
            reason=decision.reason,
            violations=decision.violations,
        )

    return MercuryControlStepResponse(
        status="accepted",
        phase=phase,
        safety_mode=safety_mode,
        contact_state=request.state.contact_state,
        command=command.model_dump(mode="json") if hasattr(command, "model_dump") else command.dict(),
        nominal_delta_deg=nominal_delta,
        residual_delta_deg=residual_delta,
        applied_delta_deg=applied_delta,
        validation=validation,
    )


def interpolate_trajectory(trajectory: PlannedTrajectory, t: float) -> dict[str, list[float]]:
    if t <= trajectory.waypoints[0].t:
        return _waypoint_angles(trajectory, trajectory.waypoints[0])
    previous = trajectory.waypoints[0]
    for current in trajectory.waypoints[1:]:
        if t <= current.t:
            span = max(current.t - previous.t, 1e-9)
            alpha = (t - previous.t) / span
            start = _waypoint_angles(trajectory, previous)
            goal = _waypoint_angles(trajectory, current)
            return {
                arm: [
                    round(a + (b - a) * alpha, 6)
                    for a, b in zip(start[arm], goal[arm], strict=True)
                ]
                for arm in ("left", "right")
            }
        previous = current
    return _waypoint_angles(trajectory, trajectory.waypoints[-1])


def _waypoint_angles(trajectory: PlannedTrajectory, waypoint: JointWaypoint | DualJointWaypoint) -> dict[str, list[float]]:
    if trajectory.arm == "dual" and isinstance(waypoint, DualJointWaypoint):
        return {"left": list(waypoint.left_angles_deg), "right": list(waypoint.right_angles_deg)}
    if isinstance(waypoint, JointWaypoint):
        zeros = [0.0] * 7
        if waypoint.arm == "left":
            return {"left": list(waypoint.angles_deg), "right": zeros}
        return {"left": zeros, "right": list(waypoint.angles_deg)}
    return {"left": [0.0] * 7, "right": [0.0] * 7}


def _bounded_delta(current: list[float], target: list[float], max_step: float) -> list[float]:
    return [round(max(-max_step, min(max_step, target_value - current_value)), 6) for current_value, target_value in zip(current, target, strict=True)]


def _apply_delta(state: MercuryControlState, applied_delta: dict) -> dict[str, list[float]]:
    return {
        "left": [round(a + b, 6) for a, b in zip(state.left_angles_deg, applied_delta["left"], strict=True)],
        "right": [round(a + b, 6) for a, b in zip(state.right_angles_deg, applied_delta["right"], strict=True)],
    }

