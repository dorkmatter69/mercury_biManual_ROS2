import math

from mercury.api.robotics.safety import MercurySafetyGate
from mercury.api.robotics.schemas import RobotAdapterCommand, SafetyContext

from .schemas import DualJointWaypoint, JointWaypoint, MotionLimits, PlannedTrajectory


def validate_trajectory(
    trajectory: PlannedTrajectory,
    safety: SafetyContext | None = None,
    speed: int = 25,
    motion_limits: MotionLimits | None = None,
    gate: MercurySafetyGate | None = None,
) -> dict:
    safety = safety or SafetyContext()
    motion_limits = motion_limits or MotionLimits()
    gate = gate or MercurySafetyGate()
    violations: list[str] = []

    if trajectory.robot_id != "mercury_b1":
        violations.append("trajectory.robot_id must be mercury_b1")
    if trajectory.unit != "degrees":
        violations.append("trajectory.unit must be degrees")
    if trajectory.waypoint_count != len(trajectory.waypoints):
        violations.append("trajectory.waypoint_count does not match waypoints length")
    if len(trajectory.waypoints) < 2:
        violations.append("trajectory must contain at least 2 waypoints")
    if trajectory.duration_s <= 0:
        violations.append("trajectory.duration_s must be positive")
    if not math.isfinite(trajectory.duration_s):
        violations.append("trajectory.duration_s must be finite")

    previous_t = -1.0
    for index, waypoint in enumerate(trajectory.waypoints):
        if waypoint.index != index:
            violations.append(f"waypoint[{index}].index must be {index}")
        if not math.isfinite(waypoint.t):
            violations.append(f"waypoint[{index}].t must be finite")
        if waypoint.t < previous_t:
            violations.append(f"waypoint[{index}].t must be monotonic")
        if index > 0 and waypoint.t <= previous_t:
            violations.append(f"waypoint[{index}].t must be greater than the previous timestamp")
        if trajectory.arm == "dual" and not isinstance(waypoint, DualJointWaypoint):
            violations.append(f"waypoint[{index}] must contain synchronized left and right arm angles")
        if trajectory.arm in {"left", "right"} and not isinstance(waypoint, JointWaypoint):
            violations.append(f"waypoint[{index}] must contain single-arm angles")
        if isinstance(waypoint, JointWaypoint) and waypoint.arm != trajectory.arm:
            violations.append(f"waypoint[{index}].arm must match trajectory.arm")
        violations.extend(_finite_angle_violations(index, waypoint))
        previous_t = waypoint.t

        command = _waypoint_command(trajectory, waypoint, safety, speed)
        decision = gate.validate(command)
        if not decision.accepted:
            violations.extend(f"waypoint[{index}]: {item}" for item in decision.violations)

    violations.extend(_motion_limit_violations(trajectory, motion_limits))

    if trajectory.waypoints and abs(trajectory.waypoints[-1].t - trajectory.duration_s) > 1e-4:
        violations.append("last waypoint timestamp must equal trajectory.duration_s")

    metrics = _trajectory_motion_metrics(trajectory)
    if violations:
        return {
            "status": "rejected",
            "accepted": False,
            "reason": "; ".join(violations),
            "violations": violations,
            "waypoint_count": len(trajectory.waypoints),
            "motion_limits": _dump_model(motion_limits),
            "motion_metrics": metrics,
        }
    return {
        "status": "accepted",
        "accepted": True,
        "reason": "trajectory accepted by Mercury planning validator",
        "violations": [],
        "waypoint_count": len(trajectory.waypoints),
        "motion_limits": _dump_model(motion_limits),
        "motion_metrics": metrics,
    }


def _waypoint_command(
    trajectory: PlannedTrajectory,
    waypoint: JointWaypoint | DualJointWaypoint,
    safety: SafetyContext,
    speed: int,
) -> RobotAdapterCommand:
    if trajectory.arm == "dual":
        if not isinstance(waypoint, DualJointWaypoint):
            return RobotAdapterCommand(
                robot_id=trajectory.robot_id,
                arm="dual",
                target_type="joint",
                left_angles_deg=[],
                right_angles_deg=[],
                speed=speed,
                source="planning_validator",
                safety=safety,
            )
        return RobotAdapterCommand(
            robot_id=trajectory.robot_id,
            arm="dual",
            target_type="joint",
            left_angles_deg=waypoint.left_angles_deg,
            right_angles_deg=waypoint.right_angles_deg,
            speed=speed,
            source="planning_validator",
            safety=safety,
        )

    if not isinstance(waypoint, JointWaypoint):
        return RobotAdapterCommand(
            robot_id=trajectory.robot_id,
            arm=trajectory.arm,
            target_type="joint",
            angles_deg=[],
            speed=speed,
            source="planning_validator",
            safety=safety,
        )
    return RobotAdapterCommand(
        robot_id=trajectory.robot_id,
        arm=waypoint.arm,
        target_type="joint",
        angles_deg=waypoint.angles_deg,
        speed=speed,
        source="planning_validator",
        safety=safety,
    )


def _finite_angle_violations(index: int, waypoint: JointWaypoint | DualJointWaypoint) -> list[str]:
    violations: list[str] = []
    if isinstance(waypoint, JointWaypoint):
        for joint_index, angle in enumerate(waypoint.angles_deg, start=1):
            if not math.isfinite(angle):
                violations.append(f"waypoint[{index}].angles_deg[{joint_index}] must be finite")
    if isinstance(waypoint, DualJointWaypoint):
        for field, angles in (
            ("left_angles_deg", waypoint.left_angles_deg),
            ("right_angles_deg", waypoint.right_angles_deg),
        ):
            for joint_index, angle in enumerate(angles, start=1):
                if not math.isfinite(angle):
                    violations.append(f"waypoint[{index}].{field}[{joint_index}] must be finite")
    return violations


def _motion_limit_violations(trajectory: PlannedTrajectory, limits: MotionLimits) -> list[str]:
    violations: list[str] = []
    series = _joint_series(trajectory)
    if len(series) < 2:
        return violations

    velocities: list[dict[str, float]] = []
    for index, (previous, current) in enumerate(zip(series, series[1:], strict=False), start=1):
        dt = current["t"] - previous["t"]
        if dt <= 0 or not math.isfinite(dt):
            continue
        velocity = {}
        for joint, current_value in current["joints"].items():
            previous_value = previous["joints"][joint]
            delta = current_value - previous_value
            velocity[joint] = delta / dt
            if abs(delta) > limits.max_segment_delta_deg:
                violations.append(
                    f"segment[{index - 1}->{index}] {joint} displacement {delta:.3f} deg exceeds "
                    f"{limits.max_segment_delta_deg:.3f} deg"
                )
            if abs(velocity[joint]) > limits.max_velocity_deg_s:
                violations.append(
                    f"segment[{index - 1}->{index}] {joint} velocity {velocity[joint]:.3f} deg/s exceeds "
                    f"{limits.max_velocity_deg_s:.3f} deg/s"
                )
        velocities.append({"t": current["t"], "dt": dt, "joints": velocity})

    for index, (previous, current) in enumerate(zip(velocities, velocities[1:], strict=False), start=2):
        dt = current["t"] - previous["t"]
        if dt <= 0 or not math.isfinite(dt):
            continue
        for joint, current_velocity in current["joints"].items():
            acceleration = (current_velocity - previous["joints"][joint]) / dt
            if abs(acceleration) > limits.max_acceleration_deg_s2:
                violations.append(
                    f"segment[{index - 1}->{index}] {joint} acceleration {acceleration:.3f} deg/s^2 exceeds "
                    f"{limits.max_acceleration_deg_s2:.3f} deg/s^2"
                )
    return violations


def _trajectory_motion_metrics(trajectory: PlannedTrajectory) -> dict:
    series = _joint_series(trajectory)
    if len(series) < 2:
        return {
            "max_abs_velocity_deg_s": 0.0,
            "max_abs_acceleration_deg_s2": 0.0,
            "max_abs_segment_delta_deg": 0.0,
        }

    velocities = []
    max_delta = 0.0
    max_velocity = 0.0
    for previous, current in zip(series, series[1:], strict=False):
        dt = current["t"] - previous["t"]
        if dt <= 0 or not math.isfinite(dt):
            continue
        velocity = {}
        for joint, current_value in current["joints"].items():
            delta = current_value - previous["joints"][joint]
            value = delta / dt
            velocity[joint] = value
            max_delta = max(max_delta, abs(delta))
            max_velocity = max(max_velocity, abs(value))
        velocities.append({"t": current["t"], "joints": velocity})

    max_acceleration = 0.0
    for previous, current in zip(velocities, velocities[1:], strict=False):
        dt = current["t"] - previous["t"]
        if dt <= 0 or not math.isfinite(dt):
            continue
        for joint, current_velocity in current["joints"].items():
            acceleration = (current_velocity - previous["joints"][joint]) / dt
            max_acceleration = max(max_acceleration, abs(acceleration))

    return {
        "max_abs_velocity_deg_s": round(max_velocity, 6),
        "max_abs_acceleration_deg_s2": round(max_acceleration, 6),
        "max_abs_segment_delta_deg": round(max_delta, 6),
    }


def _joint_series(trajectory: PlannedTrajectory) -> list[dict]:
    series = []
    for waypoint in trajectory.waypoints:
        joints = _waypoint_joint_map(trajectory, waypoint)
        series.append({"t": waypoint.t, "joints": joints})
    return series


def _waypoint_joint_map(trajectory: PlannedTrajectory, waypoint: JointWaypoint | DualJointWaypoint) -> dict[str, float]:
    if trajectory.arm == "dual" and isinstance(waypoint, DualJointWaypoint):
        return {
            **{f"left_j{index}": float(angle) for index, angle in enumerate(waypoint.left_angles_deg, start=1)},
            **{f"right_j{index}": float(angle) for index, angle in enumerate(waypoint.right_angles_deg, start=1)},
        }
    if isinstance(waypoint, JointWaypoint):
        return {f"{waypoint.arm}_j{index}": float(angle) for index, angle in enumerate(waypoint.angles_deg, start=1)}
    return {}


def _dump_model(model) -> dict:
    if hasattr(model, "model_dump"):
        return model.model_dump(mode="json")
    return model.dict()
