from .schemas import (
    MERCURY_COORD_LIMITS,
    MERCURY_JOINT_LIMITS_DEG,
    RobotAdapterCommand,
    SafetyDecision,
)


class MercurySafetyGate:
    payload_limit_kg = 1.0

    def validate(self, command: RobotAdapterCommand) -> SafetyDecision:
        violations: list[str] = []

        if command.robot_id != "mercury_b1":
            violations.append("robot_id must be mercury_b1")
        if command.safety.payload_kg > self.payload_limit_kg:
            violations.append("payload exceeds Mercury B1 1 kg limit")
        if not command.safety.estop_ok:
            violations.append("E-stop is not OK")
        if not command.safety.pose_fresh:
            violations.append("pose is stale")
        if not command.safety.risk_ok:
            violations.append("risk gate failed")
        if not command.safety.calibration_healthy:
            violations.append("calibration is unhealthy")
        if not command.safety.heartbeat_ok:
            violations.append("robot heartbeat is missing")
        if not command.safety.operator_approved:
            violations.append("operator approval missing")

        if command.target_type == "joint":
            self._validate_joint_command(command, violations)
        elif command.target_type == "cartesian":
            self._validate_cartesian_command(command, violations)
        elif command.target_type == "gripper":
            self._validate_gripper_command(command, violations)
        elif command.target_type == "base_io":
            self._validate_io(command, violations, pin_count=6, label="base")
        elif command.target_type == "tool_io":
            self._validate_io(command, violations, pin_count=2, label="tool output")
        elif command.target_type == "stop":
            pass
        else:
            violations.append(f"unsupported target_type: {command.target_type}")

        if violations:
            return SafetyDecision(
                accepted=False,
                reason="; ".join(violations),
                violations=violations,
            )
        return SafetyDecision(
            accepted=True,
            reason="command accepted by Mercury safety gate",
            violations=[],
        )

    def _validate_joint_command(self, command: RobotAdapterCommand, violations: list[str]) -> None:
        if command.arm == "dual":
            self._validate_angles(command.left_angles_deg, "left_angles_deg", violations)
            self._validate_angles(command.right_angles_deg, "right_angles_deg", violations)
            return
        if command.arm not in {"left", "right"}:
            violations.append("joint command arm must be left, right, or dual")
            return
        self._validate_angles(command.angles_deg, "angles_deg", violations)

    def _validate_angles(self, angles: list[float] | None, field: str, violations: list[str]) -> None:
        if angles is None:
            violations.append(f"{field} is required")
            return
        if len(angles) != 7:
            violations.append(f"{field} must contain 7 arm joint angles")
            return
        for index, angle in enumerate(angles, start=1):
            lower, upper = MERCURY_JOINT_LIMITS_DEG[index]
            if angle < lower or angle > upper:
                violations.append(f"{field}[{index}]={angle} outside {lower}..{upper} deg")

    def _validate_cartesian_command(self, command: RobotAdapterCommand, violations: list[str]) -> None:
        if command.arm not in {"left", "right"}:
            violations.append("cartesian command arm must be left or right")
        if command.coords is None:
            violations.append("coords is required")
            return
        if len(command.coords) != 6:
            violations.append("coords must contain [x, y, z, rx, ry, rz]")
            return
        for value, (name, limits) in zip(command.coords, MERCURY_COORD_LIMITS.items(), strict=True):
            lower, upper = limits
            if value < lower or value > upper:
                violations.append(f"coord {name}={value} outside {lower}..{upper}")

    def _validate_gripper_command(self, command: RobotAdapterCommand, violations: list[str]) -> None:
        if command.arm not in {"left", "right"}:
            violations.append("gripper command arm must be left or right")
        if command.gripper_value is None and command.gripper_state is None:
            violations.append("gripper_value or gripper_state is required")
        if command.gripper_state is not None and command.gripper_state not in {0, 1, 254}:
            violations.append("gripper_state must be 0 open, 1 close, or 254 release")

    def _validate_io(self, command: RobotAdapterCommand, violations: list[str], pin_count: int, label: str) -> None:
        if command.io_pin is None:
            violations.append(f"{label} io_pin is required")
        elif command.io_pin < 1 or command.io_pin > pin_count:
            violations.append(f"{label} io_pin must be 1..{pin_count}")
        if command.io_value not in {0, 1}:
            violations.append(f"{label} io_value must be 0 or 1")
