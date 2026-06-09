import time
import uuid
from abc import ABC, abstractmethod

from .schemas import CommandResult, MercuryRobotState, RobotAdapterCommand, SafetyDecision


class MercuryAdapterBase(ABC):
    backend = "base"

    @abstractmethod
    def connect(self) -> dict:
        raise NotImplementedError

    @abstractmethod
    def power_on(self) -> dict:
        raise NotImplementedError

    @abstractmethod
    def power_off(self) -> dict:
        raise NotImplementedError

    @abstractmethod
    def get_state(self) -> MercuryRobotState:
        raise NotImplementedError

    @abstractmethod
    def execute(self, command: RobotAdapterCommand, safety: SafetyDecision) -> CommandResult:
        raise NotImplementedError

    @abstractmethod
    def stop_all(self) -> dict:
        raise NotImplementedError

    def _command_id(self, command: RobotAdapterCommand) -> str:
        return command.command_id or str(uuid.uuid4())


class MockMercuryAdapter(MercuryAdapterBase):
    backend = "mock"

    def __init__(self):
        self.connected = True
        self.powered_on = False
        self.left_angles = [0.0] * 7
        self.right_angles = [0.0] * 7
        self.left_coords = [0.0] * 6
        self.right_coords = [0.0] * 6
        self.left_moving = False
        self.right_moving = False
        self.left_status = 0
        self.right_status = 0
        self.base_inputs = {pin: 0 for pin in range(1, 7)}
        self.base_outputs = {pin: 0 for pin in range(1, 7)}
        self.left_gripper_value = 100
        self.right_gripper_value = 100
        self.command_log: list[dict] = []

    def connect(self) -> dict:
        self.connected = True
        return {"connected": True, "backend": self.backend}

    def power_on(self) -> dict:
        self.powered_on = True
        return {"left": 1, "right": 1, "backend": self.backend}

    def power_off(self) -> dict:
        self.powered_on = False
        self.left_moving = False
        self.right_moving = False
        return {"left": 1, "right": 1, "backend": self.backend}

    def get_state(self) -> MercuryRobotState:
        return MercuryRobotState(
            backend=self.backend,
            connected=self.connected,
            powered_on=self.powered_on,
            left_angles=self.left_angles,
            right_angles=self.right_angles,
            left_coords=self.left_coords,
            right_coords=self.right_coords,
            left_moving=self.left_moving,
            right_moving=self.right_moving,
            left_status=self.left_status,
            right_status=self.right_status,
            base_inputs=self.base_inputs,
            base_outputs=self.base_outputs,
            left_gripper_value=self.left_gripper_value,
            right_gripper_value=self.right_gripper_value,
            timestamp=time.time(),
        )

    def execute(self, command: RobotAdapterCommand, safety: SafetyDecision) -> CommandResult:
        command_id = self._command_id(command)
        result = {"status": "rejected", "message": safety.reason}
        if safety.accepted:
            result = self._apply(command)
        self.command_log.append(
            {
                "command_id": command_id,
                "target_type": command.target_type,
                "arm": command.arm,
                "accepted": safety.accepted,
                "result": result,
                "timestamp": time.time(),
            }
        )
        return CommandResult(
            command_id=command_id,
            accepted=safety.accepted,
            backend=self.backend,
            result=result,
            safety=safety,
            state=self.get_state(),
        )

    def stop_all(self) -> dict:
        self.left_moving = False
        self.right_moving = False
        return {"left": 1, "right": 1, "backend": self.backend}

    def _apply(self, command: RobotAdapterCommand) -> dict:
        if not self.powered_on and command.target_type not in {"stop", "base_io", "tool_io"}:
            return {"status": "blocked", "message": "mock robot is powered off"}

        if command.target_type == "joint":
            return self._apply_joint(command)
        if command.target_type == "cartesian":
            return self._apply_cartesian(command)
        if command.target_type == "gripper":
            return self._apply_gripper(command)
        if command.target_type == "base_io":
            self.base_outputs[int(command.io_pin)] = int(command.io_value)
            return {"status": "complete", "base_output": {command.io_pin: command.io_value}}
        if command.target_type == "tool_io":
            return {"status": "complete", "tool_output": {command.io_pin: command.io_value}}
        if command.target_type == "stop":
            return self.stop_all() | {"status": "complete"}
        return {"status": "ignored", "message": f"unsupported command {command.target_type}"}

    def _apply_joint(self, command: RobotAdapterCommand) -> dict:
        if command.arm == "dual":
            self.left_angles = list(command.left_angles_deg or self.left_angles)
            self.right_angles = list(command.right_angles_deg or self.right_angles)
            return {"status": "complete", "left_angles": self.left_angles, "right_angles": self.right_angles}
        if command.arm == "left":
            self.left_angles = list(command.angles_deg or self.left_angles)
            return {"status": "complete", "left_angles": self.left_angles}
        self.right_angles = list(command.angles_deg or self.right_angles)
        return {"status": "complete", "right_angles": self.right_angles}

    def _apply_cartesian(self, command: RobotAdapterCommand) -> dict:
        if command.arm == "left":
            self.left_coords = list(command.coords or self.left_coords)
            return {"status": "complete", "left_coords": self.left_coords}
        self.right_coords = list(command.coords or self.right_coords)
        return {"status": "complete", "right_coords": self.right_coords}

    def _apply_gripper(self, command: RobotAdapterCommand) -> dict:
        value = command.gripper_value
        if value is None and command.gripper_state is not None:
            value = 0 if command.gripper_state == 1 else 100
        if command.arm == "left":
            self.left_gripper_value = int(value)
            return {"status": "complete", "left_gripper_value": self.left_gripper_value}
        self.right_gripper_value = int(value)
        return {"status": "complete", "right_gripper_value": self.right_gripper_value}


class PymycobotMercuryAdapter(MercuryAdapterBase):
    backend = "pymycobot"

    def __init__(self, left_port: str = "/dev/left_arm", right_port: str = "/dev/right_arm"):
        try:
            from pymycobot import Mercury
        except ImportError as exc:
            raise RuntimeError("pymycobot is not installed; use MERCURY_BACKEND=mock for local development") from exc
        self.left = Mercury(left_port)
        self.right = Mercury(right_port)
        self.connected = True

    def connect(self) -> dict:
        return {"connected": self.connected, "backend": self.backend}

    def power_on(self) -> dict:
        return {"left": self.left.power_on(), "right": self.right.power_on(), "backend": self.backend}

    def power_off(self) -> dict:
        return {"left": self.left.power_off(), "right": self.right.power_off(), "backend": self.backend}

    def get_state(self) -> MercuryRobotState:
        return MercuryRobotState(
            backend=self.backend,
            connected=True,
            powered_on=bool(self.left.is_power_on() == 1 and self.right.is_power_on() == 1),
            left_angles=self.left.get_angles(),
            right_angles=self.right.get_angles(),
            left_coords=self.left.get_coords(),
            right_coords=self.right.get_coords(),
            left_moving=self.left.is_moving() == 1,
            right_moving=self.right.is_moving() == 1,
            left_status=self.left.get_robot_status(),
            right_status=self.right.get_robot_status(),
            base_inputs={pin: self.left.get_basic_input(pin) for pin in range(1, 7)},
            base_outputs={},
            timestamp=time.time(),
        )

    def execute(self, command: RobotAdapterCommand, safety: SafetyDecision) -> CommandResult:
        command_id = self._command_id(command)
        if not safety.accepted:
            result = {"status": "rejected", "message": safety.reason}
        else:
            result = self._apply(command)
        return CommandResult(
            command_id=command_id,
            accepted=safety.accepted,
            backend=self.backend,
            result=result,
            safety=safety,
            state=self.get_state(),
        )

    def stop_all(self) -> dict:
        return {"left": self.left.stop(), "right": self.right.stop(), "backend": self.backend}

    def _arm(self, arm: str):
        if arm == "left":
            return self.left
        if arm == "right":
            return self.right
        raise ValueError(f"expected left or right arm, got {arm}")

    def _apply(self, command: RobotAdapterCommand) -> dict:
        if command.target_type == "joint":
            if command.arm == "dual":
                left = self.left.send_angles(command.left_angles_deg, command.speed)
                right = self.right.send_angles(command.right_angles_deg, command.speed)
                return {"status": "sent", "left": left, "right": right}
            return {"status": "sent", command.arm: self._arm(command.arm).send_angles(command.angles_deg, command.speed)}
        if command.target_type == "cartesian":
            return {"status": "sent", command.arm: self._arm(command.arm).send_coords(command.coords, command.speed, command.mode)}
        if command.target_type == "gripper":
            robot = self._arm(command.arm)
            if command.gripper_value is not None:
                return {"status": "sent", command.arm: robot.set_gripper_value(command.gripper_value, command.speed)}
            return {"status": "sent", command.arm: robot.set_gripper_state(command.gripper_state, command.speed)}
        if command.target_type == "base_io":
            return {"status": "sent", "base_output": self.left.set_basic_output(command.io_pin, command.io_value)}
        if command.target_type == "tool_io":
            return {"status": "sent", command.arm: self._arm(command.arm).set_digital_output(command.io_pin, command.io_value)}
        if command.target_type == "stop":
            return self.stop_all() | {"status": "sent"}
        return {"status": "ignored", "message": f"unsupported command {command.target_type}"}


def create_mercury_adapter(backend: str, left_port: str = "/dev/left_arm", right_port: str = "/dev/right_arm") -> MercuryAdapterBase:
    if backend == "mock":
        return MockMercuryAdapter()
    if backend == "pymycobot":
        return PymycobotMercuryAdapter(left_port=left_port, right_port=right_port)
    raise ValueError(f"unsupported Mercury backend: {backend}")
