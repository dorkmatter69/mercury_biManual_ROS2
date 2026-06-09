from typing import Literal
from pydantic import BaseModel, Field


ArmName = Literal["left", "right", "dual"]
TargetType = Literal["joint", "cartesian", "gripper", "stop", "base_io", "tool_io"]


MERCURY_JOINT_LIMITS_DEG = {
    1: (-178.0, 178.0),
    2: (-74.0, 130.0),
    3: (-178.0, 178.0),
    4: (-180.0, 10.0),
    5: (-178.0, 178.0),
    6: (-20.0, 273.0),
    7: (-180.0, 180.0),
}

MERCURY_COORD_LIMITS = {
    "x": (-466.0, 466.0),
    "y": (-466.0, 466.0),
    "z": (-240.0, 531.0),
    "rx": (-180.0, 180.0),
    "ry": (-180.0, 180.0),
    "rz": (-180.0, 180.0),
}


class SafetyContext(BaseModel):
    estop_ok: bool = True
    pose_fresh: bool = True
    risk_ok: bool = True
    calibration_healthy: bool = True
    heartbeat_ok: bool = True
    operator_approved: bool = True
    payload_kg: float = Field(default=0.0, ge=0.0)


class RobotAdapterCommand(BaseModel):
    command_id: str | None = None
    robot_id: str = "mercury_b1"
    arm: ArmName = "left"
    target_type: TargetType
    angles_deg: list[float] | None = None
    left_angles_deg: list[float] | None = None
    right_angles_deg: list[float] | None = None
    coords: list[float] | None = None
    speed: int = Field(default=25, ge=1, le=100)
    mode: int = Field(default=0, ge=0, le=1)
    gripper_value: int | None = Field(default=None, ge=0, le=100)
    gripper_state: int | None = None
    io_pin: int | None = None
    io_value: int | None = None
    source: str = "api"
    safety: SafetyContext = Field(default_factory=SafetyContext)


class SafetyDecision(BaseModel):
    accepted: bool
    reason: str
    violations: list[str] = Field(default_factory=list)


class MercuryRobotState(BaseModel):
    backend: str
    connected: bool
    powered_on: bool
    left_angles: list[float] | None = None
    right_angles: list[float] | None = None
    left_coords: list[float] | None = None
    right_coords: list[float] | None = None
    left_moving: bool = False
    right_moving: bool = False
    left_status: int | None = None
    right_status: int | None = None
    base_inputs: dict[int, int] = Field(default_factory=dict)
    base_outputs: dict[int, int] = Field(default_factory=dict)
    left_gripper_value: int | None = None
    right_gripper_value: int | None = None
    timestamp: float


class CommandResult(BaseModel):
    command_id: str
    accepted: bool
    backend: str
    result: dict
    safety: SafetyDecision
    state: MercuryRobotState
