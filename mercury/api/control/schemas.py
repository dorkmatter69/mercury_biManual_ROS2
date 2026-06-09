from typing import Literal

from pydantic import BaseModel, Field

from mercury.api.planning.schemas import MotionLimits, PlannedTrajectory
from mercury.api.robotics.schemas import SafetyContext


ContactState = Literal["FREE_SPACE", "SOFT_CONTACT", "JAMMED", "HIGH_FORCE", "EMERGENCY_STOP"]
MercuryControlPhase = Literal[
    "PICK_TOOL",
    "HOLD_OBJECT",
    "ENGAGE_TARGET",
    "PULL",
    "VERIFY",
    "RECOVER",
    "ABORT",
]
MercuryPolicyBackend = Literal[
    "mpc_residual_v1",
    "mpc_only",
    "scripted_contact_recovery_stub",
    "learned_policy_stub",
]


class MercuryControlLimits(BaseModel):
    max_step_deg: float = Field(default=4.0, gt=0.0)
    high_force_scale: float = Field(default=0.1, ge=0.0, le=1.0)
    contact_scale: float = Field(default=0.5, ge=0.0, le=1.0)
    residual_scale: float = Field(default=0.25, ge=0.0, le=1.0)


class MercuryControlState(BaseModel):
    left_angles_deg: list[float] = Field(default_factory=lambda: [0.0] * 7)
    right_angles_deg: list[float] = Field(default_factory=lambda: [0.0] * 7)
    t: float = Field(default=0.0, ge=0.0)
    phase: MercuryControlPhase = "PICK_TOOL"
    contact_state: ContactState = "FREE_SPACE"


class MercuryControlStepRequest(BaseModel):
    robot_id: str = "mercury_b1"
    trajectory: PlannedTrajectory
    state: MercuryControlState = Field(default_factory=MercuryControlState)
    dt: float = Field(default=0.05, gt=0.0, le=1.0)
    speed: int = Field(default=25, ge=1, le=100)
    safety: SafetyContext = Field(default_factory=SafetyContext)
    motion_limits: MotionLimits = Field(default_factory=MotionLimits)
    control_limits: MercuryControlLimits = Field(default_factory=MercuryControlLimits)
    residual_enabled: bool = True


class MercuryControlStepResponse(BaseModel):
    status: Literal["accepted", "rejected"]
    controller: str = "aic_inspired_joint_mpc_v1"
    phase: MercuryControlPhase
    safety_mode: str
    contact_state: ContactState
    command: dict | None = None
    nominal_delta_deg: dict
    residual_delta_deg: dict
    applied_delta_deg: dict
    validation: dict
    reason: str | None = None
    violations: list[str] = Field(default_factory=list)


class MercuryContactEvent(BaseModel):
    t: float = Field(ge=0.0)
    contact_state: ContactState


class MercuryControlRolloutRequest(BaseModel):
    robot_id: str = "mercury_b1"
    trajectory: PlannedTrajectory
    initial_state: MercuryControlState = Field(default_factory=MercuryControlState)
    dt: float = Field(default=0.05, gt=0.0, le=0.5)
    speed: int = Field(default=25, ge=1, le=100)
    safety: SafetyContext = Field(default_factory=SafetyContext)
    motion_limits: MotionLimits = Field(default_factory=MotionLimits)
    control_limits: MercuryControlLimits = Field(default_factory=MercuryControlLimits)
    residual_enabled: bool = True
    contact_events: list[MercuryContactEvent] = Field(default_factory=list)
    run_id: str | None = None
    sample_stride: int = Field(default=1, ge=1, le=1000)


class MercuryControlRolloutResponse(BaseModel):
    status: Literal["complete", "rejected"]
    controller: str = "aic_inspired_joint_mpc_v1"
    simulator: str = "mujoco"
    run_id: str | None = None
    metrics: dict | None = None
    artifacts: dict = Field(default_factory=dict)
    recording_url: str | None = None
    validation: dict | None = None
    reason: str | None = None
    violations: list[str] = Field(default_factory=list)


class MercuryPolicyEvaluationRequest(BaseModel):
    robot_id: str = "mercury_b1"
    trajectory: PlannedTrajectory
    policy_backends: list[MercuryPolicyBackend] = Field(default_factory=lambda: ["mpc_residual_v1", "mpc_only"])
    initial_state: MercuryControlState = Field(default_factory=MercuryControlState)
    dt: float = Field(default=0.05, gt=0.0, le=0.5)
    speed: int = Field(default=25, ge=1, le=100)
    safety: SafetyContext = Field(default_factory=SafetyContext)
    motion_limits: MotionLimits = Field(default_factory=MotionLimits)
    control_limits: MercuryControlLimits = Field(default_factory=MercuryControlLimits)
    contact_events: list[MercuryContactEvent] = Field(default_factory=list)
    run_id: str | None = None
    sample_stride: int = Field(default=1, ge=1, le=1000)


class MercuryPolicyEvaluationResponse(BaseModel):
    status: Literal["complete", "rejected"]
    artifact_type: str = "EvaluationReport"
    schema_version: str = "mercury_policy_eval_v1"
    run_id: str | None = None
    results: list[dict] = Field(default_factory=list)
    best_policy: str | None = None
    artifacts: dict = Field(default_factory=dict)
    recording_url: str | None = None
    reason: str | None = None
    violations: list[str] = Field(default_factory=list)
