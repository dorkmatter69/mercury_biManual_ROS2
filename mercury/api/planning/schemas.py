from typing import Literal

from pydantic import BaseModel, Field, model_validator

from mercury.api.robotics.schemas import SafetyContext


PlannerBackend = Literal[
    "joint_lerp",
    "dual_joint_lerp",
    "scene_candidate_lerp",
    "ompl_rrtconnect",
    "moveit_rrtconnect",
    "mujoco_validate",
]
PlanStatus = Literal["accepted", "rejected", "not_implemented"]
ArmName = Literal["left", "right"]


class MotionLimits(BaseModel):
    max_velocity_deg_s: float = Field(default=90.0, gt=0.0)
    max_acceleration_deg_s2: float = Field(default=360.0, gt=0.0)
    max_segment_delta_deg: float = Field(default=45.0, gt=0.0)


class JointWaypoint(BaseModel):
    index: int
    t: float
    arm: ArmName
    angles_deg: list[float]


class DualJointWaypoint(BaseModel):
    index: int
    t: float
    left_angles_deg: list[float]
    right_angles_deg: list[float]


class PlannedTrajectory(BaseModel):
    trajectory_id: str
    robot_id: str = "mercury_b1"
    planner: PlannerBackend
    arm: Literal["left", "right", "dual"]
    duration_s: float
    waypoint_count: int
    unit: Literal["degrees"] = "degrees"
    waypoints: list[JointWaypoint | DualJointWaypoint]


class PlanJointRequest(BaseModel):
    robot_id: str = "mercury_b1"
    arm: ArmName = "left"
    start_angles_deg: list[float] = Field(default_factory=lambda: [0.0] * 7)
    goal_angles_deg: list[float]
    duration_s: float = Field(default=2.0, gt=0.0, le=30.0)
    waypoint_count: int = Field(default=9, ge=2, le=200)
    speed: int = Field(default=25, ge=1, le=100)
    safety: SafetyContext = Field(default_factory=SafetyContext)
    motion_limits: MotionLimits = Field(default_factory=MotionLimits)
    scene_id: str | None = None


class PlanDualJointRequest(BaseModel):
    robot_id: str = "mercury_b1"
    backend: Literal["dual_joint_lerp", "ompl_rrtconnect", "moveit_rrtconnect"] = "dual_joint_lerp"
    start_left_angles_deg: list[float] = Field(default_factory=lambda: [0.0] * 7)
    goal_left_angles_deg: list[float]
    start_right_angles_deg: list[float] = Field(default_factory=lambda: [0.0] * 7)
    goal_right_angles_deg: list[float]
    duration_s: float = Field(default=2.0, gt=0.0, le=30.0)
    waypoint_count: int = Field(default=9, ge=2, le=200)
    speed: int = Field(default=25, ge=1, le=100)
    safety: SafetyContext = Field(default_factory=SafetyContext)
    motion_limits: MotionLimits = Field(default_factory=MotionLimits)
    scene_id: str | None = None


class PosePlanRequest(BaseModel):
    robot_id: str = "mercury_b1"
    arm: ArmName = "left"
    target_pose: dict
    start_angles_deg: list[float] | None = None
    duration_s: float = Field(default=2.0, gt=0.0, le=30.0)
    waypoint_count: int = Field(default=9, ge=2, le=200)
    speed: int = Field(default=25, ge=1, le=100)
    safety: SafetyContext = Field(default_factory=SafetyContext)
    motion_limits: MotionLimits = Field(default_factory=MotionLimits)
    scene_id: str = "tabletop_obstacle_box_v0"
    run_mujoco: bool = True
    sample_stride: int = Field(default=25, ge=1, le=1000)
    run_id: str | None = None


class PlanDualPoseRequest(BaseModel):
    robot_id: str = "mercury_b1"
    left_target_pose: dict
    right_target_pose: dict
    start_left_angles_deg: list[float] = Field(default_factory=lambda: [0.0, 20.0, 0.0, -20.0, 0.0, 30.0, 0.0])
    start_right_angles_deg: list[float] = Field(default_factory=lambda: [0.0, 20.0, 0.0, -20.0, 0.0, 30.0, 0.0])
    duration_s: float = Field(default=3.0, gt=0.0, le=30.0)
    waypoint_count: int = Field(default=9, ge=2, le=200)
    speed: int = Field(default=25, ge=1, le=100)
    safety: SafetyContext = Field(default_factory=SafetyContext)
    motion_limits: MotionLimits = Field(default_factory=MotionLimits)
    scene_id: str = "tabletop_obstacle_box_v0"
    candidate_count: int = Field(default=6, ge=1, le=6)
    run_mujoco: bool = True
    sample_stride: int = Field(default=25, ge=1, le=1000)
    run_id: str | None = None


class PlanResponse(BaseModel):
    status: PlanStatus
    planner: str
    robot_id: str = "mercury_b1"
    trajectory: PlannedTrajectory | None = None
    validation: dict | None = None
    reason: str | None = None
    violations: list[str] = Field(default_factory=list)


class ValidateTrajectoryRequest(BaseModel):
    robot_id: str = "mercury_b1"
    trajectory: PlannedTrajectory
    speed: int = Field(default=25, ge=1, le=100)
    safety: SafetyContext = Field(default_factory=SafetyContext)
    motion_limits: MotionLimits = Field(default_factory=MotionLimits)
    run_mujoco: bool = False
    scene_id: str | None = None


class ReplayCommandRequest(BaseModel):
    trajectory: PlannedTrajectory
    run_id: str | None = None
    sample_stride: int = Field(default=20, ge=1, le=1000)
    motion_limits: MotionLimits = Field(default_factory=MotionLimits)
    scene_id: str | None = None


class BenchmarkRequest(PlanDualJointRequest):
    backends: list[str] = Field(default_factory=lambda: ["joint_lerp", "dual_joint_lerp", "ompl_rrtconnect"])
    run_mujoco: bool = True
    sample_stride: int = Field(default=25, ge=1, le=1000)
    run_id: str | None = None


class SceneAwarePlanRequest(PlanDualJointRequest):
    backend: Literal["scene_candidate_lerp"] = "scene_candidate_lerp"
    scene_id: str = "tabletop_obstacle_box_v0"
    candidate_count: int = Field(default=6, ge=1, le=6)
    run_mujoco: bool = True
    sample_stride: int = Field(default=25, ge=1, le=1000)
    selection_policy: Literal["lowest_collision_cost"] = "lowest_collision_cost"
    run_id: str | None = None

    @model_validator(mode="before")
    @classmethod
    def _normalize_backend(cls, data):
        if isinstance(data, dict):
            data = dict(data)
            data["backend"] = "scene_candidate_lerp"
        return data


class ValidationResponse(BaseModel):
    status: Literal["accepted", "rejected"]
    accepted: bool
    reason: str
    violations: list[str] = Field(default_factory=list)
    waypoint_count: int = 0
    mujoco: dict | None = None
