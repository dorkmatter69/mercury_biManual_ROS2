from fastapi import FastAPI, HTTPException, Request, UploadFile, File
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import HTMLResponse, RedirectResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel
from pathlib import Path
from urllib.parse import quote
import importlib.util
import json
import mimetypes
import os
import shutil
import subprocess
import sys
import time
import uuid
import yaml

ROOT = Path(os.getenv("PHYSICAL_AI_ROOT", Path(__file__).resolve().parents[2]))
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from mercury.api.robotics.mercury_adapter import MercuryAdapterBase, create_mercury_adapter
from mercury.api.control.router import router as mercury_control_router
from mercury.api.planning.router import router as mercury_planning_router
from mercury.api.robotics.safety import MercurySafetyGate
from mercury.api.robotics.schemas import RobotAdapterCommand

app = FastAPI(title="Physical AI Sandbox API")
app.include_router(mercury_control_router)
app.include_router(mercury_planning_router)
cors_origins = os.getenv("CORS_ORIGINS", "*").split(",")
app.add_middleware(
    CORSMiddleware,
    allow_origins=cors_origins,
    allow_credentials="*" not in cors_origins,
    allow_methods=["*"],
    allow_headers=["*"],
)

FRONTEND_BASE = os.getenv("FRONTEND_BASE", "http://localhost:3000")
ASSET_DIR = ROOT / 'assets' / 'uploads'
REC_DIR = ROOT / 'recordings'
ROBOT_DIR = ROOT / 'mercury' / 'assets' / 'robots'
REGISTRY = ROOT / 'experiments' / 'registry.yaml'
DEMOS = ROOT / 'demos' / 'catalog.yaml'
RUNS_DIR = ROOT / 'runs'
CLOUD_WORKERS_DIR = RUNS_DIR / '_cloud_workers'
ASSET_DIR.mkdir(parents=True, exist_ok=True)
REC_DIR.mkdir(parents=True, exist_ok=True)
ROBOT_DIR.mkdir(parents=True, exist_ok=True)
RUNS_DIR.mkdir(parents=True, exist_ok=True)
CLOUD_WORKERS_DIR.mkdir(parents=True, exist_ok=True)
mimetypes.add_type('application/octet-stream', '.rrd')
mimetypes.add_type('application/octet-stream', '.mcap')
app.mount('/files/recordings', StaticFiles(directory=REC_DIR), name='recordings')
app.mount('/files/runs', StaticFiles(directory=RUNS_DIR), name='runs')
app.mount('/files/demos', StaticFiles(directory=ROOT / 'demos'), name='demos')
app.mount('/files/robots', StaticFiles(directory=ROBOT_DIR), name='robots')

ALLOWED_SUFFIXES = {'.urdf', '.usd', '.usda', '.usdc', '.obj', '.stl', '.glb', '.gltf', '.mcap', '.rrd', '.zip'}
MERCURY_BACKEND = os.getenv("MERCURY_BACKEND", "mock")
MERCURY_LEFT_PORT = os.getenv("MERCURY_LEFT_PORT", "/dev/left_arm")
MERCURY_RIGHT_PORT = os.getenv("MERCURY_RIGHT_PORT", "/dev/right_arm")
GCP_PROJECT_ID = os.getenv("GCP_PROJECT_ID", "project-da693f7a-9b8c-40dd-a1d")
GCP_PROJECT_NUMBER = os.getenv("GCP_PROJECT_NUMBER", "221437710191")
GCP_ZONE = os.getenv("GCP_ZONE", "us-west1-b")
GCP_ENV = os.getenv("GCP_ENV", "dev")
GCS_ARTIFACT_BUCKET = os.getenv("GCS_ARTIFACT_BUCKET", "dm-dev-physical-ai-artifacts")
GCP_WORKER_TTL_MINUTES = int(os.getenv("GCP_WORKER_TTL_MINUTES", "30"))
GCP_WORKER_IDLE_TIMEOUT_MINUTES = int(os.getenv("GCP_WORKER_IDLE_TIMEOUT_MINUTES", "10"))
mercury_adapter: MercuryAdapterBase | None = None
mercury_safety_gate = MercurySafetyGate()
sim_running = False
sim_target: dict | None = None
sim_tcp_pose = {"x": 0.32, "y": 0.0, "z": 0.22, "roll": 0.0, "pitch": 1.57, "yaw": 0.0}
sim_gripper_closed = False
active_episode: dict | None = None
cloud_workers: dict[str, dict] = {}

MOCK_JOINT_STATE = {
    "body": 0.0,
    "head": 0.0,
    "eye": 0.0,
    "joint1_L": -0.18,
    "joint2_L": 0.72,
    "joint3_L": 0.0,
    "joint4_L": -0.36,
    "joint5_L": 0.22,
    "joint6_L": 1.05,
    "joint7_L": 0.0,
    "joint1_R": 0.18,
    "joint2_R": 0.72,
    "joint3_R": 0.0,
    "joint4_R": -0.36,
    "joint5_R": -0.22,
    "joint6_R": 1.05,
    "joint7_R": 0.0,
}

SIM_OBJECTS = [
    {
        "id": "red_cube",
        "label": "Red cube",
        "pose": {"x": 0.42, "y": -0.12, "z": 0.045, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
        "grasp": {"type": "top", "width_m": 0.05, "approach_axis": [0, 0, -1]},
    },
    {
        "id": "blue_cylinder",
        "label": "Blue cylinder",
        "pose": {"x": 0.38, "y": 0.16, "z": 0.055, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
        "grasp": {"type": "pinch", "width_m": 0.04, "approach_axis": [0, 0, -1]},
    },
    {
        "id": "green_box",
        "label": "Green box",
        "pose": {"x": 0.52, "y": 0.04, "z": 0.04, "roll": 0.0, "pitch": 0.0, "yaw": 0.2},
        "grasp": {"type": "side", "width_m": 0.07, "approach_axis": [0, -1, 0]},
    },
    {
        "id": "yellow_handle",
        "label": "Yellow handle",
        "pose": {"x": 0.48, "y": -0.22, "z": 0.06, "roll": 0.0, "pitch": 0.0, "yaw": -0.3},
        "grasp": {"type": "handle", "width_m": 0.035, "approach_axis": [1, 0, 0]},
    },
]


class JobRequest(BaseModel):
    demo_id: str
    mode: str | None = None
    inputs: dict | None = None
    options: dict | None = None


class PoseRequest(BaseModel):
    x: float
    y: float
    z: float
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    frame: str = "base_link"


class SimTargetRequest(BaseModel):
    object_id: str
    goal: PoseRequest | None = None


class TeleopRequest(BaseModel):
    key: str | None = None
    dx: float = 0.0
    dy: float = 0.0
    dz: float = 0.0
    droll: float = 0.0
    dpitch: float = 0.0
    dyaw: float = 0.0
    gripper_toggle: bool = False
    event: str | None = None
    emergency_stop: bool = False


class EpisodeStartRequest(BaseModel):
    demo_id: str = "sim_gazebo_mercury"
    selected_object_id: str | None = None
    goal: PoseRequest | None = None


class EpisodeStopRequest(BaseModel):
    success: bool = False
    label: str | None = None


class CloudWorkerStartRequest(BaseModel):
    kind: str = "gazebo_rviz"
    ttl_minutes: int = GCP_WORKER_TTL_MINUTES
    dry_run: bool = False


class CloudWorkerCommandRequest(BaseModel):
    command: str
    payload: dict | None = None


class MercuryOmplPlanRequest(BaseModel):
    planner: str = "RRTConnect"
    start_joints: dict[str, float] | None = None
    goal_joints: dict[str, float] | None = None


MERCURY_JOINT_NAMES = [
    "body",
    "head",
    "eye",
    "joint1_L",
    "joint2_L",
    "joint3_L",
    "joint4_L",
    "joint5_L",
    "joint6_L",
    "joint7_L",
    "joint1_R",
    "joint2_R",
    "joint3_R",
    "joint4_R",
    "joint5_R",
    "joint6_R",
    "joint7_R",
]


def interpolate_joints(start: dict[str, float], goal: dict[str, float], alpha: float) -> dict[str, float]:
    return {
        name: round(float(start.get(name, 0.0)) + (float(goal.get(name, 0.0)) - float(start.get(name, 0.0))) * alpha, 5)
        for name in MERCURY_JOINT_NAMES
    }


def build_mercury_ompl_fallback_plan(request: MercuryOmplPlanRequest) -> dict:
    start_joints = request.start_joints or {name: 0.0 for name in MERCURY_JOINT_NAMES}
    goal_joints = request.goal_joints or {
        **{name: 0.0 for name in MERCURY_JOINT_NAMES},
        "body": 0.12,
        "joint1_L": -0.48,
        "joint2_L": 1.05,
        "joint4_L": -0.42,
        "joint5_L": 0.55,
        "joint6_L": 1.2,
        "joint1_R": 0.52,
        "joint2_R": 0.92,
        "joint4_R": -0.38,
        "joint5_R": -0.42,
        "joint6_R": 1.1,
    }
    samples = [
        {"id": "s0", "x": 250, "y": 226, "parent": None, "accepted": True},
        {"id": "s1", "x": 284, "y": 214, "parent": "s0", "accepted": True},
        {"id": "s2", "x": 316, "y": 236, "parent": "s1", "accepted": True},
        {"id": "s3", "x": 350, "y": 246, "parent": "s2", "accepted": True},
        {"id": "s4", "x": 390, "y": 230, "parent": "s3", "accepted": True},
        {"id": "s5", "x": 430, "y": 237, "parent": "s4", "accepted": True},
        {"id": "s6", "x": 472, "y": 220, "parent": "s5", "accepted": True},
        {"id": "s7", "x": 520, "y": 230, "parent": "s6", "accepted": True},
        {"id": "s8", "x": 570, "y": 226, "parent": "s7", "accepted": True},
        {"id": "r0", "x": 378, "y": 338, "parent": "s3", "accepted": False},
        {"id": "r1", "x": 438, "y": 332, "parent": "s5", "accepted": False},
        {"id": "r2", "x": 410, "y": 292, "parent": "s4", "accepted": False},
    ]
    path_ids = ["s0", "s1", "s2", "s3", "s4", "s5", "s6", "s7", "s8"]
    by_id = {sample["id"]: sample for sample in samples}
    trajectory = [
        {
            "index": index,
            "t": round(index * 0.32, 2),
            "phase": "ompl_rrtconnect_path",
            "joints": interpolate_joints(start_joints, goal_joints, index / (len(path_ids) - 1)),
            "workspace_point": {"x": by_id[sample_id]["x"], "y": by_id[sample_id]["y"]},
        }
        for index, sample_id in enumerate(path_ids)
    ]
    return {
        "planner": request.planner,
        "robot_id": "mercury_b1",
        "native_ompl_available": importlib.util.find_spec("ompl") is not None,
        "backend": "deterministic_rrtconnect_fallback",
        "status": "complete",
        "state_space": "dual_arm_joint_space_plus_workspace_projection",
        "collision_checker": "mock_fixture_aabb",
        "obstacle": {"x": 354, "y": 325, "width": 112, "height": 58},
        "samples": samples,
        "path": [by_id[sample_id] for sample_id in path_ids],
        "trajectory": trajectory,
        "duration_s": trajectory[-1]["t"],
        "notes": [
            "Local OMPL Python bindings are not installed; this response preserves the planner artifact contract.",
            "Install ROS2 MoveIt/OMPL or pybind OMPL support to replace this fallback with native planning.",
        ],
    }


def clamp(value: float, low: float, high: float) -> float:
    return round(max(low, min(high, value)), 4)


def sim_viewer_url() -> str:
    return os.getenv("GAZEBO_VIEWER_URL", "http://localhost:6080/vnc.html?autoconnect=true")


def sim_status_payload() -> dict:
    return {
        "status": "running" if sim_running else "stopped",
        "backend": "gazebo_docker_novnc",
        "viewer_url": sim_viewer_url() if sim_running else "/sim/gazebo/viewer",
        "fallback_viewer_url": "/sim/gazebo/viewer",
        "active_world": "mercury_pick_place.world",
        "active_target": sim_target,
        "active_episode": active_episode["episode_id"] if active_episode else None,
        "tcp_pose": sim_tcp_pose,
        "gripper_closed": sim_gripper_closed,
        "objects": len(SIM_OBJECTS),
    }


def append_episode_jsonl(name: str, payload: dict) -> None:
    if not active_episode:
        return
    path = Path(active_episode["run_dir"]) / name
    with path.open("a", encoding="utf-8") as f:
        f.write(json.dumps(payload, sort_keys=True) + "\n")


def sim_object_by_id(object_id: str | None) -> dict | None:
    if not object_id:
        return None
    return next((item for item in SIM_OBJECTS if item["id"] == object_id), None)


def current_episode_target() -> dict | None:
    if sim_target:
        return sim_target
    if active_episode and active_episode.get("selected_object_id"):
        item = sim_object_by_id(active_episode.get("selected_object_id"))
        if item:
            return {"object_id": item["id"], "goal": None, "updated_at": active_episode["started_at"]}
    return None


def build_training_sample(command: dict, event: str | None = None) -> dict:
    target = current_episode_target()
    object_id = target.get("object_id") if target else None
    item = sim_object_by_id(object_id)
    goal = target.get("goal") if target else None
    tcp_pose = command.get("tcp_pose", sim_tcp_pose)
    object_pose = item.get("pose") if item else None
    distance_to_goal = None
    if goal:
        distance_to_goal = round(
            ((tcp_pose["x"] - goal["x"]) ** 2 + (tcp_pose["y"] - goal["y"]) ** 2 + (tcp_pose["z"] - goal["z"]) ** 2) ** 0.5,
            5,
        )
    return {
        "schema_version": "sim_episode_v1",
        "t": command.get("t", 0.0),
        "observation": {
            "camera": {
                "color_topic": "/camera/color/image_raw",
                "depth_topic": "/camera/depth/image_raw",
                "frame_id": "camera_color_optical_frame",
                "placeholder": True,
            },
            "tcp_pose": tcp_pose,
            "joint_state": MOCK_JOINT_STATE,
            "selected_object": {
                "id": object_id,
                "pose": object_pose,
                "grasp": item.get("grasp") if item else None,
            },
            "gripper_state": {"closed": command.get("gripper_closed", sim_gripper_closed)},
            "target_goal": goal,
        },
        "action": {
            "source": "keyboard_teleop",
            "key": command.get("key"),
            "delta_pose": {
                "dx": command.get("dx", 0.0),
                "dy": command.get("dy", 0.0),
                "dz": command.get("dz", 0.0),
                "droll": command.get("droll", 0.0),
                "dpitch": command.get("dpitch", 0.0),
                "dyaw": command.get("dyaw", 0.0),
            },
            "gripper_toggle": command.get("key") == "Space",
        },
        "labels": {
            "event": event,
            "success": None,
            "distance_to_goal": distance_to_goal,
            "object_id": object_id,
        },
    }


def episode_schema_payload() -> dict:
    return {
        "schema_version": "sim_episode_v1",
        "description": "Training-ready Mercury/Gazebo teleop episode samples.",
        "sample_file": "training_samples.jsonl",
        "observation": {
            "camera": "RGB/depth topic references or future frame artifact paths.",
            "tcp_pose": "End-effector pose in base_link.",
            "joint_state": "Mock or real Mercury joint positions.",
            "selected_object": "Object id, pose, and grasp affordance metadata.",
            "gripper_state": "Open/closed state.",
            "target_goal": "Optional Cartesian goal pose.",
        },
        "action": {
            "source": "keyboard_teleop",
            "delta_pose": "Bounded Cartesian/orientation delta command.",
            "gripper_toggle": "Whether this step toggled the gripper.",
        },
        "labels": {
            "event": "Optional event marker such as grasp, place, success, or emergency_stop.",
            "success": "Filled in labels.json at episode stop.",
            "distance_to_goal": "TCP-to-goal distance when a target goal exists.",
            "object_id": "Selected object id.",
        },
    }


def docker_compose(*args: str) -> dict:
    cmd = ["docker", "compose", *args]
    try:
        result = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=25)
        return {
            "ok": result.returncode == 0,
            "cmd": " ".join(cmd),
            "stdout": result.stdout.strip(),
            "stderr": result.stderr.strip(),
        }
    except FileNotFoundError:
        return {"ok": False, "cmd": " ".join(cmd), "stderr": "Docker is not installed or not on PATH."}
    except subprocess.TimeoutExpired as exc:
        return {"ok": False, "cmd": " ".join(cmd), "stderr": f"Docker command timed out: {exc}"}


def cloud_worker_state_path(worker_id: str) -> Path:
    safe = "".join(char for char in worker_id if char.isalnum() or char in {"-", "_", "."})
    return CLOUD_WORKERS_DIR / f"{safe}.json"


def save_cloud_worker(worker: dict) -> dict:
    worker_id = worker["worker_id"]
    cloud_workers[worker_id] = worker
    cloud_worker_state_path(worker_id).write_text(json.dumps(worker, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return worker


def load_cloud_worker(worker_id: str) -> dict:
    if worker_id in cloud_workers:
        return cloud_workers[worker_id]
    path = cloud_worker_state_path(worker_id)
    if not path.exists():
        raise HTTPException(status_code=404, detail="Cloud worker not found")
    worker = json.loads(path.read_text(encoding="utf-8"))
    cloud_workers[worker_id] = worker
    return worker


def cloud_env() -> dict:
    return {
        **os.environ,
        "GCP_PROJECT_ID": GCP_PROJECT_ID,
        "GCP_PROJECT_NUMBER": GCP_PROJECT_NUMBER,
        "GCP_ZONE": GCP_ZONE,
        "GCP_ENV": GCP_ENV,
        "GCS_ARTIFACT_BUCKET": GCS_ARTIFACT_BUCKET,
    }


def run_cloud_script(script_name: str, *args: str, timeout: int = 120) -> dict:
    script = ROOT / "infra" / "gcp" / script_name
    try:
        result = subprocess.run(
            [str(script), *args],
            cwd=ROOT,
            capture_output=True,
            text=True,
            timeout=timeout,
            env=cloud_env(),
        )
    except FileNotFoundError as exc:
        raise HTTPException(status_code=503, detail=f"Cloud script not found: {script}") from exc
    except subprocess.TimeoutExpired as exc:
        raise HTTPException(status_code=504, detail=f"Cloud script timed out: {exc}") from exc
    stdout = result.stdout.strip()
    try:
        payload = json.loads(stdout[stdout.find("{"):]) if "{" in stdout else {}
    except json.JSONDecodeError:
        payload = {"raw_stdout": stdout}
    payload["ok"] = result.returncode == 0
    payload["cmd"] = " ".join([str(script), *args])
    payload["stdout"] = stdout
    payload["stderr"] = result.stderr.strip()
    if result.returncode != 0:
        raise HTTPException(status_code=502, detail=payload)
    return payload


def refresh_cloud_worker_status(worker: dict) -> dict:
    if worker.get("dry_run") or worker.get("status") in {"planned", "stopped", "stop_planned"}:
        return worker
    instance_name = worker.get("instance_name") or worker.get("worker_id")
    try:
        result = subprocess.run(
            [
                "gcloud",
                "compute",
                "instances",
                "describe",
                instance_name,
                "--project",
                worker.get("project_id", GCP_PROJECT_ID),
                "--zone",
                worker.get("zone", GCP_ZONE),
                "--format=json",
            ],
            cwd=ROOT,
            capture_output=True,
            text=True,
            timeout=20,
            env=cloud_env(),
        )
    except Exception:
        return worker
    if result.returncode != 0:
        worker["status"] = "unknown"
        worker["last_error"] = result.stderr.strip()
        return save_cloud_worker(worker)
    info = json.loads(result.stdout)
    status = str(info.get("status", "")).lower()
    external_ip = None
    interfaces = info.get("networkInterfaces") or []
    if interfaces and interfaces[0].get("accessConfigs"):
        external_ip = interfaces[0]["accessConfigs"][0].get("natIP")
    worker.update(
        {
            "status": "running" if status == "running" else status or "provisioning",
            "external_ip": external_ip,
            "viewer_url": f"http://{external_ip}:6080/vnc.html?autoconnect=true" if external_ip else worker.get("viewer_url"),
            "updated_at": time.time(),
        }
    )
    return save_cloud_worker(worker)


def write_episode_rerun(run_dir: Path, episode_id: str, commands: list[dict], events: list[dict]) -> Path | None:
    try:
        import rerun as rr
    except Exception:
        return None

    rrd_path = run_dir / "recording.rrd"
    rr.init(f"gazebo_mercury_{episode_id}", spawn=False)
    rr.save(str(rrd_path))
    rr.log("world/table", rr.Boxes3D(centers=[[0.42, 0.0, 0.0]], half_sizes=[[0.35, 0.28, 0.015]]))
    for item in SIM_OBJECTS:
        pose = item["pose"]
        rr.log(f"world/objects/{item['id']}", rr.Points3D([[pose["x"], pose["y"], pose["z"]]], labels=[item["label"]]))

    tcp_points = []
    for index, command in enumerate(commands):
        pose = command.get("tcp_pose", {})
        tcp_points.append([pose.get("x", 0.0), pose.get("y", 0.0), pose.get("z", 0.0)])
        rr.set_time("episode_time", timestamp=command.get("t", index * 0.1))
        rr.log("teleop/dx", rr.Scalars(command.get("dx", 0.0)))
        rr.log("teleop/dy", rr.Scalars(command.get("dy", 0.0)))
        rr.log("teleop/dz", rr.Scalars(command.get("dz", 0.0)))
        rr.log("mercury/gripper_closed", rr.Scalars(1.0 if command.get("gripper_closed") else 0.0))
        rr.log("mercury/tcp_pose", rr.Points3D([[pose.get("x", 0.0), pose.get("y", 0.0), pose.get("z", 0.0)]]))

    if tcp_points:
        rr.log("mercury/tcp_path", rr.LineStrips3D([tcp_points]))
    for index, event in enumerate(events):
        rr.set_time("episode_time", timestamp=event.get("t", index))
        rr.log("episode/events", rr.TextLog(f"{event.get('event', 'event')} :: {event.get('target', '')}"))
    rr.disconnect()
    return rrd_path


def finish_episode(success: bool, label: str | None) -> dict:
    global active_episode
    if not active_episode:
        raise HTTPException(status_code=404, detail="No active episode")

    run_dir = Path(active_episode["run_dir"])
    now = time.time()
    commands_path = run_dir / "commands.jsonl"
    events_path = run_dir / "events.jsonl"
    samples_path = run_dir / "training_samples.jsonl"
    commands = [json.loads(line) for line in commands_path.read_text(encoding="utf-8").splitlines() if line.strip()] if commands_path.exists() else []
    events = [json.loads(line) for line in events_path.read_text(encoding="utf-8").splitlines() if line.strip()] if events_path.exists() else []
    samples = [json.loads(line) for line in samples_path.read_text(encoding="utf-8").splitlines() if line.strip()] if samples_path.exists() else []
    duration = round(now - active_episode["started_at"], 3)
    selected_object = sim_object_by_id(active_episode.get("selected_object_id"))
    initial_object_pose = selected_object.get("pose") if selected_object else None
    final_object_pose = initial_object_pose
    displacement = 0.0
    metrics = {
        "status": "complete",
        "duration_sec": duration,
        "selected_object_id": active_episode.get("selected_object_id"),
        "command_count": len(commands),
        "training_sample_count": len(samples),
        "grasp_event_count": len([event for event in events if event.get("event") in {"grasp", "place", "success"}]),
        "success": success,
        "label": label or ("success" if success else "unlabeled"),
        "final_tcp_pose": sim_tcp_pose,
        "final_object_displacement_m": displacement,
    }
    metadata = {
        "episode_id": active_episode["episode_id"],
        "demo_id": active_episode["demo_id"],
        "started_at": active_episode["started_at"],
        "stopped_at": now,
        "schema_version": "sim_episode_v1",
        "selected_object": selected_object,
        "target": sim_target,
        "initial_state": {
            "tcp_pose": active_episode.get("initial_tcp_pose"),
            "object_pose": initial_object_pose,
            "gripper_closed": active_episode.get("initial_gripper_closed", False),
        },
        "final_state": {
            "tcp_pose": sim_tcp_pose,
            "object_pose": final_object_pose,
            "gripper_closed": sim_gripper_closed,
        },
        "required_topics": [
            "/camera/color/image_raw",
            "/camera/color/camera_info",
            "/camera/depth/image_raw",
            "/tf",
            "/tf_static",
            "/joint_states",
            "/mercury/tcp_pose",
            "/mercury/gripper_state",
            "/world/objects",
            "/teleop/commands",
            "/episode/events",
        ],
        "sim_backend": "gazebo_docker_novnc",
        "viewer_url": sim_viewer_url(),
    }
    manifest = {
        "demo_id": active_episode["demo_id"],
        "run_id": active_episode["episode_id"],
        "episode_id": active_episode["episode_id"],
        "status": "complete",
        "created_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(now)),
        "recording_url": None,
        "artifacts": [
            "episode_manifest.json",
            "metadata.json",
            "commands.jsonl",
            "events.jsonl",
            "training_samples.jsonl",
            "dataset_schema.json",
            "labels.json",
            "recording.mcap",
            "recording.rrd",
            "metrics.json",
        ],
    }
    (run_dir / "recording.mcap").write_text(
        json.dumps({"format": "mcap_placeholder", "topics": metadata["required_topics"], "commands": len(commands), "events": len(events)}, indent=2),
        encoding="utf-8",
    )
    rrd_path = write_episode_rerun(run_dir, active_episode["episode_id"], commands, events)
    if rrd_path and rrd_path.exists():
        public_rrd = REC_DIR / f"sim_gazebo_mercury_{active_episode['episode_id']}.rrd"
        shutil.copyfile(rrd_path, public_rrd)
        manifest["recording_url"] = f"http://localhost:8000/files/recordings/{public_rrd.name}"

    labels = {
        "schema_version": "sim_episode_v1",
        "episode_id": active_episode["episode_id"],
        "success": success,
        "label": label or ("success" if success else "unlabeled"),
        "selected_object_id": active_episode.get("selected_object_id"),
        "events": events,
        "final_object_displacement_m": displacement,
    }
    (run_dir / "metadata.json").write_text(json.dumps(metadata, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    (run_dir / "metrics.json").write_text(json.dumps(metrics, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    (run_dir / "labels.json").write_text(json.dumps(labels, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    (run_dir / "episode_manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    (run_dir / "manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    artifact_base = f"http://localhost:8000/files/runs/{active_episode['demo_id']}/{active_episode['episode_id']}"
    response = {
        **manifest,
        "metrics": metrics,
        "run_dir": str(run_dir),
        "artifact_urls": {name: f"{artifact_base}/{name}" for name in manifest["artifacts"]},
    }
    active_episode = None
    return response


def get_mercury_adapter() -> MercuryAdapterBase:
    global mercury_adapter
    if mercury_adapter is None:
        try:
            mercury_adapter = create_mercury_adapter(
                MERCURY_BACKEND,
                left_port=MERCURY_LEFT_PORT,
                right_port=MERCURY_RIGHT_PORT,
            )
        except Exception as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc
    return mercury_adapter

@app.get('/health')
def health():
    return {'status': 'ok', 'service': 'physical-ai-sandbox-api'}

@app.get('/cloud/config')
def cloud_config():
    return {
        "project_id": GCP_PROJECT_ID,
        "project_number": GCP_PROJECT_NUMBER,
        "zone": GCP_ZONE,
        "env": GCP_ENV,
        "artifact_bucket": GCS_ARTIFACT_BUCKET,
        "supported_worker_kinds": ["gazebo_rviz", "isaac_lab"],
        "ttl_minutes": GCP_WORKER_TTL_MINUTES,
        "idle_timeout_minutes": GCP_WORKER_IDLE_TIMEOUT_MINUTES,
    }

@app.post('/cloud/workers/start')
def cloud_worker_start(request: CloudWorkerStartRequest):
    if request.kind not in {"gazebo_rviz", "isaac_lab"}:
        raise HTTPException(status_code=400, detail="Supported worker kinds: gazebo_rviz, isaac_lab")
    if not (1 <= request.ttl_minutes <= 240):
        raise HTTPException(status_code=400, detail="ttl_minutes must be between 1 and 240")
    requested_id = uuid.uuid4().hex[:8]
    payload = run_cloud_script(
        "start_worker.sh",
        request.kind,
        requested_id,
        str(request.ttl_minutes),
        "true" if request.dry_run else "false",
        timeout=180 if not request.dry_run else 30,
    )
    now = time.time()
    worker = {
        **payload,
        "worker_id": payload.get("worker_id") or payload.get("instance_name"),
        "kind": request.kind,
        "created_at": now,
        "updated_at": now,
        "ttl_minutes": request.ttl_minutes,
        "idle_timeout_minutes": GCP_WORKER_IDLE_TIMEOUT_MINUTES,
        "artifact_prefix": f"gs://{GCS_ARTIFACT_BUCKET}/workers/{payload.get('worker_id') or payload.get('instance_name')}/",
        "commands": [],
    }
    return save_cloud_worker(worker)

@app.get('/cloud/workers/{worker_id}')
def cloud_worker_get(worker_id: str):
    return refresh_cloud_worker_status(load_cloud_worker(worker_id))

@app.post('/cloud/workers/{worker_id}/stop')
def cloud_worker_stop(worker_id: str):
    worker = load_cloud_worker(worker_id)
    instance_name = worker.get("instance_name") or worker_id
    payload = run_cloud_script(
        "stop_worker.sh",
        instance_name,
        "true" if worker.get("dry_run") else "false",
        timeout=120,
    )
    worker.update(payload)
    worker["status"] = "stopped" if not worker.get("dry_run") else "stop_planned"
    worker["updated_at"] = time.time()
    return save_cloud_worker(worker)

@app.post('/cloud/workers/{worker_id}/command')
def cloud_worker_command(worker_id: str, request: CloudWorkerCommandRequest):
    worker = load_cloud_worker(worker_id)
    if worker.get("status") in {"stopped", "stop_planned"}:
        raise HTTPException(status_code=409, detail="Cloud worker is stopped")
    record = {
        "t": time.time(),
        "command": request.command,
        "payload": request.payload or {},
        "forwarding": "contract_logged",
    }
    worker.setdefault("commands", []).append(record)
    worker["updated_at"] = record["t"]
    save_cloud_worker(worker)
    return {
        "status": "accepted",
        "worker_id": worker_id,
        "command": request.command,
        "forwarding": "contract_logged",
        "note": "Remote ROS/noVNC command bridge is the next implementation layer; this endpoint preserves the API contract now.",
    }

@app.get('/cloud/workers/{worker_id}/artifacts')
def cloud_worker_artifacts(worker_id: str):
    worker = load_cloud_worker(worker_id)
    prefix = worker.get("artifact_prefix") or f"gs://{GCS_ARTIFACT_BUCKET}/workers/{worker_id}/"
    return {
        "worker_id": worker_id,
        "artifact_prefix": prefix,
        "bucket": GCS_ARTIFACT_BUCKET,
        "expected_artifacts": [
            "episode_manifest.json",
            "metadata.json",
            "commands.jsonl",
            "events.jsonl",
            "recording.mcap",
            "recording.rrd",
            "metrics.json",
        ],
        "local_state_url": f"/files/runs/_cloud_workers/{worker_id}.json",
    }

@app.get('/robot/mercury/backend')
def mercury_backend():
    return {
        'backend': MERCURY_BACKEND,
        'left_port': MERCURY_LEFT_PORT if MERCURY_BACKEND == 'pymycobot' else None,
        'right_port': MERCURY_RIGHT_PORT if MERCURY_BACKEND == 'pymycobot' else None,
        'hardware_enabled': MERCURY_BACKEND == 'pymycobot',
    }

@app.get('/robot/mercury/state')
def mercury_state():
    return get_mercury_adapter().get_state()

@app.post('/robot/mercury/connect')
def mercury_connect():
    return get_mercury_adapter().connect()

@app.post('/robot/mercury/power-on')
def mercury_power_on():
    return get_mercury_adapter().power_on()

@app.post('/robot/mercury/power-off')
def mercury_power_off():
    return get_mercury_adapter().power_off()

@app.post('/robot/mercury/stop')
def mercury_stop():
    return get_mercury_adapter().stop_all()

@app.post('/robot/mercury/command')
def mercury_command(command: RobotAdapterCommand):
    safety = mercury_safety_gate.validate(command)
    return get_mercury_adapter().execute(command, safety)

@app.post('/planner/mercury/ompl')
def mercury_ompl_plan(request: MercuryOmplPlanRequest):
    return build_mercury_ompl_fallback_plan(request)

@app.get('/sim/gazebo/status')
def sim_gazebo_status():
    return sim_status_payload()

@app.post('/sim/gazebo/start')
def sim_gazebo_start():
    global sim_running
    result = docker_compose("--profile", "sim", "up", "-d", "gazebo-teleop")
    sim_running = True
    return {
        **sim_status_payload(),
        "docker": result,
        "note": "If the Gazebo/noVNC image is still building or unavailable, the playground fallback viewer remains usable.",
    }

@app.post('/sim/gazebo/stop')
def sim_gazebo_stop():
    global sim_running
    result = docker_compose("--profile", "sim", "stop", "gazebo-teleop")
    sim_running = False
    return {**sim_status_payload(), "docker": result}

@app.get('/sim/gazebo/viewer')
def sim_gazebo_viewer():
    return HTMLResponse(
        """
        <!doctype html>
        <html>
          <head>
            <meta charset="utf-8" />
            <style>
              body { margin: 0; font-family: system-ui, sans-serif; background: #101713; color: #fffdfa; }
              .stage { min-height: 100vh; display: grid; place-items: center; padding: 28px; }
              .panel { width: min(860px, 100%); border: 1px solid rgba(255,255,255,.16); padding: 24px; background: #17211d; }
              .world { height: 360px; margin-top: 18px; background: linear-gradient(#dfe9e4 0 58%, #83958c 58%); position: relative; overflow: hidden; }
              .robot { position: absolute; left: 44%; top: 22%; width: 90px; height: 210px; border-radius: 22px 22px 8px 8px; background: #fffdfa; border: 3px solid #17211d; }
              .arm { position: absolute; width: 170px; height: 18px; background: #2f3d38; top: 120px; transform-origin: 0 50%; border-radius: 9px; }
              .left { right: 48%; transform: rotate(152deg); }
              .right { left: 52%; transform: rotate(28deg); }
              .table { position: absolute; left: 16%; right: 16%; bottom: 74px; height: 18px; background: #2f3d38; border-radius: 12px; }
              .obj { position: absolute; bottom: 92px; width: 42px; height: 42px; border: 2px solid #17211d; }
              .red { left: 34%; background: #bf4c34; } .blue { left: 50%; background: #21766c; border-radius: 50%; } .yellow { left: 62%; background: #f4b24f; }
            </style>
          </head>
          <body>
            <main class="stage">
              <section class="panel">
                <strong>Gazebo / RViz noVNC fallback</strong>
                <p>The real Gazebo desktop should appear at port 6080 when the Docker service is running. This local fallback keeps the iframe alive and mirrors the Mercury pick-place scene contract.</p>
                <div class="world">
                  <div class="table"></div><div class="robot"></div><div class="arm left"></div><div class="arm right"></div>
                  <div class="obj red"></div><div class="obj blue"></div><div class="obj yellow"></div>
                </div>
              </section>
            </main>
          </body>
        </html>
        """
    )

@app.get('/sim/gazebo/objects')
def sim_gazebo_objects():
    return {"objects": SIM_OBJECTS}

@app.post('/sim/gazebo/target')
def sim_gazebo_target(request: SimTargetRequest):
    global sim_target
    if request.object_id not in {item["id"] for item in SIM_OBJECTS}:
        raise HTTPException(status_code=404, detail="Object not found")
    goal = request.goal.model_dump() if request.goal else None
    if goal:
        if not (-0.8 <= goal["x"] <= 0.8 and -0.8 <= goal["y"] <= 0.8 and 0.0 <= goal["z"] <= 0.8):
            raise HTTPException(status_code=400, detail="Goal is outside the bounded Mercury mock workspace")
    sim_target = {"object_id": request.object_id, "goal": goal, "updated_at": time.time()}
    append_episode_jsonl("events.jsonl", {"t": round(time.time() - active_episode["started_at"], 3), "event": "target_set", "target": sim_target} if active_episode else {"event": "target_set", "target": sim_target})
    return {"status": "target_set", "target": sim_target}

@app.post('/sim/gazebo/teleop')
def sim_gazebo_teleop(request: TeleopRequest):
    global sim_running, sim_tcp_pose, sim_gripper_closed
    if not sim_running:
        raise HTTPException(status_code=409, detail="Gazebo simulator is stopped")
    if request.emergency_stop:
        sim_running = False
        event = {"t": time.time(), "event": "emergency_stop", "key": request.key}
        append_episode_jsonl("events.jsonl", event)
        return {"status": "emergency_stop", "tcp_pose": sim_tcp_pose}

    sim_tcp_pose = {
        "x": clamp(sim_tcp_pose["x"] + request.dx, -0.8, 0.8),
        "y": clamp(sim_tcp_pose["y"] + request.dy, -0.8, 0.8),
        "z": clamp(sim_tcp_pose["z"] + request.dz, 0.02, 0.8),
        "roll": clamp(sim_tcp_pose["roll"] + request.droll, -3.14, 3.14),
        "pitch": clamp(sim_tcp_pose["pitch"] + request.dpitch, -3.14, 3.14),
        "yaw": clamp(sim_tcp_pose["yaw"] + request.dyaw, -3.14, 3.14),
    }
    if request.gripper_toggle:
        sim_gripper_closed = not sim_gripper_closed
    now = time.time()
    command = {
        "t": round(now - active_episode["started_at"], 3) if active_episode else 0.0,
        "key": request.key,
        "dx": request.dx,
        "dy": request.dy,
        "dz": request.dz,
        "droll": request.droll,
        "dpitch": request.dpitch,
        "dyaw": request.dyaw,
        "gripper_closed": sim_gripper_closed,
        "tcp_pose": sim_tcp_pose,
    }
    append_episode_jsonl("commands.jsonl", command)
    append_episode_jsonl("training_samples.jsonl", build_training_sample(command, request.event))
    if request.event:
        append_episode_jsonl("events.jsonl", {"t": command["t"], "event": request.event, "tcp_pose": sim_tcp_pose, "target": sim_target})
    return {"status": "accepted", "tcp_pose": sim_tcp_pose, "gripper_closed": sim_gripper_closed, "target": sim_target}

@app.post('/episodes/start')
def episode_start(request: EpisodeStartRequest):
    global active_episode, sim_running, sim_target
    if active_episode:
        raise HTTPException(status_code=409, detail="An episode is already active")
    if request.selected_object_id and request.selected_object_id not in {item["id"] for item in SIM_OBJECTS}:
        raise HTTPException(status_code=404, detail="Object not found")
    if request.goal and not (-0.8 <= request.goal.x <= 0.8 and -0.8 <= request.goal.y <= 0.8 and 0.0 <= request.goal.z <= 0.8):
        raise HTTPException(status_code=400, detail="Goal is outside the bounded Mercury mock workspace")
    sim_running = True
    episode_id = time.strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:8]
    demo_id = request.demo_id or "sim_gazebo_mercury"
    run_dir = RUNS_DIR / demo_id / episode_id
    run_dir.mkdir(parents=True, exist_ok=True)
    active_episode = {
        "episode_id": episode_id,
        "demo_id": demo_id,
        "run_dir": str(run_dir),
        "started_at": time.time(),
        "selected_object_id": request.selected_object_id,
        "initial_tcp_pose": dict(sim_tcp_pose),
        "initial_gripper_closed": sim_gripper_closed,
    }
    if request.selected_object_id:
        sim_target = {"object_id": request.selected_object_id, "goal": request.goal.model_dump() if request.goal else None, "updated_at": time.time()}
    (run_dir / "commands.jsonl").write_text("", encoding="utf-8")
    (run_dir / "events.jsonl").write_text("", encoding="utf-8")
    (run_dir / "training_samples.jsonl").write_text("", encoding="utf-8")
    (run_dir / "dataset_schema.json").write_text(json.dumps(episode_schema_payload(), indent=2, sort_keys=True) + "\n", encoding="utf-8")
    append_episode_jsonl("events.jsonl", {"t": 0.0, "event": "episode_start", "target": sim_target})
    return {
        "status": "recording",
        "episode_id": episode_id,
        "run_id": episode_id,
        "demo_id": demo_id,
        "target": sim_target,
        "schema_version": "sim_episode_v1",
        "run_dir": str(run_dir),
    }

@app.post('/episodes/stop')
def episode_stop(request: EpisodeStopRequest):
    return finish_episode(request.success, request.label)

@app.get('/experiments')
def experiments():
    if not REGISTRY.exists():
        raise HTTPException(status_code=404, detail='Experiment registry not found')
    with open(REGISTRY, 'r') as f:
        return yaml.safe_load(f) or {'experiments': []}

@app.get('/demos')
def demos():
    if not DEMOS.exists():
        raise HTTPException(status_code=404, detail='Demo catalog not found')
    with open(DEMOS, 'r') as f:
        payload = yaml.safe_load(f) or {'demos': []}
    for demo in payload.get('demos', []):
        readme = ROOT / 'demos' / demo['id'] / 'README.md'
        config = ROOT / 'demos' / demo['id'] / 'config.yaml'
        demo['readme_url'] = f'/files/demos/{demo["id"]}/README.md'
        demo['has_readme'] = readme.exists()
        demo['has_config'] = config.exists()
    return payload

@app.get('/experiments/{experiment_id}')
def experiment(experiment_id: str):
    registry = experiments()
    for item in registry.get('experiments', []):
        if item.get('id') == experiment_id:
            return item
    raise HTTPException(status_code=404, detail='Experiment not found')

@app.post('/assets/upload')
def upload_asset(file: UploadFile = File(...)):
    suffix = Path(file.filename or '').suffix.lower()
    if suffix not in ALLOWED_SUFFIXES:
        raise HTTPException(
            status_code=400,
            detail=f'Unsupported file type. Allowed: {", ".join(sorted(ALLOWED_SUFFIXES))}'
        )
    asset_id = str(uuid.uuid4())
    safe_name = Path(file.filename).name.replace('/', '_')
    out = ASSET_DIR / f'{asset_id}_{safe_name}'
    with out.open('wb') as buffer:
        shutil.copyfileobj(file.file, buffer)
    return {
        'asset_id': asset_id,
        'filename': safe_name,
        'bytes': out.stat().st_size,
        'kind': suffix.lstrip('.'),
        'path': str(out)
    }

@app.post('/jobs/simulate')
def simulate(asset_id: str, experiment_id: str = 'lerobot_policy_lab'):
    matches = list(ASSET_DIR.glob(f'{asset_id}_*'))
    if not matches:
        raise HTTPException(status_code=404, detail='Uploaded asset not found')
    return {
        'job_id': str(uuid.uuid4()),
        'status': 'queued_stub',
        'asset_id': asset_id,
        'experiment_id': experiment_id,
        'runner': 'sim_worker',
        'next_step': 'Wire this queue stub to Isaac Sim, MuJoCo, AIC, or a LeRobot evaluation runner.',
        'recording_target': str(REC_DIR / f'{experiment_id}_{asset_id}.rrd')
    }

@app.post('/jobs')
def create_job(request: JobRequest):
    run_id = str(uuid.uuid4())[:8]
    mode = request.mode or 'smoke'
    cmd = [
        sys.executable,
        str(ROOT / 'scripts' / 'run_demo.py'),
        '--demo',
        request.demo_id,
        '--mode',
        mode,
        '--run-id',
        run_id,
    ]
    try:
        result = subprocess.run(
            cmd,
            cwd=ROOT,
            check=True,
            capture_output=True,
            text=True,
            timeout=120,
        )
    except subprocess.CalledProcessError as exc:
        raise HTTPException(status_code=500, detail=exc.stderr or exc.stdout)
    except subprocess.TimeoutExpired as exc:
        raise HTTPException(status_code=504, detail=f'Demo timed out: {exc}')

    try:
        manifest = json.loads(result.stdout)
    except json.JSONDecodeError:
        raise HTTPException(status_code=500, detail=f'Invalid demo runner output: {result.stdout}')
    return manifest

@app.get('/jobs/{demo_id}/{run_id}')
def get_job(demo_id: str, run_id: str):
    manifest = RUNS_DIR / demo_id / run_id / 'manifest.json'
    if not manifest.exists():
        raise HTTPException(status_code=404, detail='Run not found')
    return json.loads(manifest.read_text(encoding='utf-8'))

@app.get('/artifacts/{demo_id}/{run_id}')
def get_artifacts(demo_id: str, run_id: str):
    run_dir = RUNS_DIR / demo_id / run_id
    if not run_dir.exists():
        raise HTTPException(status_code=404, detail='Run not found')
    manifest_path = run_dir / 'manifest.json'
    manifest = json.loads(manifest_path.read_text(encoding='utf-8')) if manifest_path.exists() else {}
    artifacts = []
    for path in sorted(p for p in run_dir.rglob('*') if p.is_file()):
        rel = path.relative_to(run_dir)
        artifacts.append({
            'name': str(rel),
            'bytes': path.stat().st_size,
            'url': f'/files/runs/{demo_id}/{run_id}/{rel}',
        })
    recording_url = manifest.get('recording_url')
    recording_path = run_dir / 'recording.rrd'
    if not recording_url and recording_path.exists():
        recording_url = f'http://localhost:8000/files/runs/{demo_id}/{run_id}/recording.rrd'
    return {'demo_id': demo_id, 'run_id': run_id, 'recording_url': recording_url, 'artifacts': artifacts}

@app.get('/recordings')
def recordings():
    return {
        'recordings': [
            {
                'name': p.name,
                'bytes': p.stat().st_size,
                'url': f'/files/recordings/{p.name}'
            }
            for p in sorted(REC_DIR.glob('*.rrd'))
        ]
    }

@app.get('/view/recordings/{filename}')
def view_recording(filename: str, request: Request):
    safe_name = Path(filename).name
    if safe_name != filename or Path(safe_name).suffix.lower() != '.rrd':
        raise HTTPException(status_code=400, detail='Expected a local .rrd recording filename')
    recording = REC_DIR / safe_name
    if not recording.exists():
        raise HTTPException(status_code=404, detail='Recording not found')

    recording_url = f'{request.url.scheme}://{request.url.netloc}/files/recordings/{quote(safe_name)}'
    return RedirectResponse(f'{FRONTEND_BASE}/?rrd={quote(recording_url, safe="")}#viewer')

@app.get('/robots/mercury_b1')
def mercury_b1_robot():
    robot_root = ROBOT_DIR / 'mercury_b1' / 'web'
    urdf = robot_root / 'mercury_b1.urdf'
    meshes = sorted(p.name for p in robot_root.glob('*.dae')) if robot_root.exists() else []
    return {
        'id': 'mercury_b1',
        'name': 'Mercury B1 Dual-arm Robot',
        'source_repo': 'https://github.com/elephantrobotics/mercury_ros2',
        'source_branch': 'humble',
        'urdf_url': '/files/robots/mercury_b1/web/mercury_b1.urdf' if urdf.exists() else None,
        'mesh_root_url': '/files/robots/mercury_b1/web/',
        'asset_status': 'available' if urdf.exists() and meshes else 'missing',
        'mesh_count': len(meshes),
        'meshes': meshes,
        'parameters': {
            'product_model': 'Mercury B1',
            'product_size_mm': [200, 192.5, 537],
            'dof': 17,
            'payload_kg': 1.0,
            'net_weight_kg': 8.0,
            'working_voltage_v': 24,
            'repeatability_mm': 0.05,
            'main_controller': 'NVIDIA Jetson Xavier NX 8GB',
            'camera': 'Obbec Dabai 3D camera',
            'base_io': {'inputs': 6, 'outputs': 6, 'voltage_v': 24},
            'tool_io': {'inputs': 1, 'outputs': 2, 'connector': 'M8 socket'},
            'communication': ['Wi-Fi', 'Ethernet', 'Bluetooth', 'USB', 'serial', 'TCP/IP', 'MODBUS'],
            'software': ['ROS 1', 'ROS 2 package assets', 'Python', 'C++', 'C#', 'JavaScript'],
        },
        'joint_names': [
            'body', 'head', 'eye',
            'joint1_L', 'joint2_L', 'joint3_L', 'joint4_L', 'joint5_L', 'joint6_L', 'joint7_L',
            'joint1_R', 'joint2_R', 'joint3_R', 'joint4_R', 'joint5_R', 'joint6_R', 'joint7_R',
        ],
    }
