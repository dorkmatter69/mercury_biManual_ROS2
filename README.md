# Mercury B1 Bimanual ROS 2 Sandbox

A simulation, planning and replay stack for the Elephant Robotics **Mercury B1** dual-arm robot (17 joints), built on **ROS 2 Humble (Ubuntu 22.04)** with MoveIt 2/OMPL, RViz, Gazebo and MuJoCo.

Plans are generated and checked in Python, scored against MuJoCo physics, refined by a joint-space MPC with a residual policy, and replayed into ROS 2 (`/joint_states` plus scene markers) for inspection in RViz, MoveIt and Gazebo.

> **Simulation only.** Nothing in the default `make` targets commands real hardware. See [Safety boundary](#safety-boundary).

## Verified results

Run locally on CPU on 21 Dec 2026 (`make test`-equivalent `pytest` and `make verify-mercury`):

| Check | Result |
|---|---|
| Unit tests (`tests/`) | 44 passed |
| Planner | accepted |
| MuJoCo physics replay | accepted, tracking error 0.491 rad |
| MPC rollout | complete, tracking error 0.020 rad |
| Best policy | `mpc_residual_v1` (vs `mpc_only`) |

Each verification run writes a JSON report to `runs/mercury_verification/<run_id>/` that the ROS 2 replay targets can play back.

## How it fits together

```text
goal (joint targets, or left/right TCP poses via IK)
  -> planner: joint / dual-arm interpolation, scene-aware candidates around obstacles
  -> safety gate: joint limits, Cartesian bounds, gripper and I/O checks
  -> MuJoCo replay: physics check and tracking score
  -> control: joint-space MPC + residual policy + safety projection
  -> report.json
  -> ROS 2 replay: /joint_states + /mercury_scene_markers
  -> RViz / MoveIt (OMPL) / Gazebo tabletop world
```

## Quick start

### 1. Planning and control stack (no ROS needed)

```bash
git submodule update --init          # vendor Mercury ROS 2 packages (humble branch)
python3 -m venv .venv && . .venv/bin/activate
pip install -r apps/api/requirements.txt pytest mujoco

pytest -q tests
python scripts/verify_mercury_stack.py           # planner + MuJoCo + MPC + policy comparison
python scripts/verify_mercury_scene_planner.py   # obstacle-aware plan
python scripts/verify_mercury_pose_planner.py    # IK-backed TCP pose goals
```

### 2. ROS 2 desktop (Docker + noVNC)

```bash
make mercury-ros-start    # ROS 2 Humble desktop at http://localhost:6080/vnc.html
make mercury-ros-build    # colcon build of mercury_description and mercury_b1
make mercury-rviz         # B1 URDF with joint sliders
make mercury-moveit-rviz  # MoveIt 2 planning view (OMPL)
make mercury-gazebo       # tabletop world with the B1 model
```

Replay a verified plan in ROS 2:

```bash
make mercury-gazebo-b1-replay  REPORT=runs/mercury_verification/<run_id>/verification_report.json
make mercury-rviz-scene-replay REPORT=runs/planning_mercury/<run_id>/scene_plan_report.json
make mercury-moveit-replay     REPORT=runs/planning_mercury/<run_id>/pose_plan_report.json
```

Full ROS 2 walkthrough: [mercury/sim/ros2/README.md](mercury/sim/ros2/README.md).

## Repository layout

| Path | Contents |
|---|---|
| `mercury/api/planning/` | Joint and dual-arm planners, scene-aware candidates, IK, MoveIt/OMPL backends, MuJoCo replay |
| `mercury/api/control/` | MPC, residual policy, safety projection, rollout and evaluation |
| `mercury/api/robotics/` | Command schemas, safety gate, mock and `pymycobot` adapters |
| `mercury/sim/ros2/` | Docker image, MoveIt config, RViz/Gazebo/MuJoCo launch scripts, replay publishers |
| `mercury/sim/mujoco/` | Simplified 17-DoF MuJoCo model and smoke runner |
| `sim/gazebo/` | Tabletop pick-and-place world and static B1 model |
| `mercury/vendor/mercury_ros2` | Elephant Robotics' official ROS 2 packages (submodule) |
| `infra/gcp/` | Scripts to run the sim image on GCP GPU workers |
| `apps/`, `demos/` | FastAPI + React portfolio front end and the reproducible demo catalog |

## Current limits

- Gazebo shows a **static visual** B1 model. Joint replay drives RViz directly; dynamic Gazebo control is not implemented yet. MuJoCo is the physics backend.
- `learned_policy_stub` is a placeholder until a trained policy checkpoint is connected.
- The MuJoCo model and IK are simplified approximations of the real arm.

## Safety boundary

`mercury_b1/launch/slider_control.launch.py` and `mercury_follow.launch.py` (vendor packages) import `pymycobot` and open serial devices such as `/dev/left_arm` and `/dev/right_arm`. No `make` target uses them. Run them only when you intend to drive real hardware.

## Demo catalog

`demos/` holds reproducible demo definitions (Mercury sim, AIC cable insertion baseline, vision goal provider, Gaussian scene replay and more). Each run writes `manifest.json`, `metrics.json`, `report.md` and artifacts to `runs/<demo_id>/<run_id>/`:

```bash
make run DEMO=aic_cable_insertion_baseline MODE=artifact_only
make smoke
```

Architecture notes: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).
