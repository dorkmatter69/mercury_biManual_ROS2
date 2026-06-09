# dorkmatters playground Session Context

Last updated: 2026-06-02

## Project Thesis

`dorkmatters playground` is a reproducible Physical AI lab for connecting real-world capture, digital twins, perception, contact-rich manipulation, policy learning, and deployment-grade replay.

The core pipeline is:

```text
real-world capture
-> digital twin / Gaussian scene
-> perception and calibration
-> teleop and demonstrations
-> AIC dexterity controller
-> BC / tactile / RL policy training
-> randomized evaluation
-> Rerun + web replay
```

The first flagship task is **AIC cable insertion** because local repos already contain a strong controller baseline, validation artifacts, MCAPs, BC funnel code, and a clear next blocker: replacing debug TF geometry with official-safe vision.

## Local Repo Roles

### Playground / Portfolio Layer

```text
/Users/phantomofthebedi/Developer/codex/physical-ai-vps-sandbox
```

Purpose:

- public-facing lab notebook
- demo catalog
- reproducible run artifacts
- FastAPI metadata/job API
- React/Vite frontend
- Rerun viewer wrapper

Important files:

```text
demos/catalog.yaml
scripts/run_demo.py
Makefile
apps/api/main.py
apps/frontend/src/App.jsx
docs/ARCHITECTURE.md
docs/SESSION_CONTEXT.md
runs/
```

Current implemented status:

- `GET /demos`
- `POST /jobs`
- `GET /jobs/{demo_id}/{run_id}`
- `GET /artifacts/{demo_id}/{run_id}`
- `GET /robots/mercury_b1`
- `make smoke`
- `make test`
- executable AIC baseline packaging demo
- executable AIC MCAP-to-Rerun conversion for controller state, reference TCP pose, pose commands, wrench, joints, and selected TF/scoring transforms
- executable Mercury B1 browser emulator demo
- official Mercury B1 URDF/DAE assets imported from Elephant Robotics `mercury_ros2`

### Mercury B1 Browser Emulator

The current TP7/Mercury path starts with a browser-side visual/control-semantics emulator, not Isaac Sim or real hardware.

Implemented local assets:

```text
mercury/vendor/mercury_ros2
mercury/assets/robots/mercury_b1/web/mercury_b1.urdf
mercury/assets/robots/mercury_b1/web/*.dae
mercury/frontend/MercuryEmulator.jsx
```

Important API/demo entries:

```text
GET /robots/mercury_b1
GET /files/robots/mercury_b1/web/mercury_b1.urdf
make run DEMO=mercury_browser_emulator MODE=smoke
```

The Mercury hardware boundary has started as a mock-first adapter package:

```text
mercury/api/robotics/schemas.py
mercury/api/robotics/safety.py
mercury/api/robotics/mercury_adapter.py
```

FastAPI endpoints:

```text
GET  /robot/mercury/backend
GET  /robot/mercury/state
POST /robot/mercury/connect
POST /robot/mercury/power-on
POST /robot/mercury/power-off
POST /robot/mercury/stop
POST /robot/mercury/command
```

Backend selection:

```text
MERCURY_BACKEND=mock       # default, safe local development
MERCURY_BACKEND=pymycobot  # real Mercury B1 hardware via pymycobot
MERCURY_LEFT_PORT=/dev/left_arm
MERCURY_RIGHT_PORT=/dev/right_arm
```

The emulator uses official Mercury B1 product constraints:

```text
17 DOF
1 kg payload
24 V base IO
6 base inputs / 6 base outputs
1 tool input / 2 tool outputs
NVIDIA Jetson Xavier NX 8GB
Obbec Dabai 3D camera
Wi-Fi / Ethernet / Bluetooth / USB / serial / TCP/IP / MODBUS
```

The current browser view is a deterministic SVG/CSS emulator with PLC signals, payload checks, perception freshness, safety gating, and scripted dual-arm motion. It intentionally does not simulate physics or send real robot commands.

Next Mercury milestones:

```text
browser emulator trajectory playback
-> cloud cuRobo planning worker
-> Mercury cuRobo config from official URDF
-> Isaac Sim / OVRTX USD path
-> real Mercury adapter through pymycobot or vendor ROS package
```

### Clean AIC Solution Repo

```text
/Users/phantomofthebedi/Developer/aic-embodied-insertion
```

Purpose:

- clean source of truth for AIC policy work
- portable policy code
- BC funnel scripts
- residual/SAC tooling
- MCAP conversion utilities
- tests and install scripts

Important files:

```text
policies/IntrinsicBridgePolicy.py
aic_model/aic_model/policy.py
aic_model/aic_model/residual_policy.py
bc_funnel/build_dataset.py
bc_funnel/train_bc_funnel.py
bc_funnel/evaluate_bc_offline.py
bc_funnel/learned_sfp_funnel_policy.py
scripts/install_into_aic.sh
scripts/extract_aic_run_diagnostics.py
```

Workflow:

```text
edit in aic-embodied-insertion
-> scripts/install_into_aic.sh
-> evaluate inside full AIC workbench
```

### Full AIC Workbench

```text
/Users/phantomofthebedi/Developer/intrinsic_challenge/src/aic
```

Purpose:

- heavy simulator/evaluator environment
- official AIC runtime packages
- perception work
- BC datasets/checkpoints
- MuJoCo residual experiments
- Docker/eval scripts

Important folders:

```text
aic_example_policies/
aic_model/
bc_funnel/
perception/
mujoco_residual/
docs/
```

The installed runtime policy lives at:

```text
aic_example_policies/aic_example_policies/ros/IntrinsicBridgePolicy.py
```

### AIC Artifacts

```text
/Users/phantomofthebedi/Developer/aic-artifacts
```

Purpose:

- validation runs
- scoring summaries
- MCAPs
- logs
- BC checkpoints

Known parsed artifact folder:

```text
final_validation_steady_push_frozen_validenv_20260513_023535
```

Metrics parsed into playground:

```text
mean_total: 203.613
median_total: 207.976
max_total: 233.152
gt200_count: 9/10
drop_count: 1
```

## 2026-06-09 Mercury B1 Handoff Context

Current local repo:

```text
/Users/phantomofthebedi/Developer/codex/physical-ai-vps-sandbox
```

GitHub backup:

```text
https://github.com/dorkmatter69/mercury_biManual_ROS2
branch: master
initial backup commit: e51fd8d Initial Mercury implementation backup
local bundle: /Users/phantomofthebedi/Developer/mercury-implementation.bundle
```

The repository now contains the Mercury planner/controller test harness through M6:

```text
M0 deterministic planner-test harness
M1 trajectory validation and benchmark comparison
M2 controller/MPC and residual policy evaluation hooks
M3/M4 scene-aware candidate planning and RViz scene replay
M5 pose-goal planning with simplified deterministic IK
M6 feature-detected OMPL and MoveIt integration scaffolding
```

Important planner API endpoints:

```text
GET  /planning/mercury/backends
GET  /planning/mercury/scenes
POST /planning/mercury/plan-joint
POST /planning/mercury/plan-dual-joint
POST /planning/mercury/plan-pose
POST /planning/mercury/plan-dual-pose
POST /planning/mercury/plan-scene-aware
POST /planning/mercury/validate-trajectory
POST /planning/mercury/replay-command
POST /planning/mercury/benchmark
```

Implemented planner backends:

```text
joint_lerp
dual_joint_lerp
scene_candidate_lerp
pose_numeric_ik_v1
dual_pose_numeric_ik_v1
ompl_rrtconnect       # feature-detected; unavailable unless Python OMPL bindings are installed
moveit_rrtconnect     # ROS/RViz path; unavailable outside a ROS2/MoveIt environment
mujoco_validate
```

Important Mercury planning files:

```text
mercury/api/planning/router.py
mercury/api/planning/schemas.py
mercury/api/planning/planner.py
mercury/api/planning/validators.py
mercury/api/planning/mujoco_replay.py
mercury/api/planning/scenes.py
mercury/api/planning/ik.py
mercury/api/planning/ompl_backend.py
mercury/api/planning/moveit_backend.py
```

ROS2 / RViz / MoveIt files:

```text
mercury/sim/ros2/Dockerfile
mercury/sim/ros2/setup_workspace.sh
mercury/sim/ros2/run_rviz_b1.sh
mercury/sim/ros2/run_scene_replay.sh
mercury/sim/ros2/run_moveit_rviz.sh
mercury/sim/ros2/run_moveit_trajectory_replay.sh
mercury/sim/ros2/mercury_b1_moveit_config/
```

Useful verification commands:

```text
apps/api/.venv/bin/python -m unittest tests.test_mercury_planning tests.test_mercury_control tests.test_mercury_verification tests.test_mercury_ros2_replay
apps/api/.venv/bin/python scripts/verify_mercury_stack.py --run-id m6_stack_verify --skip-mujoco
apps/api/.venv/bin/python scripts/verify_mercury_pose_planner.py --run-id m6_pose_verify
make verify-mercury-scene-planner
make verify-mercury-pose-planner
```

Last known verification:

```text
44 broader Mercury tests OK
M6 pose planner verifier accepted
M6 stack verifier accepted with new backend list
```

MoveIt/RViz local container flow:

```text
make mercury-ros-start
make mercury-ros-build
make mercury-moveit-rviz
make mercury-moveit-replay REPORT=runs/planning_mercury/<run_id>/pose_plan_report.json
```

GCP cleanup status:

```text
project: project-da693f7a-9b8c-40dd-a1d
archive bucket: gs://dm-dev-physical-ai-artifacts
archive object: gs://dm-dev-physical-ai-artifacts/cleanup/mercury-gcp-cleanup-20260608.tar.gz
archive size: 2.64 GiB
```

The GCS cleanup archive contains:

```text
runs/
recordings/
artifacts/docker/
mercury-implementation.bundle
cleanup manifest
```

Deleted GCP instances/disks after archive verification:

```text
aic-gpu-spot
aic-gpu-builder
dm-dev-gazebo-20260608154648-ecb644
dm-dev-gazebo-20260608175508-874d6d
dm-dev-isaac-20260608113249-l4
aic-sim-runner
dm-dev-gazebo-20260608133932-bf3f95
aic-gpu-fallback
aic-sim-stack-gpu
```

Final GCP verification from 2026-06-09:

```text
compute instances: none listed
persistent disks: none listed
cleanup archive in GCS: verified
```

Current architectural rule:

```text
planner proposes
validator filters
MuJoCo replays/scores
RViz visualizes
MPC/residual policy evaluates tracking/control
real Mercury hardware remains untouched unless explicitly wired through the existing safety gate
```

Prior handoff docs also mention a stronger capped candidate:

```text
steady-push-nic1-close-commit-capped-v1:frozen-20260513-0607
mean: 264.935
9/10 > 200
```

That stronger folder/tarball may be on the GCP VM/GCS rather than in the local `aic-artifacts` folder currently parsed.

### ENSC 884 Course Folder

```text
/Users/phantomofthebedi/Library/CloudStorage/OneDrive-SimonFraserUniversity(1sfu)/SFU/ENSC/ENSC 884 Robotics & Machine Learning
```

Purpose:

- robotics math/reference base
- course assignments and notes
- research paper library
- browser MuJoCo pick-and-place prototype

Important project:

```text
Project Folder/robotics-pick-and-place
```

This app is a React + Three.js + MuJoCo WASM + Gemini prototype:

```text
3D simulation
-> camera snapshot
-> vision model detects object
-> 2D detection projected into 3D
-> IK target
-> pick-and-place sequence
```

It is useful as a simple explainer/demo before the more industrial AIC insertion stack.

## AIC Controller Architecture

The AIC policy is structured as a safe, layered controller:

```text
Observation
-> GoalProvider
-> SkillExecutor
-> MPC
-> ResidualPolicy
-> SafetyProjection
-> set_pose_target()
```

### Observation Inputs

Typical AIC observation fields:

```text
center_image
camera_info
controller_state.tcp_pose
joint_states
wrist_wrench
gripper_state
task metadata
```

### GoalProvider

Produces task geometry:

```text
port_position
plug_position
tcp_position
pre_insert_pose
seated_pose
insertion_axis
orientation_error
distance_to_port
lateral_error
confidence
```

The current high-performing local policy used debug/ground-truth TF geometry. Official evaluation does not expose that path, so the next major blocker is replacing:

```text
DebugTFGoalProvider
```

with:

```text
VisionGoalProvider / PerceptionGoalProvider
```

### SkillExecutor

State machine:

```text
APPROACH
ALIGN
INSERT
VERIFY
RECOVER
ABORT
```

### MPC

Computes nominal motion toward the target pose:

```text
[vx, vy, vz, wx, wy, wz]
```

### ResidualPolicy

Uses force/contact to propose local corrections:

```text
FREE_SPACE
SOFT_CONTACT
JAMMED
```

### SafetyProjection

Final safety layer:

- clips linear/angular motion
- slows under high force
- stops under emergency force
- prevents learned components from bypassing controller safety

## Perception / VisionGoalProvider Plan

The immediate AIC technical objective is official-safe geometry estimation.

Target pipeline:

```text
center_image + camera_info + optional depth
-> keypoint model / FoundationPose / FoundationStereo
-> 2D keypoints or object pose
-> PnP / pose estimation
-> GoalState
-> existing AIC controller
```

The full AIC workbench already contains a perception path:

```text
perception/keypoint_schema.yaml
perception/keypoint_model.py
perception/pose_estimation.py
perception/project_port_keypoints.py
perception/visualize_overlays.py
perception/train_port_keypoint_model.py
perception/vision_goal_provider.py
```

Recommended development order:

1. Inventory MCAP topics.
2. Extract camera-enabled samples.
3. Use debug/teacher TF to label keypoints and port pose.
4. Visualize overlays.
5. Train keypoint heatmap model.
6. Solve PnP for port pose.
7. Run hybrid mode:

```text
command using debug TF
run vision in parallel
log vision-vs-debug error
```

8. Only then try closed-loop `AIC_GOAL_PROVIDER=vision`.

## Training Data And Episode Stack

The most important implementation concern is building high-quality annotated episodes.

Each timestep should capture:

```text
time
image
camera_info
tcp_pose
joint_states
wrench
goal_state
phase
action
safety_mode
contact_state
```

Episode-level metadata:

```text
run_id
trial_id
target_module
port_type
score
success/failure
drop
duration
peak_force
final_insertion_depth
trajectory_smoothness
```

### Dataset Uses

One episode can produce several training/eval datasets:

```text
perception:
  image -> port keypoints / port pose

behavior cloning:
  state_t -> action_t

contact/risk:
  state_t + action_t -> future outcome

residual learning:
  nominal_action_t + contact_state_t -> correction_t

evaluation:
  rollout -> score, force, insertion depth, retries
```

Priority order:

1. geometry/perception labels
2. contact/risk labels
3. action/trajectory labels
4. residual/RL labels

## Model And Tooling Map

### Behavior Cloning

Learns:

```text
observation history -> expert action
```

Best first learned baseline. Uses teleop or scripted-controller data.

### Contact-Augmented BC

Adds:

```text
wrench
contact state
force threshold crossings
jam labels
```

Goal: test whether contact features improve random-spawn generalization.

### SAC / Residual RL

Learns small corrections on top of the stable controller:

```text
nominal controller action + contact state -> residual correction
```

Best for jam recovery and contact-rich local adjustment.

### DPPO

Fine-tunes a BC/diffusion-style policy with reward. Later-stage training track after BC and evaluation infrastructure are stable.

### VLA / Action Tokens

Useful for high-level skill selection or language-conditioned behavior. Should not directly drive millimeter-level insertion at first.

### FoundationPose

Role:

```text
known object / port CAD + image/depth -> 6D object pose
```

Supports perception. Does not replace controller.

### FoundationStereo

Role:

```text
rectified stereo images -> dense disparity/depth -> point cloud
```

Useful for official-safe geometry, scene reconstruction, and depth when LiDAR/debug TF is unavailable.

### Hydra

Role:

```text
RGB-D + robot joints + robot mesh + segmentation
-> camera-to-robot calibration / transform health
```

Supports spatial trust.

### GTSAM

Role:

Manifold-aware pose and uncertainty representation:

```text
SE(3) robot/camera/object/end-effector poses
```

Use conceptually for transform graphs and uncertainty; do not treat poses/quaternions as arbitrary Euclidean vectors.

### OMPL / MoveIt / cuMotion / cuRobo

Role:

Geometric motion feasibility and trajectory planning:

```text
SceneState + ObjectState + TaskGoal
-> collision-free trajectory candidates
```

OMPL solves planning; it does not provide perception, collision models, or visualization by itself.

### ScheduleStream

Role:

Temporal multi-arm scheduling:

```text
symbolic task graph + continuous samplers
-> timed dual-arm action schedule
```

Distinct from OMPL/MoveIt, which solve geometric feasibility.

### SimToolReal

Role:

Robot policy/sim-to-real side:

```text
randomized tool/object simulations
-> train manipulation policies
-> evaluate transfer
```

### MANUS / HumanEgo

Role:

Human hand-object understanding:

```text
egocentric or multiview human manipulation
-> hand pose
-> object pose
-> contact/grasp structure
-> demonstration trajectory
```

Together with SimToolReal:

```text
MANUS/HumanEgo = understand what human did
SimToolReal/AIC = train robot to do it robustly
```

### NeuralFeels

Role:

Visuo-tactile neural-field reconstruction/tracking. Later tactile/contact perception demo or richer contact-feature adapter.

### Gaussian / Spatial Tools

`gsplat`:

- reproducible Python/CUDA Gaussian training/rendering

`SuperSplat`:

- browser-based Gaussian splat inspection/edit/publish

`LichtFeld Studio`:

- advanced native splat training/editing/export

`4DGT`:

- dynamic 4D Gaussian reconstruction for scenes changing over time

`PPISP`:

- photometric correction / rendering-quality enhancement for radiance-field pipelines

`OpenUSD ParticleField`:

- long-term USD representation path for particles / Gaussian splats

### NVIDIA VoMP

Role:

Predicts material priors from geometry/views:

```text
mesh / splat / NeRF / SDF + multiview renders
-> density
-> Young's modulus
-> Poisson ratio
```

Use as a physics prior for scanned assets, then domain-randomize around the prediction. Do not treat as safety-critical ground truth.

## MITACS Proposal Alignment

The MITACS proposal title:

```text
Contact-Grounded Skill Transfer and Temporal Multi-Arm Scheduling
for TP7 Ada/Mercury-Style Physical AI Robots
```

Core implementation framing:

```text
calibrated perception
-> SceneState / ObjectState
-> ContactGoal + RiskEstimate
-> temporal task scheduling
-> motion planning / IK
-> safety-gated execution
-> logged evaluation and replay
```

The proposal is not about transferring raw SCHUNK tactile commands. It transfers object-centric abstractions:

```text
ContactGoal
RiskEstimate
approach vector
contact patch
deformation bound
slip / jam / damage risk
retry / abort condition
```

AIC is the first concrete proof point for this thesis:

```text
cable insertion
-> force/contact/risk labels
-> controller baseline
-> VisionGoalProvider
-> contact-augmented learned policies
-> random-spawn evaluation
```

TP7/Ada stack fit:

```text
language/task intent
-> symbolic task plan
-> perception / scene state
-> OMPL/MoveIt/cuRobo trajectory planning
-> AIC-style contact-rich skill controller
-> edge safety gate
-> hardware adapter
-> Rerun evaluation
```

## Implemented Playground Demos

Current catalog:

```text
aic_cable_insertion_baseline
vision_goal_provider
iphone_gaussian_scene
dynamic_gaussian_replay
human_to_robot_data
contact_augmented_aic
dppo_finetuning
```

Run commands:

```bash
make smoke
make test
make run DEMO=aic_cable_insertion_baseline MODE=artifact_only
```

Current AIC baseline demo packages local validation artifacts into:

```text
runs/aic_cable_insertion_baseline/{run_id}/
  manifest.json
  config.resolved.yaml
  metrics.json
  logs.txt
  report.md
  artifacts/
    score_matrix.csv
    aic_summary.json
    recording_url.txt
    mcap_to_rrd_summary.json
```

The AIC baseline demo now converts a representative validation MCAP into a real local `.rrd` recording:

```text
scripts/aic_mcap_to_rrd.py
recordings/aic_cable_insertion_baseline_{run_id}.rrd
```

Representative conversion stats:

```text
duration_sec: 11.9999
messages_seen: 32362
tcp_samples: 1250
command_samples: 390
transforms_logged: 14157
topics:
  /aic_controller/controller_state
  /aic_controller/pose_commands
  /fts_broadcaster/wrench
  /joint_states
  /tf
  /tf_static
  /scoring/tf
```

The validation bags inspected so far do not contain camera image topics, so camera replay requires a camera-enabled MCAP using the perception recorder path.

## Next Recommended Work

### 1. AIC MCAP Topic Inventory

Find what is inside existing MCAPs:

```text
camera images
camera_info
tf
joint states
wrench
controller state
policy logs
```

If camera topics are missing, use the perception folder's camera-enabled recorder path.

### 2. AIC Episode Extractor

Build:

```text
scripts/aic_mcap_to_episode.py
```

Output:

```text
episodes/{run_id}/{trial_id}/episode.jsonl
```

### 3. AIC Episode To Rerun

Build:

```text
scripts/aic_episode_to_rrd.py
```

Log:

```text
/world/robot/tcp
/world/target/port
/aic/force
/aic/phase
/aic/score
/camera/center
```

Output:

```text
recordings/aic_{run_id}_{trial_id}.rrd
```

### 4. VisionGoalProvider Integration

Bring perception work into the clean overlay repo or keep it as an installable workbench module. Add provider selector:

```bash
AIC_GOAL_PROVIDER=debug_tf|vision|hybrid
```

Hybrid mode should command with debug TF and log vision-vs-debug error.

### 5. Contact/Risk Schema

Define:

```text
SceneState
ObjectState
ContactGoal
RiskEstimate
ExecutionOutcome
```

Use AIC episodes to populate force/contact/risk/outcome labels.

### 6. Policy Benchmarks

Compare:

```text
controller only
BC
BC + force/contact
residual SAC
DPPO
```

Evaluate:

```text
fixed spawns
random spawns
hard contact states
```

Metrics:

```text
success rate
insertion depth
time to success
peak force
force duration above threshold
retry count
drop count
trajectory smoothness
random-spawn generalization gap
```

## Professor-Friendly TL;DR

The project is a deployment-aware Physical AI stack for contact-rich, high-mix manipulation. It uses calibrated perception to build a reliable scene state, transfers tactile-rich source demonstrations into object-centric `ContactGoal` and `RiskEstimate` representations, plans motion through symbolic scheduling plus geometric planners, executes through safety-gated robot controllers, and evaluates everything with reproducible Rerun/logged artifacts. The AIC cable-insertion repo is the first concrete case study: the controller already works with debug geometry, and the next research step is to replace that hidden geometry with official-safe vision while building annotated episodes for perception, contact-risk prediction, and policy improvement.
