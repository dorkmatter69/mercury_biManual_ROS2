# TP7 Mock Node Architecture

## Scope

This mock architecture defines a planner-first Real2Sim2Lab2Real stack for the TP7/SFU Mitacs project. It assumes a tactile-rich SFU source robot, a non-tactile or weak-contact TP7/Mercury-style target robot, and a strict safety boundary between AI planning and robot execution.

The central control rule is:

```text
Agents, learned models, schedulers, and samplers propose.
ROS 2 validators, safety gates, and robot adapters dispose.
```

No agent or learned model sends raw low-level robot commands.

## Runtime Layers

```text
Operator / task request
  -> AI task planner and SKU memory
  -> calibrated scene state
  -> contact goal and risk estimate
  -> temporal scheduler
  -> motion planner / cuRobo trajectory worker
  -> safety gate
  -> robot adapter
  -> robot controller
  -> execution logs
  -> cloud data flywheel
```

## Edge Node Graph

The edge graph runs on the robot computer, lab workstation, or a small on-prem server close to the robot. It owns freshness, safety, logging, and low-latency robot I/O.

```text
/camera/rgbd_driver
  publishes: /camera/color, /camera/depth, /camera/info

/robot_state_bridge
  publishes: /joint_states, /tool_state, /controller_state, /heartbeat

/tf_health_monitor
  subscribes: /tf, /tf_static, /camera/info, /calibration/result
  publishes: /tf_health

/object_segmentation_node
  subscribes: /camera/color, /camera/depth
  publishes: /object_masks

/pose_estimation_node
  subscribes: /camera/color, /camera/depth, /object_masks, /tf_health
  publishes: /object_pose_estimates

/deformation_feature_node
  subscribes: /camera/color, /camera/depth, /object_masks, /object_pose_estimates
  publishes: /deformation_features, /visual_slip_features

/world_model_node
  subscribes: /joint_states, /tf, /tf_health, /object_pose_estimates, /deformation_features
  publishes: /scene_state, /object_state

/contact_goal_node
  subscribes: /scene_state, /object_state, /sku_contact_profile
  publishes: /contact_goal_candidates

/risk_model_node
  subscribes: /scene_state, /object_state, /contact_goal_candidates, /contact_proxy
  publishes: /risk_estimates

/schedulestream_bridge_node
  subscribes: /task_graph, /scene_state, /contact_goal_candidates, /risk_estimates
  publishes: /scheduled_actions

/motion_planner_adapter
  subscribes: /scheduled_actions, /scene_state, /collision_scene
  publishes: /trajectory_candidates

/curobo_planner_bridge
  subscribes: /scheduled_actions, /scene_state, /collision_scene, /robot_config
  publishes: /trajectory_candidates, /planning_metrics
  runs: cloud GPU worker or lab NVIDIA workstation

/safety_gate_node
  subscribes: /trajectory_candidates, /tf_health, /risk_estimates, /heartbeat, /operator_approval
  publishes: /approved_robot_commands, /rejected_robot_commands

/mercury_tp7_robot_adapter
  subscribes: /approved_robot_commands
  publishes: /robot_command_status, /controller_state

/contact_proxy_node
  subscribes: /tool_state, /controller_state, /object_state, /visual_slip_features
  publishes: /contact_proxy

/mcap_logger
  subscribes: selected runtime topics
  writes: local MCAP or rosbag2 chunks

/edge_upload_agent
  subscribes: /episode_manifest, /upload_queue
  uploads: validated logs, metrics, thumbnails, and metadata to cloud storage
```

## Source Teacher Nodes

These run only for the SFU Kinova/SCHUNK tactile-teacher setup.

```text
/kinova_kortex_bridge
  publishes: /joint_states, /ee_pose, /wrench_or_effort_proxy
  accepts: guarded Cartesian or joint commands

/schunk_sdh_bridge
  publishes: /hand_joint_state, /tactile_pressure, /grasp_state
  accepts: guarded finger and pivot commands

/sfu_grasp_rectangle_node
  subscribes: /camera/color, /camera/depth, /object_masks
  publishes: /grasp_rectangle, /grasp_primitive

/tactile_labeler_node
  subscribes: /tactile_pressure, /hand_joint_state, /object_state, /execution_outcome
  publishes: /contact_labels, /slip_labels, /missed_contact_labels
```

The source teacher emits labels, not transferable motor commands.

## Cloud Data Plane

Cloud services are not in the robot control loop. They support storage, indexing, offline processing, model training, replay, and reporting.

```text
Object storage
  raw MCAP/rosbag2 chunks
  RGB/depth snippets
  masks and thumbnails
  mesh/USD/CAD/reference images
  trained model artifacts

Metadata database
  SKUContactProfile
  EpisodeManifest
  ExecutionOutcome
  calibration records
  model versions
  dataset splits

Processing queue
  log validation jobs
  LeRobot export jobs
  feature extraction jobs
  offline reconstruction jobs
  training/evaluation jobs

Vector/search index
  episode summaries
  failure reports
  operator notes
  similar SKU retrieval

Dashboard/API
  experiment registry
  episode browser
  risk model metrics
  calibration health history
  transfer-readiness report
  Mercury B1 browser emulator and trajectory playback
```

## Data Ingestion Flow

### Edge Ingestion

1. Runtime topics are recorded locally into short MCAP or rosbag2 chunks.
2. Each chunk gets an `EpisodeManifest` with task id, SKU id, robot id, software versions, calibration id, and operator notes.
3. The edge validates basic integrity before upload: timestamps, missing topics, frame ids, transform freshness, camera info, and command/rejection records.
4. Upload is asynchronous. Robot execution does not wait for cloud confirmation.
5. If the network fails, the edge keeps a local upload queue and marks episodes as pending.

### Cloud Processing

1. Store raw logs immutably.
2. Extract synchronized samples for perception, contact, and risk modelling.
3. Generate thumbnails and replay artifacts for review.
4. Export learning-ready datasets in LeRobot-style format.
5. Compute metrics: calibration residuals, pose freshness, contact consistency, slip/deformation scores, risk calibration, and outcome taxonomy.
6. Version models and push approved lightweight artifacts back to the edge.

## Message Schemas

The minimum mock schemas are:

```text
SKUContactProfile
SceneState
ObjectState
ContactGoal
RiskEstimate
ScheduleStreamTask
RobotAdapterCommand
ExecutionOutcome
EpisodeManifest
ModelArtifact
CalibrationRecord
PlannedTrajectory
PlanningMetrics
```

These should be represented as Pydantic models for API/cloud processing and ROS 2 messages or JSON-encoded messages at the robotics boundary.

## Edge Versus Cloud Responsibilities

| Responsibility | Edge | Cloud |
|---|---|---|
| Robot drivers | yes | no |
| Safety gate | yes | no |
| Stale data rejection | yes | no |
| Emergency hold/retreat/abort | yes | no |
| Runtime logging | yes | no |
| Heavy training | no | yes |
| Dataset indexing | limited | yes |
| Episode review | limited | yes |
| Long-term storage | cache only | yes |
| Model registry | pull approved artifacts | source of truth |
| Agent workflows | constrained operator assist | full offline analysis |

## Agent Framework Use

Agents should be used above the safety boundary for workflow automation, not servo control.

### Recommended Default: LangGraph

Use LangGraph for explicit, stateful workflows where we need deterministic transitions, retries, human approval, and auditability.

Good fits:

- episode triage workflow;
- failed-trial root-cause assistant;
- SKU onboarding assistant;
- calibration checklist assistant;
- TP7 transfer memo generator;
- data-quality gate before training;
- operator approval workflow.

Why it fits this project:

- the robotics stack is already graph-shaped;
- explicit nodes and transitions match safety and audit needs;
- stateful retries are useful for long-running ingestion/training jobs.

### Good Secondary Option: OpenAI Agents SDK

Use the OpenAI Agents SDK for coding, file inspection, report generation, and sandboxed long-running engineering tasks. It is suitable for developer tooling around the project, not the hard robot loop.

Good fits:

- generating ROS interface stubs;
- inspecting logs and producing reports;
- maintaining docs and integration specs;
- running controlled data-processing tools in a sandbox.

### Good Human-Team Option: CrewAI

Use CrewAI if the demo needs named roles such as `Data Curator`, `Calibration Reviewer`, `Risk Analyst`, and `Report Writer`.

Good fits:

- proposal/demo storytelling;
- structured multi-role review;
- non-real-time pipeline automation.

### Use Cautiously: AutoGen / Microsoft Agent Framework

AutoGen-style multi-agent conversation is useful for experiments, but it is less attractive as the main control-plane abstraction here. If Microsoft Agent Framework is already preferred by a partner, use it for enterprise integration or Azure-heavy workflows, not robot control.

## Proposed Agent Workflows

### SKU Onboarding Agent

```text
Inputs: CAD/reference images, SKU metadata, material tags
Tools: object storage, metadata DB, segmentation/pose jobs
Outputs: SKUContactProfile draft, missing-data checklist, onboarding report
Human gate: approve SKU profile before robot use
```

### Calibration Review Agent

```text
Inputs: CalibrationRecord, tf_health history, reprojection residuals
Tools: plotting, episode browser, calibration logs
Outputs: pass/fail recommendation and reason
Human gate: lab operator or supervisor approval
```

### Episode Triage Agent

```text
Inputs: ExecutionOutcome, MCAP summary, rejected commands, risk estimates
Tools: log index, replay thumbnails, metrics API
Outputs: failure taxonomy label, likely root cause, next experiment suggestion
Human gate: reviewer confirms labels
```

### Training Data Curator Agent

```text
Inputs: episode manifests and labels
Tools: dataset validator, LeRobot exporter, object storage
Outputs: dataset split, rejected episodes, data-quality report
Human gate: approve dataset version before training
```

### Transfer Memo Agent

```text
Inputs: source results, target adapter assumptions, hardware/API notes
Tools: experiment registry, metrics DB, report templates
Outputs: TP7 integration memo and risk register update
Human gate: intern/supervisor review
```

## MVP Implementation Order

1. Define Pydantic schemas and a mock topic catalog.
2. Implement local file-backed episode ingestion using MCAP placeholders or JSONL logs.
3. Add FastAPI endpoints for episodes, SKUs, calibration records, and outcomes.
4. Add cloud-style object storage abstraction with local filesystem first and S3/MinIO later.
5. Add LeRobot export skeleton.
6. Add a LangGraph workflow for episode triage.
7. Add a mocked safety-gated command path.
8. Add dashboard panels for ingestion status, calibration health, risk outcomes, and transfer readiness.

## Minimal Demo Path

The minimal feasible demo does not need real TP7 hardware.

```text
Recorded or synthetic episode
  -> ingestion validator
  -> SceneState and ObjectState extraction
  -> ContactGoal draft
  -> engineered RiskEstimate
  -> mocked ScheduleStream action
  -> safety gate accepts/rejects
  -> ExecutionOutcome logged
  -> episode triage agent produces report
  -> dashboard displays transfer memo evidence
```

This proves the data flywheel, safety boundary, and transfer representation before full robot access.

## Mercury B1 Browser Emulator

The local Mercury implementation begins as a browser-side visual/control-semantics emulator using official Elephant Robotics assets:

```text
mercury/vendor/mercury_ros2
mercury/assets/robots/mercury_b1/web/mercury_b1.urdf
mercury/assets/robots/mercury_b1/web/*.dae
```

The FastAPI robot metadata endpoint is:

```text
GET /robots/mercury_b1
```

The executable demo is:

```text
make run DEMO=mercury_browser_emulator MODE=smoke
```

The browser emulator validates these official Mercury B1 constraints:

```text
17 DOF
1 kg payload
24 V IO
6 base inputs / 6 base outputs
1 tool input / 2 tool outputs
Jetson Xavier NX
Obbec Dabai 3D camera
```

It shows mock TwinCAT-style PLC signals, perception freshness, safety-gate acceptance/rejection, and deterministic dual-arm motion. It does not simulate contact physics or command real hardware.

## Mercury Adapter Boundary

The Mercury hardware boundary is implemented as a mock-first adapter layer:

```text
RobotAdapterCommand
  -> MercurySafetyGate
  -> MockMercuryAdapter or PymycobotMercuryAdapter
  -> Mercury B1 vendor API
```

Current API endpoints:

```text
GET  /robot/mercury/backend
GET  /robot/mercury/state
POST /robot/mercury/connect
POST /robot/mercury/power-on
POST /robot/mercury/power-off
POST /robot/mercury/stop
POST /robot/mercury/command
```

The default backend is `MERCURY_BACKEND=mock`. Real hardware is only enabled when `MERCURY_BACKEND=pymycobot` is explicitly configured. The adapter validates payload, E-stop state, pose freshness, risk state, calibration health, heartbeat, operator approval, joint limits, coordinate limits, gripper commands, and IO pin ranges before dispatch.

## cuRobo Cloud Planning Worker

cuRobo should be integrated as a GPU-side trajectory backend after the browser emulator is stable.

```text
Mercury browser emulator / API
  -> planning request: start joints + goal pose + collision scene
  -> GCP GPU cuRobo worker
  -> planned_trajectory.json + planning_metrics.json
  -> browser trajectory playback
  -> safety gate
```

Recommended first worker target:

```text
GCP g2-standard-8
NVIDIA L4 GPU
Ubuntu 22.04
CUDA-compatible PyTorch
cuRobo
official Mercury B1 URDF/mesh assets
Mercury cuRobo robot config and collision spheres
```

The main engineering task is converting the official Mercury B1 URDF/DAE asset set into a cuRobo-compatible robot config, including joint limits, end-effector frame names, collision geometry, and self-collision settings.
