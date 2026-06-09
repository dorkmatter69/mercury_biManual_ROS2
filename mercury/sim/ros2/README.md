# Mercury B1 ROS2 RViz/Gazebo Local Setup

This folder contains the local ROS2 desktop rollout for visualizing Mercury B1 in RViz, opening the existing Gazebo tabletop world, and inspecting the simplified Mercury MuJoCo model.

The default path is visual/simulation-only. It does not command real Mercury hardware.

## Start The Desktop

```bash
make mercury-ros-start
```

Open:

```text
http://localhost:6080/vnc.html?autoconnect=true
```

Password:

```text
ubuntu
```

## Build The ROS2 Workspace

```bash
make mercury-ros-build
```

This creates `/workspace/mercury_ws` inside the container and builds the vendored `mercury_description` and `mercury_b1` packages.

## Launch RViz With Mercury B1

```bash
make mercury-rviz
```

Expected result: RViz opens in the noVNC desktop with the Mercury B1 URDF and joint sliders.

## Launch The Gazebo Tabletop World

```bash
make mercury-gazebo
```

Expected result: Gazebo opens in the noVNC desktop with the existing table/object scene and a visual Mercury B1 model from `sim/gazebo/models/mercury_b1_static`.

Check that the B1 model is wired into the Gazebo world:

```bash
make mercury-gazebo-b1-check
```

Publish a short safe `/joint_states` demo for RViz:

```bash
make mercury-gazebo-b1-demo
```

Replay a verified planner trajectory through `/joint_states`:

```bash
make verify-mercury
make mercury-gazebo-b1-replay REPORT=runs/mercury_verification/<run_id>/verification_report.json
```

This reads the trajectory from the verification report, converts Mercury degrees to ROS radians, and publishes the 17 B1 joint positions to `/joint_states` in a loop. RViz follows this directly. Gazebo still shows a static visual model, so this target is a visual replay bridge, not Gazebo dynamics control.

Replay an obstacle-aware scene plan with RViz scene markers:

```bash
make verify-mercury-scene-planner
make mercury-rviz-scene-replay REPORT=runs/planning_mercury/<run_id>/scene_plan_report.json
```

This starts the selected trajectory replay and publishes `/mercury_scene_markers` so RViz shows the table, target object, obstacle, forbidden zone, straight baseline trace, and selected path trace together.

Launch the MoveIt/RViz planning view:

```bash
make mercury-moveit-rviz
```

Replay an API-generated trajectory in the same ROS/RViz desktop:

```bash
make mercury-moveit-replay REPORT=runs/planning_mercury/<run_id>/pose_plan_report.json
```

The first MoveIt milestone is RViz visual execution. MoveIt provides the ROS planning view and OMPL plugin configuration, while MuJoCo remains the physics replay and scoring oracle.

Replay an IK-backed pose goal plan:

```bash
make verify-mercury-pose-planner
make mercury-rviz-scene-replay REPORT=runs/planning_mercury/<run_id>/pose_plan_report.json
```

This solves simplified Mercury B1 IK for left/right TCP target poses, feeds those joint goals into the scene-aware planner, and reuses the same RViz scene marker replay.

The first Gazebo B1 model is visual/static. This makes the robot visible in the Gazebo world now. Full Gazebo joint dynamics and controllers are a separate follow-up; MuJoCo remains the current controlled physics backend.

## Launch The MuJoCo GUI

```bash
make mercury-mujoco-gui
```

Expected result: the MuJoCo viewer opens in the same noVNC desktop with `mercury/sim/mujoco/mercury_b1_simplified.xml`.

The MuJoCo GUI path is for visual inspection. Planner and policy APIs still use the headless MuJoCo replay harness for repeatable metrics and artifacts.

## Reusable Image

Build and save a local reusable image:

```bash
make sim-image IMAGE_TAG=20260608
```

Build, save, and push the same image to GCP Artifact Registry:

```bash
make sim-image-push IMAGE_TAG=20260608
```

Start a GCP worker from the prebuilt image:

```bash
MERCURY_SIM_IMAGE=us-west1-docker.pkg.dev/project-da693f7a-9b8c-40dd-a1d/dm-sim/mercury-ros2-mujoco:20260608 \
  infra/gcp/start_worker.sh gazebo_rviz "" 120 false
```

The local tarball is written to `artifacts/docker/`. GCP workers should pull from Artifact Registry; uploading the tarball on every startup is slower than pulling the versioned image.

## Verify Planner And Control Stack

Run the deterministic planner, MuJoCo replay, MPC rollout, and policy comparison:

```bash
make verify-mercury
```

The report is written to:

```text
runs/mercury_verification/<run_id>/verification_report.json
```

The current policy comparison includes `mpc_only` and `mpc_residual_v1`. `learned_policy_stub` remains explicitly not implemented until a real learned policy checkpoint is connected.

## Safety Boundary

These launch files are not used by the Makefile targets and should only be run deliberately when real Mercury hardware is intended:

```text
mercury_b1/launch/slider_control.launch.py
mercury_b1/launch/mercury_follow.launch.py
```

They import `pymycobot` and attempt to open hardware serial devices such as `/dev/left_arm` and `/dev/right_arm`.

## Current Limitation

RViz can visualize Mercury B1 now. Gazebo can open the tabletop scene with a visual B1 model now. MuJoCo can open the simplified B1 model in the same browser desktop now.

Dynamic joint control inside Gazebo is a later step. The current Gazebo B1 model is for scene visibility and ROS/Gazebo integration checks, while MuJoCo remains the validated 17-DoF trajectory replay backend.
