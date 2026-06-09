# Architecture

## Goal

Build a live Physical AI portfolio lab where each robotics experiment has a clear narrative, an interactive Rerun recording, source links, deployment notes, and a path from simulation to edge inference.

## Layers

### 1. Portfolio frontend

React/Vite MVP for the current sandbox. It is structured so it can later move to Next.js static generation:

- Section filters for Dexterity & Assembly, Spatial AI / Reconstruction, Industrial Physical AI, and the Rerun Experiment Gallery
- Experiment detail panels following Problem -> Method -> Dataset/Sim -> Visualization -> Industry Relevance
- Embedded Rerun Web Viewer iframe for public `.rrd` recordings
- Mercury B1 browser emulator for visual/control-semantics testing before Isaac Sim or hardware
- Upload and queue controls for user assets

### 2. API layer

FastAPI service for:

- experiment registry reads from `experiments/registry.yaml`
- demo catalog reads from `demos/catalog.yaml`
- single experiment lookup
- upload validation for URDF, USD, mesh, MCAP, RRD, and zip assets
- static serving for local recordings
- static serving for robot assets under `/files/robots`
- Mercury B1 metadata endpoint at `/robots/mercury_b1`
- simulation job stub creation
- reproducible demo job creation and artifact listing

### 2.5. Reproducible demo layer

Each demo has a small contract:

- docs and config in `demos/<demo_id>/`
- executable entry through `scripts/run_demo.py`
- run outputs in `runs/{demo_id}/{run_id}/`
- `artifact_only`, `smoke`, and `full_gpu` modes

The executable demos include:

- `aic_cable_insertion_baseline`, which packages existing local AIC validation artifacts into metrics, reports, and frontend artifact links.
- `mercury_browser_emulator`, which packages official Mercury B1 URDF/DAE asset metadata, a scripted joint cycle, mock TwinCAT-style PLC trace, perception frame, safety decision, and execution outcome.

### 3. Data collection layer

Preferred sources:

- Isaac Sim, MuJoCo, PhysX, or task-specific simulators for simulation-first data
- ROS2 topics for real robot sensors, joint states, transforms, force, tactile, and RGB-D streams
- Teleoperation demonstrations from VR controllers, 3D mice, or scripted policies
- Rerun `.rrd` and MCAP for multimodal serialization

### 4. Training layer

Model families to integrate:

- imitation learning and LeRobot policies
- diffusion policies for manipulation
- residual RL for contact-rich correction
- world models and transformer action models
- JEPA-style state representations for spatial and tactile features

Training should run in PyTorch containers on GPU workstations or servers, with metrics stored beside recordings and checkpoints.

### 5. Simulation worker

The worker should eventually:

1. Pull a queued asset and experiment definition.
2. Validate or convert URDF/USD/mesh inputs.
3. Launch Isaac Sim, MuJoCo, AIC, cuRobo, OVRTX, or a LeRobot evaluation runner.
4. Run the selected baseline or learned policy.
5. Write metrics and a Rerun `.rrd` recording.
6. Mark the job complete for frontend playback.

For Mercury B1, the staged path is:

```text
browser emulator
-> cuRobo cloud trajectory worker
-> OVRTX sensor-rendering worker
-> Isaac Sim ROS 2 bridge worker
-> real Mercury adapter
```

The cloud cuRobo worker should accept robot state, goal pose, and collision objects, then return a planned trajectory artifact that the browser emulator can replay.

### 6. Serving and inference layer

Deployment target:

- Export policies to ONNX, TorchScript, or TensorRT.
- Bundle inference nodes with ROS2 and Rerun logging.
- Use `dusty-nv/jetson-containers` for Jetson AGX Orin, Xavier, or server-side NVIDIA runtimes.
- Publish control commands through ROS2 while recording observations and predictions.

### 7. Storage layer

MVP:

- `recordings/` for `.rrd`
- `assets/uploads/` for user assets
- `experiments/registry.yaml` for portfolio metadata

Production:

- S3 or MinIO for large recordings, MCAP logs, meshes, videos, and checkpoints
- PostgreSQL for experiments, uploaded assets, jobs, metrics, and artifact versions
- GitHub Releases for public portfolio recordings

## Deployment

### Static MVP

Build the frontend and deploy it to GitHub Pages. Use public Rerun recording URLs from GitHub Releases or object storage.

### Full VPS

Run the included Docker Compose stack:

- frontend on port 3000
- FastAPI on port 8000
- PostgreSQL for future metadata persistence
- sim and train worker containers
- Nginx reverse proxy for `/` and `/api`

### GPU lab

Add an NVIDIA runtime host with simulation workers. Keep the web server small and route heavy Isaac Sim or training work to GPU runner nodes.

For cuRobo/Mercury planning, use an NVIDIA GPU worker such as a GCP G2/L4 VM. The frontend/API remain lightweight and consume returned trajectory artifacts.
