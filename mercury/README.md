# Mercury B1 Workspace

This directory contains Mercury-specific code, assets, adapter APIs, and future deployment/container files for the sandbox.

## Layout

```text
api/robotics/
  Mercury command schemas, safety gate, mock adapter, and optional pymycobot adapter.

assets/robots/mercury_b1/web/
  Browser-served Mercury B1 URDF and DAE meshes.

frontend/
  Mercury browser emulator and planner/control workbench components.

sim/mujoco/
  Local headless MuJoCo model and smoke runner for simplified Mercury B1 trajectory validation.

vendor/mercury_ros2/
  Official Elephant Robotics ROS 2 assets cloned from the vendor repository.

containers/
  Reserved for Mercury-specific edge, planner, Isaac, OVRTX, or cuRobo containers.

docs/
  Reserved for Mercury-specific design notes and setup docs.
```

The shared sandbox app still hosts FastAPI and React, but Mercury-owned implementation details should live here.
