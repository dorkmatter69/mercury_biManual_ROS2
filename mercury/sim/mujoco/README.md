# Mercury B1 MuJoCo Simulation

This directory contains the local MuJoCo test scaffold for the Mercury B1 work.

The first model is intentionally simplified. It uses primitive geometry for the base, body, table, object, and two 7-DOF arms so we can test planner/controller contracts before converting the official URDF/DAE assets into high-fidelity MuJoCo assets.

## Files

```text
mercury_b1_simplified.xml
  Simplified MJCF scene with dual 7-DOF arms, position actuators, table, and object.

run_smoke.py
  Headless MuJoCo rollout that commands a deterministic dual-arm joint trajectory and writes JSON artifacts.
```

## Run

```bash
apps/api/.venv/bin/python mercury/sim/mujoco/run_smoke.py --output runs/manual_mercury_mujoco
```

If `mujoco` is not installed in the active Python environment, the script exits with a dependency message and does not try to install packages automatically.
