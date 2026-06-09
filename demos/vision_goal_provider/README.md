# Official-Safe VisionGoalProvider

Executable scaffold for replacing debug TF geometry in AIC with camera-based GoalState estimation.

## Reproduce

```bash
make run DEMO=vision_goal_provider MODE=smoke
```

## Intended Pipeline

```text
center_image + camera_info + optional depth
-> keypoints / FoundationPose / FoundationStereo
-> PnP or pose estimation
-> GoalState
-> existing AIC steady-push controller
```

## Outputs

- `goal_state.json`
- `vision_vs_debug_metrics.json`
- `report.md`
