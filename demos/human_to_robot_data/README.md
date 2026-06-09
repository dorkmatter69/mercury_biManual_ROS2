# Human Manipulation to Robot Data

Executable scaffold for HumanEgo/MANUS-inspired hand-object tracking and teleop dataset generation.

## Reproduce

```bash
make run DEMO=human_to_robot_data MODE=smoke
```

The output dataset contract is `states`, `actions`, `images`, and `traj_lengths`.
