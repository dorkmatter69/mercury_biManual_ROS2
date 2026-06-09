# AIC Cable Insertion Baseline

Packages the existing AIC steady-push validation artifacts into a reproducible playground run.

## Reproduce

```bash
make run DEMO=aic_cable_insertion_baseline MODE=artifact_only
```

## Inputs

- `/Users/phantomofthebedi/Developer/aic-embodied-insertion`
- `/Users/phantomofthebedi/Developer/intrinsic_challenge/src/aic`
- `/Users/phantomofthebedi/Developer/aic-artifacts/final_validation_steady_push_frozen_validenv_20260513_023535`

## Outputs

- `metrics.json`
- `artifacts/score_matrix.csv`
- `artifacts/aic_summary.json`
- `report.md`
- `logs.txt`

## Current Limitation

The first implementation packages scores and metadata. The MCAP-to-Rerun adapter is the next step for full pose, force, contact, and phase replay.
