# DPPO Fine-Tuning Track

Executable scaffold for fine-tuning a BC or diffusion-policy checkpoint on randomized AIC-style insertion tasks.

## Reproduce

```bash
make run DEMO=dppo_finetuning MODE=artifact_only
```

Start with low-dimensional state-only DPPO before pixel-conditioned training.
