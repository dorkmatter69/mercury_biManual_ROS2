# iPhone to Gaussian Scene

Executable scaffold for turning iPhone scans, RGB-D, or video into simulation-ready spatial assets.

## Reproduce

```bash
make run DEMO=iphone_gaussian_scene MODE=artifact_only
```

## Intended Pipeline

```text
iPhone scan / RGB-D / video
-> mesh / point cloud / Gaussian splat
-> scale alignment
-> USD / GLB / PLY / splat
-> Rerun + SuperSplat replay
```
