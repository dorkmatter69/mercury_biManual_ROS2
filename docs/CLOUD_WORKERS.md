# GCP Cloud Workers

The playground can run local simulator fallbacks and can also provision on-demand GCP workers for heavier simulator sessions.

Defaults:

- Project: `project-da693f7a-9b8c-40dd-a1d`
- Zone: `us-west1-b`
- Environment: `dev`
- Artifact bucket: `dm-dev-physical-ai-artifacts`
- Worker kinds: `gazebo_rviz`, `isaac_lab`

Bootstrap once:

```bash
make cloud-bootstrap
```

Plan workers without creating VMs:

```bash
make cloud-plan-gazebo
make cloud-plan-isaac
```

Launch from the API or frontend by sending `dry_run: false` to `/cloud/workers/start`.

Stop/delete a VM:

```bash
make cloud-stop WORKER=dm-dev-gazebo-...
```

The first implementation deliberately supports dry-runs because the Isaac profile uses a G2/L4 GPU VM. Artifact upload and remote ROS command forwarding should use the same episode contract already used by the local Gazebo TeleOp lab.
