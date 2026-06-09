# dorkmatters playground

A deployable MVP for **dorkmatters playground**, an interactive robotics portfolio notebook for dexterity, spatial AI, industrial manipulation, Rerun recordings, and Jetson deployment stories.

## What this includes

- React/Vite portfolio frontend with experiment sections, storytelling panels, upload controls, and embedded Rerun Web Viewer playback
- FastAPI backend for experiment metadata, upload validation, recording file serving, and simulation job stubs
- YAML experiment registry for Residual RL, OmniReset, SimToolReal, Intrinsic AIC cable insertion, reconstruction, LeRobot, and Jetson runtime demos
- Simulation and training worker placeholders for Isaac Sim, MuJoCo, AIC, LeRobot, diffusion policy, and residual RL integrations
- Docker Compose stack plus Nginx reverse proxy config for VPS deployment

## Local development

Run the API:

```bash
cd apps/api
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
uvicorn main:app --reload --port 8000
```

Run the frontend:

```bash
cd apps/frontend
npm install
npm run dev -- --host 0.0.0.0
```

Open:

- Frontend: http://localhost:3000
- API health: http://localhost:8000/health
- Experiment registry: http://localhost:8000/experiments

## VPS quick start

```bash
sudo apt update && sudo apt install -y docker.io docker-compose-plugin git nginx
cd physical-ai-vps-sandbox
cp .env.example .env
docker compose up --build -d
```

With the included Nginx config:

- Frontend: `http://YOUR_SERVER`
- API: `http://YOUR_SERVER/api/health`

## Portfolio workflow

1. Add or edit experiment metadata in `experiments/registry.yaml`.
2. Store `.rrd` recordings in `recordings/` or point `recording_url` at GitHub Releases, S3, or another public object URL.
3. Upload URDF, USD, mesh, MCAP, or RRD files through the API or frontend intake panel.
4. Queue a simulation job through `/jobs/simulate`.
5. Replace the worker stubs with Isaac Sim, MuJoCo, AIC, or LeRobot runners.
6. Log outputs to Rerun `.rrd` files and attach them to each experiment page.

## Reproducible demos

The playground now has a Made-With-ML-style demo contract. Each demo lives under
`demos/<demo_id>/` with a `README.md`, `config.yaml`, executable runner support,
and a run artifact folder under `runs/`.

Run the first real demo, which packages the existing local AIC validation
artifacts:

```bash
make run DEMO=aic_cable_insertion_baseline MODE=artifact_only
```

Run CPU-safe smoke checks:

```bash
make smoke
```

Every run writes:

```text
runs/{demo_id}/{run_id}/
  manifest.json
  config.resolved.yaml
  metrics.json
  logs.txt
  report.md
  artifacts/
```

The FastAPI service exposes:

- `GET /demos`
- `POST /jobs`
- `GET /jobs/{demo_id}/{run_id}`
- `GET /artifacts/{demo_id}/{run_id}`

## Static MVP path

The frontend works as a static portfolio if the API is offline because it includes fallback experiment metadata. For GitHub Pages, build the frontend and embed public recordings:

```bash
cd apps/frontend
npm run build
```

Publish `apps/frontend/dist` and use public `.rrd` URLs in `experiments/registry.yaml`.

## Full lab path

- Add PostgreSQL tables for uploads, jobs, metrics, and experiment versions.
- Replace stub job submission with Redis, Celery, RQ, or a small queue service.
- Add S3-compatible storage for recordings, MCAP logs, meshes, policy checkpoints, and metrics.
- Run GPU simulation workers on a server and Jetson inference containers at the edge.
- Move from iframe playback to `@rerun-io/web-viewer-react` when programmatic viewer control is needed.
