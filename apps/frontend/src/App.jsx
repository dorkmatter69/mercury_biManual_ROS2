import React, { useEffect, useMemo, useState } from 'react';
import { createRoot } from 'react-dom/client';
import WebViewer from '@rerun-io/web-viewer-react';
import {
  Activity,
  Boxes,
  Braces,
  Cpu,
  Database,
  ExternalLink,
  Factory,
  GitBranch,
  Code,
  FileText,
  HardDriveUpload,
  Layers3,
  Play,
  RadioTower,
  RefreshCcw,
  ScanSearch,
  Server,
  Sparkles,
  UploadCloud,
  Waypoints,
} from 'lucide-react';
import GazeboTeleopLab from './GazeboTeleopLab.jsx';
import MercuryEmulator from '../../../mercury/frontend/MercuryEmulator.jsx';
import './styles.css';

const rerunVersion = import.meta.env.VITE_RERUN_VERSION || '0.33.0';
const apiBase = import.meta.env.VITE_API_BASE || 'http://localhost:8000';

const fallbackExperiments = [
  {
    id: 'sim_gazebo_mercury',
    name: 'Gazebo Mercury TeleOp Episode Lab',
    section: 'Industrial Physical AI',
    repo: 'https://gazebosim.org/',
    stage: 'executable',
    use_case: 'Generate Mercury pick-place training episodes with object selection, Cartesian goals, keyboard teleop, and Rerun replay.',
    method: 'Dockerized Gazebo/noVNC viewer with FastAPI control endpoints and deterministic episode artifacts.',
    dataset: 'RGB-D topic contract, TF, joint states, TCP pose, object state, teleop commands, and episode events.',
    lessons: 'A simulator-first episode loop is the bridge from browser demos to perception and policy training data.',
    recording_url: 'https://app.rerun.io/version/0.20.3/examples/arkit_scenes.rrd',
    signals: ['Gazebo', 'teleop', 'episodes', 'Rerun'],
    command: 'make sim-start',
    default_mode: 'smoke',
  },
  {
    id: 'mercury_browser_emulator',
    name: 'Mercury B1 Browser Emulator',
    section: 'Industrial Physical AI',
    repo: 'https://github.com/elephantrobotics/mercury_ros2',
    stage: 'executable',
    use_case: 'Browser-side Mercury B1 digital twin using official URDF/DAE assets, mock TwinCAT-style PLC signals, perception freshness, safety gating, and scripted dual-arm motion.',
    method: 'Serve normalized Mercury B1 robot assets through FastAPI and animate a deterministic safety-gated PLC cycle in the browser.',
    dataset: 'Mercury B1 URDF, DAE meshes, PLC signal traces, perception frame, safety decision, and execution outcome.',
    lessons: 'The browser emulator gives a fast local control-semantics testbed before Isaac Sim, OVRTX, or real hardware.',
    recording_url: 'https://app.rerun.io/version/0.20.3/examples/arkit_scenes.rrd',
    signals: ['URDF', 'PLC', 'safety', 'dual-arm'],
    command: 'make run DEMO=mercury_browser_emulator MODE=smoke',
    default_mode: 'smoke',
  },
  {
    id: 'aic_cable_insertion_baseline',
    name: 'AIC Cable Insertion Baseline',
    section: 'Industrial Physical AI',
    repo: '/Users/phantomofthebedi/Developer/aic-embodied-insertion',
    stage: 'executable',
    use_case: 'Package the existing steady-push AIC insertion controller validation into reproducible metrics and replay artifacts.',
    method: 'Parse local AIC scoring summaries, preserve source/workbench links, and produce playground run artifacts.',
    dataset: 'AIC validation summaries, scoring YAML, MCAP metadata, and local run logs.',
    lessons: 'The strongest first demo is the real controller and validation history already on disk.',
    recording_url: 'https://app.rerun.io/version/0.20.3/examples/arkit_scenes.rrd',
    signals: ['score', 'trials', 'force', 'phase'],
    command: 'make run DEMO=aic_cable_insertion_baseline MODE=artifact_only',
    default_mode: 'artifact_only',
  },
  {
    id: 'residual_assembly',
    name: 'Residual Assembly Policy',
    section: 'Dexterity & Assembly',
    repo: 'https://residual-assembly.github.io/',
    stage: 'research',
    use_case: 'Correct insertion and mating errors in contact-rich assembly cells.',
    method: 'Behavior cloning policy with a residual RL controller for contact corrections.',
    dataset: 'Simulation rollouts, teleop demonstrations, force traces, and success metrics.',
    lessons: 'Residual control is a practical bridge between clean demos and messy hardware.',
    recording_url: 'https://app.rerun.io/version/0.20.3/examples/arkit_scenes.rrd',
    signals: ['RGB-D', 'force', 'joints', 'reward'],
  },
  {
    id: 'contact_grounded_policy',
    name: 'Contact-Grounded Visuotactile Policy',
    section: 'Dexterity & Assembly',
    repo: 'https://contact-grounded-policy.github.io/',
    stage: 'research',
    use_case: 'Dexterous manipulation where visual evidence is incomplete without touch.',
    method: 'Generate contact-aware policy rollouts from vision, tactile state, and action history.',
    dataset: 'Visuotactile demonstrations with synchronized contacts and object poses.',
    lessons: 'Tactile traces make policy behavior legible when object motion is partially hidden.',
    recording_url: 'https://app.rerun.io/version/0.20.3/examples/arkit_scenes.rrd',
    signals: ['tactile', 'video', 'poses', 'actions'],
  },
  {
    id: 'simtoolreal',
    name: 'SimToolReal Tool-Use Transfer',
    section: 'Industrial Physical AI',
    repo: 'https://github.com/tylerlum/simtoolreal',
    stage: 'research',
    use_case: 'Robust tool use for shop-floor tasks with varied parts and fixtures.',
    method: 'Object-centric sim-to-real policies with randomized tools, contacts, and geometry.',
    dataset: 'Synthetic manipulation episodes paired with real validation clips.',
    lessons: 'Object-centric state reduces brittleness when the exact tool changes.',
    recording_url: 'https://app.rerun.io/version/0.20.3/examples/arkit_scenes.rrd',
    signals: ['mesh', 'trajectory', 'wrench', 'success'],
  },
  {
    id: 'spatial_reconstruction',
    name: 'Spatial AI Reconstruction Bench',
    section: 'Spatial AI / Reconstruction',
    repo: 'https://github.com/rerun-io/rerun',
    stage: 'mvp',
    use_case: 'Reconstruct workcells, objects, and robot context for inspection and planning.',
    method: 'Gaussian splats, SPZ assets, 4DGS sequences, point clouds, and camera transforms.',
    dataset: 'RGB-D scans, calibrated camera poses, point clouds, and time-varying scenes.',
    lessons: 'A viewer-first workflow makes spatial debugging easier to review and share.',
    recording_url: 'https://app.rerun.io/version/0.20.3/examples/arkit_scenes.rrd',
    signals: ['point cloud', 'splat', 'camera', 'timeline'],
  },
  {
    id: 'ar_gaussian_hand_tracking',
    name: 'AR Gaussian Hand-Object TeleOp',
    section: 'Spatial AI / Reconstruction',
    repo: 'https://github.com/NVlabs/FoundationPose',
    stage: 'design',
    use_case: 'Represent a simulated workcell as an AR-ready Gaussian scene while tracking hands and object poses for teleoperation.',
    method: 'Render sim state into Gaussian splats, track object 6D pose with FoundationPose, capture hand-object motion with MANUS-style articulated Gaussians, and retarget intent to robot commands.',
    dataset: 'Egocentric frames, splat assets, CAD meshes, hand keypoints, 6D poses, robot joints, gripper state, and contact events.',
    lessons: 'The strongest AR demo spatially aligns human hand intent, object pose, robot state, and simulator playback.',
    recording_url: 'https://app.rerun.io/version/0.20.3/examples/arkit_scenes.rrd',
    signals: ['Gaussian splats', 'hands', 'object pose', 'teleop'],
  },
  {
    id: 'jetson_edge_runtime',
    name: 'Jetson Edge Runtime',
    section: 'Rerun Experiment Gallery',
    repo: 'https://github.com/dusty-nv/jetson-containers',
    stage: 'edge-deploy',
    use_case: 'Package ROS2, PyTorch, Rerun logging, and policy inference for edge robots.',
    method: 'Composable containers for ROS2 topics, policy servers, loggers, and TensorRT export.',
    dataset: 'Live robot topics, MCAP bags, RRD recordings, and model artifacts.',
    lessons: 'The portfolio becomes stronger when every demo has a deployment story.',
    recording_url: 'https://app.rerun.io/version/0.20.3/examples/arkit_scenes.rrd',
    signals: ['ROS2', 'MCAP', 'TensorRT', 'RRD'],
  },
];

const sections = [
  { name: 'Dexterity & Assembly', icon: Boxes },
  { name: 'Spatial AI / Reconstruction', icon: ScanSearch },
  { name: 'Industrial Physical AI', icon: Factory },
  { name: 'Rerun Experiment Gallery', icon: Layers3 },
];

const architecture = [
  { label: 'Assets', detail: 'URDF, USD, mesh, MCAP, RRD', icon: HardDriveUpload },
  { label: 'API', detail: 'metadata, uploads, jobs', icon: Server },
  { label: 'Workers', detail: 'Isaac Sim, MuJoCo, LeRobot', icon: Cpu },
  { label: 'Storage', detail: 'S3, releases, disk', icon: Database },
  { label: 'Viewer', detail: 'Rerun web playback', icon: RadioTower },
];

function normalizeExperiments(payload) {
  if (!payload) return fallbackExperiments;
  if (Array.isArray(payload)) return payload;
  if (Array.isArray(payload.experiments)) return payload.experiments;
  if (Array.isArray(payload.demos)) {
    return payload.demos.map((demo) => ({
      id: demo.id,
      name: demo.title,
      section: demo.section,
      repo: demo.source_repo || demo.repo || '',
      stage: demo.stage,
      use_case: demo.summary,
      method: `Executable modes: artifact_only, smoke, full_gpu. Default: ${demo.default_mode || 'smoke'}.`,
      dataset: (demo.inputs || []).join(', '),
      lessons: `Reproduce with: ${demo.command}`,
      recording_url: 'https://app.rerun.io/version/0.20.3/examples/arkit_scenes.rrd',
      signals: demo.metrics || [],
      command: demo.command,
      default_mode: demo.default_mode || 'smoke',
      outputs: demo.outputs || [],
      gpu_required: demo.gpu_required,
      readme_url: demo.readme_url,
    }));
  }
  return fallbackExperiments;
}

function statusText(value) {
  return String(value || 'draft').replaceAll('-', ' ');
}

function externalUrl(value) {
  return typeof value === 'string' && value.startsWith('http') ? value : '';
}

function App() {
  const [experiments, setExperiments] = useState(fallbackExperiments);
  const [selectedId, setSelectedId] = useState(fallbackExperiments[0].id);
  const [activeSection, setActiveSection] = useState('All');
  const [uploadStatus, setUploadStatus] = useState('Ready for URDF, USD, mesh, MCAP, or RRD.');
  const [assetId, setAssetId] = useState('');
  const [jobStatus, setJobStatus] = useState(null);
  const [runMode, setRunMode] = useState('smoke');
  const [artifacts, setArtifacts] = useState([]);

  useEffect(() => {
    fetch(`${apiBase}/demos`)
      .then((response) => (response.ok ? response.json() : Promise.reject(response)))
      .then((payload) => {
        const nextExperiments = normalizeExperiments(payload);
        setExperiments(nextExperiments);
        setSelectedId(nextExperiments[0]?.id || fallbackExperiments[0].id);
      })
      .catch(() => {
        fetch(`${apiBase}/experiments`)
          .then((response) => (response.ok ? response.json() : Promise.reject(response)))
          .then((payload) => {
            const nextExperiments = normalizeExperiments(payload);
            setExperiments(nextExperiments);
            setSelectedId(nextExperiments[0]?.id || fallbackExperiments[0].id);
          })
          .catch(() => setExperiments(fallbackExperiments));
      });
  }, []);

  const filteredExperiments = useMemo(() => {
    if (activeSection === 'All') return experiments;
    return experiments.filter((experiment) => experiment.section === activeSection);
  }, [activeSection, experiments]);

  const requestedRecording = useMemo(() => {
    const params = new URLSearchParams(window.location.search);
    return params.get('rrd');
  }, []);

  const selected = experiments.find((experiment) => experiment.id === selectedId) || experiments[0] || fallbackExperiments[0];
  const repoHref = externalUrl(selected.repo);
  const viewerRecording = requestedRecording || jobStatus?.recording_url || selected.recording_url || selected.recording || fallbackExperiments[0].recording_url;
  const viewerUrl = `https://app.rerun.io/version/${rerunVersion}/?url=${encodeURIComponent(viewerRecording)}&theme=dark`;
  const isHostedRerunRecording = viewerRecording.includes('app.rerun.io');
  const embeddedRecording = isHostedRerunRecording ? undefined : viewerRecording;

  useEffect(() => {
    setRunMode(selected.default_mode || 'smoke');
    setJobStatus(null);
    setArtifacts([]);
  }, [selected.id]);

  async function handleUpload(event) {
    const file = event.target.files?.[0];
    if (!file) return;

    const formData = new FormData();
    formData.append('file', file);
    setUploadStatus(`Uploading ${file.name}...`);
    setJobStatus(null);

    try {
      const response = await fetch(`${apiBase}/assets/upload`, { method: 'POST', body: formData });
      if (!response.ok) throw new Error('Upload failed');
      const payload = await response.json();
      setAssetId(payload.asset_id);
      setUploadStatus(`${payload.filename} registered as ${payload.asset_id.slice(0, 8)}.`);
    } catch {
      setUploadStatus('API is offline. The static portfolio still works; start FastAPI to enable uploads.');
    }
  }

  async function startSimulation() {
    if (!assetId) {
      setJobStatus({ status: 'waiting_for_asset', note: 'Upload an asset before queuing a simulation.' });
      return;
    }

    const params = new URLSearchParams({ asset_id: assetId, experiment_id: selected.id });
    try {
      const response = await fetch(`${apiBase}/jobs/simulate?${params.toString()}`, { method: 'POST' });
      if (!response.ok) throw new Error('Job submit failed');
      setJobStatus(await response.json());
    } catch {
      setJobStatus({
        status: 'api_offline',
        note: 'Start the FastAPI service to queue Isaac Sim, MuJoCo, AIC, or LeRobot jobs.',
      });
    }
  }

  async function runDemo(mode = runMode) {
    setJobStatus({ status: 'running', demo_id: selected.id, mode });
    setArtifacts([]);

    try {
      const response = await fetch(`${apiBase}/jobs`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ demo_id: selected.id, mode }),
      });
      if (!response.ok) throw new Error(await response.text());
      const payload = await response.json();
      setJobStatus(payload);
      const artifactResponse = await fetch(`${apiBase}/artifacts/${payload.demo_id}/${payload.run_id}`);
      if (artifactResponse.ok) {
        const artifactPayload = await artifactResponse.json();
        if (!payload.recording_url && artifactPayload.recording_url) {
          setJobStatus({ ...payload, recording_url: artifactPayload.recording_url });
        }
        setArtifacts(artifactPayload.artifacts || []);
      }
    } catch (error) {
      setJobStatus({
        status: 'failed',
        demo_id: selected.id,
        mode,
        note: String(error.message || error),
      });
    }
  }

  return (
    <main className="app-shell">
      <section className="hero">
        <div className="hero-copy">
          <div className="eyebrow"><Sparkles size={16} /> dorkmatters playground</div>
          <h1>Robotics Sandbox Notebook</h1>
          <p>
            A robotics portfolio lab for simulation-first experiments, dexterous manipulation,
            spatial reconstruction, Rerun recordings, and edge deployment stories.
          </p>
          <div className="hero-actions">
            <a className="primary-link" href="#viewer"><Play size={18} /> Open viewer</a>
            {repoHref ? (
              <a className="secondary-link" href={repoHref} target="_blank" rel="noreferrer"><Code size={18} /> Current repo</a>
            ) : null}
          </div>
        </div>
        <div className="hero-panel" aria-label="Physical AI stack summary">
          {architecture.map((item, index) => {
            const Icon = item.icon;
            return (
              <div className="stack-row" key={item.label}>
                <div className="stack-index">{String(index + 1).padStart(2, '0')}</div>
                <Icon size={22} />
                <div>
                  <strong>{item.label}</strong>
                  <span>{item.detail}</span>
                </div>
              </div>
            );
          })}
        </div>
      </section>

      <section className="section-tabs" aria-label="Portfolio sections">
        <button className={activeSection === 'All' ? 'active' : ''} onClick={() => setActiveSection('All')}>
          <Waypoints size={18} /> All
        </button>
        {sections.map((section) => {
          const Icon = section.icon;
          return (
            <button
              className={activeSection === section.name ? 'active' : ''}
              key={section.name}
              onClick={() => setActiveSection(section.name)}
            >
              <Icon size={18} /> {section.name}
            </button>
          );
        })}
      </section>

      <section className="workspace-grid">
        <aside className="experiment-list" aria-label="Experiments">
          <div className="panel-heading">
            <div>
              <span>Experiment Gallery</span>
              <strong>{filteredExperiments.length} runs</strong>
            </div>
            <RefreshCcw size={18} />
          </div>
          {filteredExperiments.map((experiment) => (
            <button
              className={experiment.id === selected.id ? 'experiment-card selected' : 'experiment-card'}
              key={experiment.id}
              onClick={() => setSelectedId(experiment.id)}
            >
              <span className="stage">{statusText(experiment.stage)}</span>
              <strong>{experiment.name}</strong>
              <small>{experiment.use_case || experiment.purpose}</small>
            </button>
          ))}
        </aside>

        <section className="lab-detail">
          <div className="detail-header">
            <div>
              <span className="section-label">{selected.section || 'Rerun Experiment Gallery'}</span>
              <h2>{selected.name}</h2>
            </div>
            {repoHref ? (
              <a className="icon-link" href={repoHref} target="_blank" rel="noreferrer" aria-label="Open repository">
                <ExternalLink size={20} />
              </a>
            ) : null}
          </div>

          <div className="story-grid">
            <article>
              <Braces size={22} />
              <span>Problem</span>
              <p>{selected.use_case || selected.purpose}</p>
            </article>
            <article>
              <GitBranch size={22} />
              <span>Method</span>
              <p>{selected.method || 'Simulation-first robotics workflow with logged multimodal state.'}</p>
            </article>
            <article>
              <Activity size={22} />
              <span>Dataset / Sim</span>
              <p>{selected.dataset || 'Rerun recordings, robot state, camera streams, and experiment metrics.'}</p>
            </article>
          </div>

          {selected.id === 'sim_gazebo_mercury' && !requestedRecording ? (
            <GazeboTeleopLab />
          ) : selected.id === 'mercury_browser_emulator' && !requestedRecording ? (
            <MercuryEmulator runDemo={runDemo} runMode={runMode} jobStatus={jobStatus} artifacts={artifacts} />
          ) : (
            <div className="viewer-shell" id="viewer">
              <div className="viewer-toolbar">
                <div>
                  <span>Rerun Visualization</span>
                  <strong>{embeddedRecording ? `local viewer ${rerunVersion}` : `hosted Rerun ${rerunVersion}`}</strong>
                </div>
                <div className="signal-list">
                  {(selected.signals || ['images', 'points', 'transforms']).map((signal) => (
                    <span key={signal}>{signal}</span>
                  ))}
                </div>
              </div>
              {embeddedRecording ? (
                <div className="rerun-embed">
                  <WebViewer width="100%" height="660px" rrd={embeddedRecording} hide_welcome_screen />
                </div>
              ) : (
                <iframe title={`${selected.name} Rerun viewer`} src={viewerUrl} />
              )}
              <div className="viewer-links">
                <a href={viewerRecording} target="_blank" rel="noreferrer">
                  <HardDriveUpload size={16} /> Open recording
                </a>
                <a href={viewerUrl} target="_blank" rel="noreferrer">
                  <ExternalLink size={16} /> Hosted Rerun
                </a>
              </div>
            </div>
          )}

          <div className="bottom-grid">
            <article className="lesson-panel">
              <span>Industry Relevance</span>
              <p>{selected.lessons || 'Connect research artifacts to inspection, assembly, warehouse, and edge robotics workflows.'}</p>
              {selected.command && (
                <div className="command-panel">
                  <span>Reproduce</span>
                  <code>{selected.command}</code>
                </div>
              )}
            </article>
            <article className="upload-panel">
              <span>Demo Runner</span>
              <div className="mode-row">
                {['artifact_only', 'smoke', 'full_gpu'].map((mode) => (
                  <button
                    className={runMode === mode ? 'mode-button active' : 'mode-button'}
                    key={mode}
                    onClick={() => setRunMode(mode)}
                  >
                    {mode.replace('_', ' ')}
                  </button>
                ))}
              </div>
              <button className="queue-button" onClick={() => runDemo()}><Play size={16} /> Run demo</button>
              {selected.id === 'mercury_mujoco_local' && jobStatus?.recording_url ? (
                <a
                  className="queue-button replay-action"
                  href={`/?rrd=${encodeURIComponent(jobStatus.recording_url)}#viewer`}
                  target="_blank"
                  rel="noreferrer"
                >
                  <RadioTower size={16} /> Open MuJoCo Replay
                </a>
              ) : null}
              {jobStatus && <pre>{JSON.stringify(jobStatus, null, 2)}</pre>}
              {artifacts.length > 0 && (
                <div className="artifact-list">
                  <span>Artifacts</span>
                  {artifacts.map((artifact) => (
                    <a key={artifact.name} href={`${apiBase}${artifact.url}`} target="_blank" rel="noreferrer">
                      <FileText size={15} /> {artifact.name}
                    </a>
                  ))}
                </div>
              )}
            </article>
          </div>

          <div className="bottom-grid">
            <article className="upload-panel">
              <span>Asset Intake</span>
              <label className="upload-target">
                <UploadCloud size={22} />
                <input type="file" onChange={handleUpload} />
                <strong>Upload asset or recording</strong>
              </label>
              <p>{uploadStatus}</p>
              <button className="queue-button" onClick={startSimulation}><Play size={16} /> Queue simulation</button>
              {jobStatus && <pre>{JSON.stringify(jobStatus, null, 2)}</pre>}
            </article>
            <article className="lesson-panel">
              <span>Outputs</span>
              <p>{(selected.outputs || ['metrics.json', 'recording.rrd', 'logs.txt']).join(', ')}</p>
            </article>
          </div>
        </section>
      </section>
    </main>
  );
}

createRoot(document.getElementById('root')).render(<App />);
