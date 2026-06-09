import React, { useEffect, useMemo, useState } from 'react';
import {
  Box,
  CheckCircle2,
  Cloud,
  Crosshair,
  Gamepad2,
  Keyboard,
  Play,
  RadioTower,
  Save,
  Server,
  Square,
  Target,
  XCircle,
} from 'lucide-react';

const apiBase = import.meta.env.VITE_API_BASE || 'http://localhost:8000';

const defaultGoal = {
  x: 0.42,
  y: 0.0,
  z: 0.18,
  roll: 0,
  pitch: 1.57,
  yaw: 0,
};

const keyMap = {
  w: { dz: 0.01 },
  s: { dz: -0.01 },
  a: { dy: 0.01 },
  d: { dy: -0.01 },
  q: { dx: -0.01 },
  e: { dx: 0.01 },
  ArrowLeft: { dyaw: 0.05 },
  ArrowRight: { dyaw: -0.05 },
  ArrowUp: { dpitch: 0.05 },
  ArrowDown: { dpitch: -0.05 },
};

function numericGoal(goal) {
  return Object.fromEntries(Object.entries(goal).map(([key, value]) => [key, Number(value)]));
}

export default function GazeboTeleopLab() {
  const [status, setStatus] = useState(null);
  const [objects, setObjects] = useState([]);
  const [selectedObject, setSelectedObject] = useState('red_cube');
  const [goal, setGoal] = useState(defaultGoal);
  const [teleopArmed, setTeleopArmed] = useState(false);
  const [episode, setEpisode] = useState(null);
  const [lastCommand, setLastCommand] = useState(null);
  const [cloudWorker, setCloudWorker] = useState(null);
  const [message, setMessage] = useState('Ready to start Gazebo Docker or use the local iframe fallback.');
  const [elapsed, setElapsed] = useState(0);

  const viewerUrl = useMemo(() => {
    if (cloudWorker?.viewer_url && cloudWorker.status !== 'stopped' && cloudWorker.status !== 'stop_planned') {
      return cloudWorker.viewer_url;
    }
    if (!status?.viewer_url) return `${apiBase}/sim/gazebo/viewer`;
    if (status.viewer_url.startsWith('/')) return `${apiBase}${status.viewer_url}`;
    return status.viewer_url;
  }, [cloudWorker, status]);

  async function refreshStatus() {
    const response = await fetch(`${apiBase}/sim/gazebo/status`);
    if (!response.ok) throw new Error(await response.text());
    setStatus(await response.json());
  }

  async function refreshObjects() {
    const response = await fetch(`${apiBase}/sim/gazebo/objects`);
    if (!response.ok) throw new Error(await response.text());
    const payload = await response.json();
    setObjects(payload.objects || []);
    if (payload.objects?.[0] && !selectedObject) setSelectedObject(payload.objects[0].id);
  }

  useEffect(() => {
    refreshStatus().catch(() => setStatus(null));
    refreshObjects().catch(() => setObjects([]));
  }, []);

  useEffect(() => {
    if (!episode?.startedAt) return undefined;
    const timer = window.setInterval(() => setElapsed((Date.now() - episode.startedAt) / 1000), 250);
    return () => window.clearInterval(timer);
  }, [episode?.startedAt]);

  async function postJson(path, body = {}) {
    const response = await fetch(`${apiBase}${path}`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body),
    });
    if (!response.ok) throw new Error(await response.text());
    return response.json();
  }

  async function startSim() {
    setMessage('Starting Gazebo Docker/noVNC service...');
    const payload = await postJson('/sim/gazebo/start');
    setStatus(payload);
    setMessage(payload.docker?.ok ? 'Gazebo service requested.' : 'Using iframe fallback until the Gazebo container is available.');
  }

  async function stopSim() {
    const payload = await postJson('/sim/gazebo/stop');
    setStatus(payload);
    setTeleopArmed(false);
    setMessage('Simulator stopped.');
  }

  async function launchCloud(kind, dryRun = true) {
    setMessage(`${dryRun ? 'Planning' : 'Launching'} ${kind.replace('_', ' ')} worker...`);
    const payload = await postJson('/cloud/workers/start', {
      kind,
      dry_run: dryRun,
      ttl_minutes: 30,
    });
    setCloudWorker(payload);
    setMessage(dryRun ? `Cloud worker plan ready: ${payload.worker_id}` : `Cloud worker requested: ${payload.worker_id}`);
  }

  async function refreshCloudWorker() {
    if (!cloudWorker?.worker_id) return;
    const response = await fetch(`${apiBase}/cloud/workers/${cloudWorker.worker_id}`);
    if (!response.ok) throw new Error(await response.text());
    const payload = await response.json();
    setCloudWorker(payload);
    setMessage(`Cloud worker status: ${payload.status}`);
  }

  async function stopCloudWorker() {
    if (!cloudWorker?.worker_id) return;
    const payload = await postJson(`/cloud/workers/${cloudWorker.worker_id}/stop`);
    setCloudWorker(payload);
    setMessage(`Cloud worker ${payload.worker_id} ${payload.status}.`);
  }

  async function setTarget() {
    const payload = await postJson('/sim/gazebo/target', {
      object_id: selectedObject,
      goal: { ...numericGoal(goal), frame: 'base_link' },
    });
    setMessage(`Target set: ${payload.target.object_id}`);
    await refreshStatus();
  }

  async function startEpisode() {
    const payload = await postJson('/episodes/start', {
      demo_id: 'sim_gazebo_mercury',
      selected_object_id: selectedObject,
      goal: { ...numericGoal(goal), frame: 'base_link' },
    });
    setEpisode({ ...payload, startedAt: Date.now() });
    setElapsed(0);
    setMessage(`Recording episode ${payload.episode_id}`);
    await refreshStatus();
  }

  async function stopEpisode(success = false) {
    const payload = await postJson('/episodes/stop', {
      success,
      label: success ? 'success' : 'manual_stop',
    });
    setEpisode({ ...payload, startedAt: null });
    setTeleopArmed(false);
    setMessage(`Episode complete: ${payload.run_id}`);
    await refreshStatus();
  }

  async function sendTeleop(command) {
    if (cloudWorker?.worker_id && cloudWorker.status !== 'stopped' && cloudWorker.status !== 'stop_planned') {
      const payload = await postJson(`/cloud/workers/${cloudWorker.worker_id}/command`, {
        command: 'teleop',
        payload: command,
      });
      setLastCommand(payload);
      return;
    }
    const payload = await postJson('/sim/gazebo/teleop', command);
    setLastCommand(payload);
    setStatus((value) => ({ ...(value || {}), tcp_pose: payload.tcp_pose, gripper_closed: payload.gripper_closed }));
  }

  useEffect(() => {
    if (!teleopArmed) return undefined;
    const onKeyDown = (event) => {
      const base = keyMap[event.key];
      const lower = keyMap[event.key.toLowerCase?.()];
      const motion = base || lower;
      if (motion) {
        event.preventDefault();
        sendTeleop({ key: event.key, ...motion }).catch((error) => setMessage(String(error.message || error)));
      } else if (event.code === 'Space') {
        event.preventDefault();
        sendTeleop({ key: 'Space', gripper_toggle: true }).catch((error) => setMessage(String(error.message || error)));
      } else if (event.key === 'Enter') {
        event.preventDefault();
        sendTeleop({ key: 'Enter', event: 'grasp' }).catch((error) => setMessage(String(error.message || error)));
      } else if (event.key === 'Escape') {
        event.preventDefault();
        sendTeleop({ key: 'Escape', emergency_stop: true }).catch((error) => setMessage(String(error.message || error)));
        setTeleopArmed(false);
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [teleopArmed]);

  return (
    <section className="gazebo-lab" id="viewer">
      <div className="gazebo-frame-panel">
        <div className="gazebo-toolbar">
          <div>
            <span><RadioTower size={16} /> Gazebo / RViz iframe</span>
            <strong>{status?.status || 'unknown'} · {status?.active_world || 'mercury_pick_place.world'}</strong>
          </div>
          <div className={teleopArmed ? 'safety-chip accepted' : 'safety-chip rejected'}>
            {teleopArmed ? <CheckCircle2 size={17} /> : <XCircle size={17} />}
            {teleopArmed ? 'teleop armed' : 'teleop paused'}
          </div>
        </div>
        <iframe className="gazebo-iframe" title="Gazebo Mercury teleop viewer" src={viewerUrl} />
        <div className="gazebo-actions">
          <button onClick={startSim}><Play size={16} /> Start sim</button>
          <button onClick={stopSim}><Square size={16} /> Stop sim</button>
          <button className={teleopArmed ? 'active' : ''} onClick={() => setTeleopArmed((value) => !value)}>
            <Keyboard size={16} /> {teleopArmed ? 'Disarm keyboard' : 'Arm keyboard'}
          </button>
          <button onClick={setTarget}><Target size={16} /> Set target</button>
        </div>
      </div>

      <aside className="gazebo-side-panel">
        <article>
          <span><Cloud size={16} /> Cloud Worker</span>
          <div className="cloud-actions">
            <button onClick={() => launchCloud('gazebo_rviz', true)}><Server size={16} /> Plan Gazebo</button>
            <button onClick={() => launchCloud('gazebo_rviz', false)}><Cloud size={16} /> Launch Gazebo</button>
            <button onClick={() => launchCloud('isaac_lab', true)}><Server size={16} /> Plan Isaac</button>
            <button onClick={() => launchCloud('isaac_lab', false)}><Cloud size={16} /> Launch Isaac</button>
            <button onClick={refreshCloudWorker} disabled={!cloudWorker?.worker_id}>Refresh</button>
            <button onClick={stopCloudWorker} disabled={!cloudWorker?.worker_id}>Stop cloud</button>
          </div>
          <div className="trajectory-readout">
            <label>kind<strong>{cloudWorker?.kind || 'local'}</strong></label>
            <label>state<strong>{cloudWorker?.status || 'none'}</strong></label>
            <label>ttl<strong>{cloudWorker?.ttl_minutes || 30}m</strong></label>
          </div>
        </article>

        <article>
          <span><Box size={16} /> Graspable Object</span>
          <select value={selectedObject} onChange={(event) => setSelectedObject(event.target.value)}>
            {objects.map((item) => <option key={item.id} value={item.id}>{item.label}</option>)}
          </select>
          <p>{objects.find((item) => item.id === selectedObject)?.grasp?.type || 'top'} grasp target.</p>
        </article>

        <article>
          <span><Crosshair size={16} /> Cartesian Goal</span>
          <div className="pose-grid">
            {Object.keys(defaultGoal).map((key) => (
              <label key={key}>
                {key}
                <input value={goal[key]} type="number" step="0.01" onChange={(event) => setGoal((value) => ({ ...value, [key]: event.target.value }))} />
              </label>
            ))}
          </div>
        </article>

        <article>
          <span><Gamepad2 size={16} /> Keyboard Map</span>
          <div className="key-grid">
            <kbd>W/S</kbd><small>Z up/down</small>
            <kbd>A/D</kbd><small>Y left/right</small>
            <kbd>Q/E</kbd><small>X back/forward</small>
            <kbd>Arrows</kbd><small>wrist orientation</small>
            <kbd>Space</kbd><small>gripper</small>
            <kbd>Enter</kbd><small>mark grasp</small>
            <kbd>Esc</kbd><small>stop</small>
          </div>
        </article>

        <article>
          <span><Save size={16} /> Episode</span>
          <div className="episode-actions">
            <button onClick={startEpisode}>Start episode</button>
            <button onClick={() => stopEpisode(false)} disabled={!episode?.startedAt}>Stop</button>
            <button onClick={() => stopEpisode(true)} disabled={!episode?.startedAt}>Stop success</button>
          </div>
          <p>{message}</p>
          <div className="trajectory-readout">
            <label>time<strong>{elapsed.toFixed(1)}s</strong></label>
            <label>gripper<strong>{status?.gripper_closed ? 'closed' : 'open'}</strong></label>
            <label>target<strong>{status?.active_target?.object_id || selectedObject}</strong></label>
          </div>
          {episode?.recording_url && (
            <a href={`/?rrd=${encodeURIComponent(episode.recording_url)}#viewer`}>
              Open Rerun replay
            </a>
          )}
          {episode?.artifact_urls?.['training_samples.jsonl'] && (
            <a href={episode.artifact_urls['training_samples.jsonl']}>
              Open training samples
            </a>
          )}
          {episode?.artifact_urls?.['dataset_schema.json'] && (
            <a href={episode.artifact_urls['dataset_schema.json']}>
              Open dataset schema
            </a>
          )}
        </article>

        <article>
          <span>Status</span>
          <pre>{JSON.stringify({ status, cloudWorker, lastCommand, episode }, null, 2)}</pre>
        </article>
      </aside>
    </section>
  );
}
