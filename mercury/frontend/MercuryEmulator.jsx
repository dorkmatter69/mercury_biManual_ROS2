import React, { useEffect, useMemo, useState } from 'react';
import {
  AlertTriangle,
  Camera,
  CheckCircle2,
  Cpu,
  FileCode2,
  Gauge,
  Pause,
  Play,
  RotateCcw,
  ShieldCheck,
  Workflow,
  XCircle,
} from 'lucide-react';

const apiBase = import.meta.env.VITE_API_BASE || 'http://localhost:8000';

const jointNames = [
  'body',
  'head',
  'eye',
  'joint1_L',
  'joint2_L',
  'joint3_L',
  'joint4_L',
  'joint5_L',
  'joint6_L',
  'joint7_L',
  'joint1_R',
  'joint2_R',
  'joint3_R',
  'joint4_R',
  'joint5_R',
  'joint6_R',
  'joint7_R',
];

const defaultJoints = Object.fromEntries(jointNames.map((name) => [name, 0]));
const leftArmJointKeys = ['joint1_L', 'joint2_L', 'joint3_L', 'joint4_L', 'joint5_L', 'joint6_L', 'joint7_L'];
const rightArmJointKeys = ['joint1_R', 'joint2_R', 'joint3_R', 'joint4_R', 'joint5_R', 'joint6_R', 'joint7_R'];
const plannerModes = [
  { id: 'joint_lerp', label: 'Joint LERP', detail: 'Linear joint interpolation for browser playback.' },
  { id: 'coordinated_dual', label: 'Dual Arm', detail: 'Synchronized left/right mirrored pick-place motion.' },
  { id: 'ompl_rrtconnect', label: 'OMPL RRTConnect', detail: 'Shows sampled free-space tree, obstacle clearance, and final path.' },
  { id: 'plc_guarded', label: 'PLC Guarded', detail: 'Adds hold waypoints around fixture and E-stop checks.' },
  { id: 'curobo_stub', label: 'cuRobo Stub', detail: 'Mocks the cloud GPU trajectory artifact shape.' },
];

const cycle = [
  {
    phase: 'Idle',
    plc: { part: false, clamped: false, estop: true, ready: true, busy: false, done: false, fault: false },
    joints: defaultJoints,
    safety: { accepted: true, reason: 'Robot ready. Waiting for part-present signal.' },
  },
  {
    phase: 'Perception',
    plc: { part: true, clamped: true, estop: true, ready: true, busy: false, done: false, fault: false },
    joints: { ...defaultJoints, head: 0.22, eye: -0.25, joint1_L: -0.35, joint1_R: 0.35 },
    safety: { accepted: true, reason: 'Obbec Dabai frame fresh; payload below 1 kg.' },
  },
  {
    phase: 'Approach',
    plc: { part: true, clamped: true, estop: true, ready: false, busy: true, done: false, fault: false },
    joints: {
      ...defaultJoints,
      head: 0.15,
      eye: -0.18,
      joint1_L: -0.72,
      joint2_L: 0.78,
      joint3_L: -0.35,
      joint4_L: -0.68,
      joint5_L: 0.35,
      joint1_R: 0.72,
      joint2_R: 0.66,
      joint3_R: 0.32,
      joint4_R: -0.55,
      joint5_R: -0.2,
    },
    safety: { accepted: true, reason: 'Safety gate accepted guarded dual-arm approach.' },
  },
  {
    phase: 'Place',
    plc: { part: true, clamped: true, estop: true, ready: false, busy: true, done: false, fault: false },
    joints: {
      ...defaultJoints,
      body: 0.12,
      joint1_L: -0.48,
      joint2_L: 1.05,
      joint4_L: -0.42,
      joint5_L: 0.55,
      joint6_L: 1.2,
      joint1_R: 0.52,
      joint2_R: 0.92,
      joint4_R: -0.38,
      joint5_R: -0.42,
      joint6_R: 1.1,
    },
    safety: { accepted: true, reason: 'Command remains inside mock workspace and IO limits.' },
  },
  {
    phase: 'Done',
    plc: { part: false, clamped: true, estop: true, ready: true, busy: false, done: true, fault: false },
    joints: { ...defaultJoints, eye: -0.1 },
    safety: { accepted: true, reason: 'Cycle complete; robot done output asserted.' },
  },
];

function deg(value) {
  return `${Math.round((value || 0) * 57.2958)} deg`;
}

function signalLabel(value) {
  return value ? 'on' : 'off';
}

function interpolateJoints(start, end, alpha) {
  return Object.fromEntries(jointNames.map((name) => [name, (start[name] || 0) + ((end[name] || 0) - (start[name] || 0)) * alpha]));
}

function interpolatePoint(start, end, alpha) {
  return {
    x: Math.round(start.x + (end.x - start.x) * alpha),
    y: Math.round(start.y + (end.y - start.y) * alpha),
  };
}

function armAnglesDeg(joints, side) {
  const keys = side === 'left' ? leftArmJointKeys : rightArmJointKeys;
  return keys.map((key) => Number(((joints[key] || 0) * 57.2958).toFixed(2)));
}

function normalizeOmplTrace(plan) {
  const fallbackSamples = [
    { id: 's0', x: 250, y: 226, parent: null, accepted: true },
    { id: 's1', x: 284, y: 214, parent: 's0', accepted: true },
    { id: 's2', x: 316, y: 236, parent: 's1', accepted: true },
    { id: 's3', x: 350, y: 246, parent: 's2', accepted: true },
    { id: 's4', x: 390, y: 230, parent: 's3', accepted: true },
    { id: 's5', x: 430, y: 237, parent: 's4', accepted: true },
    { id: 's6', x: 472, y: 220, parent: 's5', accepted: true },
    { id: 's7', x: 520, y: 230, parent: 's6', accepted: true },
    { id: 's8', x: 570, y: 226, parent: 's7', accepted: true },
    { id: 'r0', x: 378, y: 338, parent: 's3', accepted: false },
    { id: 'r1', x: 438, y: 332, parent: 's5', accepted: false },
    { id: 'r2', x: 410, y: 292, parent: 's4', accepted: false },
  ];
  const samples = plan?.samples || fallbackSamples;
  const byId = Object.fromEntries(samples.map((sample) => [sample.id, sample]));
  const path = plan?.path || ['s0', 's1', 's2', 's3', 's4', 's5', 's6', 's7', 's8'].map((id) => byId[id]);
  return {
    planner: plan?.planner || 'ompl_rrtconnect',
    backend: plan?.backend || 'browser_fallback',
    native_ompl_available: Boolean(plan?.native_ompl_available),
    state_space: 'dual_arm_joint_space_plus_workspace_projection',
    collision_checker: 'mock_fixture_aabb',
    start: { x: 250, y: 226 },
    goal: { x: 570, y: 226 },
    obstacle: plan?.obstacle || { x: 354, y: 325, width: 112, height: 58 },
    samples,
    edges: samples
      .filter((sample) => sample.parent && sample.accepted)
      .map((sample) => ({ from: byId[sample.parent], to: sample })),
    path,
  };
}

function buildTrajectory(mode) {
  const approach = cycle[2].joints;
  const place = cycle[3].joints;
  const segments = mode === 'plc_guarded'
    ? [
        { label: 'ready-hold', joints: defaultJoints, duration: 0.5 },
        { label: 'perception-hold', joints: cycle[1].joints, duration: 0.5 },
        { label: 'approach', joints: approach, duration: 1.2 },
        { label: 'fixture-hold', joints: approach, duration: 0.4 },
        { label: 'place', joints: place, duration: 1.0 },
        { label: 'retreat', joints: defaultJoints, duration: 0.9 },
      ]
    : mode === 'ompl_rrtconnect'
      ? [
          { label: 'start_state', joints: defaultJoints, duration: 0.4 },
          { label: 'sample_free_space', joints: interpolateJoints(defaultJoints, approach, 0.38), duration: 0.7 },
          { label: 'connect_trees', joints: interpolateJoints(defaultJoints, place, 0.64), duration: 0.8 },
          { label: 'shortcut_path', joints: place, duration: 0.8 },
          { label: 'validated_goal', joints: defaultJoints, duration: 0.7 },
        ]
    : mode === 'coordinated_dual'
      ? [
          { label: 'home', joints: defaultJoints, duration: 0.4 },
          { label: 'dual-approach', joints: approach, duration: 1.1 },
          { label: 'dual-place', joints: place, duration: 1.1 },
          { label: 'home', joints: defaultJoints, duration: 0.8 },
        ]
      : mode === 'curobo_stub'
        ? [
            { label: 'start_state', joints: defaultJoints, duration: 0.3 },
            { label: 'gpu_seed', joints: interpolateJoints(defaultJoints, approach, 0.45), duration: 0.5 },
            { label: 'optimized_approach', joints: approach, duration: 0.7 },
            { label: 'optimized_place', joints: place, duration: 0.7 },
            { label: 'smooth_retreat', joints: defaultJoints, duration: 0.6 },
          ]
        : [
            { label: 'home', joints: defaultJoints, duration: 0.5 },
            { label: 'approach', joints: approach, duration: 1.3 },
            { label: 'place', joints: place, duration: 1.2 },
            { label: 'home', joints: defaultJoints, duration: 0.8 },
          ];

  const waypoints = [];
  let t = 0;
  for (let i = 0; i < segments.length - 1; i += 1) {
    const current = segments[i];
    const next = segments[i + 1];
    const samples = Math.max(2, Math.round(next.duration * 5));
    for (let sample = 0; sample < samples; sample += 1) {
      const alpha = sample / samples;
      waypoints.push({
        index: waypoints.length,
        t: Number(t.toFixed(2)),
        phase: `${current.label}->${next.label}`,
        joints: interpolateJoints(current.joints, next.joints, alpha),
      });
      t += next.duration / samples;
    }
  }
  waypoints.push({
    index: waypoints.length,
    t: Number(t.toFixed(2)),
    phase: segments.at(-1).label,
    joints: segments.at(-1).joints,
  });
  return {
    planner: mode,
    generated_at: new Date().toISOString(),
    duration_s: Number(t.toFixed(2)),
    waypoint_count: waypoints.length,
    waypoints,
  };
}

function Arm({ side, joints }) {
  const sign = side === 'left' ? -1 : 1;
  const shoulder = side === 'left' ? joints.joint1_L : joints.joint1_R;
  const elbow = side === 'left' ? joints.joint2_L : joints.joint2_R;
  const wrist = side === 'left' ? joints.joint4_L : joints.joint4_R;
  const shoulderAngle = sign * (34 + shoulder * 18);
  const elbowAngle = sign * (-18 + elbow * 16);
  const wristAngle = sign * (10 + wrist * 14);

  return (
    <g transform={`scale(${sign} 1)`}>
      <g transform={`rotate(${shoulderAngle} 0 0)`}>
        <line x1="0" y1="0" x2="92" y2="20" className="robot-link" />
        <circle cx="0" cy="0" r="14" className="robot-joint" />
        <g transform={`translate(92 20) rotate(${elbowAngle})`}>
          <line x1="0" y1="0" x2="82" y2="18" className="robot-link mid" />
          <circle cx="0" cy="0" r="12" className="robot-joint" />
          <g transform={`translate(82 18) rotate(${wristAngle})`}>
            <line x1="0" y1="0" x2="48" y2="8" className="robot-link tool" />
            <circle cx="0" cy="0" r="9" className="robot-joint wrist" />
            <path d="M48 8 l22 -10 M48 8 l22 10" className="robot-gripper" />
          </g>
        </g>
      </g>
    </g>
  );
}

export default function MercuryEmulator({ runDemo, runMode, jobStatus, artifacts }) {
  const [robot, setRobot] = useState(null);
  const [step, setStep] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [massKg, setMassKg] = useState(0.42);
  const [estopOk, setEstopOk] = useState(true);
  const [plannerMode, setPlannerMode] = useState('joint_lerp');
  const [trajectory, setTrajectory] = useState(() => buildTrajectory('joint_lerp'));
  const [trajectoryIndex, setTrajectoryIndex] = useState(0);
  const [apiResult, setApiResult] = useState(null);
  const [plannerResult, setPlannerResult] = useState(null);
  const omplTrace = useMemo(() => normalizeOmplTrace(plannerResult), [plannerResult]);

  useEffect(() => {
    fetch(`${apiBase}/robots/mercury_b1`)
      .then((response) => (response.ok ? response.json() : Promise.reject(response)))
      .then(setRobot)
      .catch(() => setRobot(null));
  }, []);

  useEffect(() => {
    if (!playing) return undefined;
    const timer = window.setInterval(() => setTrajectoryIndex((value) => (value + 1) % trajectory.waypoint_count), 180);
    return () => window.clearInterval(timer);
  }, [playing, trajectory.waypoint_count]);

  const activeWaypoint = trajectory.waypoints[trajectoryIndex] || trajectory.waypoints[0];
  const progress = trajectory.waypoint_count > 1 ? trajectoryIndex / (trajectory.waypoint_count - 1) : 0;
  const cycleStep = Math.min(cycle.length - 1, Math.floor(progress * cycle.length));
  const current = {
    ...cycle[cycleStep],
    phase: activeWaypoint?.phase || cycle[step].phase,
    joints: activeWaypoint?.joints || cycle[step].joints,
  };
  const payloadOk = massKg <= 1;
  const accepted = current.safety.accepted && payloadOk && estopOk;
  const plc = { ...current.plc, estop: estopOk, fault: !estopOk || !payloadOk };
  const robotParams = robot?.parameters;
  const leftReach = 115 + (current.joints.joint2_L || 0) * 18;
  const rightReach = 115 + (current.joints.joint2_R || 0) * 18;
  const omplPathPoint = useMemo(() => {
    if (plannerMode !== 'ompl_rrtconnect') return null;
    const path = omplTrace.path;
    const scaled = progress * (path.length - 1);
    const index = Math.min(path.length - 2, Math.max(0, Math.floor(scaled)));
    return interpolatePoint(path[index], path[index + 1], scaled - index);
  }, [omplTrace.path, plannerMode, progress]);

  const assetSummary = useMemo(() => {
    if (!robot) return 'API offline; using built-in Mercury B1 parameters.';
    if (robot.asset_status === 'available') return `${robot.mesh_count} DAE meshes and URDF served by FastAPI.`;
    return 'Mercury asset endpoint reachable, but URDF or meshes are missing.';
  }, [robot]);

  async function requestOmplPlan(nextMode) {
    const localTrajectory = buildTrajectory(nextMode);
    setPlannerResult({ status: 'requesting', backend: 'api_pending' });
    try {
      const response = await fetch(`${apiBase}/planner/mercury/ompl`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          planner: 'RRTConnect',
          start_joints: localTrajectory.waypoints[0]?.joints,
          goal_joints: localTrajectory.waypoints.at(-1)?.joints,
        }),
      });
      if (!response.ok) throw new Error(await response.text());
      const plan = await response.json();
      setPlannerResult(plan);
      return {
        planner: nextMode,
        generated_at: new Date().toISOString(),
        duration_s: plan.duration_s || localTrajectory.duration_s,
        waypoint_count: plan.trajectory?.length || localTrajectory.waypoint_count,
        waypoints: plan.trajectory?.map((point) => ({
          index: point.index,
          t: point.t,
          phase: point.phase,
          joints: point.joints,
        })) || localTrajectory.waypoints,
      };
    } catch (error) {
      setPlannerResult({ status: 'api_offline_or_rejected', backend: 'browser_fallback', note: String(error.message || error) });
      return localTrajectory;
    }
  }

  async function regenerateTrajectory(nextMode = plannerMode) {
    const nextTrajectory = nextMode === 'ompl_rrtconnect'
      ? await requestOmplPlan(nextMode)
      : buildTrajectory(nextMode);
    if (nextMode !== 'ompl_rrtconnect') setPlannerResult(null);
    setPlannerMode(nextMode);
    setTrajectory(nextTrajectory);
    setTrajectoryIndex(0);
    setStep(0);
    setApiResult(null);
  }

  async function dryRunFinalWaypoint() {
    const finalWaypoint = trajectory.waypoints.at(-1);
    const command = {
      robot_id: 'mercury_b1',
      target_type: 'joint',
      arm: 'dual',
      left_angles_deg: armAnglesDeg(finalWaypoint.joints, 'left'),
      right_angles_deg: armAnglesDeg(finalWaypoint.joints, 'right'),
      speed: 25,
      source: `browser_${plannerMode}`,
      safety: {
        estop_ok: estopOk,
        pose_fresh: true,
        risk_ok: payloadOk,
        calibration_healthy: true,
        heartbeat_ok: true,
        operator_approved: true,
        payload_kg: massKg,
      },
    };
    setApiResult({ status: 'sending', command });
    try {
      await fetch(`${apiBase}/robot/mercury/power-on`, { method: 'POST' });
      const response = await fetch(`${apiBase}/robot/mercury/command`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(command),
      });
      if (!response.ok) throw new Error(await response.text());
      setApiResult(await response.json());
    } catch (error) {
      setApiResult({ status: 'api_offline_or_rejected', note: String(error.message || error), command });
    }
  }

  return (
    <section className="mercury-emulator" aria-label="Mercury B1 browser emulator">
      <div className="mercury-stage">
        <div className="emulator-toolbar">
          <div>
            <span>Mercury B1 Browser Emulator</span>
            <strong>{current.phase}</strong>
          </div>
          <div className={accepted ? 'safety-chip accepted' : 'safety-chip rejected'}>
            {accepted ? <CheckCircle2 size={17} /> : <XCircle size={17} />}
            {accepted ? 'safety accepted' : 'safety rejected'}
          </div>
        </div>

        <svg className="robot-svg" viewBox="0 0 820 520" role="img" aria-label="Mercury B1 dual-arm robot emulator">
          <defs>
            <linearGradient id="floor" x1="0" y1="0" x2="1" y2="1">
              <stop offset="0%" stopColor="#eef4f0" />
              <stop offset="100%" stopColor="#d8e4df" />
            </linearGradient>
          </defs>
          <rect x="0" y="0" width="820" height="520" fill="url(#floor)" />
          <path d="M80 410 H740" className="worktable" />
          <rect x="354" y="325" width="112" height="58" rx="5" className={payloadOk ? 'sku-box' : 'sku-box rejected'} />
          <text x="410" y="356" textAnchor="middle" className="sku-label">{massKg.toFixed(2)} kg</text>
          {plannerMode === 'ompl_rrtconnect' && (
            <g className="ompl-layer" aria-label="OMPL planner overlay">
              <rect
                x={omplTrace.obstacle.x - 8}
                y={omplTrace.obstacle.y - 8}
                width={omplTrace.obstacle.width + 16}
                height={omplTrace.obstacle.height + 16}
                rx="7"
                className="ompl-clearance"
              />
              {omplTrace.edges.map((edge) => (
                <line
                  key={`${edge.from.id}-${edge.to.id}`}
                  x1={edge.from.x}
                  y1={edge.from.y}
                  x2={edge.to.x}
                  y2={edge.to.y}
                  className="ompl-edge"
                />
              ))}
              <polyline
                points={omplTrace.path.map((point) => `${point.x},${point.y}`).join(' ')}
                className="ompl-path"
              />
              {omplTrace.samples.map((sample) => (
                <circle
                  key={sample.id}
                  cx={sample.x}
                  cy={sample.y}
                  r={sample.accepted ? 4 : 5}
                  className={sample.accepted ? 'ompl-sample' : 'ompl-sample rejected'}
                />
              ))}
              <circle cx={omplTrace.start.x} cy={omplTrace.start.y} r="8" className="ompl-start" />
              <circle cx={omplTrace.goal.x} cy={omplTrace.goal.y} r="8" className="ompl-goal" />
              {omplPathPoint && <circle cx={omplPathPoint.x} cy={omplPathPoint.y} r="10" className="ompl-active" />}
            </g>
          )}
          <path d="M410 152 L350 302 H470 Z" className="camera-frustum" />
          <circle cx="410" cy="160" r="14" className="camera-dot" />
          <g transform={`translate(${410 + current.joints.body * 80} 165)`}>
            <rect x="-46" y="-44" width="92" height="66" rx="8" className="robot-head" transform={`rotate(${(current.joints.head || 0) * 20})`} />
            <rect x="-13" y="-18" width="26" height="17" rx="4" className="robot-eye" transform={`translate(0 ${(current.joints.eye || 0) * 18})`} />
            <rect x="-58" y="25" width="116" height="150" rx="20" className="robot-body" />
            <rect x="-76" y="166" width="152" height="46" rx="12" className="robot-base" />
            <circle cx="-55" cy="72" r="16" className="robot-shoulder" />
            <circle cx="55" cy="72" r="16" className="robot-shoulder" />
            <g transform={`translate(${-55} 72)`}>
              <Arm side="left" joints={current.joints} />
            </g>
            <g transform={`translate(${55} 72)`}>
              <Arm side="right" joints={current.joints} />
            </g>
          </g>
          <path d={`M354 325 C${320 - leftReach * 0.2} 300, ${300 - leftReach * 0.2} 250, 250 226`} className="contact-goal" />
          <path d={`M466 325 C${500 + rightReach * 0.2} 298, ${520 + rightReach * 0.2} 250, 570 226`} className="contact-goal right" />
        </svg>

        <div className="emulator-controls">
          <button onClick={() => setPlaying((value) => !value)}>
            {playing ? <Pause size={16} /> : <Play size={16} />}
            {playing ? 'Pause cycle' : 'Play cycle'}
          </button>
          <button onClick={() => { setPlaying(false); setStep(0); setTrajectoryIndex(0); }}>
            <RotateCcw size={16} />
            Reset
          </button>
          <button onClick={dryRunFinalWaypoint}>
            <ShieldCheck size={16} />
            Dry-run adapter
          </button>
          <button onClick={() => runDemo(runMode)}>
            <FileCode2 size={16} />
            Generate artifacts
          </button>
        </div>
      </div>

      <aside className="mercury-sidebar">
        <article>
          <span><Cpu size={16} /> Official Asset</span>
          <strong>{robot?.name || 'Mercury B1 Dual-arm Robot'}</strong>
          <p>{assetSummary}</p>
          {robot?.urdf_url && <a href={`${apiBase}${robot.urdf_url}`} target="_blank" rel="noreferrer">Open normalized URDF</a>}
        </article>

        <article>
          <span><Gauge size={16} /> Mercury Parameters</span>
          <div className="metric-grid">
            <label>DOF<strong>{robotParams?.dof || 17}</strong></label>
            <label>Payload<strong>{robotParams?.payload_kg || 1} kg</strong></label>
            <label>Voltage<strong>{robotParams?.working_voltage_v || 24} V</strong></label>
            <label>Repeatability<strong>+/- {robotParams?.repeatability_mm || 0.05} mm</strong></label>
          </div>
        </article>

        <article>
          <span><Workflow size={16} /> Trajectory Planner</span>
          <div className="planner-mode-grid">
            {plannerModes.map((mode) => (
              <button
                className={plannerMode === mode.id ? 'active' : ''}
                key={mode.id}
                type="button"
                onClick={() => regenerateTrajectory(mode.id)}
              >
                <strong>{mode.label}</strong>
                <small>{mode.detail}</small>
              </button>
            ))}
          </div>
          <div className="trajectory-readout">
            <label>planner<strong>{plannerMode}</strong></label>
            <label>waypoint<strong>{trajectoryIndex + 1}/{trajectory.waypoint_count}</strong></label>
            <label>duration<strong>{trajectory.duration_s}s</strong></label>
          </div>
          <pre>{JSON.stringify({
            phase: current.phase,
            t: activeWaypoint?.t,
            planner_contract: plannerMode === 'ompl_rrtconnect' ? {
              library: 'OMPL',
              algorithm: 'RRTConnect',
              output: 'joint trajectory',
              backend: omplTrace.backend,
              native_ompl_available: omplTrace.native_ompl_available,
              browser_role: 'visualization and adapter dry-run',
            } : undefined,
            left_deg: armAnglesDeg(current.joints, 'left'),
            right_deg: armAnglesDeg(current.joints, 'right'),
          }, null, 2)}</pre>
          {plannerResult && (
            <pre>{JSON.stringify({
              planner_status: plannerResult.status,
              backend: plannerResult.backend,
              native_ompl_available: plannerResult.native_ompl_available,
              sample_count: plannerResult.samples?.length,
              trajectory_points: plannerResult.trajectory?.length,
            }, null, 2)}</pre>
          )}
        </article>

        <article>
          <span><Workflow size={16} /> TwinCAT-style PLC</span>
          <div className="plc-grid">
            {Object.entries(plc).map(([key, value]) => (
              <button className={value ? 'on' : 'off'} key={key} type="button">
                <small>{key}</small>
                <strong>{signalLabel(value)}</strong>
              </button>
            ))}
          </div>
        </article>

        <article>
          <span><ShieldCheck size={16} /> Safety Gate</span>
          <p>{accepted ? current.safety.reason : payloadOk ? 'E-stop signal is false; command blocked.' : 'Payload exceeds Mercury B1 1 kg limit.'}</p>
          <label className="toggle-row">
            <input type="checkbox" checked={estopOk} onChange={(event) => setEstopOk(event.target.checked)} />
            E-stop OK
          </label>
          <label className="slider-row">
            Demo object mass: <strong>{massKg.toFixed(2)} kg</strong>
            <input type="range" min="0.1" max="1.4" step="0.01" value={massKg} onChange={(event) => setMassKg(Number(event.target.value))} />
          </label>
          {!payloadOk && <div className="warning-line"><AlertTriangle size={16} /> Payload above official Mercury B1 limit.</div>}
        </article>

        <article>
          <span><Camera size={16} /> Perception</span>
          <p>Obbec Dabai 3D camera frame is treated as fresh in this mock cycle. Object pose and contact goals are deterministic overlays.</p>
        </article>

        {jobStatus && (
          <article>
            <span><FileCode2 size={16} /> Latest Run</span>
            <pre>{JSON.stringify(jobStatus, null, 2)}</pre>
            {artifacts?.length > 0 && <p>{artifacts.length} artifacts available from the demo runner.</p>}
          </article>
        )}

        {apiResult && (
          <article>
            <span><ShieldCheck size={16} /> Adapter Dry Run</span>
            <pre>{JSON.stringify(apiResult, null, 2)}</pre>
          </article>
        )}
      </aside>
    </section>
  );
}
