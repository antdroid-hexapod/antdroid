/**
 * AntDroid 3D Hexapod Simulator — Main Entry Point.
 */

import './style.css';
import { clamp } from './kinematics/constants';
import { GaitEngine } from './kinematics/gaitEngine';
import { AntDroidModel } from './scene/AntDroidModel';
import { GroundAndDebug } from './scene/GroundAndDebug';
import { SceneManager } from './scene/SceneManager';
import { InputController } from './controls/InputController';
import { RosbridgeClient } from './ros/rosbridgeClient';
import { HudController, type SimMode } from './ui/HudController';

const viewport = document.getElementById('viewport')!;
const hudRoot = document.getElementById('hud-root')!;

const engine = new GaitEngine();
const sceneManager = new SceneManager(viewport);
const model = new AntDroidModel();
const groundDebug = new GroundAndDebug();

sceneManager.scene.add(groundDebug.group);
sceneManager.scene.add(model.worldGroup);

let activeMode: SimMode = 'autonomous';
let lastCmdVelSentAt = 0;

// Forward declare hud so callbacks can reference it cleanly
let hud: HudController;

const ros = new RosbridgeClient({
  onStatus: (status, msg) => hud.setRosStatus(status, msg),
  onTelemetry: (telemetry) => {
    hud.updateRosTelemetry(telemetry);
    if (activeMode === 'ros2' && telemetry.jointStates) {
      engine.setExternalJointAngles(telemetry.jointStates);
    }
  },
});

const input = new InputController({
  onGaitShortcut: (gait) => {
    engine.setGaitType(gait);
    hud.syncGaitButtons(gait);
    if (activeMode === 'ros2') {
      ros.publishGait(
        gait,
        engine.getSequence(),
        engine.config.stepHeight,
        engine.config.footDistance,
        Math.abs(engine.config.footHeight),
      );
    }
  },
  onHeightDelta: (deltaMm) => {
    engine.config.footHeight = clamp(engine.config.footHeight + deltaMm, -165, -65);
    hud.syncHeightDisplay(engine.config.footHeight);
  },
  onStop: () => {
    engine.setCommand({ vx: 0, vy: 0, wz: 0 });
    if (activeMode === 'ros2') ros.publishCmdVel(0, 0, 0);
  },
});

hud = new HudController(hudRoot, engine, {
  onModeChange: (mode) => {
    activeMode = mode;
    if (mode === 'autonomous') {
      engine.setExternalJointAngles(null);
    } else if (ros.telemetry.jointStates) {
      engine.setExternalJointAngles(ros.telemetry.jointStates);
    }
  },
  onViewModeChange: (mode) => model.applyViewMode(mode),
  onCameraPreset: (preset) =>
    sceneManager.setCameraPreset(preset, engine.getState().bodyPosWorld),
  onToggleVirtualJoysticks: (visible) => input.setVirtualJoysticksVisible(visible),
  onToggleSupportPolygon: (show) => groundDebug.setShowSupportPolygon(show),
  onToggleTrails: (show) => groundDebug.setShowTrails(show),
  onToggleJointAxes: (show) => model.setShowJointAxes(show),
  onResetOdometry: () => {
    engine.resetOdometry();
    groundDebug.clearTrails();
    sceneManager.setCameraPreset(
      sceneManager.getCameraPreset(),
      engine.getState().bodyPosWorld,
    );
  },
  onRosConnect: (url) => ros.connect(url),
  onRosDisconnect: () => {
    ros.disconnect();
    engine.setExternalJointAngles(null);
  },
  onServoPowerToggle: (enabled) => {
    ros.setServoPower(enabled).catch(() => {});
  },
  onPoseCommand: (pose) => {
    engine.setPose(pose);
    if (activeMode === 'ros2') ros.publishPose(pose);
  },
  onGaitCommand: (gait, customSeq) => {
    engine.setGaitType(gait, customSeq);
    if (activeMode === 'ros2') {
      ros.publishGait(
        gait,
        engine.getSequence(),
        engine.config.stepHeight,
        engine.config.footDistance,
        Math.abs(engine.config.footHeight),
      );
    }
  },
  onBalanceChange: () => {
    if (activeMode === 'ros2') {
      ros.publishBalance(
        engine.balance.rollDeg,
        engine.balance.pitchDeg,
        engine.balance.yawDeg,
      );
    }
  },
});

input.mountVirtualJoysticks(hudRoot);

// Track STL mesh load progress
let stlErrors = 0;
model.onLoadError = (name, err) => {
  stlErrors++;
  console.warn(`No se pudo cargar STL ${name}:`, err);
};
model.onLoadProgress = (loaded, total) => {
  hud.setMeshLoadStatus(loaded, total, stlErrors);
};
void model.loadSTLs();

// Initial isometric framing matching official AntDroid render
sceneManager.setCameraPreset('isometric', engine.getState().bodyPosWorld);

// Main animation loop
let lastTs = performance.now();
function tick(ts: number): void {
  const dt = Math.min(0.05, Math.max(0.001, (ts - lastTs) / 1000));
  lastTs = ts;

  const sample = input.sample();
  const maxLinMmS = 95 * clamp(engine.config.speed / 180, 0.35, 1.35);
  const maxYawRadS = 1.0 * clamp(engine.config.speed / 180, 0.35, 1.35);

  const vx = sample.vxNorm * maxLinMmS;
  const vy = sample.vyNorm * maxLinMmS;
  const wz = sample.wzNorm * maxYawRadS;

  if (activeMode === 'autonomous') {
    engine.setCommand({ vx, vy, wz });
  } else {
    // In ROS 2 mode, throttle /cmd_vel publishing to 15 Hz
    if (ts - lastCmdVelSentAt > 66) {
      ros.publishCmdVel(vx / 1000, vy / 1000, wz);
      lastCmdVelSentAt = ts;
    }
  }

  const state = engine.step(dt);
  model.updateFromState(state);
  groundDebug.update(state);
  sceneManager.render(dt, state.bodyPosWorld);
  hud.updateFrame(state, sceneManager.currentFps);

  requestAnimationFrame(tick);
}

requestAnimationFrame(tick);

// Expose minimal debug handle for automated browser checks
(window as unknown as Record<string, unknown>).__antdroidSim = {
  engine,
  model,
  sceneManager,
  hud,
};
