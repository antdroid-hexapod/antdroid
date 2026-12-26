/**
 * Sleek dark collapsible Spanish HUD for the AntDroid 3D Simulator.
 *
 * Tabs:
 *   1. Control         — Mode (Autónomo / ROS 2), gaits, presets, poses, sliders, view & camera
 *   2. Calibración     — 18 live servo angle readouts + per-joint offsets & manual override
 *   3. Telemetría/ROS2 — WebSocket URL, connect, battery, servo power, IMU, MJPEG preview, overlays
 */

import {
  LEG_CONFIGS,
  LEG_NAMES,
  STANCE_PRESETS,
  type GaitType,
  type PoseType,
} from '../kinematics/constants';
import { jointAnglesToServoDeg } from '../kinematics/ik';
import type { GaitEngine, SimulationState } from '../kinematics/gaitEngine';
import type { ViewMode } from '../scene/AntDroidModel';
import type { CameraPreset } from '../scene/SceneManager';
import {
  RosbridgeClient,
  type RosConnectionStatus,
  type RosTelemetry,
} from '../ros/rosbridgeClient';

export type SimMode = 'autonomous' | 'ros2';

export interface HudCallbacks {
  onModeChange: (mode: SimMode) => void;
  onViewModeChange: (mode: ViewMode) => void;
  onCameraPreset: (preset: CameraPreset) => void;
  onToggleVirtualJoysticks: (visible: boolean) => void;
  onToggleSupportPolygon: (show: boolean) => void;
  onToggleTrails: (show: boolean) => void;
  onToggleJointAxes: (show: boolean) => void;
  onResetOdometry: () => void;
  onRosConnect: (url: string) => void;
  onRosDisconnect: () => void;
  onServoPowerToggle: (enabled: boolean) => void;
  onPoseCommand: (pose: PoseType) => void;
  onGaitCommand: (gait: GaitType, customSeq?: number[]) => void;
  onBalanceChange: () => void;
}

export class HudController {
  private root: HTMLElement;
  private engine: GaitEngine;
  private cb: HudCallbacks;

  private panel!: HTMLElement;
  private statusBadge!: HTMLElement;
  private fpsValue!: HTMLElement;
  private stabilityValue!: HTMLElement;
  private meshStatusEl!: HTMLElement;
  private ikWarnEl!: HTMLElement;

  // Dynamic elements updated every frame/tick
  private servoValueEls: Array<{ coxa: HTMLElement; femur: HTMLElement; tibia: HTMLElement }> = [];
  private manualSliders: Array<{
    coxa: HTMLInputElement;
    femur: HTMLInputElement;
    tibia: HTMLInputElement;
  }> = [];
  private offsetSliders: Array<{
    coxa: HTMLInputElement;
    femur: HTMLInputElement;
    tibia: HTMLInputElement;
  }> = [];

  private rosStatusEl!: HTMLElement;
  private rosConnectBtn!: HTMLButtonElement;
  private rosUrlInput!: HTMLInputElement;
  private batteryEl!: HTMLElement;
  private imuEl!: HTMLElement;
  private mjpegImg!: HTMLImageElement;
  private mjpegInput!: HTMLInputElement;
  private heightSlider!: HTMLInputElement;
  private heightValEl!: HTMLElement;
  private distSlider!: HTMLInputElement;
  private distValEl!: HTMLElement;
  private customSeqRow!: HTMLElement;
  private servoPowerEnabled = true;
  private activeMode: SimMode = 'autonomous';
  private collapsed = false;

  constructor(root: HTMLElement, engine: GaitEngine, cb: HudCallbacks) {
    this.root = root;
    this.engine = engine;
    this.cb = cb;
    this.render();
  }

  private render(): void {
    this.root.innerHTML = '';

    // Top-left minimal brand + live KPIs pill
    const topBar = document.createElement('div');
    topBar.className = 'topbar';
    topBar.innerHTML = `
      <div class="brand">
        <span class="brand-dot"></span>
        <span class="brand-name">AntDroid</span>
        <span class="brand-tag">SIM 3D</span>
      </div>
      <div class="kpi-pill">
        <span id="kpi-fps">60 FPS</span>
        <span class="sep">•</span>
        <span id="kpi-stability">Estable</span>
        <span class="sep">•</span>
        <span id="kpi-mode">Autónomo</span>
      </div>
      <div id="ik-warning" class="ik-warn hidden">Límite IK</div>
      <div id="mesh-status" class="mesh-status">Cargando STL...</div>
    `;
    this.root.appendChild(topBar);

    this.fpsValue = topBar.querySelector('#kpi-fps')!;
    this.stabilityValue = topBar.querySelector('#kpi-stability')!;
    this.statusBadge = topBar.querySelector('#kpi-mode')!;
    this.meshStatusEl = topBar.querySelector('#mesh-status')!;
    this.ikWarnEl = topBar.querySelector('#ik-warning')!;

    // Bottom-left keyboard hint strip
    const hint = document.createElement('div');
    hint.className = 'kbd-hint';
    hint.innerHTML = `
      <kbd>WASD</kbd> Caminar · <kbd>Q/E</kbd> Girar · <kbd>R/F</kbd> Altura · <kbd>1/2/3</kbd> Marchas · <kbd>Espacio</kbd> Stop
    `;
    this.root.appendChild(hint);

    // Floating camera/view quickbar (bottom-center)
    const camBar = document.createElement('div');
    camBar.className = 'camera-bar';
    camBar.innerHTML = `
      <button data-cam="isometric" class="active">Isométrica</button>
      <button data-cam="profile">Perfil</button>
      <button data-cam="top">Superior</button>
      <button data-cam="follow">Seguir</button>
      <span class="bar-sep"></span>
      <button data-view="realistic" class="active">STL Real</button>
      <button data-view="hybrid">Híbrido</button>
      <button data-view="schematic">Esquema</button>
    `;
    this.root.appendChild(camBar);

    camBar.querySelectorAll('[data-cam]').forEach((btn) => {
      btn.addEventListener('click', () => {
        camBar.querySelectorAll('[data-cam]').forEach((b) => b.classList.remove('active'));
        btn.classList.add('active');
        this.cb.onCameraPreset(btn.getAttribute('data-cam') as CameraPreset);
      });
    });

    camBar.querySelectorAll('[data-view]').forEach((btn) => {
      btn.addEventListener('click', () => {
        camBar.querySelectorAll('[data-view]').forEach((b) => b.classList.remove('active'));
        btn.classList.add('active');
        this.cb.onViewModeChange(btn.getAttribute('data-view') as ViewMode);
      });
    });

    // Right collapsible HUD panel
    this.panel = document.createElement('aside');
    this.panel.className = 'hud-panel';
    this.panel.innerHTML = `
      <div class="hud-header">
        <div class="mode-switch">
          <button id="mode-auto" class="active">Autónomo</button>
          <button id="mode-ros">ROS 2</button>
        </div>
        <button id="hud-collapse" class="icon-btn" title="Contraer panel">⟩</button>
      </div>

      <div class="hud-tabs">
        <button data-tab="control" class="active">Control</button>
        <button data-tab="calibration">18 Servos</button>
        <button data-tab="telemetry">Telemetría</button>
      </div>

      <div class="hud-body">
        <div class="tab-pane active" id="tab-control"></div>
        <div class="tab-pane" id="tab-calibration"></div>
        <div class="tab-pane" id="tab-telemetry"></div>
      </div>
    `;
    this.root.appendChild(this.panel);

    // Floating button to reopen when collapsed
    const reopenBtn = document.createElement('button');
    reopenBtn.className = 'hud-reopen hidden';
    reopenBtn.textContent = '⟨ Panel';
    this.root.appendChild(reopenBtn);

    const collapseBtn = this.panel.querySelector('#hud-collapse')!;
    const setCollapsed = (c: boolean) => {
      this.collapsed = c;
      this.panel.classList.toggle('collapsed', c);
      reopenBtn.classList.toggle('hidden', !c);
    };
    collapseBtn.addEventListener('click', () => setCollapsed(!this.collapsed));
    reopenBtn.addEventListener('click', () => setCollapsed(false));

    // Mode toggle
    const btnAuto = this.panel.querySelector('#mode-auto')!;
    const btnRos = this.panel.querySelector('#mode-ros')!;
    btnAuto.addEventListener('click', () => {
      this.activeMode = 'autonomous';
      btnAuto.classList.add('active');
      btnRos.classList.remove('active');
      this.statusBadge.textContent = 'Autónomo';
      this.cb.onModeChange('autonomous');
    });
    btnRos.addEventListener('click', () => {
      this.activeMode = 'ros2';
      btnRos.classList.add('active');
      btnAuto.classList.remove('active');
      this.statusBadge.textContent = 'ROS 2';
      this.cb.onModeChange('ros2');
    });

    // Tab switching
    this.panel.querySelectorAll('[data-tab]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const id = btn.getAttribute('data-tab');
        this.panel.querySelectorAll('[data-tab]').forEach((b) => b.classList.remove('active'));
        this.panel.querySelectorAll('.tab-pane').forEach((p) => p.classList.remove('active'));
        btn.classList.add('active');
        this.panel.querySelector(`#tab-${id}`)?.classList.add('active');
      });
    });

    this.buildControlTab(this.panel.querySelector('#tab-control')!);
    this.buildCalibrationTab(this.panel.querySelector('#tab-calibration')!);
    this.buildTelemetryTab(this.panel.querySelector('#tab-telemetry')!);
  }

  private buildControlTab(container: HTMLElement): void {
    container.innerHTML = `
      <section class="card">
        <h3>Marcha (Gait)</h3>
        <div class="btn-grid-4">
          <button data-gait="tripod" class="active">Trípode</button>
          <button data-gait="ripple">Ripple</button>
          <button data-gait="wave">Wave</button>
          <button data-gait="custom">Custom</button>
        </div>
        <div id="custom-seq-row" class="custom-seq hidden">
          ${LEG_NAMES.map(
            (n, i) => `
            <label>${n}<input type="number" min="0" max="5" step="1" data-seq-idx="${i}" value="${this.engine.config.customSequence[i]}"/></label>
          `,
          ).join('')}
        </div>
      </section>

      <section class="card">
        <h3>Posturas Especiales</h3>
        <div class="btn-grid-2">
          <button data-pose="stand" class="active">Stand</button>
          <button data-pose="attack">Attack</button>
          <button data-pose="say_hello">Say Hello</button>
          <button data-pose="calibration_zero">Calibración 0°</button>
        </div>
      </section>

      <section class="card">
        <h3>Altura & Geometría</h3>
        <div class="btn-grid-3">
          <button data-preset="low">Bajo</button>
          <button data-preset="mid" class="active">Medio</button>
          <button data-preset="high">Alto</button>
        </div>
        <div class="slider-row">
          <label>Velocidad <span id="val-speed">${this.engine.config.speed}</span></label>
          <input id="sl-speed" type="range" min="40" max="255" step="1" value="${this.engine.config.speed}" />
        </div>
        <div class="slider-row">
          <label>Altura cuerpo <span id="val-height">${Math.abs(this.engine.config.footHeight)} mm</span></label>
          <input id="sl-height" type="range" min="65" max="165" step="1" value="${Math.abs(this.engine.config.footHeight)}" />
        </div>
        <div class="slider-row">
          <label>Dist. patas <span id="val-dist">${this.engine.config.footDistance} mm</span></label>
          <input id="sl-dist" type="range" min="95" max="175" step="1" value="${this.engine.config.footDistance}" />
        </div>
        <div class="slider-row">
          <label>Elevación paso <span id="val-step">${this.engine.config.stepHeight} mm</span></label>
          <input id="sl-step" type="range" min="10" max="60" step="1" value="${this.engine.config.stepHeight}" />
        </div>
      </section>

      <section class="card">
        <h3>Balance 3D (Cuerpo)</h3>
        <div class="slider-row">
          <label>Pitch <span id="val-pitch">0°</span></label>
          <input id="sl-pitch" type="range" min="-15" max="15" step="0.5" value="0" />
        </div>
        <div class="slider-row">
          <label>Roll <span id="val-roll">0°</span></label>
          <input id="sl-roll" type="range" min="-15" max="15" step="0.5" value="0" />
        </div>
        <div class="slider-row">
          <label>Yaw <span id="val-yaw">0°</span></label>
          <input id="sl-yaw" type="range" min="-20" max="20" step="0.5" value="0" />
        </div>
        <div class="btn-row">
          <button id="btn-reset-balance" class="secondary">Centrar Balance</button>
          <button id="btn-reset-odom" class="secondary">Origen</button>
        </div>
      </section>

      <section class="card">
        <h3>Controles & Capas</h3>
        <label class="toggle-row">
          <input id="chk-joystick" type="checkbox" />
          <span>Joysticks virtuales en pantalla</span>
        </label>
        <label class="toggle-row">
          <input id="chk-support" type="checkbox" checked />
          <span>Polígono de soporte (CoM)</span>
        </label>
        <label class="toggle-row">
          <input id="chk-trails" type="checkbox" />
          <span>Estelas 3D de patas</span>
        </label>
        <label class="toggle-row">
          <input id="chk-axes" type="checkbox" />
          <span>Ejes articulares XYZ</span>
        </label>
      </section>
    `;

    this.customSeqRow = container.querySelector('#custom-seq-row')!;

    // Gait buttons
    container.querySelectorAll('[data-gait]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const gait = btn.getAttribute('data-gait') as GaitType;
        container.querySelectorAll('[data-gait]').forEach((b) => b.classList.remove('active'));
        btn.classList.add('active');
        this.customSeqRow.classList.toggle('hidden', gait !== 'custom');
        this.cb.onGaitCommand(gait, this.readCustomSeq(container));
      });
    });

    container.querySelectorAll('[data-seq-idx]').forEach((input) => {
      input.addEventListener('change', () => {
        if (this.engine.config.gaitType === 'custom') {
          this.cb.onGaitCommand('custom', this.readCustomSeq(container));
        }
      });
    });

    // Pose buttons
    container.querySelectorAll('[data-pose]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const pose = btn.getAttribute('data-pose') as PoseType;
        container.querySelectorAll('[data-pose]').forEach((b) => b.classList.remove('active'));
        btn.classList.add('active');
        this.cb.onPoseCommand(pose);
      });
    });

    // Stance presets
    this.heightSlider = container.querySelector('#sl-height')!;
    this.heightValEl = container.querySelector('#val-height')!;
    this.distSlider = container.querySelector('#sl-dist')!;
    this.distValEl = container.querySelector('#val-dist')!;

    container.querySelectorAll('[data-preset]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const id = btn.getAttribute('data-preset') as 'low' | 'mid' | 'high';
        const p = STANCE_PRESETS[id];
        container.querySelectorAll('[data-preset]').forEach((b) => b.classList.remove('active'));
        btn.classList.add('active');
        this.engine.config.footHeight = p.footHeight;
        this.engine.config.footDistance = p.footDistance;
        this.heightSlider.value = String(Math.abs(p.footHeight));
        this.heightValEl.textContent = `${Math.abs(p.footHeight)} mm`;
        this.distSlider.value = String(p.footDistance);
        this.distValEl.textContent = `${p.footDistance} mm`;
      });
    });

    // Sliders
    const slSpeed = container.querySelector('#sl-speed') as HTMLInputElement;
    const valSpeed = container.querySelector('#val-speed')!;
    slSpeed.addEventListener('input', () => {
      this.engine.config.speed = Number(slSpeed.value);
      valSpeed.textContent = slSpeed.value;
    });

    this.heightSlider.addEventListener('input', () => {
      const h = Number(this.heightSlider.value);
      this.engine.config.footHeight = -h;
      this.heightValEl.textContent = `${h} mm`;
    });

    this.distSlider.addEventListener('input', () => {
      const d = Number(this.distSlider.value);
      this.engine.config.footDistance = d;
      this.distValEl.textContent = `${d} mm`;
    });

    const slStep = container.querySelector('#sl-step') as HTMLInputElement;
    const valStep = container.querySelector('#val-step')!;
    slStep.addEventListener('input', () => {
      this.engine.config.stepHeight = Number(slStep.value);
      valStep.textContent = `${slStep.value} mm`;
    });

    // Balance sliders
    const bindBal = (id: string, valId: string, key: 'pitchDeg' | 'rollDeg' | 'yawDeg') => {
      const el = container.querySelector(id) as HTMLInputElement;
      const valEl = container.querySelector(valId)!;
      el.addEventListener('input', () => {
        const v = Number(el.value);
        this.engine.setBalance({ [key]: v });
        valEl.textContent = `${v.toFixed(1)}°`;
        this.cb.onBalanceChange();
      });
      return { el, valEl };
    };
    const bPitch = bindBal('#sl-pitch', '#val-pitch', 'pitchDeg');
    const bRoll = bindBal('#sl-roll', '#val-roll', 'rollDeg');
    const bYaw = bindBal('#sl-yaw', '#val-yaw', 'yawDeg');

    container.querySelector('#btn-reset-balance')!.addEventListener('click', () => {
      this.engine.setBalance({ pitchDeg: 0, rollDeg: 0, yawDeg: 0 });
      bPitch.el.value = '0';
      bPitch.valEl.textContent = '0°';
      bRoll.el.value = '0';
      bRoll.valEl.textContent = '0°';
      bYaw.el.value = '0';
      bYaw.valEl.textContent = '0°';
      this.cb.onBalanceChange();
    });

    container.querySelector('#btn-reset-odom')!.addEventListener('click', () => {
      this.cb.onResetOdometry();
    });

    // Toggles
    container.querySelector('#chk-joystick')!.addEventListener('change', (e) => {
      this.cb.onToggleVirtualJoysticks((e.target as HTMLInputElement).checked);
    });
    container.querySelector('#chk-support')!.addEventListener('change', (e) => {
      this.cb.onToggleSupportPolygon((e.target as HTMLInputElement).checked);
    });
    container.querySelector('#chk-trails')!.addEventListener('change', (e) => {
      this.cb.onToggleTrails((e.target as HTMLInputElement).checked);
    });
    container.querySelector('#chk-axes')!.addEventListener('change', (e) => {
      this.cb.onToggleJointAxes((e.target as HTMLInputElement).checked);
    });
  }

  private buildCalibrationTab(container: HTMLElement): void {
    const header = document.createElement('section');
    header.className = 'card';
    header.innerHTML = `
      <h3>Calibración de 18 Servos</h3>
      <label class="toggle-row">
        <input id="chk-manual-override" type="checkbox" />
        <span>Control manual directo (sobrescribe cinemática)</span>
      </label>
      <div class="btn-row">
        <button id="btn-cal-zero" class="secondary">Ir a 0°</button>
        <button id="btn-cal-reset-off" class="secondary">Reset Offsets</button>
      </div>
    `;
    container.appendChild(header);

    const chkManual = header.querySelector('#chk-manual-override') as HTMLInputElement;
    chkManual.addEventListener('change', () => {
      this.engine.manualOverride = chkManual.checked;
      if (chkManual.checked) {
        const st = this.engine.getState();
        for (let i = 0; i < 6; i++) {
          this.engine.manualAngles[i] = { ...st.legs[i].commandedAngles };
          this.manualSliders[i].coxa.value = String(st.legs[i].commandedAngles.coxa.toFixed(1));
          this.manualSliders[i].femur.value = String(st.legs[i].commandedAngles.femur.toFixed(1));
          this.manualSliders[i].tibia.value = String(st.legs[i].commandedAngles.tibia.toFixed(1));
        }
      }
    });

    header.querySelector('#btn-cal-zero')!.addEventListener('click', () => {
      if (this.engine.manualOverride) {
        for (let i = 0; i < 6; i++) {
          this.engine.manualAngles[i] = { coxa: 0, femur: 0, tibia: 0 };
          this.manualSliders[i].coxa.value = '0';
          this.manualSliders[i].femur.value = '0';
          this.manualSliders[i].tibia.value = '0';
        }
      } else {
        this.cb.onPoseCommand('calibration_zero');
      }
    });

    header.querySelector('#btn-cal-reset-off')!.addEventListener('click', () => {
      this.engine.resetCalibrationOffsets();
      for (let i = 0; i < 6; i++) {
        this.offsetSliders[i].coxa.value = '0';
        this.offsetSliders[i].femur.value = '0';
        this.offsetSliders[i].tibia.value = '0';
      }
    });

    for (let i = 0; i < 6; i++) {
      const cfg = LEG_CONFIGS[i];
      const card = document.createElement('section');
      card.className = 'card leg-cal-card';
      card.innerHTML = `
        <div class="leg-cal-title">
          <strong>${cfg.label}</strong>
          <span class="leg-side">${cfg.isLeft ? 'Izq' : 'Der'}</span>
        </div>
        <div class="joint-cal-grid">
          <div class="jc-head">Art.</div><div class="jc-head">Ángulo / Servo</div><div class="jc-head">Manual</div><div class="jc-head">Offset</div>
          <div>Coxa</div><div class="jc-val" id="jv-${i}-c">0.0°</div>
          <input type="range" min="${cfg.limits.coxa[0]}" max="${cfg.limits.coxa[1]}" step="0.5" value="0" id="jm-${i}-c"/>
          <input type="range" min="-15" max="15" step="0.5" value="0" id="jo-${i}-c"/>
          <div>Fémur</div><div class="jc-val" id="jv-${i}-f">0.0°</div>
          <input type="range" min="${cfg.limits.femur[0]}" max="${cfg.limits.femur[1]}" step="0.5" value="-35" id="jm-${i}-f"/>
          <input type="range" min="-15" max="15" step="0.5" value="0" id="jo-${i}-f"/>
          <div>Tibia</div><div class="jc-val" id="jv-${i}-t">0.0°</div>
          <input type="range" min="${cfg.limits.tibia[0]}" max="${cfg.limits.tibia[1]}" step="0.5" value="35" id="jm-${i}-t"/>
          <input type="range" min="-15" max="15" step="0.5" value="0" id="jo-${i}-t"/>
        </div>
      `;
      container.appendChild(card);

      this.servoValueEls.push({
        coxa: card.querySelector(`#jv-${i}-c`)!,
        femur: card.querySelector(`#jv-${i}-f`)!,
        tibia: card.querySelector(`#jv-${i}-t`)!,
      });

      const mc = card.querySelector(`#jm-${i}-c`) as HTMLInputElement;
      const mf = card.querySelector(`#jm-${i}-f`) as HTMLInputElement;
      const mt = card.querySelector(`#jm-${i}-t`) as HTMLInputElement;
      this.manualSliders.push({ coxa: mc, femur: mf, tibia: mt });

      mc.addEventListener('input', () => {
        this.engine.manualAngles[i].coxa = Number(mc.value);
      });
      mf.addEventListener('input', () => {
        this.engine.manualAngles[i].femur = Number(mf.value);
      });
      mt.addEventListener('input', () => {
        this.engine.manualAngles[i].tibia = Number(mt.value);
      });

      const oc = card.querySelector(`#jo-${i}-c`) as HTMLInputElement;
      const of = card.querySelector(`#jo-${i}-f`) as HTMLInputElement;
      const ot = card.querySelector(`#jo-${i}-t`) as HTMLInputElement;
      this.offsetSliders.push({ coxa: oc, femur: of, tibia: ot });

      oc.addEventListener('input', () => {
        this.engine.calibrationOffsets[i].coxa = Number(oc.value);
      });
      of.addEventListener('input', () => {
        this.engine.calibrationOffsets[i].femur = Number(of.value);
      });
      ot.addEventListener('input', () => {
        this.engine.calibrationOffsets[i].tibia = Number(ot.value);
      });
    }
  }

  private buildTelemetryTab(container: HTMLElement): void {
    const defaultHost = window.location.hostname || 'localhost';
    const defaultWs = `ws://${defaultHost}:9090`;
    const defaultMjpeg = RosbridgeClient.buildMjpegUrl(defaultWs);

    container.innerHTML = `
      <section class="card">
        <h3>Conexión ROS 2 (rosbridge)</h3>
        <div class="input-group">
          <label>WebSocket URL</label>
          <input id="ros-url" type="text" value="${defaultWs}" placeholder="ws://192.168.1.50:9090" />
        </div>
        <div class="btn-row">
          <button id="btn-ros-connect">Conectar</button>
          <span id="ros-status" class="ros-badge disconnected">Desconectado</span>
        </div>
      </section>

      <section class="card">
        <h3>Estado del Robot</h3>
        <div class="telemetry-grid">
          <div class="tel-item"><span>Batería</span><strong id="tel-battery">-- V</strong></div>
          <div class="tel-item"><span>IMU (R/P/Y)</span><strong id="tel-imu">-- / -- / --</strong></div>
        </div>
        <div class="btn-row">
          <button id="btn-servo-power" class="secondary">Servos: ON</button>
        </div>
      </section>

      <section class="card">
        <h3>Cámara MJPEG (opcional)</h3>
        <div class="input-group">
          <input id="mjpeg-url" type="text" value="${defaultMjpeg}" />
        </div>
        <div class="btn-row">
          <button id="btn-mjpeg-load" class="secondary">Mostrar Stream</button>
          <button id="btn-mjpeg-hide" class="secondary">Ocultar</button>
        </div>
        <div class="mjpeg-box hidden" id="mjpeg-box">
          <img id="mjpeg-img" alt="Stream cámara ROS 2" />
        </div>
      </section>

      <section class="card">
        <h3>Topics / Servicios</h3>
        <ul class="topic-list">
          <li><code>/joint_states</code> (sub)</li>
          <li><code>/antdroid/battery</code> (sub)</li>
          <li><code>/imu/data</code> (sub)</li>
          <li><code>/cmd_vel</code> · <code>/antdroid/gait</code> (pub)</li>
          <li><code>/antdroid/balance</code> · <code>/antdroid/pose_cmd</code> (pub)</li>
          <li><code>/antdroid/set_servo_power</code> (srv)</li>
          <li><code>/antdroid/calibration_control</code> (srv)</li>
        </ul>
      </section>
    `;

    this.rosUrlInput = container.querySelector('#ros-url')!;
    this.rosStatusEl = container.querySelector('#ros-status')!;
    this.rosConnectBtn = container.querySelector('#btn-ros-connect')!;
    this.batteryEl = container.querySelector('#tel-battery')!;
    this.imuEl = container.querySelector('#tel-imu')!;
    this.mjpegInput = container.querySelector('#mjpeg-url')!;
    this.mjpegImg = container.querySelector('#mjpeg-img')!;
    const mjpegBox = container.querySelector('#mjpeg-box')!;

    let connected = false;
    this.rosConnectBtn.addEventListener('click', () => {
      if (connected) {
        this.cb.onRosDisconnect();
        connected = false;
      } else {
        const url = this.rosUrlInput.value.trim();
        this.mjpegInput.value = RosbridgeClient.buildMjpegUrl(url);
        this.cb.onRosConnect(url);
        connected = true;
      }
    });

    const pwrBtn = container.querySelector('#btn-servo-power') as HTMLButtonElement;
    pwrBtn.addEventListener('click', () => {
      this.servoPowerEnabled = !this.servoPowerEnabled;
      pwrBtn.textContent = `Servos: ${this.servoPowerEnabled ? 'ON' : 'OFF'}`;
      this.cb.onServoPowerToggle(this.servoPowerEnabled);
    });

    container.querySelector('#btn-mjpeg-load')!.addEventListener('click', () => {
      this.mjpegImg.src = this.mjpegInput.value.trim();
      mjpegBox.classList.remove('hidden');
    });
    container.querySelector('#btn-mjpeg-hide')!.addEventListener('click', () => {
      this.mjpegImg.src = '';
      mjpegBox.classList.add('hidden');
    });
  }

  private readCustomSeq(container: HTMLElement): number[] {
    const arr: number[] = [];
    container.querySelectorAll('[data-seq-idx]').forEach((el) => {
      arr.push(Number((el as HTMLInputElement).value));
    });
    return arr.length === 6 ? arr : [0, 1, 1, 0, 0, 1];
  }

  public syncHeightDisplay(footHeightMm: number): void {
    const absH = Math.round(Math.abs(footHeightMm));
    if (this.heightSlider) this.heightSlider.value = String(absH);
    if (this.heightValEl) this.heightValEl.textContent = `${absH} mm`;
  }

  public syncGaitButtons(gait: GaitType): void {
    this.panel.querySelectorAll('[data-gait]').forEach((b) => {
      b.classList.toggle('active', b.getAttribute('data-gait') === gait);
    });
    this.customSeqRow?.classList.toggle('hidden', gait !== 'custom');
  }

  public setMeshLoadStatus(loaded: number, total: number, errorCount = 0): void {
    if (loaded < total) {
      this.meshStatusEl.textContent = `STL ${loaded}/${total}`;
      this.meshStatusEl.classList.remove('hidden', 'error');
    } else if (errorCount > 0) {
      this.meshStatusEl.textContent = `STL: ${errorCount} error`;
      this.meshStatusEl.classList.add('error');
    } else {
      this.meshStatusEl.textContent = `10/10 STL ✓`;
      window.setTimeout(() => this.meshStatusEl.classList.add('fade'), 2500);
    }
  }

  public setRosStatus(status: RosConnectionStatus, message?: string): void {
    this.rosStatusEl.className = `ros-badge ${status}`;
    this.rosStatusEl.textContent =
      status === 'connected'
        ? 'Conectado'
        : status === 'connecting'
          ? 'Conectando...'
          : status === 'error'
            ? 'Error'
            : 'Desconectado';
    if (message) this.rosStatusEl.title = message;
    this.rosConnectBtn.textContent = status === 'connected' ? 'Desconectar' : 'Conectar';
  }

  public updateRosTelemetry(t: RosTelemetry): void {
    if (t.batteryVoltage !== null) {
      this.batteryEl.textContent = `${t.batteryVoltage.toFixed(2)} V`;
    }
    if (t.imuRollDeg !== null && t.imuPitchDeg !== null && t.imuYawDeg !== null) {
      this.imuEl.textContent = `${t.imuRollDeg.toFixed(0)}° / ${t.imuPitchDeg.toFixed(0)}° / ${t.imuYawDeg.toFixed(0)}°`;
    }
  }

  public updateFrame(state: SimulationState, fps: number): void {
    this.fpsValue.textContent = `${fps} FPS`;

    const margin = state.stabilityMarginMm;
    if (margin > 25) {
      this.stabilityValue.textContent = `Estable (+${Math.round(margin)}mm)`;
      this.stabilityValue.style.color = '#4ade80';
    } else if (margin > 0) {
      this.stabilityValue.textContent = `Margen bajo (${Math.round(margin)}mm)`;
      this.stabilityValue.style.color = '#fbbf24';
    } else {
      this.stabilityValue.textContent = `Inestable (${Math.round(margin)}mm)`;
      this.stabilityValue.style.color = '#f87171';
    }

    this.ikWarnEl.classList.toggle('hidden', !state.anyIKWarning);

    // Update 18 servo live readouts only when calibration tab is visible
    const calTabActive = this.panel
      .querySelector('#tab-calibration')
      ?.classList.contains('active');
    if (calTabActive) {
      for (let i = 0; i < 6; i++) {
        const leg = state.legs[i];
        const srv = jointAnglesToServoDeg(i, leg.angles);
        const els = this.servoValueEls[i];
        els.coxa.textContent = `${leg.angles.coxa.toFixed(1)}° (${srv.coxa.toFixed(0)}°)`;
        els.femur.textContent = `${leg.angles.femur.toFixed(1)}° (${srv.femur.toFixed(0)}°)`;
        els.tibia.textContent = `${leg.angles.tibia.toFixed(1)}° (${srv.tibia.toFixed(0)}°)`;
      }
    }
  }

  public getMode(): SimMode {
    return this.activeMode;
  }
}
