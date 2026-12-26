/**
 * Three.js SceneManager: WebGL renderer (with fallback), studio lighting,
 * OrbitControls, smooth camera presets, resize observer, and FPS readout.
 */

import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { toThreeVec3, type Vec3 } from '../kinematics/constants';

export type CameraPreset = 'isometric' | 'profile' | 'top' | 'follow';

export class SceneManager {
  public readonly scene = new THREE.Scene();
  public readonly camera: THREE.PerspectiveCamera;
  public readonly renderer: THREE.WebGLRenderer | null = null;
  public readonly controls: OrbitControls | null = null;

  private container: HTMLElement;
  private resizeObserver: ResizeObserver;
  private preset: CameraPreset = 'isometric';
  private followOffset = new THREE.Vector3(-480, 260, 340);
  private targetPos = new THREE.Vector3(0, 60, 0);
  private desiredCamPos = new THREE.Vector3(480, 220, 460);
  private isTransitioning = false;

  private fpsFrames = 0;
  private fpsAccum = 0;
  public currentFps = 60;

  constructor(container: HTMLElement) {
    this.container = container;
    this.scene.background = new THREE.Color(0x0b0f17);
    this.scene.fog = new THREE.Fog(0x0b0f17, 900, 2600);

    const width = Math.max(1, container.clientWidth);
    const height = Math.max(1, container.clientHeight);
    this.camera = new THREE.PerspectiveCamera(42, width / height, 5, 6000);
    this.camera.position.copy(this.desiredCamPos);

    try {
      const renderer = new THREE.WebGLRenderer({
        antialias: true,
        powerPreference: 'high-performance',
      });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      renderer.setSize(width, height);
      renderer.shadowMap.enabled = true;
      renderer.shadowMap.type = THREE.PCFSoftShadowMap;
      renderer.toneMapping = THREE.ACESFilmicToneMapping;
      renderer.toneMappingExposure = 1.15;
      container.appendChild(renderer.domElement);
      this.renderer = renderer;

      const controls = new OrbitControls(this.camera, renderer.domElement);
      controls.enableDamping = true;
      controls.dampingFactor = 0.08;
      controls.minDistance = 120;
      controls.maxDistance = 1500;
      controls.maxPolarAngle = Math.PI / 2 - 0.02;
      controls.target.copy(this.targetPos);
      controls.addEventListener('start', () => {
        this.isTransitioning = false;
      });
      controls.update();
      this.controls = controls;
    } catch (err) {
      // Graceful fallback for environments without WebGL
      const msg = document.createElement('div');
      msg.className = 'webgl-fallback';
      msg.innerHTML =
        '<strong>WebGL no disponible</strong><br/>El motor cinemático y la telemetría siguen activos, pero el visor 3D requiere aceleración gráfica.';
      container.appendChild(msg);
      console.warn('WebGL init failed:', err);
    }

    this.setupLighting();

    this.resizeObserver = new ResizeObserver(() => this.handleResize());
    this.resizeObserver.observe(container);
  }

  private setupLighting(): void {
    // Soft ambient / sky-ground hemisphere
    const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.9);
    hemi.position.set(0, 600, 0);
    this.scene.add(hemi);

    // Key studio light (front-right-top)
    const key = new THREE.DirectionalLight(0xfff7ed, 2.0);
    key.position.set(360, 520, 320);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.camera.near = 100;
    key.shadow.camera.far = 1600;
    const d = 420;
    key.shadow.camera.left = -d;
    key.shadow.camera.right = d;
    key.shadow.camera.top = d;
    key.shadow.camera.bottom = -d;
    key.shadow.bias = -0.0005;
    this.scene.add(key);

    // Cool fill light (left side)
    const fill = new THREE.DirectionalLight(0x93c5fd, 0.9);
    fill.position.set(-380, 260, -240);
    this.scene.add(fill);

    // Crisp rim light (back-top)
    const rim = new THREE.DirectionalLight(0xe0f2fe, 0.75);
    rim.position.set(-220, 300, 360);
    this.scene.add(rim);
  }

  public setCameraPreset(preset: CameraPreset, bodyPosRobotics: Vec3): void {
    this.preset = preset;
    const b = toThreeVec3(bodyPosRobotics);
    const bodyTarget = new THREE.Vector3(b.x, Math.max(40, b.y * 0.55), b.z);
    this.targetPos.copy(bodyTarget);

    switch (preset) {
      case 'isometric':
        this.desiredCamPos.set(b.x + 480, b.y + 210, b.z + 460);
        break;
      case 'profile':
        this.desiredCamPos.set(b.x, b.y + 55, b.z + 620);
        break;
      case 'top':
        this.desiredCamPos.set(b.x + 1, b.y + 680, b.z + 10);
        break;
      case 'follow':
        this.followOffset.set(-480, 260, 340);
        this.desiredCamPos.copy(bodyTarget).add(this.followOffset);
        break;
    }
    this.isTransitioning = true;
  }

  public getCameraPreset(): CameraPreset {
    return this.preset;
  }

  public handleResize(): void {
    const width = Math.max(1, this.container.clientWidth);
    const height = Math.max(1, this.container.clientHeight);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer?.setSize(width, height);
  }

  public render(dtSec: number, bodyPosRobotics: Vec3): void {
    this.fpsFrames++;
    this.fpsAccum += dtSec;
    if (this.fpsAccum >= 0.4) {
      this.currentFps = Math.round(this.fpsFrames / this.fpsAccum);
      this.fpsFrames = 0;
      this.fpsAccum = 0;
    }

    if (this.controls) {
      const b = toThreeVec3(bodyPosRobotics);
      if (this.preset === 'follow' && !this.isTransitioning) {
        const nextTarget = new THREE.Vector3(b.x, Math.max(40, b.y * 0.55), b.z);
        const delta = nextTarget.clone().sub(this.controls.target);
        this.controls.target.addScaledVector(delta, 0.08);
        this.camera.position.addScaledVector(delta, 0.08);
      } else if (this.isTransitioning) {
        const k = Math.min(1, dtSec * 6.5);
        this.controls.target.lerp(this.targetPos, k);
        this.camera.position.lerp(this.desiredCamPos, k);
        if (
          this.camera.position.distanceTo(this.desiredCamPos) < 2 &&
          this.controls.target.distanceTo(this.targetPos) < 2
        ) {
          this.isTransitioning = false;
        }
      }
      this.controls.update();
    }

    this.renderer?.render(this.scene, this.camera);
  }

  public dispose(): void {
    this.resizeObserver.disconnect();
    this.controls?.dispose();
    this.renderer?.dispose();
  }
}
