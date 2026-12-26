/**
 * Hierarchical 3D AntDroid Hexapod Assembly in Three.js.
 *
 * Loads all 10 Binary STLs from `/meshes/*.stl` and mounts them inside a
 * robotics-aligned root group (`rotation.x = -Math.PI / 2`), so every child
 * pivot operates in canonical robotics coordinates:
 *   +X = Forward, +Y = Left, +Z = Up, units = mm.
 *
 * Hierarchy:
 *   rootGroup (world Y-up wrapper)
 *     └── bodyGroup (robotics Z-up, body pos & Euler ZYX yaw/pitch/roll)
 *           ├── bodyVisual (base_inferior, base_superior_rpi2, separador_cuerpo,
 *           │               soporte_camara, RPi 4 PCB, Pi Camera v2 PCB, standoffs)
 *           └── legMount[0..5] (at verified COXA_MOUNTS: (±77.82, ±54.49), (0, ±78.0))
 *                 └── coxaPivot (rotates around local +Z = vertical yaw axis)
 *                       ├── coxa.stl + horizontal MG996R servo + horn
 *                       └── femurPivot (at +54 mm along +X, rotates around local +Y)
 *                             ├── femur.stl + femur_simetria.stl + separador_pata.stl
 *                             │   + vertical MG996R femur servo + tapa_servo.stl
 *                             └── tibiaPivot (at +70 mm along +X, rotates around local +Y)
 *                                   ├── tibia.stl + MG996R tibia servo + horn + tapa_servo.stl
 *                                   └── footTip (at +155 mm along +X)
 *
 * View modes:
 *   - 'realistic': Full PBR STLs matching official AntDroid CAD renders
 *   - 'hybrid':    Translucent ghosted STLs + internal skeleton, axes & target spheres
 *   - 'schematic': Pure kinematic bones, XYZ joint axes, IK target spheres & contact rings
 */

import * as THREE from 'three';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import {
  COXA_LENGTH,
  FEMUR_LENGTH,
  LEG_CONFIGS,
  PLATE_SPAN_Z,
  TIBIA_LENGTH,
  degToRad,
} from '../kinematics/constants';
import { jointAnglesToGeometric } from '../kinematics/ik';
import type { SimulationState } from '../kinematics/gaitEngine';

export type ViewMode = 'realistic' | 'hybrid' | 'schematic';

interface LegAssembly {
  mount: THREE.Group;
  coxaPivot: THREE.Group;
  femurPivot: THREE.Group;
  tibiaPivot: THREE.Group;
  footTip: THREE.Object3D;
  stlGroupList: THREE.Object3D[];
  schematicGroup: THREE.Group;
  footMarker: THREE.Mesh;
  targetMarker: THREE.Mesh;
}

const MESH_BASE_URL = '/meshes/';

// Shared STL geometries cache (loaded once, cloned/instanced across legs)
type MeshKey =
  | 'base_inferior'
  | 'base_superior_rpi2'
  | 'separador_cuerpo'
  | 'soporte_camara'
  | 'coxa'
  | 'femur'
  | 'femur_simetria'
  | 'separador_pata'
  | 'tibia'
  | 'tapa_servo';

const MESH_FILES: Record<MeshKey, string> = {
  base_inferior: 'base_inferior.stl',
  base_superior_rpi2: 'base_superior_rpi2.stl',
  separador_cuerpo: 'separador_cuerpo.stl',
  soporte_camara: 'soporte_camara.stl',
  coxa: 'coxa.stl',
  femur: 'femur.stl',
  femur_simetria: 'femur_simetria.stl',
  separador_pata: 'separador_pata.stl',
  tibia: 'tibia.stl',
  tapa_servo: 'tapa_servo.stl',
};

export class AntDroidModel {
  /** Add this object to the Three.js scene (Y-up world frame, mm). */
  public readonly worldGroup = new THREE.Group();

  /** Robotics Z-up body group inside `worldGroup`. */
  public readonly bodyGroup = new THREE.Group();

  public readonly legs: LegAssembly[] = [];

  private readonly bodyVisual = new THREE.Group();
  private readonly stlMeshes: THREE.Mesh[] = [];
  private readonly schematicObjects: THREE.Object3D[] = [];
  private readonly jointAxesObjects: THREE.Object3D[] = [];
  private readonly targetMarkersGroup = new THREE.Group();

  private viewMode: ViewMode = 'realistic';
  private showJointAxes = false;

  // PBR Materials matching official AntDroid CAD renders
  private readonly matAluminum = new THREE.MeshStandardMaterial({
    color: 0xb7bdc4,
    metalness: 0.48,
    roughness: 0.42,
  });

  private readonly matTibiaGrey = new THREE.MeshStandardMaterial({
    color: 0xc5cbd2,
    metalness: 0.25,
    roughness: 0.36,
  });

  private readonly matRedAccent = new THREE.MeshStandardMaterial({
    color: 0xd92626,
    metalness: 0.16,
    roughness: 0.32,
  });

  private readonly matSpacerMetal = new THREE.MeshStandardMaterial({
    color: 0x9aa2ab,
    metalness: 0.82,
    roughness: 0.28,
  });

  private readonly matServoBody = new THREE.MeshStandardMaterial({
    color: 0x1e2126,
    metalness: 0.12,
    roughness: 0.55,
  });

  private readonly matServoAccent = new THREE.MeshStandardMaterial({
    color: 0x2c4b75,
    metalness: 0.2,
    roughness: 0.45,
  });

  private readonly matServoHorn = new THREE.MeshStandardMaterial({
    color: 0x2b2f36,
    metalness: 0.35,
    roughness: 0.4,
  });

  private readonly matServoHornRed = new THREE.MeshStandardMaterial({
    color: 0xc82323,
    metalness: 0.3,
    roughness: 0.35,
  });

  private readonly matPcbGreen = new THREE.MeshStandardMaterial({
    color: 0x1a6b38,
    metalness: 0.15,
    roughness: 0.5,
  });

  private readonly matLensBlack = new THREE.MeshStandardMaterial({
    color: 0x111317,
    metalness: 0.5,
    roughness: 0.2,
  });

  private readonly matBrass = new THREE.MeshStandardMaterial({
    color: 0xc4a44b,
    metalness: 0.85,
    roughness: 0.28,
  });

  private readonly matBone = new THREE.MeshStandardMaterial({
    color: 0x38bdf8,
    emissive: 0x0ea5e9,
    emissiveIntensity: 0.35,
    metalness: 0.2,
    roughness: 0.35,
  });

  private readonly matJointSphere = new THREE.MeshStandardMaterial({
    color: 0xf97316,
    emissive: 0xea580c,
    emissiveIntensity: 0.4,
    roughness: 0.3,
  });

  private readonly matStanceFoot = new THREE.MeshStandardMaterial({
    color: 0x22c55e,
    emissive: 0x16a34a,
    emissiveIntensity: 0.5,
    roughness: 0.3,
  });

  private readonly matTargetMarker = new THREE.MeshBasicMaterial({
    color: 0xfacc15,
    wireframe: true,
    transparent: true,
    opacity: 0.85,
  });

  public onLoadProgress?: (loaded: number, total: number) => void;
  public onLoadError?: (meshName: string, err: unknown) => void;

  constructor() {
    // Rotate robotics Z-up -> Three.js Y-up: (x, y, z) -> (x, z, -y)
    this.worldGroup.rotation.x = -Math.PI / 2;
    this.worldGroup.name = 'AntDroidWorldRoot';

    this.bodyGroup.name = 'AntDroidBody';
    this.bodyGroup.rotation.order = 'ZYX'; // yaw (Z) -> pitch (Y) -> roll (X)
    this.worldGroup.add(this.bodyGroup);

    this.bodyVisual.name = 'BodyVisual';
    this.bodyGroup.add(this.bodyVisual);

    this.targetMarkersGroup.name = 'IKTargetMarkers';
    this.worldGroup.add(this.targetMarkersGroup);

    // Build internal PCBs & chassis placeholder + kinematic hierarchy immediately
    this.buildInternalElectronics();
    this.buildBodySchematic();
    this.buildLegsHierarchy();
    this.applyViewMode(this.viewMode);
  }

  /** Build procedural RPi 4 PCB, Pi Camera v2 PCB, and AntDroid shield inside the body. */
  private buildInternalElectronics(): void {
    const elec = new THREE.Group();
    elec.name = 'InternalElectronics';

    // Raspberry Pi 4 PCB (85 x 56 x 1.6 mm), mounted on upper plate (±29, ±24.5 mm holes)
    const rpiBoard = new THREE.Mesh(
      new THREE.BoxGeometry(85, 56, 1.8),
      this.matPcbGreen,
    );
    rpiBoard.position.set(0, 0, PLATE_SPAN_Z / 2 - 11.5);
    rpiBoard.castShadow = true;
    rpiBoard.receiveShadow = true;
    elec.add(rpiBoard);

    // RPi 4 SoC + metal shield
    const soc = new THREE.Mesh(
      new THREE.BoxGeometry(15, 15, 2.6),
      this.matSpacerMetal,
    );
    soc.position.set(-4, 2, PLATE_SPAN_Z / 2 - 13.5);
    elec.add(soc);

    // USB/Ethernet port housings (hanging downward between plates)
    const portMat = this.matSpacerMetal;
    for (const [py, w] of [[-17, 16], [2, 13], [19, 13]] as Array<[number, number]>) {
      const port = new THREE.Mesh(new THREE.BoxGeometry(18, w, 14), portMat);
      port.position.set(-34, py, PLATE_SPAN_Z / 2 - 19.5);
      elec.add(port);
    }

    // AntDroid controller / Arduino Mega shield above bottom plate
    const ctrlBoard = new THREE.Mesh(
      new THREE.BoxGeometry(102, 54, 1.8),
      this.matServoAccent,
    );
    ctrlBoard.position.set(-2, 0, -PLATE_SPAN_Z / 2 + 8);
    elec.add(ctrlBoard);

    // Brass standoffs between PCBs & plates
    const standoffGeo = new THREE.CylinderGeometry(2.2, 2.2, 10, 12);
    standoffGeo.rotateX(Math.PI / 2);
    for (const sx of [-29, 29]) {
      for (const sy of [-24.5, 24.5]) {
        const s = new THREE.Mesh(standoffGeo, this.matBrass);
        s.position.set(sx, sy, PLATE_SPAN_Z / 2 - 5);
        elec.add(s);
      }
    }

    // Pi Camera v2 PCB (25 x 24 x 1.5 mm) mounted on front red camera bracket
    const camGroup = new THREE.Group();
    camGroup.position.set(89.5, 0, PLATE_SPAN_Z / 2 + 23.5);

    const camPcb = new THREE.Mesh(
      new THREE.BoxGeometry(1.8, 25, 24),
      this.matPcbGreen,
    );
    camPcb.castShadow = true;
    camGroup.add(camPcb);

    const camHousing = new THREE.Mesh(
      new THREE.BoxGeometry(6.5, 9, 9),
      this.matLensBlack,
    );
    camHousing.position.set(3.5, 0, 0);
    camGroup.add(camHousing);

    const camLens = new THREE.Mesh(
      new THREE.CylinderGeometry(3.4, 3.8, 4.2, 20),
      this.matLensBlack,
    );
    camLens.rotation.z = Math.PI / 2;
    camLens.position.set(7.5, 0, 0);
    camGroup.add(camLens);

    // Glass optical glint
    const glint = new THREE.Mesh(
      new THREE.CylinderGeometry(1.8, 1.8, 0.5, 16),
      new THREE.MeshStandardMaterial({
        color: 0x0ea5e9,
        emissive: 0x0284c7,
        emissiveIntensity: 0.6,
        metalness: 0.9,
        roughness: 0.1,
      }),
    );
    glint.rotation.z = Math.PI / 2;
    glint.position.set(9.7, 0, 0);
    camGroup.add(glint);

    elec.add(camGroup);

    // Register meshes so hybrid/schematic view modes can adjust opacity
    elec.traverse((obj) => {
      if (obj instanceof THREE.Mesh) {
        this.stlMeshes.push(obj);
      }
    });

    this.bodyVisual.add(elec);
  }

  /** Build schematic hexagon body frame + body XYZ axes. */
  private buildBodySchematic(): void {
    const group = new THREE.Group();
    group.name = 'BodySchematic';

    const pts = [
      LEG_CONFIGS[0].mount,
      LEG_CONFIGS[2].mount,
      LEG_CONFIGS[4].mount,
      LEG_CONFIGS[5].mount,
      LEG_CONFIGS[3].mount,
      LEG_CONFIGS[1].mount,
      LEG_CONFIGS[0].mount,
    ].map((p) => new THREE.Vector3(p.x, p.y, 0));

    const lineGeo = new THREE.BufferGeometry().setFromPoints(pts);
    const lineMat = new THREE.LineBasicMaterial({ color: 0x38bdf8, linewidth: 2 });
    const hexOutline = new THREE.Line(lineGeo, lineMat);
    group.add(hexOutline);

    // Crosshair struts to body center
    for (const cfg of LEG_CONFIGS) {
      const sGeo = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, 0, 0),
        new THREE.Vector3(cfg.mount.x, cfg.mount.y, 0),
      ]);
      group.add(new THREE.Line(sGeo, new THREE.LineBasicMaterial({ color: 0x0284c7 })));
    }

    // Center CoM marker sphere
    const comSphere = new THREE.Mesh(
      new THREE.SphereGeometry(7, 16, 16),
      new THREE.MeshStandardMaterial({
        color: 0xf43f5e,
        emissive: 0xe11d48,
        emissiveIntensity: 0.5,
      }),
    );
    group.add(comSphere);

    // Forward indicator arrow (+X)
    const arrow = new THREE.ArrowHelper(
      new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(0, 0, 8),
      95,
      0x22c55e,
      16,
      10,
    );
    group.add(arrow);

    this.bodyGroup.add(group);
    this.schematicObjects.push(group);

    // Body XYZ axes helper (separately toggled)
    const bodyAxes = new THREE.AxesHelper(60);
    bodyAxes.position.set(0, 0, 12);
    this.bodyGroup.add(bodyAxes);
    this.jointAxesObjects.push(bodyAxes);
  }

  /** Build a crisp procedural MG996R servo mesh (40.7 x 19.7 x 42.9 mm, horn at origin). */
  private createProceduralServo(withHorn = true, hornColor: 'dark' | 'red' = 'dark'): THREE.Group {
    const g = new THREE.Group();
    g.name = 'MG996R';

    // Main body centered offset from shaft by -10.2 mm along X
    const body = new THREE.Mesh(new THREE.BoxGeometry(40.7, 19.7, 36.5), this.matServoBody);
    body.position.set(-10.2, 0, -21.0);
    body.castShadow = true;
    body.receiveShadow = true;
    g.add(body);

    // Mounting tabs (ear-to-ear = 54.5 mm)
    const tabs = new THREE.Mesh(new THREE.BoxGeometry(54.5, 19.7, 2.5), this.matServoBody);
    tabs.position.set(-10.2, 0, -10.5);
    g.add(tabs);

    // Bottom cover subtle blue-grey cap (like official MG996R render)
    const cap = new THREE.Mesh(new THREE.BoxGeometry(40.2, 19.2, 3.0), this.matServoAccent);
    cap.position.set(-10.2, 0, -40.5);
    g.add(cap);

    // Output gearbox boss centered on shaft (0, 0, 0)
    const boss = new THREE.Mesh(new THREE.CylinderGeometry(8.5, 9.5, 6.0, 20), this.matServoBody);
    boss.rotation.x = Math.PI / 2;
    boss.position.set(0, 0, -2.5);
    g.add(boss);

    if (withHorn) {
      const horn = new THREE.Mesh(
        new THREE.CylinderGeometry(10.0, 10.0, 3.2, 24),
        hornColor === 'red' ? this.matServoHornRed : this.matServoHorn,
      );
      horn.rotation.x = Math.PI / 2;
      horn.position.set(0, 0, 1.5);
      g.add(horn);

      const screw = new THREE.Mesh(
        new THREE.CylinderGeometry(2.6, 2.6, 4.2, 12),
        this.matSpacerMetal,
      );
      screw.rotation.x = Math.PI / 2;
      screw.position.set(0, 0, 1.8);
      g.add(screw);
    }

    return g;
  }

  /** Build the 6-leg kinematic hierarchy + schematic bones + procedural servos. */
  private buildLegsHierarchy(): void {
    const boneGeoUnit = new THREE.CylinderGeometry(3.2, 3.2, 1, 10);
    boneGeoUnit.rotateZ(Math.PI / 2); // align along +X

    const jointGeo = new THREE.SphereGeometry(5.5, 14, 14);
    const footMarkerGeo = new THREE.SphereGeometry(6.0, 14, 14);
    const targetGeo = new THREE.OctahedronGeometry(7.5, 0);

    for (let i = 0; i < 6; i++) {
      const cfg = LEG_CONFIGS[i];
      const mount = new THREE.Group();
      mount.name = `LegMount_${cfg.name}`;
      mount.position.set(cfg.mount.x, cfg.mount.y, cfg.mount.z);
      this.bodyGroup.add(mount);

      const coxaPivot = new THREE.Group();
      coxaPivot.name = `CoxaPivot_${cfg.name}`;
      mount.add(coxaPivot);

      const femurPivot = new THREE.Group();
      femurPivot.name = `FemurPivot_${cfg.name}`;
      femurPivot.position.set(COXA_LENGTH, 0, 0);
      coxaPivot.add(femurPivot);

      const tibiaPivot = new THREE.Group();
      tibiaPivot.name = `TibiaPivot_${cfg.name}`;
      tibiaPivot.position.set(FEMUR_LENGTH, 0, 0);
      femurPivot.add(tibiaPivot);

      const footTip = new THREE.Object3D();
      footTip.name = `FootTip_${cfg.name}`;
      footTip.position.set(TIBIA_LENGTH, 0, 0);
      tibiaPivot.add(footTip);

      // Joint XYZ axes helpers (toggled from UI)
      const coxaAxes = new THREE.AxesHelper(24);
      coxaPivot.add(coxaAxes);
      this.jointAxesObjects.push(coxaAxes);

      const femurAxes = new THREE.AxesHelper(22);
      femurPivot.add(femurAxes);
      this.jointAxesObjects.push(femurAxes);

      const tibiaAxes = new THREE.AxesHelper(22);
      tibiaPivot.add(tibiaAxes);
      this.jointAxesObjects.push(tibiaAxes);

      // Schematic bones & joint spheres
      const schGroup = new THREE.Group();
      schGroup.name = `Schematic_${cfg.name}`;

      const coxaBone = new THREE.Mesh(boneGeoUnit, this.matBone);
      coxaBone.scale.set(COXA_LENGTH, 1, 1);
      coxaBone.position.set(COXA_LENGTH / 2, 0, 0);
      coxaPivot.add(coxaBone);
      this.schematicObjects.push(coxaBone);

      const coxaSphere = new THREE.Mesh(jointGeo, this.matJointSphere);
      coxaPivot.add(coxaSphere);
      this.schematicObjects.push(coxaSphere);

      const femurBone = new THREE.Mesh(boneGeoUnit, this.matBone);
      femurBone.scale.set(FEMUR_LENGTH, 1, 1);
      femurBone.position.set(FEMUR_LENGTH / 2, 0, 0);
      femurPivot.add(femurBone);
      this.schematicObjects.push(femurBone);

      const femurSphere = new THREE.Mesh(jointGeo, this.matJointSphere);
      femurPivot.add(femurSphere);
      this.schematicObjects.push(femurSphere);

      const tibiaBone = new THREE.Mesh(boneGeoUnit, this.matBone);
      tibiaBone.scale.set(TIBIA_LENGTH, 1, 1);
      tibiaBone.position.set(TIBIA_LENGTH / 2, 0, 0);
      tibiaPivot.add(tibiaBone);
      this.schematicObjects.push(tibiaBone);

      const tibiaSphere = new THREE.Mesh(jointGeo, this.matJointSphere);
      tibiaPivot.add(tibiaSphere);
      this.schematicObjects.push(tibiaSphere);

      const footMarker = new THREE.Mesh(footMarkerGeo, this.matStanceFoot.clone());
      footTip.add(footMarker);
      this.schematicObjects.push(footMarker);

      // IK Target sphere in world space (visible in Hybrid / Schematic)
      const targetMarker = new THREE.Mesh(targetGeo, this.matTargetMarker);
      this.targetMarkersGroup.add(targetMarker);

      // Procedural MG996R servos matching official assembly renders:
      const stlGroupList: THREE.Object3D[] = [];

      // 1) Coxa servo (horizontal inside coxa cavity, vertical shaft at coxa pivot)
      const coxaServo = this.createProceduralServo(true, 'dark');
      coxaServo.position.set(0, 0, 22);
      // Orient servo body pointing inward (-X) inside the body plates
      coxaServo.rotation.set(0, 0, Math.PI);
      coxaPivot.add(coxaServo);
      coxaServo.traverse((o) => {
        if (o instanceof THREE.Mesh) this.stlMeshes.push(o);
      });
      stlGroupList.push(coxaServo);

      // 2) Femur servo (fixed inside coxa.stl at outer femur pivot, shaft along horizontal +Y)
      const femurServo = this.createProceduralServo(true, 'red');
      femurServo.rotation.order = 'XYZ';
      femurServo.rotation.set(-Math.PI / 2, 0, 0);
      femurServo.position.set(COXA_LENGTH, 21.0, 0);
      coxaPivot.add(femurServo);
      femurServo.traverse((o) => {
        if (o instanceof THREE.Mesh) this.stlMeshes.push(o);
      });
      stlGroupList.push(femurServo);

      // 3) Tibia servo (fixed inside tibia.stl, tucked downward along +X toward the foot)
      const tibiaServo = this.createProceduralServo(true, 'red');
      tibiaServo.rotation.order = 'XYZ';
      // Rx(-pi/2) * Rz(pi) maps horn +Z -> +Y and servo body -X -> +X (inside tibia.stl)
      tibiaServo.rotation.set(-Math.PI / 2, 0, Math.PI);
      tibiaServo.position.set(0, 20.5, 0);
      tibiaPivot.add(tibiaServo);
      tibiaServo.traverse((o) => {
        if (o instanceof THREE.Mesh) this.stlMeshes.push(o);
      });
      stlGroupList.push(tibiaServo);

      this.legs.push({
        mount,
        coxaPivot,
        femurPivot,
        tibiaPivot,
        footTip,
        stlGroupList,
        schematicGroup: schGroup,
        footMarker,
        targetMarker,
      });
    }
  }

  /** Asynchronously load all 10 Binary STLs from `/meshes/` and attach with exact pivots. */
  public async loadSTLs(): Promise<void> {
    const loader = new STLLoader();
    const keys = Object.keys(MESH_FILES) as MeshKey[];
    const geometries = new Map<MeshKey, THREE.BufferGeometry>();
    let loaded = 0;

    await Promise.all(
      keys.map(async (key) => {
        const url = MESH_BASE_URL + MESH_FILES[key];
        try {
          const geo = await loader.loadAsync(url);
          geo.computeVertexNormals();
          geometries.set(key, geo);
        } catch (err) {
          this.onLoadError?.(MESH_FILES[key], err);
        } finally {
          loaded++;
          this.onLoadProgress?.(loaded, keys.length);
        }
      }),
    );

    const addShadowMesh = (
      parent: THREE.Object3D,
      geo: THREE.BufferGeometry,
      mat: THREE.Material,
    ): THREE.Mesh => {
      const m = new THREE.Mesh(geo, mat);
      m.castShadow = true;
      m.receiveShadow = true;
      parent.add(m);
      this.stlMeshes.push(m);
      return m;
    };

    // --- BODY PLATES ---
    const baseInfGeo = geometries.get('base_inferior');
    if (baseInfGeo) {
      const m = addShadowMesh(this.bodyVisual, baseInfGeo, this.matAluminum);
      // Place plate top inner face at -PLATE_SPAN_Z / 2 (-27.25 mm)
      m.position.set(0, 0, -PLATE_SPAN_Z / 2 - 1.0);
    }

    const baseSupGeo = geometries.get('base_superior_rpi2');
    if (baseSupGeo) {
      const m = addShadowMesh(this.bodyVisual, baseSupGeo, this.matAluminum);
      // Place plate bottom inner face at +PLATE_SPAN_Z / 2 (+27.25 mm)
      m.position.set(0, 0, PLATE_SPAN_Z / 2 + 1.0);
    }

    // --- BODY SPACERS (separador_cuerpo.stl) ---
    // Raw bbox: X:[-12.475, 46.475] (c=17.0), Y:[-46.877, 15.137] (c=-15.87, h=62.01), Z:[3.5, 11.5] (c=7.5)
    const sepCuerpoGeo = geometries.get('separador_cuerpo');
    if (sepCuerpoGeo) {
      const centered = sepCuerpoGeo.clone();
      centered.translate(-17.0, 15.87, -7.5);
      // Stand upright: flat Y becomes vertical Z, thickness Z becomes X
      centered.rotateX(Math.PI / 2);
      centered.rotateZ(Math.PI / 2);

      // Front and rear vertical panels (matching elevation.jpg & isometric5.jpg)
      const frontSpacer = addShadowMesh(this.bodyVisual, centered, this.matAluminum);
      frontSpacer.position.set(78, 0, 0);

      const rearSpacer = addShadowMesh(this.bodyVisual, centered, this.matAluminum);
      rearSpacer.position.set(-78, 0, 0);
      rearSpacer.rotation.z = Math.PI;
    }

    // --- CAMERA MOUNT BRACKET (soporte_camara.stl) ---
    // Raw bbox: X:[73.5, 115.5] (c=94.5, w=42), Y:[67.513, 126.487] (c=97.0, h=59), Z:[0, 14] (c=7)
    const camBracketGeo = geometries.get('soporte_camara');
    if (camBracketGeo) {
      const g = camBracketGeo.clone();
      g.translate(-94.5, -97.0, -7.0);
      // Stand upright facing +X
      g.rotateX(Math.PI / 2);
      g.rotateZ(Math.PI / 2);
      const m = addShadowMesh(this.bodyVisual, g, this.matRedAccent);
      m.position.set(84.5, 0, PLATE_SPAN_Z / 2 + 17.5);
    }

    // --- PREPARE SHARED LEG GEOMETRIES ---
    // coxa.stl: servo shaft at (+10.26, 0, 10), femur pivot bosses at (-43.737, 0, 10), span 54.0 mm exact
    const coxaGeoRaw = geometries.get('coxa');
    let coxaGeo: THREE.BufferGeometry | null = null;
    if (coxaGeoRaw) {
      coxaGeo = coxaGeoRaw.clone();
      coxaGeo.translate(-10.26, 0, -10.0);
      // Rotate 180° around Z so coxa pivot is at (0,0,0) and femur pivot sits at (+54.0, 0, 0)
      coxaGeo.rotateZ(Math.PI);
    }

    // femur.stl & femur_simetria.stl: horn hole (+35, 0, 0), knee hole (-35, 0, 0) -> 70.0 mm EXACT
    const femurGeoRaw = geometries.get('femur');
    let femurGeo: THREE.BufferGeometry | null = null;
    if (femurGeoRaw) {
      femurGeo = femurGeoRaw.clone();
      // Place big horn hole (+35, 0) at origin, then rotate 180° so knee hole is at (+70, 0)
      femurGeo.translate(-35.0, 0, -2.0);
      femurGeo.rotateZ(Math.PI);
      // Raw belly is -Y -> rotateZ(pi) puts it at +Y -> rotateX(-pi/2) maps +Y -> -Z (downward arch!)
      femurGeo.rotateX(-Math.PI / 2);
    }

    const femurSymGeoRaw = geometries.get('femur_simetria');
    let femurSymGeo: THREE.BufferGeometry | null = null;
    if (femurSymGeoRaw) {
      femurSymGeo = femurSymGeoRaw.clone();
      femurSymGeo.translate(-35.0, 0, -2.0);
      femurSymGeo.rotateZ(Math.PI);
      // Raw belly is +Y -> rotateZ(pi) puts it at -Y -> rotateX(+pi/2) maps -Y -> -Z (downward arch!)
      femurSymGeo.rotateX(Math.PI / 2);
    }

    // separador_pata.stl: 45.1 mm long along X, centered at (0, -6.4, 0)
    const sepPataGeoRaw = geometries.get('separador_pata');
    let sepPataGeo: THREE.BufferGeometry | null = null;
    if (sepPataGeoRaw) {
      sepPataGeo = sepPataGeoRaw.clone();
      sepPataGeo.translate(0, 6.4, 0);
      sepPataGeo.rotateZ(Math.PI / 2); // span along Y between the two femur plates
    }

    // tibia.stl: servo pivot at (0, 0, 13.5), foot tip at (+156.06, -0.34, 13.5)
    const tibiaGeoRaw = geometries.get('tibia');
    let tibiaGeo: THREE.BufferGeometry | null = null;
    if (tibiaGeoRaw) {
      tibiaGeo = tibiaGeoRaw.clone();
      tibiaGeo.translate(0, 0, -13.5);
      // Rotate so curved outer shark-fin spine arches UPWARD (+Z in tibia frame)
      tibiaGeo.rotateX(-Math.PI / 2);
      // Sub-millimeter match from 156.06 mm tip to kinematic TIBIA_LENGTH = 155.0 mm
      const sx = TIBIA_LENGTH / 156.064;
      tibiaGeo.scale(sx, 1, 1);
    }

    // tapa_servo.stl: back bearing cover (41 x 20.5 x 9 mm)
    const tapaGeoRaw = geometries.get('tapa_servo');
    let tapaGeo: THREE.BufferGeometry | null = null;
    if (tapaGeoRaw) {
      tapaGeo = tapaGeoRaw.clone();
      tapaGeo.translate(0, 0, -4.5);
      tapaGeo.rotateX(Math.PI / 2);
    }

    // --- ATTACH STLs TO ALL 6 LEGS ---
    for (let i = 0; i < 6; i++) {
      const leg = this.legs[i];

      if (coxaGeo) {
        addShadowMesh(leg.coxaPivot, coxaGeo, this.matAluminum);
      }

      if (femurGeo) {
        const f1 = addShadowMesh(leg.femurPivot, femurGeo, this.matRedAccent);
        f1.position.set(0, 24.55, 0); // inner face at +22.55 mm
      }
      if (femurSymGeo) {
        const f2 = addShadowMesh(leg.femurPivot, femurSymGeo, this.matRedAccent);
        f2.position.set(0, -24.55, 0); // inner face at -22.55 mm (total inner span = 45.1 mm)
      }
      if (sepPataGeo) {
        const sp = addShadowMesh(leg.femurPivot, sepPataGeo, this.matSpacerMetal);
        sp.position.set(35, 0, -10.87);
      }

      if (tibiaGeo) {
        addShadowMesh(leg.tibiaPivot, tibiaGeo, this.matTibiaGrey);
      }

      if (tapaGeo) {
        // Hip servo back cover stays fixed on coxaPivot alongside femurServo
        const tf = addShadowMesh(leg.coxaPivot, tapaGeo, this.matServoBody);
        tf.position.set(COXA_LENGTH, -19.5, 0);
        const tt = addShadowMesh(leg.tibiaPivot, tapaGeo, this.matServoBody);
        tt.position.set(0, -19.0, 0);
      }
    }

    this.applyViewMode(this.viewMode);
  }

  /** Switch visual mode: Realistic STL / Hybrid / Schematic. */
  public applyViewMode(mode: ViewMode): void {
    this.viewMode = mode;

    for (const mesh of this.stlMeshes) {
      const mat = mesh.material;
      if (mat instanceof THREE.MeshStandardMaterial) {
        if (mode === 'realistic') {
          mesh.visible = true;
          mat.transparent = false;
          mat.opacity = 1.0;
          mat.depthWrite = true;
        } else if (mode === 'hybrid') {
          mesh.visible = true;
          mat.transparent = true;
          mat.opacity = 0.28;
          mat.depthWrite = false;
        } else {
          mesh.visible = false;
        }
        mat.needsUpdate = true;
      }
    }

    const showSch = mode === 'hybrid' || mode === 'schematic';
    for (const obj of this.schematicObjects) {
      obj.visible = showSch;
    }
    this.targetMarkersGroup.visible = showSch;

    for (const ax of this.jointAxesObjects) {
      ax.visible = this.showJointAxes || mode === 'schematic';
    }
  }

  public setShowJointAxes(show: boolean): void {
    this.showJointAxes = show;
    for (const ax of this.jointAxesObjects) {
      ax.visible = show || this.viewMode === 'schematic';
    }
  }

  /** Apply a SimulationState frame to the 3D robot hierarchy. */
  public updateFromState(state: SimulationState): void {
    // Robotics body pose inside `worldGroup` (which already applies Z-up -> Y-up!)
    this.bodyGroup.position.set(
      state.bodyPosWorld.x,
      state.bodyPosWorld.y,
      state.bodyPosWorld.z,
    );
    this.bodyGroup.rotation.set(
      state.bodyRotRad.rollRad,
      state.bodyRotRad.pitchRad,
      state.bodyRotRad.yawRad,
      'ZYX',
    );

    for (let i = 0; i < 6; i++) {
      const legState = state.legs[i];
      const legObj = this.legs[i];
      const cfg = LEG_CONFIGS[i];

      const { legAzimuthDeg, femurElevDeg, kneeInteriorDeg } = jointAnglesToGeometric(
        cfg,
        legState.angles,
      );

      // 1. Coxa rotates around local +Z (vertical axis)
      legObj.coxaPivot.rotation.set(0, 0, degToRad(legAzimuthDeg));

      // 2. Femur rotates around local +Y (horizontal tangent axis).
      //    Positive rotation around +Y tilts +X DOWN toward -Z, so negate elevation!
      legObj.femurPivot.rotation.set(0, -degToRad(femurElevDeg), 0);

      // 3. Tibia rotates relative to femur around local +Y.
      //    Interior knee angle B -> elevation offset is (B - 180°), negated for +Y RHR!
      const tibiaRelElevDeg = kneeInteriorDeg - 180;
      legObj.tibiaPivot.rotation.set(0, -degToRad(tibiaRelElevDeg), 0);

      // Update schematic foot contact marker color
      const footMat = legObj.footMarker.material as THREE.MeshStandardMaterial;
      if (legState.isStance) {
        footMat.color.setHex(0x22c55e);
        footMat.emissive.setHex(0x16a34a);
      } else {
        footMat.color.setHex(0x38bdf8);
        footMat.emissive.setHex(0x0284c7);
      }

      // Update IK target sphere in robotics world frame
      legObj.targetMarker.position.set(
        legState.footTargetWorld.x,
        legState.footTargetWorld.y,
        legState.footTargetWorld.z,
      );
    }
  }
}
