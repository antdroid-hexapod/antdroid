/**
 * Studio floor with metric grid, soft shadows, dynamic 2D convex-hull
 * support polygon, CoM stability projection indicator, and 3D foot trails.
 */

import * as THREE from 'three';
import { toThreeVec3 } from '../kinematics/constants';
import type { SimulationState } from '../kinematics/gaitEngine';

const MAX_TRAIL_POINTS = 90;
const LEG_TRAIL_COLORS = [
  0x22c55e, // LF
  0x3b82f6, // RF
  0xa855f7, // LM
  0xec4899, // RM
  0xf59e0b, // LR
  0x06b6d4, // RR
];

export class GroundAndDebug {
  public readonly group = new THREE.Group();

  private readonly supportGroup = new THREE.Group();
  private supportFillMesh: THREE.Mesh;
  private supportOutline: THREE.LineLoop;
  private comDot: THREE.Mesh;
  private comDropLine: THREE.Line;
  private stanceRings: THREE.Mesh[] = [];

  private readonly trailsGroup = new THREE.Group();
  private trails: Array<{
    points: THREE.Vector3[];
    line: THREE.Line;
    geo: THREE.BufferGeometry;
  }> = [];

  private showSupportPolygon = true;
  private showTrails = false;

  constructor() {
    this.group.name = 'GroundAndDebug';

    // Shadow-receiving matte studio floor
    const floorGeo = new THREE.PlaneGeometry(3600, 3600);
    const floorMat = new THREE.MeshStandardMaterial({
      color: 0x10141c,
      roughness: 0.92,
      metalness: 0.08,
    });
    const floor = new THREE.Mesh(floorGeo, floorMat);
    floor.rotation.x = -Math.PI / 2;
    floor.position.y = -0.3;
    floor.receiveShadow = true;
    this.group.add(floor);

    // Subtle metric grid (50 mm minor cells, 200 mm major emphasis)
    const gridMinor = new THREE.GridHelper(2400, 48, 0x263245, 0x19212e);
    gridMinor.position.y = 0.0;
    this.group.add(gridMinor);

    const gridMajor = new THREE.GridHelper(2400, 12, 0x334155, 0x233044);
    gridMajor.position.y = 0.15;
    this.group.add(gridMajor);

    // Subtle origin world axes (X=red, Y=green(Three Z), Z=blue(Three Y))
    const originRing = new THREE.Mesh(
      new THREE.RingGeometry(18, 20, 48),
      new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.25, side: THREE.DoubleSide }),
    );
    originRing.rotation.x = -Math.PI / 2;
    originRing.position.y = 0.25;
    this.group.add(originRing);

    // --- Dynamic Support Polygon ---
    this.supportGroup.name = 'SupportPolygon';
    this.group.add(this.supportGroup);

    this.supportFillMesh = new THREE.Mesh(
      new THREE.BufferGeometry(),
      new THREE.MeshBasicMaterial({
        color: 0x22c55e,
        transparent: true,
        opacity: 0.16,
        side: THREE.DoubleSide,
        depthWrite: false,
      }),
    );
    this.supportFillMesh.position.y = 0.6;
    this.supportGroup.add(this.supportFillMesh);

    this.supportOutline = new THREE.LineLoop(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0x22c55e, linewidth: 2 }),
    );
    this.supportOutline.position.y = 0.9;
    this.supportGroup.add(this.supportOutline);

    // CoM projection dot on ground
    this.comDot = new THREE.Mesh(
      new THREE.CircleGeometry(7, 24),
      new THREE.MeshBasicMaterial({ color: 0x22c55e, side: THREE.DoubleSide }),
    );
    this.comDot.rotation.x = -Math.PI / 2;
    this.comDot.position.y = 1.2;
    this.supportGroup.add(this.comDot);

    // Vertical plumb line from body CoM to floor
    this.comDropLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, 0, 0),
        new THREE.Vector3(0, 110, 0),
      ]),
      new THREE.LineBasicMaterial({ color: 0x94a3b8, transparent: true, opacity: 0.45 }),
    );
    this.supportGroup.add(this.comDropLine);

    // Foot contact rings on floor
    const ringGeo = new THREE.RingGeometry(8, 12, 24);
    for (let i = 0; i < 6; i++) {
      const ring = new THREE.Mesh(
        ringGeo,
        new THREE.MeshBasicMaterial({
          color: 0x22c55e,
          transparent: true,
          opacity: 0.75,
          side: THREE.DoubleSide,
        }),
      );
      ring.rotation.x = -Math.PI / 2;
      ring.position.y = 1.0;
      this.supportGroup.add(ring);
      this.stanceRings.push(ring);
    }

    // --- 3D Foot Trajectory Trails ---
    this.trailsGroup.name = 'FootTrails';
    this.group.add(this.trailsGroup);

    for (let i = 0; i < 6; i++) {
      const geo = new THREE.BufferGeometry();
      const line = new THREE.Line(
        geo,
        new THREE.LineBasicMaterial({
          color: LEG_TRAIL_COLORS[i],
          transparent: true,
          opacity: 0.8,
        }),
      );
      this.trailsGroup.add(line);
      this.trails.push({ points: [], line, geo });
    }

    this.supportGroup.visible = this.showSupportPolygon;
    this.trailsGroup.visible = this.showTrails;
  }

  public setShowSupportPolygon(show: boolean): void {
    this.showSupportPolygon = show;
    this.supportGroup.visible = show;
  }

  public setShowTrails(show: boolean): void {
    this.showTrails = show;
    this.trailsGroup.visible = show;
    if (!show) {
      this.clearTrails();
    }
  }

  public clearTrails(): void {
    for (const t of this.trails) {
      t.points.length = 0;
      t.geo.setFromPoints([]);
    }
  }

  public update(state: SimulationState): void {
    // Support polygon
    if (this.showSupportPolygon) {
      const hull = state.supportPolygonWorld;
      const color =
        state.stabilityMarginMm > 25
          ? 0x22c55e
          : state.stabilityMarginMm > 0
            ? 0xf59e0b
            : 0xef4444;

      (this.supportFillMesh.material as THREE.MeshBasicMaterial).color.setHex(color);
      (this.supportOutline.material as THREE.LineBasicMaterial).color.setHex(color);
      (this.comDot.material as THREE.MeshBasicMaterial).color.setHex(color);

      if (hull.length >= 3) {
        this.supportFillMesh.visible = true;
        this.supportOutline.visible = true;

        const outlinePts = hull.map((p) => {
          const v = toThreeVec3({ x: p.x, y: p.y, z: 0 });
          return new THREE.Vector3(v.x, 0, v.z);
        });
        this.supportOutline.geometry.dispose();
        this.supportOutline.geometry = new THREE.BufferGeometry().setFromPoints(outlinePts);

        // Fan triangulation in XZ plane
        const verts: number[] = [];
        const p0 = outlinePts[0];
        for (let i = 1; i < outlinePts.length - 1; i++) {
          const p1 = outlinePts[i];
          const p2 = outlinePts[i + 1];
          verts.push(p0.x, 0, p0.z, p1.x, 0, p1.z, p2.x, 0, p2.z);
        }
        const fillGeo = new THREE.BufferGeometry();
        fillGeo.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
        this.supportFillMesh.geometry.dispose();
        this.supportFillMesh.geometry = fillGeo;
      } else {
        this.supportFillMesh.visible = false;
        this.supportOutline.visible = false;
      }

      const comThree = toThreeVec3({
        x: state.comProjectionWorld.x,
        y: state.comProjectionWorld.y,
        z: 0,
      });
      const bodyThree = toThreeVec3(state.bodyPosWorld);
      this.comDot.position.set(comThree.x, 1.2, comThree.z);
      this.comDropLine.geometry.setFromPoints([
        new THREE.Vector3(comThree.x, 1.2, comThree.z),
        new THREE.Vector3(bodyThree.x, bodyThree.y, bodyThree.z),
      ]);

      for (let i = 0; i < 6; i++) {
        const leg = state.legs[i];
        const ring = this.stanceRings[i];
        ring.visible = leg.isStance;
        if (leg.isStance) {
          const fv = toThreeVec3(leg.footWorld);
          ring.position.set(fv.x, 1.0, fv.z);
        }
      }
    }

    // Foot trajectory trails
    if (this.showTrails) {
      for (let i = 0; i < 6; i++) {
        const fv = toThreeVec3(state.legs[i].footWorld);
        const pt = new THREE.Vector3(fv.x, fv.y, fv.z);
        const trail = this.trails[i];
        const last = trail.points[trail.points.length - 1];
        if (!last || last.distanceToSquared(pt) > 4) {
          trail.points.push(pt);
          if (trail.points.length > MAX_TRAIL_POINTS) {
            trail.points.shift();
          }
          trail.geo.setFromPoints(trail.points);
        }
      }
    }
  }
}
