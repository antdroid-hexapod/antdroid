/**
 * Real-time Gait, Balance & Pose Engine for the AntDroid Hexapod.
 *
 * Supports:
 *   - Gaits: Tripod [0,1,1,0,0,1], Ripple [0,2,3,1,2,0], Wave [0,1,2,3,4,5], Custom
 *   - Omnidirectional velocity (vx, vy in mm/s) + yaw rate (wz in rad/s)
 *   - Smooth cycloidal/sinusoidal swing lift (stepHeight mm)
 *   - 3D body balance (pitch, roll, yaw in deg, body height & foot distance)
 *     keeping grounded feet planted on world z = 0!
 *   - Special poses: Stand, Attack, SayHello (animated waving LF), CalibrationZero
 *   - 18 servo calibration offsets (deg) + manual override for the calibration tab
 *   - Dynamic 2D convex-hull support polygon & stability margin
 */

import {
  ATTACK_POSE_LEG_TARGETS,
  DEFAULT_FOOT_DISTANCE,
  DEFAULT_FOOT_HEIGHT,
  DEFAULT_GAP,
  GAIT_SEQUENCES,
  LEG_CONFIGS,
  SAY_HELLO_TARGETS,
  clamp,
  degToRad,
  type GaitType,
  type JointAnglesDeg,
  type PoseType,
  type Vec3,
} from './constants';
import {
  bodyRotationMatrix,
  clampFootToWorkspace,
  getDefaultFootInBodyFrame,
  getDefaultFootInLegFrame,
  mat3MulVec3,
  mat3TransposeMulVec3,
  solveLegFKBody,
  solveLegIK,
  type IKResult,
} from './ik';

export interface BalanceParams {
  pitchDeg: number; // + = nose down or up per RHR around Y; let's clamp [-18, 18]
  rollDeg: number;  // clamp [-18, 18]
  yawDeg: number;   // clamp [-25, 25]
}

export interface WalkCommand {
  vx: number; // forward mm/s (normalized UI -1..1 scaled to speed)
  vy: number; // left mm/s
  wz: number; // CCW rad/s around +Z
}

export interface GaitConfig {
  gaitType: GaitType;
  customSequence: number[];
  footDistance: number; // mm
  footHeight: number;   // negative mm from body center to floor (e.g. -110)
  stepHeight: number;   // mm lift during swing
  speed: number;        // 0..255 (like firmware)
  cycleDurationSec: number; // base gait cycle duration at nominal speed
}

export interface LegRuntimeState {
  index: number;
  name: string;
  angles: JointAnglesDeg;          // applied joint angles (deg, includes calibration offset)
  commandedAngles: JointAnglesDeg; // pure IK angles before offset
  footWorld: Vec3;                 // foot tip in world frame (mm)
  footTargetWorld: Vec3;           // IK target foot in world frame (mm)
  footBody: Vec3;                  // foot tip in body frame (mm)
  isStance: boolean;               // true when touching ground
  swingProgress: number;           // 0..1 during swing, 0 during stance
  ik: IKResult;
}

export interface SimulationState {
  bodyPosWorld: Vec3;     // body center position in world frame (mm, z >= 0)
  bodyRotRad: BalanceParams & { rollRad: number; pitchRad: number; yawRad: number };
  headingWorldRad: number; // accumulated world heading from walking/turning
  legs: LegRuntimeState[];
  supportPolygonWorld: Array<{ x: number; y: number }>; // 2D CCW convex hull on z=0
  comProjectionWorld: { x: number; y: number };
  stabilityMarginMm: number; // >0 inside support polygon, <0 outside
  isWalking: boolean;
  pose: PoseType;
  gaitType: GaitType;
  phase: number; // [0..1)
  timeSec: number;
  anyIKWarning: boolean;
}

export interface Point2D {
  x: number;
  y: number;
}

/** 2D Monotone Chain Convex Hull (CCW order) */
export function computeConvexHull2D(points: Point2D[]): Point2D[] {
  if (points.length <= 2) return [...points];
  const sorted = [...points].sort((a, b) => (a.x !== b.x ? a.x - b.x : a.y - b.y));
  const cross = (o: Point2D, a: Point2D, b: Point2D) =>
    (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);

  const lower: Point2D[] = [];
  for (const p of sorted) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], p) <= 0) {
      lower.pop();
    }
    lower.push(p);
  }
  const upper: Point2D[] = [];
  for (let i = sorted.length - 1; i >= 0; i--) {
    const p = sorted[i];
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], p) <= 0) {
      upper.pop();
    }
    upper.push(p);
  }
  lower.pop();
  upper.pop();
  return lower.concat(upper);
}

/**
 * Signed minimum distance from point `p` to edges of a CCW convex polygon.
 * Positive = strictly inside; negative = outside.
 */
export function polygonStabilityMargin(p: Point2D, hull: Point2D[]): number {
  if (hull.length < 3) return -100;
  let minDist = Infinity;
  let inside = true;
  for (let i = 0; i < hull.length; i++) {
    const a = hull[i];
    const b = hull[(i + 1) % hull.length];
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const len = Math.hypot(dx, dy);
    if (len < 1e-9) continue;
    // Left-hand signed distance for CCW edge a->b
    const sDist = (dx * (p.y - a.y) - dy * (p.x - a.x)) / len;
    if (sDist < 0) inside = false;
    if (Math.abs(sDist) < minDist) minDist = Math.abs(sDist);
  }
  return inside ? minDist : -minDist;
}

function lerpVec3(a: Vec3, b: Vec3, t: number): Vec3 {
  return {
    x: a.x + (b.x - a.x) * t,
    y: a.y + (b.y - a.y) * t,
    z: a.z + (b.z - a.z) * t,
  };
}

function lerpAngle(a: JointAnglesDeg, b: JointAnglesDeg, t: number): JointAnglesDeg {
  return {
    coxa: a.coxa + (b.coxa - a.coxa) * t,
    femur: a.femur + (b.femur - a.femur) * t,
    tibia: a.tibia + (b.tibia - a.tibia) * t,
  };
}

export class GaitEngine {
  public config: GaitConfig = {
    gaitType: 'tripod',
    customSequence: [0, 1, 1, 0, 0, 1],
    footDistance: DEFAULT_FOOT_DISTANCE,
    footHeight: DEFAULT_FOOT_HEIGHT,
    stepHeight: DEFAULT_GAP,
    speed: 180,
    cycleDurationSec: 1.0,
  };

  public balance: BalanceParams = {
    pitchDeg: 0,
    rollDeg: 0,
    yawDeg: 0,
  };

  public command: WalkCommand = { vx: 0, vy: 0, wz: 0 };
  public pose: PoseType = 'stand';

  /** Per-leg joint calibration offsets in degrees [6][coxa, femur, tibia] */
  public calibrationOffsets: JointAnglesDeg[] = Array.from({ length: 6 }, () => ({
    coxa: 0,
    femur: 0,
    tibia: 0,
  }));

  /** When enabled, joints track `manualAngles` directly (for Calibration tab testing). */
  public manualOverride = false;
  public manualAngles: JointAnglesDeg[] = Array.from({ length: 6 }, () => ({
    coxa: 0,
    femur: -35,
    tibia: 35,
  }));

  private phase = 0;
  private timeSec = 0;
  private worldPos: Vec3 = { x: 0, y: 0, z: -DEFAULT_FOOT_HEIGHT };
  private headingRad = 0;
  private lastAngles: JointAnglesDeg[] = Array.from({ length: 6 }, () => ({
    coxa: 0,
    femur: -39.5,
    tibia: 35.1,
  }));
  private externalAngles: JointAnglesDeg[] | null = null;
  private currentState: SimulationState;

  constructor() {
    this.currentState = this.evaluate(0);
  }

  public getSequence(): readonly number[] {
    if (this.config.gaitType === 'tripod') return GAIT_SEQUENCES.tripod;
    if (this.config.gaitType === 'ripple') return GAIT_SEQUENCES.ripple;
    if (this.config.gaitType === 'wave') return GAIT_SEQUENCES.wave;
    return this.config.customSequence;
  }

  public setGaitType(type: GaitType, customSequence?: number[]): void {
    this.config.gaitType = type;
    if (customSequence && customSequence.length === 6) {
      this.config.customSequence = customSequence.map((v) => clamp(Math.round(v), 0, 5));
    }
    if (this.pose !== 'stand') this.pose = 'stand';
  }

  public setPose(pose: PoseType): void {
    this.pose = pose;
    if (pose !== 'stand') {
      this.command = { vx: 0, vy: 0, wz: 0 };
    }
  }

  public setBalance(b: Partial<BalanceParams>): void {
    if (b.pitchDeg !== undefined) this.balance.pitchDeg = clamp(b.pitchDeg, -18, 18);
    if (b.rollDeg !== undefined) this.balance.rollDeg = clamp(b.rollDeg, -18, 18);
    if (b.yawDeg !== undefined) this.balance.yawDeg = clamp(b.yawDeg, -25, 25);
  }

  public setCommand(cmd: Partial<WalkCommand>): void {
    if (cmd.vx !== undefined) this.command.vx = clamp(cmd.vx, -120, 120);
    if (cmd.vy !== undefined) this.command.vy = clamp(cmd.vy, -120, 120);
    if (cmd.wz !== undefined) this.command.wz = clamp(cmd.wz, -1.6, 1.6);
    if (
      Math.hypot(this.command.vx, this.command.vy) > 1 ||
      Math.abs(this.command.wz) > 0.02
    ) {
      this.pose = 'stand';
    }
  }

  public resetOdometry(): void {
    this.worldPos.x = 0;
    this.worldPos.y = 0;
    this.headingRad = 0;
    this.phase = 0;
  }

  public resetCalibrationOffsets(): void {
    for (let i = 0; i < 6; i++) {
      this.calibrationOffsets[i] = { coxa: 0, femur: 0, tibia: 0 };
    }
  }

  /** Inject live joint angles from ROS 2 `/joint_states` */
  public setExternalJointAngles(angles: JointAnglesDeg[] | null): void {
    this.externalAngles = angles;
  }

  public getState(): SimulationState {
    return this.currentState;
  }

  public getPhase(): number {
    return this.phase;
  }

  public step(dtSec: number): SimulationState {
    const dt = clamp(dtSec, 0, 0.08);
    this.currentState = this.evaluate(dt);
    return this.currentState;
  }

  /** Compute leg phase status for a given normalized cycle phase [0..1). */
  public getLegGaitPhase(legIndex: number, cyclePhase: number): {
    isStance: boolean;
    stanceFrac: number; // -0.5..+0.5 during stance (back-to-front relative to body motion)
    swingT: number;     // 0..1 during swing
  } {
    const seq = this.getSequence();
    const maxSlot = Math.max(1, ...seq);
    const numGroups = maxSlot + 1;
    const dutySwing = 1 / numGroups; // fraction of cycle each group swings
    const slot = seq[legIndex] % numGroups;

    const swingStart = slot / numGroups;
    let rel = (cyclePhase - swingStart) % 1;
    if (rel < 0) rel += 1;

    if (rel < dutySwing) {
      return {
        isStance: false,
        stanceFrac: 0,
        swingT: rel / dutySwing,
      };
    }

    const stanceT = (rel - dutySwing) / (1 - dutySwing); // 0 (front touch-down) -> 1 (rear lift-off)
    // Stance sweeps foot from +0.5 (front) to -0.5 (back) while body moves forward
    return {
      isStance: true,
      stanceFrac: 0.5 - stanceT,
      swingT: 0,
    };
  }

  private evaluate(dt: number): SimulationState {
    this.timeSec += dt;

    const speedNorm = clamp(this.config.speed / 255, 0.15, 1.5);
    const effectiveCmdMag =
      Math.hypot(this.command.vx, this.command.vy) + Math.abs(this.command.wz) * 80;
    const isWalking =
      this.pose === 'stand' &&
      !this.manualOverride &&
      !this.externalAngles &&
      effectiveCmdMag > 1.5;

    // Cycle rate scales with speed slider
    const cycleRateHz = (speedNorm * 1.1) / Math.max(0.3, this.config.cycleDurationSec);

    if (isWalking) {
      this.phase = (this.phase + dt * cycleRateHz) % 1;
      // Integrate world odometry
      const cosH = Math.cos(this.headingRad);
      const sinH = Math.sin(this.headingRad);
      const dxWorld = (this.command.vx * cosH - this.command.vy * sinH) * dt;
      const dyWorld = (this.command.vx * sinH + this.command.vy * cosH) * dt;
      this.worldPos.x += dxWorld;
      this.worldPos.y += dyWorld;
      this.headingRad += this.command.wz * dt;
    }

    const targetBodyZ = -this.config.footHeight;
    this.worldPos.z += (targetBodyZ - this.worldPos.z) * (dt > 0 ? Math.min(1, dt * 12) : 1);

    // Body pose angles in radians (world = heading + balance)
    const isPoseFlat = this.pose === 'calibration_zero' || this.manualOverride;
    const rollRad = isPoseFlat ? 0 : degToRad(this.balance.rollDeg);
    const pitchRad = isPoseFlat ? 0 : degToRad(this.balance.pitchDeg);
    const yawRad = isPoseFlat ? 0 : degToRad(this.balance.yawDeg);

    // Local balance rotation matrix (body relative to level heading frame)
    const Rbal = bodyRotationMatrix(rollRad, pitchRad, yawRad);
    // World body rotation matrix (adds world heading)
    const Rworld = bodyRotationMatrix(rollRad, pitchRad, this.headingRad + yawRad);

    // Compute stance stride amplitude per cycle
    const seq = this.getSequence();
    const numGroups = Math.max(1, ...seq) + 1;
    const dutyStance = (numGroups - 1) / numGroups;
    const cyclePeriodSec = 1 / Math.max(0.1, cycleRateHz);
    const stanceDurationSec = cyclePeriodSec * dutyStance;

    // Limit stride so feet stay comfortably inside workspace
    const maxStrideMm = 52;
    const strideX = clamp(this.command.vx * stanceDurationSec, -maxStrideMm, maxStrideMm);
    const strideY = clamp(this.command.vy * stanceDurationSec, -maxStrideMm, maxStrideMm);
    const strideYaw = clamp(this.command.wz * stanceDurationSec, -0.35, 0.35);

    const legs: LegRuntimeState[] = [];
    let anyIKWarning = false;

    for (let i = 0; i < 6; i++) {
      const cfg = LEG_CONFIGS[i];
      let commanded: JointAnglesDeg;
      let isStance = true;
      let swingProgress = 0;
      let footTargetInBody: Vec3;
      let ikRes: IKResult;

      if (this.externalAngles && this.externalAngles[i]) {
        // ROS 2 driven joint states
        commanded = { ...this.externalAngles[i] };
        const fk = solveLegFKBody(i, commanded);
        footTargetInBody = fk.footTip;
        ikRes = { ok: true, angles: commanded, hipToFootMm: 0 };
        isStance = fk.footTip.z < this.config.footHeight + 12;
      } else if (this.manualOverride) {
        commanded = { ...this.manualAngles[i] };
        const fk = solveLegFKBody(i, commanded);
        footTargetInBody = fk.footTip;
        ikRes = { ok: true, angles: commanded, hipToFootMm: 0 };
        isStance = false;
      } else if (this.pose === 'calibration_zero') {
        commanded = { coxa: 0, femur: 0, tibia: 0 };
        const fk = solveLegFKBody(i, commanded);
        footTargetInBody = fk.footTip;
        ikRes = { ok: true, angles: commanded, hipToFootMm: 0 };
        isStance = false;
      } else if (this.pose === 'attack') {
        const legTarget = ATTACK_POSE_LEG_TARGETS[i];
        ikRes = solveLegIK(i, clampFootToWorkspace(legTarget), true);
        commanded = ikRes.angles;
        if (!ikRes.ok) anyIKWarning = true;
        isStance = i >= 2; // middle and rear legs braced
        footTargetInBody = {
          x: cfg.mount.x + legTarget.x,
          y: cfg.mount.y + legTarget.y,
          z: cfg.mount.z + legTarget.z,
        };
      } else if (this.pose === 'say_hello') {
        if (i === 0) {
          // Animated waving left-front leg between SAY_HELLO A and B
          const wave = 0.5 + 0.5 * Math.sin(this.timeSec * 4.2);
          const legTarget = lerpVec3(SAY_HELLO_TARGETS.a, SAY_HELLO_TARGETS.b, wave);
          ikRes = solveLegIK(i, clampFootToWorkspace(legTarget), true);
          commanded = ikRes.angles;
          if (!ikRes.ok) anyIKWarning = true;
          isStance = false;
          swingProgress = wave;
          footTargetInBody = {
            x: cfg.mount.x + legTarget.x,
            y: cfg.mount.y + legTarget.y,
            z: cfg.mount.z + legTarget.z,
          };
        } else {
          // Planted stance legs with subtle counterbalance
          const neutralLeg = getDefaultFootInLegFrame(i, this.config.footDistance, this.config.footHeight);
          const neutralBody: Vec3 = {
            x: cfg.mount.x + neutralLeg.x,
            y: cfg.mount.y + neutralLeg.y,
            z: neutralLeg.z,
          };
          const footRot = mat3TransposeMulVec3(Rbal, neutralBody);
          const localTarget = {
            x: footRot.x - cfg.mount.x,
            y: footRot.y - cfg.mount.y,
            z: footRot.z - cfg.mount.z,
          };
          ikRes = solveLegIK(i, clampFootToWorkspace(localTarget), true);
          commanded = ikRes.angles;
          if (!ikRes.ok) anyIKWarning = true;
          isStance = true;
          footTargetInBody = footRot;
        }
      } else {
        // Normal Stand / Walk with 3D body balance keeping feet planted on z = 0
        const neutralBody = getDefaultFootInBodyFrame(
          i,
          this.config.footDistance,
          this.config.footHeight,
        );

        let dx = 0;
        let dy = 0;
        let dz = 0;

        if (isWalking) {
          const gp = this.getLegGaitPhase(i, this.phase);
          isStance = gp.isStance;
          swingProgress = gp.swingT;

          // Offset vector due to body yaw rotation around origin
          const yawScale = gp.isStance ? gp.stanceFrac : -0.5 + gp.swingT;
          const dTheta = strideYaw * yawScale;
          const rotX = neutralBody.x * Math.cos(dTheta) - neutralBody.y * Math.sin(dTheta) - neutralBody.x;
          const rotY = neutralBody.x * Math.sin(dTheta) + neutralBody.y * Math.cos(dTheta) - neutralBody.y;

          if (gp.isStance) {
            dx = strideX * gp.stanceFrac + rotX;
            dy = strideY * gp.stanceFrac + rotY;
            dz = 0;
          } else {
            // Smooth cycloidal horizontal swing + parabolic/sinusoidal vertical lift
            const s = gp.swingT;
            const eased = s - Math.sin(2 * Math.PI * s) / (2 * Math.PI);
            const swingFrac = -0.5 + eased;
            dx = strideX * swingFrac + rotX;
            dy = strideY * swingFrac + rotY;
            // Peak lift = stepHeight at s = 0.5
            dz = this.config.stepHeight * Math.sin(Math.PI * s);
          }
        }

        // Desired foot position in the level heading frame (origin at body center)
        const footInLevelFrame: Vec3 = {
          x: neutralBody.x + dx,
          y: neutralBody.y + dy,
          z: neutralBody.z + dz,
        };

        // Transform into rotated body frame so grounded feet stay planted on z=0
        footTargetInBody = mat3TransposeMulVec3(Rbal, footInLevelFrame);

        const localTarget: Vec3 = {
          x: footTargetInBody.x - cfg.mount.x,
          y: footTargetInBody.y - cfg.mount.y,
          z: footTargetInBody.z - cfg.mount.z,
        };

        ikRes = solveLegIK(i, localTarget, true);
        if (!ikRes.ok) {
          anyIKWarning = true;
          // Soft clamp for continuous visual motion
          const clamped = clampFootToWorkspace(localTarget);
          const fallback = solveLegIK(i, clamped, false);
          commanded = fallback.angles;
        } else {
          commanded = ikRes.angles;
        }
      }

      // Smooth transitions between poses (stand <-> attack <-> say_hello <-> zero)
      const smoothRate = dt > 0 ? Math.min(1, dt * (isWalking || this.manualOverride || this.externalAngles ? 28 : 9)) : 1;
      const smoothed = lerpAngle(this.lastAngles[i], commanded, smoothRate);
      this.lastAngles[i] = smoothed;

      const off = this.calibrationOffsets[i];
      const appliedAngles: JointAnglesDeg = {
        coxa: smoothed.coxa + off.coxa,
        femur: smoothed.femur + off.femur,
        tibia: smoothed.tibia + off.tibia,
      };

      const fkBody = solveLegFKBody(i, this.manualOverride || this.externalAngles ? appliedAngles : smoothed);
      const footWorldOffset = mat3MulVec3(Rworld, fkBody.footTip);
      const footWorld: Vec3 = {
        x: this.worldPos.x + footWorldOffset.x,
        y: this.worldPos.y + footWorldOffset.y,
        z: this.worldPos.z + footWorldOffset.z,
      };
      const targetWorldOffset = mat3MulVec3(Rworld, footTargetInBody);
      const footTargetWorld: Vec3 = {
        x: this.worldPos.x + targetWorldOffset.x,
        y: this.worldPos.y + targetWorldOffset.y,
        z: this.worldPos.z + targetWorldOffset.z,
      };

      legs.push({
        index: i,
        name: cfg.name,
        angles: appliedAngles,
        commandedAngles: smoothed,
        footWorld,
        footTargetWorld,
        footBody: fkBody.footTip,
        isStance,
        swingProgress,
        ik: ikRes,
      });
    }

    // Dynamic 2D support polygon from grounded feet
    const stancePts: Point2D[] = legs
      .filter((l) => l.isStance)
      .map((l) => ({ x: l.footWorld.x, y: l.footWorld.y }));
    const supportPolygonWorld = computeConvexHull2D(stancePts);
    const comProjectionWorld = { x: this.worldPos.x, y: this.worldPos.y };
    const stabilityMarginMm = polygonStabilityMargin(comProjectionWorld, supportPolygonWorld);

    return {
      bodyPosWorld: { ...this.worldPos },
      bodyRotRad: {
        pitchDeg: isPoseFlat ? 0 : this.balance.pitchDeg,
        rollDeg: isPoseFlat ? 0 : this.balance.rollDeg,
        yawDeg: isPoseFlat ? 0 : this.balance.yawDeg,
        rollRad,
        pitchRad,
        yawRad: this.headingRad + yawRad,
      },
      headingWorldRad: this.headingRad,
      legs,
      supportPolygonWorld,
      comProjectionWorld,
      stabilityMarginMm,
      isWalking,
      pose: this.pose,
      gaitType: this.config.gaitType,
      phase: this.phase,
      timeSec: this.timeSec,
      anyIKWarning,
    };
  }
}
