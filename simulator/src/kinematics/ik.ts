/**
 * Analytical 3-DOF Inverse & Forward Kinematics for the AntDroid Hexapod.
 *
 * All math uses pure float64 in the canonical robotics frame:
 *   +X = Forward, +Y = Left, +Z = Up, units = mm & degrees.
 *
 * Exact signed joint-angle convention (matching Configuration.h & leg.cpp):
 *   1. `coxa` (deg, range [-45, +45] for all legs):
 *      Measured relative to the leg's default radial angle (`defaultCoxaAngleDeg`).
 *      Positive `coxa` rotates CLOCKWISE viewed from above (+Z), so:
 *        legAzimuthDeg = defaultCoxaAngleDeg - coxa
 *      (Matches leg.cpp line 245: `_coxaAngle = -(atan2(y, x) - defaultCoxaAngle)`.)
 *
 *   2. `femur` (deg, Left [-100, +10], Right [-10, +100]):
 *      Let `femurElevDeg` be the angle of the femur segment above the horizontal
 *      radial outward axis (+U), positive = UP (knee above hip), negative = DOWN.
 *        Left legs:  femur = -femurElevDeg
 *        Right legs: femur = +femurElevDeg
 *      (Matches leg.cpp lines 273-276.)
 *
 *   3. `tibia` (deg, range [-85, +85] for all legs):
 *      Let `kneeInteriorDeg` be the interior angle (0..180) between the femur
 *      and tibia links at the knee joint.
 *        Left legs:  tibia = -(kneeInteriorDeg - 90)
 *        Right legs: tibia = +(kneeInteriorDeg - 90)
 *      (Matches leg.cpp lines 292-294.)
 *      In the radial vertical plane, the tibia world elevation angle is:
 *        tibiaElevDeg = femurElevDeg + kneeInteriorDeg - 180
 */

import {
  COXA_LENGTH,
  FEMUR_LENGTH,
  TIBIA_LENGTH,
  LEG_CONFIGS,
  MAX_REACH_FEMUR_TIBIA,
  MIN_REACH_FEMUR_TIBIA,
  DEFAULT_SERVO_CENTER_DEG,
  clamp,
  degToRad,
  radToDeg,
  wrapAngleDeg180,
  type JointAnglesDeg,
  type LegConfig,
  type Vec3,
} from './constants';

export interface IKResult {
  ok: boolean;
  angles: JointAnglesDeg;
  error?: string;
  outOfReach?: boolean;
  limitViolation?: 'coxa' | 'femur' | 'tibia';
  hipToFootMm: number;
}

export interface FKChain {
  coxaPivot: Vec3;
  femurPivot: Vec3;
  tibiaPivot: Vec3;
  footTip: Vec3;
  femurElevDeg: number;
  tibiaElevDeg: number;
  legAzimuthDeg: number;
}

/**
 * Default neutral foot position in the leg-mount frame for a given stance.
 */
export function getDefaultFootInLegFrame(
  legIndex: number,
  footDistance: number,
  footHeight: number,
): Vec3 {
  const cfg = LEG_CONFIGS[legIndex];
  const rad = degToRad(cfg.defaultCoxaAngleDeg);
  return {
    x: footDistance * Math.cos(rad),
    y: footDistance * Math.sin(rad),
    z: footHeight,
  };
}

/**
 * Default neutral foot position in the body frame.
 */
export function getDefaultFootInBodyFrame(
  legIndex: number,
  footDistance: number,
  footHeight: number,
): Vec3 {
  const cfg = LEG_CONFIGS[legIndex];
  const local = getDefaultFootInLegFrame(legIndex, footDistance, footHeight);
  return {
    x: cfg.mount.x + local.x,
    y: cfg.mount.y + local.y,
    z: cfg.mount.z + local.z,
  };
}

/**
 * Convert signed IK angles to physical MG996R servo angle [0..180] deg.
 */
export function jointAnglesToServoDeg(legIndex: number, angles: JointAnglesDeg): JointAnglesDeg {
  const cfg = LEG_CONFIGS[legIndex];
  const femurCenter = cfg.isLeft
    ? DEFAULT_SERVO_CENTER_DEG.leftFemur
    : DEFAULT_SERVO_CENTER_DEG.rightFemur;
  return {
    coxa: DEFAULT_SERVO_CENTER_DEG.coxa + angles.coxa,
    femur: femurCenter + angles.femur,
    tibia: DEFAULT_SERVO_CENTER_DEG.tibia + angles.tibia,
  };
}

/**
 * Extract geometric angles (azimuth, femur elevation, knee interior, tibia elevation)
 * from signed joint angles. Useful for both FK and 3D rendering!
 */
export function jointAnglesToGeometric(leg: LegConfig, angles: JointAnglesDeg) {
  const legAzimuthDeg = leg.defaultCoxaAngleDeg - angles.coxa;
  const femurElevDeg = leg.isLeft ? -angles.femur : angles.femur;
  const kneeInteriorDeg = (leg.isLeft ? -angles.tibia : angles.tibia) + 90;
  const tibiaElevDeg = femurElevDeg + kneeInteriorDeg - 180;
  return { legAzimuthDeg, femurElevDeg, kneeInteriorDeg, tibiaElevDeg };
}

/**
 * Analytical 3-DOF Inverse Kinematics for one leg.
 * Input `footPos` is in the **leg-mount frame** (origin at the coxa vertical axis,
 * axes aligned with body frame: X forward, Y left, Z up, mm).
 */
export function solveLegIK(
  legIndex: number,
  footPos: Vec3,
  checkLimits = true,
): IKResult {
  const leg = LEG_CONFIGS[legIndex];
  const rXY = Math.hypot(footPos.x, footPos.y);

  // Guard against singularity directly on the coxa vertical shaft
  if (rXY < 1e-6) {
    return {
      ok: false,
      angles: { coxa: 0, femur: 0, tibia: 0 },
      error: 'Singularidad en el eje de coxa',
      outOfReach: true,
      hipToFootMm: Math.abs(footPos.z),
    };
  }

  const phiDeg = radToDeg(Math.atan2(footPos.y, footPos.x));
  const deltaDeg = wrapAngleDeg180(phiDeg - leg.defaultCoxaAngleDeg);
  const coxaDeg = -deltaDeg;

  const u = rXY - COXA_LENGTH;
  const hipToFootMm = Math.hypot(u, footPos.z);

  const eps = 1e-6;
  const outOfReach =
    hipToFootMm > MAX_REACH_FEMUR_TIBIA + eps ||
    hipToFootMm < MIN_REACH_FEMUR_TIBIA - eps;

  // Clamp distance for safe angle computation even when reporting outOfReach
  const dClamped = clamp(hipToFootMm, MIN_REACH_FEMUR_TIBIA, MAX_REACH_FEMUR_TIBIA);

  const alphaRad = Math.atan2(u, -footPos.z);

  const cosA = clamp(
    (FEMUR_LENGTH * FEMUR_LENGTH + dClamped * dClamped - TIBIA_LENGTH * TIBIA_LENGTH) /
      (2 * FEMUR_LENGTH * dClamped),
    -1,
    1,
  );
  const angleA = Math.acos(cosA);
  const femurElevDeg = radToDeg(alphaRad - Math.PI / 2 + angleA);
  const femurDeg = leg.isLeft ? -femurElevDeg : femurElevDeg;

  const cosB = clamp(
    (FEMUR_LENGTH * FEMUR_LENGTH + TIBIA_LENGTH * TIBIA_LENGTH - dClamped * dClamped) /
      (2 * FEMUR_LENGTH * TIBIA_LENGTH),
    -1,
    1,
  );
  const angleB = Math.acos(cosB);
  const tibiaRawDeg = radToDeg(angleB - Math.PI / 2);
  const tibiaDeg = leg.isLeft ? -tibiaRawDeg : tibiaRawDeg;

  const angles: JointAnglesDeg = {
    coxa: coxaDeg,
    femur: femurDeg,
    tibia: tibiaDeg,
  };

  if (outOfReach) {
    return {
      ok: false,
      angles,
      error: `Fuera de alcance (${hipToFootMm.toFixed(1)} mm; rango ${MIN_REACH_FEMUR_TIBIA}–${MAX_REACH_FEMUR_TIBIA} mm)`,
      outOfReach: true,
      hipToFootMm,
    };
  }

  if (checkLimits) {
    const { coxa: cLim, femur: fLim, tibia: tLim } = leg.limits;
    if (angles.coxa < cLim[0] - eps || angles.coxa > cLim[1] + eps) {
      return {
        ok: false,
        angles,
        error: `Coxa fuera de límite (${angles.coxa.toFixed(1)}°; [${cLim[0]}°, ${cLim[1]}°])`,
        limitViolation: 'coxa',
        hipToFootMm,
      };
    }
    if (angles.femur < fLim[0] - eps || angles.femur > fLim[1] + eps) {
      return {
        ok: false,
        angles,
        error: `Fémur fuera de límite (${angles.femur.toFixed(1)}°; [${fLim[0]}°, ${fLim[1]}°])`,
        limitViolation: 'femur',
        hipToFootMm,
      };
    }
    if (angles.tibia < tLim[0] - eps || angles.tibia > tLim[1] + eps) {
      return {
        ok: false,
        angles,
        error: `Tibia fuera de límite (${angles.tibia.toFixed(1)}°; [${tLim[0]}°, ${tLim[1]}°])`,
        limitViolation: 'tibia',
        hipToFootMm,
      };
    }
  }

  return {
    ok: true,
    angles,
    hipToFootMm,
  };
}

/**
 * Forward Kinematics for one leg in the **leg-mount frame**.
 * Returns exact 3D positions of coxa, femur, tibia pivots and the foot tip.
 */
export function solveLegFK(legIndex: number, angles: JointAnglesDeg): FKChain {
  const leg = LEG_CONFIGS[legIndex];
  const { legAzimuthDeg, femurElevDeg, tibiaElevDeg } = jointAnglesToGeometric(leg, angles);

  const az = degToRad(legAzimuthDeg);
  const cosAz = Math.cos(az);
  const sinAz = Math.sin(az);

  const fRad = degToRad(femurElevDeg);
  const tRad = degToRad(tibiaElevDeg);

  const rFemur = COXA_LENGTH;
  const rTibia = rFemur + FEMUR_LENGTH * Math.cos(fRad);
  const zTibia = FEMUR_LENGTH * Math.sin(fRad);

  const rFoot = rTibia + TIBIA_LENGTH * Math.cos(tRad);
  const zFoot = zTibia + TIBIA_LENGTH * Math.sin(tRad);

  return {
    coxaPivot: { x: 0, y: 0, z: 0 },
    femurPivot: { x: rFemur * cosAz, y: rFemur * sinAz, z: 0 },
    tibiaPivot: { x: rTibia * cosAz, y: rTibia * sinAz, z: zTibia },
    footTip: { x: rFoot * cosAz, y: rFoot * sinAz, z: zFoot },
    femurElevDeg,
    tibiaElevDeg,
    legAzimuthDeg,
  };
}

/**
 * Forward Kinematics returning all chain points in the **body frame**.
 */
export function solveLegFKBody(legIndex: number, angles: JointAnglesDeg): FKChain {
  const m = LEG_CONFIGS[legIndex].mount;
  const c = solveLegFK(legIndex, angles);
  const shift = (p: Vec3): Vec3 => ({ x: p.x + m.x, y: p.y + m.y, z: p.z + m.z });
  return {
    ...c,
    coxaPivot: shift(c.coxaPivot),
    femurPivot: shift(c.femurPivot),
    tibiaPivot: shift(c.tibiaPivot),
    footTip: shift(c.footTip),
  };
}

/**
 * Clamp a foot target softly into the spherical reach shell of the femur+tibia
 * so animation never jumps discontinuously during extreme inputs.
 */
export function clampFootToWorkspace(footPos: Vec3): Vec3 {
  const rXY = Math.hypot(footPos.x, footPos.y);
  const safeR = Math.max(rXY, 1.0);
  const ux = footPos.x / safeR;
  const uy = footPos.y / safeR;

  const u = rXY - COXA_LENGTH;
  const d = Math.hypot(u, footPos.z);
  const maxD = MAX_REACH_FEMUR_TIBIA - 1.0;
  const minD = MIN_REACH_FEMUR_TIBIA + 1.0;

  if (d >= minD && d <= maxD) return footPos;

  const dClamped = clamp(d, minD, maxD);
  const scale = d > 1e-6 ? dClamped / d : 1;
  const uNew = u * scale;
  const zNew = footPos.z * scale;
  const rNew = COXA_LENGTH + uNew;
  return { x: ux * rNew, y: uy * rNew, z: zNew };
}

/**
 * Compute 3D body rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll)
 * (radians, robotics Z-up frame).
 */
export function bodyRotationMatrix(rollRad: number, pitchRad: number, yawRad: number): number[][] {
  const cr = Math.cos(rollRad);
  const sr = Math.sin(rollRad);
  const cp = Math.cos(pitchRad);
  const sp = Math.sin(pitchRad);
  const cy = Math.cos(yawRad);
  const sy = Math.sin(yawRad);

  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
}

export function mat3MulVec3(m: number[][], v: Vec3): Vec3 {
  return {
    x: m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
    y: m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
    z: m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
  };
}

export function mat3TransposeMulVec3(m: number[][], v: Vec3): Vec3 {
  return {
    x: m[0][0] * v.x + m[1][0] * v.y + m[2][0] * v.z,
    y: m[0][1] * v.x + m[1][1] * v.y + m[2][1] * v.z,
    z: m[0][2] * v.x + m[1][2] * v.y + m[2][2] * v.z,
  };
}
