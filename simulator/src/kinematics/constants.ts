/**
 * AntDroid Hexapod physical dimensions, mount coordinates, joint limits,
 * stance presets, and coordinate-frame conversions.
 *
 * Canonical robotics frame (matches Configuration.h & ROS 2 REP-103):
 *   +X = Forward
 *   +Y = Left
 *   +Z = Up
 *   Units = millimeters (mm), degrees (deg)
 *
 * Three.js scene frame (Y-up, right-handed):
 *   three = (x, z, -y)
 *   robotics = (three.x, -three.z, three.y)
 */

export type LegName = 'LF' | 'RF' | 'LM' | 'RM' | 'LR' | 'RR';
export type JointName = 'coxa' | 'femur' | 'tibia';

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface JointAnglesDeg {
  coxa: number;
  femur: number;
  tibia: number;
}

export interface JointLimitsDeg {
  coxa: [number, number];
  femur: [number, number];
  tibia: [number, number];
}

export interface LegConfig {
  index: number;
  name: LegName;
  label: string;
  isLeft: boolean;
  mount: Vec3;
  defaultCoxaAngleDeg: number;
  limits: JointLimitsDeg;
}

export const LEG_NAMES: readonly LegName[] = ['LF', 'RF', 'LM', 'RM', 'LR', 'RR'] as const;

export const LEG_LABELS: Record<LegName, string> = {
  LF: 'Delantera Izq (LF)',
  RF: 'Delantera Der (RF)',
  LM: 'Media Izq (LM)',
  RM: 'Media Der (RM)',
  LR: 'Trasera Izq (LR)',
  RR: 'Trasera Der (RR)',
};

// Verified mechanical link lengths (mm) from Configuration.h & mesh_manifest.json
export const COXA_LENGTH = 54.0;
export const FEMUR_LENGTH = 70.0;
export const TIBIA_LENGTH = 155.0;

// Verified body chassis geometry (mm) from base_inferior.stl & base_superior_rpi2.stl
export const COXA_OFFSET_X = 77.82;
export const COXA_OFFSET_Y = 54.49;
export const MIDDLE_COXA_OFFSET_Y = 78.0; // Verified bearing holes at (0, ±78.0), NOT 55!
export const PLATE_SPAN_Z = 54.5; // Vertical pivot-to-pivot span between lower and upper plates

// Default stance & gait parameters (mm) matching Configuration.h
export const DEFAULT_FOOT_DISTANCE = 120.0;
export const DEFAULT_FOOT_HEIGHT = -110.0;
export const DEFAULT_GAP = 30.0;

export const MAX_REACH_FEMUR_TIBIA = FEMUR_LENGTH + TIBIA_LENGTH; // 225 mm
export const MIN_REACH_FEMUR_TIBIA = Math.abs(TIBIA_LENGTH - FEMUR_LENGTH); // 85 mm

// Default coxa angles around +Z from +X (deg)
export const DEFAULT_COXA_ANGLES_DEG: readonly number[] = [
  45,   // LF
  -45,  // RF
  90,   // LM
  -90,  // RM
  135,  // LR
  -135, // RR
] as const;

// Mount positions in body frame (mm)
export const COXA_MOUNTS: readonly Vec3[] = [
  { x: COXA_OFFSET_X, y: COXA_OFFSET_Y, z: 0 },        // LF
  { x: COXA_OFFSET_X, y: -COXA_OFFSET_Y, z: 0 },       // RF
  { x: 0, y: MIDDLE_COXA_OFFSET_Y, z: 0 },             // LM
  { x: 0, y: -MIDDLE_COXA_OFFSET_Y, z: 0 },            // RM
  { x: -COXA_OFFSET_X, y: COXA_OFFSET_Y, z: 0 },       // LR
  { x: -COXA_OFFSET_X, y: -COXA_OFFSET_Y, z: 0 },      // RR
] as const;

// Signed joint limits matching Configuration.h (1/10 deg converted to deg)
export const LEFT_LIMITS: JointLimitsDeg = {
  coxa: [-45, 45],
  femur: [-100, 10],
  tibia: [-85, 85],
};

export const RIGHT_LIMITS: JointLimitsDeg = {
  coxa: [-45, 45],
  femur: [-10, 100],
  tibia: [-85, 85],
};

// Default firmware calibration center angles (aligned with firmware/config.h & antdroid_kinematics)
export const DEFAULT_SERVO_CENTER_DEG = {
  coxa: 90,
  leftFemur: 130,
  rightFemur: 50,
  tibia: 90,
} as const;

export const LEG_CONFIGS: readonly LegConfig[] = LEG_NAMES.map((name, index) => {
  const isLeft = index % 2 === 0;
  return {
    index,
    name,
    label: LEG_LABELS[name],
    isLeft,
    mount: COXA_MOUNTS[index],
    defaultCoxaAngleDeg: DEFAULT_COXA_ANGLES_DEG[index],
    limits: isLeft ? LEFT_LIMITS : RIGHT_LIMITS,
  };
});

// Stance presets from Configuration.h (BasicControlMode)
export interface StancePreset {
  id: 'low' | 'mid' | 'high';
  label: string;
  footHeight: number;
  footDistance: number;
}

export const STANCE_PRESETS: Record<'low' | 'mid' | 'high', StancePreset> = {
  low: { id: 'low', label: 'Bajo', footHeight: -80, footDistance: 150 },
  mid: { id: 'mid', label: 'Medio', footHeight: -110, footDistance: 120 },
  high: { id: 'high', label: 'Alto', footHeight: -150, footDistance: 120 },
};

// Gait sequences from hexapod.cpp (phase slot per leg [LF, RF, LM, RM, LR, RR])
export const GAIT_SEQUENCES = {
  tripod: [0, 1, 1, 0, 0, 1] as readonly number[],
  ripple: [0, 2, 3, 1, 2, 0] as readonly number[],
  wave: [0, 1, 2, 3, 4, 5] as readonly number[],
} as const;

export type GaitType = 'tripod' | 'ripple' | 'wave' | 'custom';
export type PoseType = 'stand' | 'attack' | 'say_hello' | 'calibration_zero';

// Special poses from hexapod.h (scaled by DEFAULT_FOOT_DISTANCE / DEFAULT_FOOT_HEIGHT)
const FD = DEFAULT_FOOT_DISTANCE;
const FH = DEFAULT_FOOT_HEIGHT;

export const ATTACK_POSE_LEG_TARGETS: readonly Vec3[] = [
  { x: FD * 1.75, y: FD * 0.5, z: FH * -1.27 },   // LF raised
  { x: FD * 1.75, y: -FD * 0.5, z: FH * -1.27 },  // RF raised
  { x: FD * 0.5, y: FD * 0.75, z: FH * 1.2 },     // LM braced low
  { x: FD * 0.5, y: -FD * 0.75, z: FH * 1.2 },    // RM braced low
  { x: FD * -1.33, y: FD * 0.33, z: FH * 0.72 },  // LR low back
  { x: FD * -1.33, y: -FD * 0.33, z: FH * 0.72 }, // RR low back
] as const;

export const SAY_HELLO_TARGETS = {
  a: { x: FD * 1.875, y: FD * 0.25, z: FH * -1.27 },
  b: { x: FD * 1.66, y: FD * 0.66, z: FH * -1.27 },
} as const;

// Physical MG996R reference speed (deg/s at ~6V)
export const MAX_SERVO_SPEED_DEG_S = 370;

export function degToRad(deg: number): number {
  return (deg * Math.PI) / 180;
}

export function radToDeg(rad: number): number {
  return (rad * 180) / Math.PI;
}

export function clamp(val: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, val));
}

export function wrapAngleDeg180(deg: number): number {
  let a = ((deg + 180) % 360 + 360) % 360 - 180;
  if (a === -180 && deg > 0) a = 180;
  return a;
}

/** Robotics (X fwd, Y left, Z up) -> Three.js (X fwd, Y up, Z right) */
export function toThreeVec3(v: Vec3): Vec3 {
  return { x: v.x, y: v.z, z: -v.y };
}

/** Three.js (X fwd, Y up, Z right) -> Robotics (X fwd, Y left, Z up) */
export function toRoboticsVec3(v: Vec3): Vec3 {
  return { x: v.x, y: -v.z, z: v.y };
}
