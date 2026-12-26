import { describe, expect, it } from 'vitest';
import {
  COXA_LENGTH,
  COXA_MOUNTS,
  DEFAULT_FOOT_DISTANCE,
  DEFAULT_FOOT_HEIGHT,
  FEMUR_LENGTH,
  LEG_CONFIGS,
  LEG_NAMES,
  MIDDLE_COXA_OFFSET_Y,
  STANCE_PRESETS,
  TIBIA_LENGTH,
  ATTACK_POSE_LEG_TARGETS,
  SAY_HELLO_TARGETS,
  degToRad,
  toRoboticsVec3,
  toThreeVec3,
} from '../constants';
import {
  getDefaultFootInLegFrame,
  jointAnglesToServoDeg,
  solveLegFK,
  solveLegIK,
} from '../ik';
import {
  GaitEngine,
  computeConvexHull2D,
  polygonStabilityMargin,
} from '../gaitEngine';

function dist3(a: { x: number; y: number; z: number }, b: { x: number; y: number; z: number }) {
  return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

describe('AntDroid constants & coordinate conversion', () => {
  it('uses verified mechanical dimensions including MiddleCoxaOffsetY = 78 mm', () => {
    expect(COXA_LENGTH).toBe(54);
    expect(FEMUR_LENGTH).toBe(70);
    expect(TIBIA_LENGTH).toBe(155);
    expect(LEG_NAMES).toEqual(['LF', 'RF', 'LM', 'RM', 'LR', 'RR']);
    expect(MIDDLE_COXA_OFFSET_Y).toBe(78);
    expect(COXA_MOUNTS[2].y).toBe(78);
    expect(COXA_MOUNTS[3].y).toBe(-78);
    expect(COXA_MOUNTS[0].x).toBeCloseTo(77.82, 2);
    expect(COXA_MOUNTS[0].y).toBeCloseTo(54.49, 2);
  });

  it('round-trips robotics <-> Three.js coordinates cleanly', () => {
    const sample = { x: 120, y: -55.5, z: 42.25 };
    const t = toThreeVec3(sample);
    expect(t).toEqual({ x: 120, y: 42.25, z: 55.5 });
    expect(toRoboticsVec3(t)).toEqual(sample);
  });
});

describe('Analytical 3-DOF IK <-> FK round-trip', () => {
  it('achieves < 0.1 mm error across all 6 legs at stance presets', () => {
    const presets = [STANCE_PRESETS.low, STANCE_PRESETS.mid, STANCE_PRESETS.high];
    for (const preset of presets) {
      for (let i = 0; i < 6; i++) {
        const target = getDefaultFootInLegFrame(i, preset.footDistance, preset.footHeight);
        const ik = solveLegIK(i, target, true);
        expect(ik.ok, `Leg ${LEG_NAMES[i]} preset ${preset.id}: ${ik.error}`).toBe(true);

        const fk = solveLegFK(i, ik.angles);
        const err = dist3(fk.footTip, target);
        expect(err).toBeLessThan(0.1);

        // Link lengths must be exact
        expect(dist3(fk.coxaPivot, fk.femurPivot)).toBeCloseTo(COXA_LENGTH, 6);
        expect(dist3(fk.femurPivot, fk.tibiaPivot)).toBeCloseTo(FEMUR_LENGTH, 6);
        expect(dist3(fk.tibiaPivot, fk.footTip)).toBeCloseTo(TIBIA_LENGTH, 6);
      }
    }
  });

  it('achieves < 0.1 mm error across a dense workspace grid on all 6 legs', () => {
    const distances = [95, 110, 125, 145, 165, 185];
    const heights = [-160, -135, -110, -85, -60, -25];
    const yawOffsets = [-35, -15, 0, 15, 35];

    let checked = 0;
    for (let i = 0; i < 6; i++) {
      const baseDeg = LEG_CONFIGS[i].defaultCoxaAngleDeg;
      for (const r of distances) {
        for (const z of heights) {
          for (const dyaw of yawOffsets) {
            const rad = degToRad(baseDeg + dyaw);
            const target = { x: r * Math.cos(rad), y: r * Math.sin(rad), z };
            const ik = solveLegIK(i, target, false);
            if (!ik.outOfReach) {
              const fk = solveLegFK(i, ik.angles);
              expect(dist3(fk.footTip, target)).toBeLessThan(0.1);
              checked++;
            }
          }
        }
      }
    }
    expect(checked).toBeGreaterThan(500);
  });

  it('detects out-of-reach targets and joint limit violations', () => {
    // Far beyond 54 + 70 + 155 = 279 mm
    const far = { x: 250, y: 250, z: -100 };
    const ikFar = solveLegIK(0, far, true);
    expect(ikFar.ok).toBe(false);
    expect(ikFar.outOfReach).toBe(true);

    // Too close to coxa pivot
    const near = { x: 40, y: 40, z: 0 };
    const ikNear = solveLegIK(0, near, true);
    expect(ikNear.ok).toBe(false);
    expect(ikNear.outOfReach).toBe(true);

    // Coxa yaw violation (> 45 deg from LF default 45 deg)
    const badYaw = { x: 120, y: -40, z: -110 };
    const ikYaw = solveLegIK(0, badYaw, true);
    expect(ikYaw.ok).toBe(false);
    expect(ikYaw.limitViolation).toBe('coxa');
  });

  it('maps signed IK angles cleanly into valid [0, 180] servo angles', () => {
    for (let i = 0; i < 6; i++) {
      const target = getDefaultFootInLegFrame(i, DEFAULT_FOOT_DISTANCE, DEFAULT_FOOT_HEIGHT);
      const ik = solveLegIK(i, target, true);
      const srv = jointAnglesToServoDeg(i, ik.angles);
      expect(srv.coxa).toBeGreaterThan(0);
      expect(srv.coxa).toBeLessThan(180);
      expect(srv.femur).toBeGreaterThan(0);
      expect(srv.femur).toBeLessThan(180);
      expect(srv.tibia).toBeGreaterThan(0);
      expect(srv.tibia).toBeLessThan(180);
    }
  });

  it('validates Attack and SayHello targets are reachable within limits', () => {
    for (let i = 0; i < 6; i++) {
      const ik = solveLegIK(i, ATTACK_POSE_LEG_TARGETS[i], true);
      expect(ik.ok, `Attack leg ${LEG_NAMES[i]}: ${ik.error}`).toBe(true);
    }
    expect(solveLegIK(0, SAY_HELLO_TARGETS.a, true).ok).toBe(true);
    expect(solveLegIK(0, SAY_HELLO_TARGETS.b, true).ok).toBe(true);
  });
});

describe('GaitEngine locomotion, balance, and poses', () => {
  it('maintains expected stance counts for Tripod (3), Ripple (4-5), and Wave (5)', () => {
    const engine = new GaitEngine();
    engine.setCommand({ vx: 40, vy: 0, wz: 0 });

    // Tripod: exactly 3 legs in stance at any phase
    engine.setGaitType('tripod');
    for (let k = 0; k < 20; k++) {
      const st = engine.step(0.05);
      const stanceCount = st.legs.filter((l) => l.isStance).length;
      expect(stanceCount).toBe(3);
      expect(st.anyIKWarning).toBe(false);
    }

    // Ripple: 4 groups -> at least 4 legs in stance at any phase
    engine.setGaitType('ripple');
    for (let k = 0; k < 20; k++) {
      const st = engine.step(0.05);
      const stanceCount = st.legs.filter((l) => l.isStance).length;
      expect(stanceCount).toBeGreaterThanOrEqual(4);
    }

    // Wave: 6 groups -> exactly 5 legs in stance at any phase
    engine.setGaitType('wave');
    for (let k = 0; k < 24; k++) {
      const st = engine.step(0.05);
      const stanceCount = st.legs.filter((l) => l.isStance).length;
      expect(stanceCount).toBe(5);
    }
  });

  it('keeps grounded feet planted at world z ≈ 0 during walking and lifts swinging feet', () => {
    const engine = new GaitEngine();
    engine.setGaitType('tripod');
    engine.config.stepHeight = 30;
    engine.setCommand({ vx: 40, vy: 0, wz: 0 });

    let maxLift = 0;
    for (let k = 0; k < 60; k++) {
      const st = engine.step(0.025);
      for (const leg of st.legs) {
        if (leg.isStance) {
          expect(Math.abs(leg.footWorld.z)).toBeLessThan(1.5);
        } else {
          if (leg.footWorld.z > maxLift) maxLift = leg.footWorld.z;
        }
      }
    }
    expect(maxLift).toBeGreaterThan(22);
    expect(engine.getState().bodyPosWorld.x).toBeGreaterThan(40);
  });

  it('supports Custom gait sequence', () => {
    const engine = new GaitEngine();
    engine.setGaitType('custom', [0, 0, 1, 1, 2, 2]);
    expect(engine.getSequence()).toEqual([0, 0, 1, 1, 2, 2]);
    engine.setCommand({ vx: 30 });
    const st = engine.step(0.05);
    expect(st.legs.filter((l) => l.isStance).length).toBe(4);
  });

  it('keeps feet planted on ground when applying 3D Balance pitch/roll/yaw', () => {
    const engine = new GaitEngine();
    engine.setBalance({ pitchDeg: 8, rollDeg: -6, yawDeg: 10 });
    // Let smoother settle
    let st = engine.getState();
    for (let k = 0; k < 40; k++) {
      st = engine.step(0.04);
    }
    expect(st.anyIKWarning).toBe(false);
    for (const leg of st.legs) {
      expect(Math.abs(leg.footWorld.z)).toBeLessThan(1.5);
    }
    expect(st.stabilityMarginMm).toBeGreaterThan(0);
  });

  it('transitions into Attack, animated SayHello, and CalibrationZero poses', () => {
    const engine = new GaitEngine();

    // Attack: LF & RF raised well above ground
    engine.setPose('attack');
    let st = engine.getState();
    for (let k = 0; k < 40; k++) st = engine.step(0.04);
    expect(st.legs[0].footWorld.z).toBeGreaterThan(150);
    expect(st.legs[1].footWorld.z).toBeGreaterThan(150);

    // SayHello: LF foot animates back and forth
    engine.setPose('say_hello');
    const ySamples: number[] = [];
    for (let k = 0; k < 40; k++) {
      st = engine.step(0.05);
      if (k > 15) ySamples.push(st.legs[0].footWorld.y);
    }
    const yRange = Math.max(...ySamples) - Math.min(...ySamples);
    expect(yRange).toBeGreaterThan(25);

    // CalibrationZero: all joint angles -> 0°
    engine.setPose('calibration_zero');
    for (let k = 0; k < 40; k++) st = engine.step(0.05);
    for (const leg of st.legs) {
      expect(Math.abs(leg.angles.coxa)).toBeLessThan(0.5);
      expect(Math.abs(leg.angles.femur)).toBeLessThan(0.5);
      expect(Math.abs(leg.angles.tibia)).toBeLessThan(0.5);
    }
  });

  it('computes convex hull & stability margin accurately', () => {
    const square = [
      { x: -100, y: -100 },
      { x: 100, y: -100 },
      { x: 100, y: 100 },
      { x: -100, y: 100 },
      { x: 0, y: 0 }, // interior point must be excluded
    ];
    const hull = computeConvexHull2D(square);
    expect(hull.length).toBe(4);
    expect(polygonStabilityMargin({ x: 0, y: 0 }, hull)).toBeCloseTo(100, 3);
    expect(polygonStabilityMargin({ x: 150, y: 0 }, hull)).toBeLessThan(0);
  });
});
