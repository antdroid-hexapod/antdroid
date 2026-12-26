"""Pure-Python unit tests for antdroid_kinematics.core (pytest & unittest compatible)."""

from __future__ import annotations

import math
import os
import sys
import unittest

# Allow direct execution from repository root without colcon install
_PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from antdroid_kinematics.core import (
    BalanceCommand,
    COXA_DEFAULT_DEG,
    COXA_MOUNTS_MM,
    GAIT_CUSTOM,
    GAIT_RIPPLE,
    GAIT_TRIPOD,
    GAIT_WAVE,
    GaitConfig,
    GaitEngine,
    HexapodController,
    JOINT_NAMES,
    LEG_NAMES,
    POSE_ATTACK,
    POSE_CALIBRATION_ZERO,
    POSE_HIGH,
    POSE_LOW,
    POSE_MID,
    POSE_SAY_HELLO,
    POSE_STAND,
    canonical_to_servo_tenths_deg,
    servo_tenths_deg_to_canonical,
    solve_leg_fk,
    solve_leg_ik,
)
from antdroid_kinematics.core.constants import (
    DEFAULT_FOOT_DISTANCE_MM,
    DEFAULT_FOOT_HEIGHT_MM,
    FEMUR_LENGTH_MM,
    TIBIA_LENGTH_MM,
)


class TestGeometryAndIK(unittest.TestCase):
    def test_verified_coxa_mounts_and_joint_names(self) -> None:
        self.assertEqual(len(LEG_NAMES), 6)
        self.assertEqual(len(JOINT_NAMES), 18)
        # MiddleCoxaOffsetY must be 78.0 mm (fixing legacy ROS 1 hexapod.cpp bug)
        self.assertAlmostEqual(COXA_MOUNTS_MM[2][1], 78.0, places=3)
        self.assertAlmostEqual(COXA_MOUNTS_MM[3][1], -78.0, places=3)
        self.assertAlmostEqual(COXA_MOUNTS_MM[0][0], 77.82, places=3)
        self.assertAlmostEqual(COXA_MOUNTS_MM[0][1], 54.49, places=3)

    def test_ik_fk_roundtrip_dense_workspace_all_legs(self) -> None:
        """Every reachable target across all 6 legs must round-trip IK<->FK under 0.1 mm."""
        checked = 0
        for leg_idx in range(6):
            base_ang = COXA_DEFAULT_DEG[leg_idx]
            for coxa_off in (-35.0, -15.0, 0.0, 15.0, 35.0):
                heading = math.radians(base_ang + coxa_off)
                for radius in (90.0, 120.0, 150.0, 180.0):
                    for z in (-150.0, -120.0, -90.0, -60.0):
                        tx = radius * math.cos(heading)
                        ty = radius * math.sin(heading)
                        res = solve_leg_ik(leg_idx, tx, ty, z)
                        if not res.valid:
                            continue
                        fx, fy, fz = solve_leg_fk(
                            leg_idx, res.coxa_deg, res.femur_deg, res.tibia_deg
                        )
                        err = math.sqrt((fx - tx) ** 2 + (fy - ty) ** 2 + (fz - z) ** 2)
                        self.assertLess(
                            err,
                            0.1,
                            f"leg={LEG_NAMES[leg_idx]} target=({tx:.1f},{ty:.1f},{z:.1f}) err={err:.4f}mm",
                        )
                        checked += 1
        self.assertGreater(checked, 200)

    def test_nominal_stance_ik_matches_leg_cpp_convention(self) -> None:
        for leg_idx in range(6):
            ang = math.radians(COXA_DEFAULT_DEG[leg_idx])
            tx = DEFAULT_FOOT_DISTANCE_MM * math.cos(ang)
            ty = DEFAULT_FOOT_DISTANCE_MM * math.sin(ang)
            res = solve_leg_ik(leg_idx, tx, ty, DEFAULT_FOOT_HEIGHT_MM)
            self.assertTrue(res.valid, res.error)
            self.assertAlmostEqual(res.coxa_deg, 0.0, places=3)
            self.assertAlmostEqual(res.femur_deg, 39.50, delta=0.1)
            self.assertAlmostEqual(res.tibia_deg, -35.07, delta=0.1)
            # Check left vs right servo polarity mirror
            c, f, t = res.servo_tenths_deg
            self.assertEqual(c, 0)
            if leg_idx in (0, 2, 4):
                self.assertLess(f, 0)
                self.assertGreater(t, 0)
            else:
                self.assertGreater(f, 0)
                self.assertLess(t, 0)

    def test_servo_tenths_roundtrip(self) -> None:
        for leg_idx in range(6):
            sample = (12.3, 35.6, -24.1)
            tenths = canonical_to_servo_tenths_deg(leg_idx, *sample)
            back = servo_tenths_deg_to_canonical(leg_idx, *tenths)
            for a, b in zip(sample, back):
                self.assertAlmostEqual(a, b, places=1)

    def test_unreachable_and_limit_detection(self) -> None:
        max_r = 54.0 + FEMUR_LENGTH_MM + TIBIA_LENGTH_MM
        far = solve_leg_ik(0, max_r + 25.0, max_r + 25.0, 0.0)
        self.assertFalse(far.valid)
        self.assertIn("unreachable_far", far.error)

        # Too close to femur pivot (hip_foot < |155 - 70| = 85 mm)
        near = solve_leg_ik(2, 0.0, 60.0, 0.0)
        self.assertFalse(near.valid)
        self.assertIn("unreachable_near", near.error)

        # Outside coxa yaw limit (+/-45 deg)
        over_coxa = solve_leg_ik(2, 120.0, 20.0, -110.0)
        self.assertFalse(over_coxa.valid)
        self.assertIn("coxa_limit", over_coxa.error)


class TestGaitBalanceAndPoses(unittest.TestCase):
    def test_tripod_ripple_wave_cycles_and_grounding(self) -> None:
        for gait_type, valid_grounded_counts in (
            (GAIT_TRIPOD, (3,)),
            (GAIT_RIPPLE, (4, 5)),
            (GAIT_WAVE, (5,)),
        ):
            engine = GaitEngine(GaitConfig(gait_type=gait_type))
            engine.set_velocity(60.0, 0.0, 0.0)
            swing_seen = [False] * 6
            for _ in range(50):
                state = engine.update(0.02)
                grounded = sum(1 for c in state.contacts if c)
                self.assertIn(grounded, valid_grounded_counts, f"gait={gait_type}")
                for i in range(6):
                    self.assertTrue(
                        state.ik_results[i].valid,
                        f"gait={gait_type} leg={LEG_NAMES[i]} err={state.ik_results[i].error}",
                    )
                    if state.contacts[i]:
                        # Grounded feet stay on floor z = -body_height_mm
                        self.assertAlmostEqual(
                            state.foot_positions_body_mm[i][2],
                            -engine.config.body_height_mm,
                            places=3,
                        )
                    else:
                        swing_seen[i] = True
                        self.assertGreaterEqual(
                            state.foot_positions_body_mm[i][2],
                            -engine.config.body_height_mm - 1e-6,
                        )
            self.assertTrue(all(swing_seen), f"not all legs swung in gait {gait_type}")

    def test_omnidirectional_and_yaw_turn(self) -> None:
        engine = GaitEngine()
        engine.set_velocity(40.0, 30.0, 0.4)
        for _ in range(25):
            state = engine.update(0.04)
            self.assertTrue(state.walking)
            self.assertTrue(all(r.valid for r in state.ik_results))

    def test_custom_gait(self) -> None:
        engine = GaitEngine()
        engine.set_gait(GAIT_CUSTOM, sequence=(0, 1, 2, 0, 1, 2))
        engine.set_velocity(50.0, 0.0, 0.0)
        state = engine.update(0.05)
        self.assertEqual(state.active_gait, GAIT_CUSTOM)
        self.assertEqual(sum(state.contacts), 4)

    def test_balance_transform_tilts_grounded_feet(self) -> None:
        engine = GaitEngine()
        engine.set_balance(BalanceCommand(pitch_deg=6.0, roll_deg=-5.0, offset_z_mm=5.0))
        state = engine.update(0.02)
        self.assertTrue(all(r.valid for r in state.ik_results))
        # Positive pitch raises front feet relative to rear feet in body frame
        lf_z = state.foot_positions_body_mm[0][2]
        lr_z = state.foot_positions_body_mm[4][2]
        self.assertGreater(lf_z, lr_z)
        # REP-103 negative roll tilts left side down, so grounded left foot rises in body frame
        lm_z = state.foot_positions_body_mm[2][2]
        rm_z = state.foot_positions_body_mm[3][2]
        self.assertGreater(lm_z, rm_z)

    def test_imu_stabilization_counters_tilt(self) -> None:
        base = GaitEngine(enable_imu_stabilization=False)
        base.set_imu_orientation(roll_rad=math.radians(8.0), pitch_rad=math.radians(6.0))
        s_off = base.update(0.02)

        stab = GaitEngine(enable_imu_stabilization=True, imu_gain=1.0)
        stab.set_imu_orientation(roll_rad=math.radians(8.0), pitch_rad=math.radians(6.0))
        s_on = stab.update(0.02)

        self.assertTrue(all(r.valid for r in s_on.ik_results))
        # Compensation changes leg heights asymmetrically across legs vs uncompensated
        max_diff = max(
            abs(s_on.foot_positions_body_mm[i][2] - s_off.foot_positions_body_mm[i][2])
            for i in range(6)
        )
        self.assertGreater(max_diff, 15.0)

    def test_stance_presets_and_special_poses(self) -> None:
        ctrl = HexapodController()

        for pose, expected_z in (
            (POSE_LOW, -80.0),
            (POSE_MID, -110.0),
            (POSE_HIGH, -150.0),
            (POSE_STAND, -110.0),
        ):
            ctrl.set_pose(pose)
            st = ctrl.update(0.02)
            self.assertTrue(all(st.ik_valid), f"pose={pose}")
            self.assertAlmostEqual(st.foot_positions_body_mm[0][2], expected_z, places=3)

        ctrl.set_pose(POSE_ATTACK)
        atk = ctrl.update(0.02)
        self.assertTrue(all(atk.ik_valid))
        self.assertGreater(atk.foot_positions_body_mm[0][2], 100.0)
        self.assertGreater(atk.foot_positions_body_mm[1][2], 100.0)

        ctrl.set_pose(POSE_SAY_HELLO)
        h1 = ctrl.update(0.0)
        h2 = ctrl.update(0.4)
        self.assertTrue(all(h1.ik_valid))
        self.assertTrue(all(h2.ik_valid))
        # LF leg waves between positions A and B
        self.assertNotAlmostEqual(
            h1.foot_positions_body_mm[0][1], h2.foot_positions_body_mm[0][1], places=1
        )

        ctrl.set_pose(POSE_CALIBRATION_ZERO)
        zero = ctrl.update(0.02)
        self.assertTrue(all(zero.ik_valid))
        self.assertEqual(zero.servo_targets_tenths_deg, (0,) * 18)
        self.assertEqual(zero.joint_positions_rad, (0.0,) * 18)


if __name__ == "__main__":
    unittest.main()
