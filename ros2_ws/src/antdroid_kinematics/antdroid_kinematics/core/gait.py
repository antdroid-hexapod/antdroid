"""Continuous time-stepped gait generator, balance transform, and pose engine."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import List, Optional, Sequence, Tuple

from .constants import (
    ATTACK_FOOT_POSITIONS_MM,
    COXA_DEFAULT_DEG,
    DEFAULT_CYCLE_PERIOD_S,
    DEFAULT_FOOT_DISTANCE_MM,
    DEFAULT_FOOT_HEIGHT_MM,
    DEFAULT_MAX_STRIDE_MM,
    DEFAULT_MAX_YAW_STEP_DEG,
    DEFAULT_STEP_HEIGHT_MM,
    GAIT_CUSTOM,
    GAIT_SEQUENCES,
    GAIT_TRIPOD,
    POSE_ATTACK,
    POSE_CALIBRATION_ZERO,
    POSE_HIGH,
    POSE_LOW,
    POSE_MID,
    POSE_SAY_HELLO,
    POSE_STAND,
    SAY_HELLO_POS_A_MM,
    SAY_HELLO_POS_B_MM,
    STANCE_HIGH,
    STANCE_LOW,
    STANCE_MID,
)
from .ik import IKResult, body_to_leg, leg_to_body, solve_leg_fk, solve_leg_ik


def _clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else (hi if value > hi else value)


def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def _rotation_matrix_zyx(
    roll_rad: float,
    pitch_rad: float,
    yaw_rad: float,
) -> Tuple[Tuple[float, float, float], ...]:
    """Return 3x3 body orientation matrix ``R = Rz(yaw) * Ry(pitch) * Rx(roll)``."""
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _apply_r_transpose(
    r: Tuple[Tuple[float, float, float], ...],
    v: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    """Compute ``R^T * v`` (world-to-body rotation for orthogonal ``R``)."""
    x, y, z = v
    return (
        r[0][0] * x + r[1][0] * y + r[2][0] * z,
        r[0][1] * x + r[1][1] * y + r[2][1] * z,
        r[0][2] * x + r[1][2] * y + r[2][2] * z,
    )


@dataclass
class GaitConfig:
    """Active gait type and foot trajectory parameters."""

    gait_type: int = GAIT_TRIPOD
    sequence: Optional[Tuple[int, ...]] = None
    step_height_mm: float = DEFAULT_STEP_HEIGHT_MM
    foot_distance_mm: float = DEFAULT_FOOT_DISTANCE_MM
    body_height_mm: float = -DEFAULT_FOOT_HEIGHT_MM
    cycle_period_s: float = DEFAULT_CYCLE_PERIOD_S
    max_stride_mm: float = DEFAULT_MAX_STRIDE_MM
    max_yaw_step_deg: float = DEFAULT_MAX_YAW_STEP_DEG

    def __post_init__(self) -> None:
        if self.sequence is None:
            self.sequence = GAIT_SEQUENCES.get(self.gait_type, GAIT_SEQUENCES[GAIT_TRIPOD])


@dataclass
class BalanceCommand:
    """Desired body attitude (degrees) and translation offset (mm)."""

    pitch_deg: float = 0.0
    roll_deg: float = 0.0
    yaw_deg: float = 0.0
    offset_x_mm: float = 0.0
    offset_y_mm: float = 0.0
    offset_z_mm: float = 0.0


@dataclass
class GaitState:
    """Output snapshot of one gait engine update step."""

    foot_positions_leg_mm: Tuple[Tuple[float, float, float], ...]
    foot_positions_body_mm: Tuple[Tuple[float, float, float], ...]
    contacts: Tuple[bool, ...]
    ik_results: Tuple[IKResult, ...]
    phase: float
    active_gait: int
    active_pose: int
    walking: bool


class GaitEngine:
    """Real-time hexapod gait generator with balance transform and IMU leveling."""

    def __init__(
        self,
        config: Optional[GaitConfig] = None,
        enable_imu_stabilization: bool = False,
        imu_gain: float = 1.0,
        imu_max_compensation_deg: float = 15.0,
    ) -> None:
        self.config: GaitConfig = config if config is not None else GaitConfig()
        self.balance: BalanceCommand = BalanceCommand()
        self.active_pose: int = POSE_STAND
        self.phase: float = 0.0

        # Velocity commands (normalized or physical mm/s, rad/s)
        self._vx_mm_s: float = 0.0
        self._vy_mm_s: float = 0.0
        self._wz_rad_s: float = 0.0

        # Optional IMU auto-leveling
        self.enable_imu_stabilization: bool = enable_imu_stabilization
        self.imu_gain: float = imu_gain
        self.imu_max_compensation_deg: float = imu_max_compensation_deg
        self._imu_roll_deg: float = 0.0
        self._imu_pitch_deg: float = 0.0

        # Special pose animation clock
        self._pose_time_s: float = 0.0

        # Single-leg direct command override
        self._move_leg_target: Optional[Tuple[int, Tuple[float, float, float]]] = None

        # Current smoothed foot positions in leg-mount frame for transitions
        self._current_feet_leg: List[Tuple[float, float, float]] = [
            self._neutral_foot_leg(i) for i in range(6)
        ]

    def _neutral_foot_leg(self, leg_index: int) -> Tuple[float, float, float]:
        angle_rad = math.radians(COXA_DEFAULT_DEG[leg_index])
        return (
            self.config.foot_distance_mm * math.cos(angle_rad),
            self.config.foot_distance_mm * math.sin(angle_rad),
            -self.config.body_height_mm,
        )

    def _num_groups(self) -> int:
        seq = self.config.sequence
        return max(seq) + 1 if seq else 1

    def set_velocity(self, vx_mm_s: float, vy_mm_s: float, wz_rad_s: float) -> None:
        """Set desired body velocity (mm/s, mm/s, rad/s)."""
        self._vx_mm_s = vx_mm_s
        self._vy_mm_s = vy_mm_s
        self._wz_rad_s = wz_rad_s
        if abs(vx_mm_s) > 1e-3 or abs(vy_mm_s) > 1e-3 or abs(wz_rad_s) > 1e-3:
            if self.active_pose in (POSE_ATTACK, POSE_SAY_HELLO, POSE_CALIBRATION_ZERO):
                self.active_pose = POSE_STAND
            self._move_leg_target = None

    def set_gait(
        self,
        gait_type: int,
        sequence: Optional[Sequence[int]] = None,
        step_height_mm: Optional[float] = None,
        foot_distance_mm: Optional[float] = None,
        body_height_mm: Optional[float] = None,
    ) -> None:
        """Switch gait pattern and optionally update step geometry."""
        if gait_type == GAIT_CUSTOM:
            if sequence is not None and len(sequence) == 6:
                self.config.sequence = tuple(max(0, int(v)) for v in sequence)
            self.config.gait_type = GAIT_CUSTOM
        elif gait_type in GAIT_SEQUENCES:
            self.config.gait_type = gait_type
            self.config.sequence = GAIT_SEQUENCES[gait_type]
        else:
            raise ValueError(f"Unsupported gait_type: {gait_type}")

        if step_height_mm is not None and step_height_mm > 0.0:
            self.config.step_height_mm = float(step_height_mm)
        if foot_distance_mm is not None and foot_distance_mm > 0.0:
            self.config.foot_distance_mm = float(foot_distance_mm)
        if body_height_mm is not None and body_height_mm > 0.0:
            self.config.body_height_mm = float(body_height_mm)

        self.phase = 0.0

    def set_balance(self, balance: BalanceCommand) -> None:
        """Set desired body balance attitude and translation offsets."""
        self.balance = BalanceCommand(
            pitch_deg=_clamp(balance.pitch_deg, -25.0, 25.0),
            roll_deg=_clamp(balance.roll_deg, -25.0, 25.0),
            yaw_deg=_clamp(balance.yaw_deg, -25.0, 25.0),
            offset_x_mm=_clamp(balance.offset_x_mm, -40.0, 40.0),
            offset_y_mm=_clamp(balance.offset_y_mm, -40.0, 40.0),
            offset_z_mm=_clamp(balance.offset_z_mm, -50.0, 50.0),
        )

    def set_pose(self, pose: int) -> None:
        """Select a stance preset or special pose."""
        self.active_pose = pose
        self._pose_time_s = 0.0
        self._move_leg_target = None

        if pose == POSE_LOW:
            self.config.foot_distance_mm, self.config.body_height_mm = STANCE_LOW
        elif pose in (POSE_MID, POSE_STAND):
            self.config.foot_distance_mm, self.config.body_height_mm = STANCE_MID
        elif pose == POSE_HIGH:
            self.config.foot_distance_mm, self.config.body_height_mm = STANCE_HIGH
        elif pose in (POSE_ATTACK, POSE_SAY_HELLO, POSE_CALIBRATION_ZERO):
            self._vx_mm_s = 0.0
            self._vy_mm_s = 0.0
            self._wz_rad_s = 0.0
        else:
            raise ValueError(f"Unsupported pose: {pose}")

    def set_imu_orientation(self, roll_rad: float, pitch_rad: float) -> None:
        """Feed measured body roll/pitch (radians) for optional auto-leveling."""
        self._imu_roll_deg = math.degrees(roll_rad)
        self._imu_pitch_deg = math.degrees(pitch_rad)

    def set_move_leg(self, leg_index: int, x_mm: float, y_mm: float, z_mm: float) -> None:
        """Override a single leg target in leg-mount frame (mm)."""
        if not 0 <= leg_index < 6:
            raise ValueError(f"leg_index must be in [0, 5], got {leg_index}")
        self._move_leg_target = (leg_index, (float(x_mm), float(y_mm), float(z_mm)))

    def _effective_balance(self) -> BalanceCommand:
        roll = self.balance.roll_deg
        pitch = self.balance.pitch_deg
        if self.enable_imu_stabilization:
            comp_roll = _clamp(
                -self._imu_roll_deg * self.imu_gain,
                -self.imu_max_compensation_deg,
                self.imu_max_compensation_deg,
            )
            comp_pitch = _clamp(
                -self._imu_pitch_deg * self.imu_gain,
                -self.imu_max_compensation_deg,
                self.imu_max_compensation_deg,
            )
            roll = _clamp(roll + comp_roll, -25.0, 25.0)
            pitch = _clamp(pitch + comp_pitch, -25.0, 25.0)
        return BalanceCommand(
            pitch_deg=pitch,
            roll_deg=roll,
            yaw_deg=self.balance.yaw_deg,
            offset_x_mm=self.balance.offset_x_mm,
            offset_y_mm=self.balance.offset_y_mm,
            offset_z_mm=self.balance.offset_z_mm,
        )

    def _apply_body_balance_to_foot(
        self,
        leg_index: int,
        world_foot_body_mm: Tuple[float, float, float],
        bal: BalanceCommand,
    ) -> Tuple[float, float, float]:
        """Transform a ground-fixed foot position (in nominal body frame) into tilted body frame.

        To tilt the body by ``(roll, pitch, yaw)`` and translate it by ``(ox, oy, oz)`` while
        keeping grounded feet planted on the world floor, each foot relative to the shifted body
        becomes: ``p_body_new = R^T * (p_world - offset)``.
        """
        r = _rotation_matrix_zyx(
            math.radians(bal.roll_deg),
            math.radians(bal.pitch_deg),
            math.radians(bal.yaw_deg),
        )
        shifted = (
            world_foot_body_mm[0] - bal.offset_x_mm,
            world_foot_body_mm[1] - bal.offset_y_mm,
            world_foot_body_mm[2] - bal.offset_z_mm,
        )
        rotated_body = _apply_r_transpose(r, shifted)
        return body_to_leg(leg_index, rotated_body[0], rotated_body[1], rotated_body[2])

    def update(self, dt: float) -> GaitState:
        """Advance the gait engine by ``dt`` seconds and return foot positions + IK."""
        dt = max(0.0, float(dt))
        self._pose_time_s += dt

        # Calibration zero pose: exact canonical (0, 0, 0) on every leg
        if self.active_pose == POSE_CALIBRATION_ZERO:
            zero_ik = IKResult(
                coxa_deg=0.0,
                femur_deg=0.0,
                tibia_deg=0.0,
                coxa_rad=0.0,
                femur_rad=0.0,
                tibia_rad=0.0,
                servo_tenths_deg=(0, 0, 0),
                valid=True,
                error="",
            )
            ik_results = tuple(zero_ik for _ in range(6))
            feet_leg = tuple(solve_leg_fk(i, 0.0, 0.0, 0.0) for i in range(6))
            feet_body = tuple(leg_to_body(i, *feet_leg[i]) for i in range(6))
            return GaitState(
                foot_positions_leg_mm=feet_leg,
                foot_positions_body_mm=feet_body,
                contacts=(True,) * 6,
                ik_results=ik_results,
                phase=self.phase,
                active_gait=self.config.gait_type,
                active_pose=self.active_pose,
                walking=False,
            )

        # Attack pose (fixed dramatic stance)
        if self.active_pose == POSE_ATTACK:
            feet_leg = ATTACK_FOOT_POSITIONS_MM
            feet_body = tuple(leg_to_body(i, *feet_leg[i]) for i in range(6))
            ik_results = tuple(solve_leg_ik(i, *feet_leg[i]) for i in range(6))
            return GaitState(
                foot_positions_leg_mm=feet_leg,
                foot_positions_body_mm=feet_body,
                contacts=(False, False, True, True, True, True),
                ik_results=ik_results,
                phase=self.phase,
                active_gait=self.config.gait_type,
                active_pose=self.active_pose,
                walking=False,
            )

        # Say Hello pose (animated wave on LF leg, other 5 planted)
        if self.active_pose == POSE_SAY_HELLO:
            wave_s = 0.5 * (1.0 - math.cos(2.0 * math.pi * 1.25 * self._pose_time_s))
            lf_pos = (
                _lerp(SAY_HELLO_POS_A_MM[0], SAY_HELLO_POS_B_MM[0], wave_s),
                _lerp(SAY_HELLO_POS_A_MM[1], SAY_HELLO_POS_B_MM[1], wave_s),
                _lerp(SAY_HELLO_POS_A_MM[2], SAY_HELLO_POS_B_MM[2], wave_s),
            )
            feet_leg_list = [self._neutral_foot_leg(i) for i in range(6)]
            feet_leg_list[0] = lf_pos
            feet_leg = tuple(feet_leg_list)
            feet_body = tuple(leg_to_body(i, *feet_leg[i]) for i in range(6))
            ik_results = tuple(solve_leg_ik(i, *feet_leg[i]) for i in range(6))
            return GaitState(
                foot_positions_leg_mm=feet_leg,
                foot_positions_body_mm=feet_body,
                contacts=(False, True, True, True, True, True),
                ik_results=ik_results,
                phase=self.phase,
                active_gait=self.config.gait_type,
                active_pose=self.active_pose,
                walking=False,
            )

        # Normal walking / standing / balance mode
        walking = (
            abs(self._vx_mm_s) > 1e-3
            or abs(self._vy_mm_s) > 1e-3
            or abs(self._wz_rad_s) > 1e-3
        )
        period = max(0.2, self.config.cycle_period_s)
        if walking:
            self.phase = (self.phase + dt / period) % 1.0
        else:
            self.phase = 0.0

        num_groups = max(1, self._num_groups())
        swing_frac = 1.0 / num_groups if num_groups > 1 else 0.5
        stance_frac = 1.0 - swing_frac

        # Stride per cycle clamped cleanly to workspace
        half_dx = _clamp(0.5 * self._vx_mm_s * period, -self.config.max_stride_mm, self.config.max_stride_mm)
        half_dy = _clamp(0.5 * self._vy_mm_s * period, -self.config.max_stride_mm, self.config.max_stride_mm)
        max_yaw_rad = math.radians(self.config.max_yaw_step_deg)
        half_dyaw = _clamp(0.5 * self._wz_rad_s * period, -max_yaw_rad, max_yaw_rad)

        bal = self._effective_balance()
        feet_leg_out: List[Tuple[float, float, float]] = []
        feet_body_out: List[Tuple[float, float, float]] = []
        contacts_out: List[bool] = []
        ik_out: List[IKResult] = []

        for leg_idx in range(6):
            neutral_leg = self._neutral_foot_leg(leg_idx)
            neutral_body = leg_to_body(leg_idx, *neutral_leg)

            if walking and num_groups > 1:
                group = self.config.sequence[leg_idx] % num_groups
                leg_phase = (self.phase - group / num_groups) % 1.0

                if leg_phase < swing_frac:
                    # Swing phase: cycloidal horizontal progress + sinusoidal lift
                    s = leg_phase / swing_frac
                    u = s - math.sin(2.0 * math.pi * s) / (2.0 * math.pi)
                    frac = -1.0 + 2.0 * u  # -1 -> +1 (moves foot forward in body frame)
                    lift = self.config.step_height_mm * math.sin(math.pi * s)
                    in_contact = False
                else:
                    # Stance phase: linear sweep +1 -> -1 (pushes body forward)
                    s = (leg_phase - swing_frac) / max(stance_frac, 1e-6)
                    frac = 1.0 - 2.0 * s
                    lift = 0.0
                    in_contact = True

                # Combine linear translation and yaw rotation around body origin
                yaw_angle = frac * half_dyaw
                cy, sy = math.cos(yaw_angle), math.sin(yaw_angle)
                rx = neutral_body[0] * cy - neutral_body[1] * sy
                ry = neutral_body[0] * sy + neutral_body[1] * cy

                world_body = (
                    rx + frac * half_dx,
                    ry + frac * half_dy,
                    neutral_body[2] + lift,
                )
            else:
                world_body = neutral_body
                in_contact = True

            target_leg = self._apply_body_balance_to_foot(leg_idx, world_body, bal)

            # Optional direct single-leg override
            if self._move_leg_target is not None and self._move_leg_target[0] == leg_idx:
                target_leg = self._move_leg_target[1]
                in_contact = False

            self._current_feet_leg[leg_idx] = target_leg
            feet_leg_out.append(target_leg)
            feet_body_out.append(leg_to_body(leg_idx, *target_leg))
            contacts_out.append(in_contact)
            ik_out.append(solve_leg_ik(leg_idx, *target_leg))

        return GaitState(
            foot_positions_leg_mm=tuple(feet_leg_out),
            foot_positions_body_mm=tuple(feet_body_out),
            contacts=tuple(contacts_out),
            ik_results=tuple(ik_out),
            phase=self.phase,
            active_gait=self.config.gait_type,
            active_pose=self.active_pose,
            walking=walking,
        )
