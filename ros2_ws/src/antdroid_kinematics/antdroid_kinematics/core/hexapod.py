"""High-level hexapod controller wrapping GaitEngine and outputting ROS-ready arrays."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

from .constants import JOINT_NAMES
from .gait import BalanceCommand, GaitConfig, GaitEngine, GaitState


@dataclass(frozen=True)
class HexapodState:
    """Synchronized 18-DOF state ready for ``/joint_states`` and ``/antdroid/servo_targets``."""

    joint_names: Tuple[str, ...]
    joint_positions_rad: Tuple[float, ...]
    servo_targets_tenths_deg: Tuple[int, ...]
    foot_positions_body_mm: Tuple[Tuple[float, float, float], ...]
    contacts: Tuple[bool, ...]
    ik_valid: Tuple[bool, ...]
    active_gait: int
    active_pose: int
    walking: bool
    phase: float


class HexapodController:
    """Facade combining ``GaitEngine`` with joint/servo packing."""

    def __init__(
        self,
        config: Optional[GaitConfig] = None,
        enable_imu_stabilization: bool = False,
        imu_gain: float = 1.0,
        imu_max_compensation_deg: float = 15.0,
    ) -> None:
        self.gait = GaitEngine(
            config=config,
            enable_imu_stabilization=enable_imu_stabilization,
            imu_gain=imu_gain,
            imu_max_compensation_deg=imu_max_compensation_deg,
        )

    def set_velocity(self, vx_mm_s: float, vy_mm_s: float, wz_rad_s: float) -> None:
        self.gait.set_velocity(vx_mm_s, vy_mm_s, wz_rad_s)

    def set_gait(
        self,
        gait_type: int,
        sequence: Optional[Sequence[int]] = None,
        step_height_mm: Optional[float] = None,
        foot_distance_mm: Optional[float] = None,
        body_height_mm: Optional[float] = None,
    ) -> None:
        self.gait.set_gait(
            gait_type=gait_type,
            sequence=sequence,
            step_height_mm=step_height_mm,
            foot_distance_mm=foot_distance_mm,
            body_height_mm=body_height_mm,
        )

    def set_balance(self, balance: BalanceCommand) -> None:
        self.gait.set_balance(balance)

    def set_pose(self, pose: int) -> None:
        self.gait.set_pose(pose)

    def set_move_leg(self, leg_index: int, x_mm: float, y_mm: float, z_mm: float) -> None:
        self.gait.set_move_leg(leg_index, x_mm, y_mm, z_mm)

    def set_imu_orientation(self, roll_rad: float, pitch_rad: float) -> None:
        self.gait.set_imu_orientation(roll_rad, pitch_rad)

    def update(self, dt: float) -> HexapodState:
        gait_state: GaitState = self.gait.update(dt)

        joint_rad = []
        servo_tenths = []
        ik_valid = []
        for res in gait_state.ik_results:
            joint_rad.extend((res.coxa_rad, res.femur_rad, res.tibia_rad))
            servo_tenths.extend(res.servo_tenths_deg)
            ik_valid.append(res.valid)

        return HexapodState(
            joint_names=JOINT_NAMES,
            joint_positions_rad=tuple(joint_rad),
            servo_targets_tenths_deg=tuple(servo_tenths),
            foot_positions_body_mm=gait_state.foot_positions_body_mm,
            contacts=gait_state.contacts,
            ik_valid=tuple(ik_valid),
            active_gait=gait_state.active_gait,
            active_pose=gait_state.active_pose,
            walking=gait_state.walking,
            phase=gait_state.phase,
        )
