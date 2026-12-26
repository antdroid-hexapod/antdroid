"""Analytical 3-DOF IK and FK for the AntDroid hexapod (float64, pure Python).

Sign convention
---------------
Canonical right-handed joint angles (used by URDF and ``/joint_states``):
  - Frame: leg-mount frame centered at the vertical coxa pivot, ``+X`` forward,
    ``+Y`` left, ``+Z`` up (mm).
  - ``coxa_deg``:  heading offset from ``COXA_DEFAULT_DEG[leg]``; ``+`` rotates CCW from top.
                   Limits: ``[-45, +45]`` deg.
  - ``femur_deg``: elevation above horizontal; ``+`` raises femur UP (``+Z``).
                   Limits: ``[-10, +100]`` deg.
  - ``tibia_deg``: ``interior_angle - 90 deg``; ``0`` is a 90 deg L-shape (tibia straight down
                   when ``femur_deg == 0``), ``+`` extends tibia outward.
                   Limits: ``[-85, +85]`` deg.

Hardware servo mapping (``/antdroid/servo_targets``, relative to EEPROM neutral, tenths of deg),
matching ``antdroid-indigo-devel/antdroid_antfirm/firmware/leg.cpp`` verbatim:
  - Coxa (all 6 legs):  ``servo_coxa  = -coxa_deg``
  - Left  (LF, LM, LR): ``servo_femur = -femur_deg``, ``servo_tibia = -tibia_deg``
  - Right (RF, RM, RR): ``servo_femur = +femur_deg``, ``servo_tibia = +tibia_deg``
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Tuple

from .constants import (
    COXA_DEFAULT_DEG,
    COXA_LENGTH_MM,
    COXA_MAX_DEG,
    COXA_MIN_DEG,
    COXA_MOUNTS_MM,
    FEMUR_LENGTH_MM,
    FEMUR_MAX_DEG,
    FEMUR_MIN_DEG,
    IS_LEFT_LEG,
    TIBIA_LENGTH_MM,
    TIBIA_MAX_DEG,
    TIBIA_MIN_DEG,
)


@dataclass(frozen=True)
class IKResult:
    """Result of an analytical 3-DOF leg IK calculation."""

    coxa_deg: float
    femur_deg: float
    tibia_deg: float
    coxa_rad: float
    femur_rad: float
    tibia_rad: float
    servo_tenths_deg: Tuple[int, int, int]
    valid: bool
    error: str = ""


def _wrap_deg_180(angle_deg: float) -> float:
    """Wrap an angle in degrees into ``(-180, 180]``."""
    wrapped = (angle_deg + 180.0) % 360.0 - 180.0
    if wrapped == -180.0:
        return 180.0
    return wrapped


def _clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else (hi if value > hi else value)


def canonical_to_servo_tenths_deg(
    leg_index: int,
    coxa_deg: float,
    femur_deg: float,
    tibia_deg: float,
) -> Tuple[int, int, int]:
    """Convert canonical joint angles (deg) to hardware servo tenths-of-degree."""
    if not 0 <= leg_index < 6:
        raise ValueError(f"leg_index must be in [0, 5], got {leg_index}")

    servo_coxa = -coxa_deg
    if IS_LEFT_LEG[leg_index]:
        servo_femur = -femur_deg
        servo_tibia = -tibia_deg
    else:
        servo_femur = femur_deg
        servo_tibia = tibia_deg

    return (
        int(round(servo_coxa * 10.0)),
        int(round(servo_femur * 10.0)),
        int(round(servo_tibia * 10.0)),
    )


def servo_tenths_deg_to_canonical(
    leg_index: int,
    coxa_tenths: int,
    femur_tenths: int,
    tibia_tenths: int,
) -> Tuple[float, float, float]:
    """Convert hardware servo tenths-of-degree back to canonical angles (deg)."""
    if not 0 <= leg_index < 6:
        raise ValueError(f"leg_index must be in [0, 5], got {leg_index}")

    coxa_deg = -coxa_tenths / 10.0
    if IS_LEFT_LEG[leg_index]:
        femur_deg = -femur_tenths / 10.0
        tibia_deg = -tibia_tenths / 10.0
    else:
        femur_deg = femur_tenths / 10.0
        tibia_deg = tibia_tenths / 10.0

    return (coxa_deg, femur_deg, tibia_deg)


def leg_to_body(
    leg_index: int,
    x_mm: float,
    y_mm: float,
    z_mm: float,
) -> Tuple[float, float, float]:
    """Transform a point from leg-mount frame to body (``base_link``) frame."""
    mx, my, mz = COXA_MOUNTS_MM[leg_index]
    return (x_mm + mx, y_mm + my, z_mm + mz)


def body_to_leg(
    leg_index: int,
    bx_mm: float,
    by_mm: float,
    bz_mm: float,
) -> Tuple[float, float, float]:
    """Transform a point from body (``base_link``) frame to leg-mount frame."""
    mx, my, mz = COXA_MOUNTS_MM[leg_index]
    return (bx_mm - mx, by_mm - my, bz_mm - mz)


def solve_leg_fk(
    leg_index: int,
    coxa_deg: float,
    femur_deg: float,
    tibia_deg: float,
) -> Tuple[float, float, float]:
    """Compute foot position ``(x_mm, y_mm, z_mm)`` in leg-mount frame from canonical angles."""
    if not 0 <= leg_index < 6:
        raise ValueError(f"leg_index must be in [0, 5], got {leg_index}")

    heading_rad = math.radians(COXA_DEFAULT_DEG[leg_index] + coxa_deg)
    femur_rad = math.radians(femur_deg)
    # tibia_deg = interior_angle - 90 deg; tibia elevation = femur_deg - (180 - interior_angle)
    tibia_elev_rad = math.radians(femur_deg - 90.0 + tibia_deg)

    radial = (
        COXA_LENGTH_MM
        + FEMUR_LENGTH_MM * math.cos(femur_rad)
        + TIBIA_LENGTH_MM * math.cos(tibia_elev_rad)
    )
    z = FEMUR_LENGTH_MM * math.sin(femur_rad) + TIBIA_LENGTH_MM * math.sin(tibia_elev_rad)

    x = radial * math.cos(heading_rad)
    y = radial * math.sin(heading_rad)
    return (x, y, z)


def solve_leg_ik(
    leg_index: int,
    x_mm: float,
    y_mm: float,
    z_mm: float,
) -> IKResult:
    """Solve analytical 3-DOF IK for a foot target in leg-mount coordinates (mm)."""
    if not 0 <= leg_index < 6:
        raise ValueError(f"leg_index must be in [0, 5], got {leg_index}")

    error = ""
    xy_dist = math.hypot(x_mm, y_mm)

    if xy_dist < 1e-6:
        coxa_deg = 0.0
        error = "singularity_at_coxa_axis"
    else:
        heading_deg = math.degrees(math.atan2(y_mm, x_mm))
        coxa_deg = _wrap_deg_180(heading_deg - COXA_DEFAULT_DEG[leg_index])

    # Horizontal reach from femur pivot (may be negative if target is inside coxa radius)
    r = xy_dist - COXA_LENGTH_MM
    hip_foot = math.hypot(r, z_mm)

    max_reach = FEMUR_LENGTH_MM + TIBIA_LENGTH_MM
    min_reach = abs(TIBIA_LENGTH_MM - FEMUR_LENGTH_MM)

    if hip_foot > max_reach + 1e-9:
        error = f"unreachable_far: d={hip_foot:.2f} > max={max_reach:.2f}"
    elif hip_foot < min_reach - 1e-9:
        error = f"unreachable_near: d={hip_foot:.2f} < min={min_reach:.2f}"

    d_clamped = _clamp(hip_foot, min_reach + 1e-9, max_reach - 1e-9)

    # Interior angle at hip between femur and hip-to-foot segment
    cos_alpha = (
        FEMUR_LENGTH_MM * FEMUR_LENGTH_MM
        + d_clamped * d_clamped
        - TIBIA_LENGTH_MM * TIBIA_LENGTH_MM
    ) / (2.0 * FEMUR_LENGTH_MM * d_clamped)
    alpha_rad = math.acos(_clamp(cos_alpha, -1.0, 1.0))

    # Elevation of femur above horizontal (+Z)
    femur_deg = math.degrees(math.atan2(z_mm, r) + alpha_rad)

    # Interior angle at knee between femur and tibia (180 deg = straight, 90 deg = L-shape)
    cos_beta = (
        FEMUR_LENGTH_MM * FEMUR_LENGTH_MM
        + TIBIA_LENGTH_MM * TIBIA_LENGTH_MM
        - d_clamped * d_clamped
    ) / (2.0 * FEMUR_LENGTH_MM * TIBIA_LENGTH_MM)
    beta_deg = math.degrees(math.acos(_clamp(cos_beta, -1.0, 1.0)))
    tibia_deg = beta_deg - 90.0

    # Check joint limits
    eps = 1e-6
    if not error:
        if coxa_deg < COXA_MIN_DEG - eps or coxa_deg > COXA_MAX_DEG + eps:
            error = f"coxa_limit: {coxa_deg:.2f} not in [{COXA_MIN_DEG}, {COXA_MAX_DEG}]"
        elif femur_deg < FEMUR_MIN_DEG - eps or femur_deg > FEMUR_MAX_DEG + eps:
            error = f"femur_limit: {femur_deg:.2f} not in [{FEMUR_MIN_DEG}, {FEMUR_MAX_DEG}]"
        elif tibia_deg < TIBIA_MIN_DEG - eps or tibia_deg > TIBIA_MAX_DEG + eps:
            error = f"tibia_limit: {tibia_deg:.2f} not in [{TIBIA_MIN_DEG}, {TIBIA_MAX_DEG}]"

    # When invalid due to reach/limits, clamp returned angles safely
    valid = error == ""
    coxa_out = _clamp(coxa_deg, COXA_MIN_DEG, COXA_MAX_DEG) if not valid else coxa_deg
    femur_out = _clamp(femur_deg, FEMUR_MIN_DEG, FEMUR_MAX_DEG) if not valid else femur_deg
    tibia_out = _clamp(tibia_deg, TIBIA_MIN_DEG, TIBIA_MAX_DEG) if not valid else tibia_deg

    return IKResult(
        coxa_deg=coxa_out,
        femur_deg=femur_out,
        tibia_deg=tibia_out,
        coxa_rad=math.radians(coxa_out),
        femur_rad=math.radians(femur_out),
        tibia_rad=math.radians(tibia_out),
        servo_tenths_deg=canonical_to_servo_tenths_deg(leg_index, coxa_out, femur_out, tibia_out),
        valid=valid,
        error=error,
    )
