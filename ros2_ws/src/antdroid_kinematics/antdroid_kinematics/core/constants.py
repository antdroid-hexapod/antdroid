"""Verified mechanical constants, joint limits, gait patterns, and poses for AntDroid.

All lengths are in millimeters, angles in degrees unless suffixed with ``_rad``.
Coordinate system (canonical robotics frame, matching ROS REP-103 and Configuration.h):
  - +X: forward
  - +Y: left
  - +Z: up

Verified against ``hardware/meshes/mesh_manifest.json``:
  - Corner coxa mounts (LF/RF/LR/RR): (+/-77.82, +/-54.49) mm
  - Middle coxa mounts (LM/RM):       (0.0, +/-78.00) mm  (fixes ROS 1 hexapod.cpp bug of 55 mm)
  - Coxa / Femur / Tibia lengths:     54.0 / 70.0 / 155.0 mm
"""

from __future__ import annotations

from typing import Dict, Tuple

# Leg ordering (matches serial 'T' frame channels a0..a17 and URDF macros)
LEG_NAMES: Tuple[str, ...] = ("LF", "RF", "LM", "RM", "LR", "RR")
LEG_PREFIXES: Tuple[str, ...] = ("lf", "rf", "lm", "rm", "lr", "rr")
JOINT_SUFFIXES: Tuple[str, ...] = ("coxa_joint", "femur_joint", "tibia_joint")

# All 18 joint names matching antdroid_description/urdf/antdroid.urdf.xacro
JOINT_NAMES: Tuple[str, ...] = tuple(
    f"{prefix}_{suffix}" for prefix in LEG_PREFIXES for suffix in JOINT_SUFFIXES
)

# Link lengths (mm)
COXA_LENGTH_MM: float = 54.0
FEMUR_LENGTH_MM: float = 70.0
TIBIA_LENGTH_MM: float = 155.0

# Chassis coxa pivot mounts in base_link frame (mm), verified from STL bearing holes
CORNER_COXA_OFFSET_X_MM: float = 77.82
CORNER_COXA_OFFSET_Y_MM: float = 54.49
MIDDLE_COXA_OFFSET_Y_MM: float = 78.00
PLATE_BOSS_SPAN_MM: float = 54.50

COXA_MOUNTS_MM: Tuple[Tuple[float, float, float], ...] = (
    (CORNER_COXA_OFFSET_X_MM, CORNER_COXA_OFFSET_Y_MM, 0.0),    # 0: LF
    (CORNER_COXA_OFFSET_X_MM, -CORNER_COXA_OFFSET_Y_MM, 0.0),   # 1: RF
    (0.0, MIDDLE_COXA_OFFSET_Y_MM, 0.0),                         # 2: LM
    (0.0, -MIDDLE_COXA_OFFSET_Y_MM, 0.0),                        # 3: RM
    (-CORNER_COXA_OFFSET_X_MM, CORNER_COXA_OFFSET_Y_MM, 0.0),   # 4: LR
    (-CORNER_COXA_OFFSET_X_MM, -CORNER_COXA_OFFSET_Y_MM, 0.0),  # 5: RR
)

# Neutral radial heading of each leg relative to +X (degrees)
COXA_DEFAULT_DEG: Tuple[float, ...] = (45.0, -45.0, 90.0, -90.0, 135.0, -135.0)

# True for left-side legs (LF, LM, LR), False for right-side legs (RF, RM, RR)
IS_LEFT_LEG: Tuple[bool, ...] = (True, False, True, False, True, False)

# Canonical right-handed joint limits (degrees), matching Configuration.h & URDF:
#   - coxa:  0 deg = neutral heading; +deg = CCW from above. Limits [-45, +45]
#   - femur: 0 deg = horizontal; +deg = UP above horizontal. Limits [-10, +100]
#   - tibia: 0 deg = 90 deg L-shape (straight down when femur=0);
#            +deg = extended outward (interior angle > 90 deg). Limits [-85, +85]
COXA_MIN_DEG: float = -45.0
COXA_MAX_DEG: float = 45.0
FEMUR_MIN_DEG: float = -10.0
FEMUR_MAX_DEG: float = 100.0
TIBIA_MIN_DEG: float = -85.0
TIBIA_MAX_DEG: float = 85.0

# Default EEPROM neutral servo angles (matches firmware/antdroid_mega_driver)
DEFAULT_CALIBRATION_DEG: Tuple[int, ...] = (
    90, 130, 90,   # LF
    90, 50, 90,    # RF
    90, 130, 90,   # LM
    90, 50, 90,    # RM
    90, 130, 90,   # LR
    90, 50, 90,    # RR
)

# Hardware safety clamp on absolute servo angles (deg)
SERVO_ABS_MIN_DEG: float = 10.0
SERVO_ABS_MAX_DEG: float = 170.0

# Nominal stance defaults (matching Configuration.h)
DEFAULT_FOOT_DISTANCE_MM: float = 120.0
DEFAULT_FOOT_HEIGHT_MM: float = -110.0
DEFAULT_STEP_HEIGHT_MM: float = 30.0
DEFAULT_MAX_STRIDE_MM: float = 42.0
DEFAULT_MAX_YAW_STEP_DEG: float = 16.0
DEFAULT_CYCLE_PERIOD_S: float = 1.0

# Stance presets: (foot_distance_mm, body_height_mm)
STANCE_LOW: Tuple[float, float] = (150.0, 80.0)
STANCE_MID: Tuple[float, float] = (120.0, 110.0)
STANCE_HIGH: Tuple[float, float] = (120.0, 150.0)

# Gait constants (matching antdroid_msgs/msg/Gait.msg)
GAIT_CUSTOM: int = 0
GAIT_TRIPOD: int = 1
GAIT_RIPPLE: int = 2
GAIT_WAVE: int = 3

GAIT_SEQUENCES: Dict[int, Tuple[int, ...]] = {
    GAIT_TRIPOD: (0, 1, 1, 0, 0, 1),
    GAIT_RIPPLE: (0, 2, 3, 1, 2, 0),
    GAIT_WAVE: (0, 1, 2, 3, 4, 5),
}

# Pose constants (matching antdroid_msgs/msg/PoseCommand.msg)
POSE_STAND: int = 0
POSE_LOW: int = 1
POSE_MID: int = 2
POSE_HIGH: int = 3
POSE_ATTACK: int = 4
POSE_SAY_HELLO: int = 5
POSE_CALIBRATION_ZERO: int = 6

# Special pose foot positions in each leg-mount frame (mm), derived from hexapod.h
_FD = DEFAULT_FOOT_DISTANCE_MM
_FH = DEFAULT_FOOT_HEIGHT_MM

ATTACK_FOOT_POSITIONS_MM: Tuple[Tuple[float, float, float], ...] = (
    (_FD * 1.75, _FD * 0.50, _FH * -1.27),    # LF (raised aggressively)
    (_FD * 1.75, -_FD * 0.50, _FH * -1.27),   # RF (raised aggressively)
    (_FD * 0.50, _FD * 0.75, _FH * 1.20),     # LM (planted low)
    (_FD * 0.50, -_FD * 0.75, _FH * 1.20),    # RM (planted low)
    (_FD * -1.33, _FD * 0.33, _FH * 0.72),    # LR (crouched back)
    (_FD * -1.33, -_FD * 0.33, _FH * 0.72),   # RR (crouched back)
)

SAY_HELLO_POS_A_MM: Tuple[float, float, float] = (_FD * 1.875, _FD * 0.25, _FH * -1.27)
SAY_HELLO_POS_B_MM: Tuple[float, float, float] = (_FD * 1.66, _FD * 0.66, _FH * -1.27)
