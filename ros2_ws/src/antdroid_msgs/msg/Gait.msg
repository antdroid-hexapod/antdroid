# Gait selection and step geometry parameters
uint8 GAIT_CUSTOM=0
uint8 GAIT_TRIPOD=1
uint8 GAIT_RIPPLE=2
uint8 GAIT_WAVE=3

uint8 gait_type
# Phase group index per leg [LF, RF, LM, RM, LR, RR] (used when gait_type == GAIT_CUSTOM)
uint8[6] sequence
float32 step_height_mm
float32 foot_distance_mm
float32 body_height_mm
