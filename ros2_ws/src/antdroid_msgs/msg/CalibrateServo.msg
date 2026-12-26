# Calibration command for a single servo
# leg: 0..5 (LF, RF, LM, RM, LR, RR)
# joint: 0=coxa, 1=femur, 2=tibia
uint8 leg
uint8 joint
uint8 angle_deg
bool move_to_angle
