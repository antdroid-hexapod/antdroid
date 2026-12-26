# Synchronized 18-servo targets relative to EEPROM-calibrated neutral
# Order: [LF(C,F,T), RF(C,F,T), LM(C,F,T), RM(C,F,T), LR(C,F,T), RR(C,F,T)]
# Units: tenths of a degree (matches serial 'T,<dur_ms>,<a0>,...,<a17>' frame)
std_msgs/Header header
uint16 duration_ms
int16[18] angles_tenths_deg
