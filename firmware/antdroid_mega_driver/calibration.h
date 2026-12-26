#ifndef ANTDROID_CALIBRATION_H
#define ANTDROID_CALIBRATION_H

#include <Arduino.h>
#include "config.h"

// EEPROM layout:
//   Addresses 0..17 : uint8_t neutral angle (degrees, clamped [10, 170]) per servo
//   Address   25    : uint8_t magic validity flag (192 / 0xC0)
// Matches the legacy Antfirm EEPROM address map for backward compatibility.
#define CALIB_EEPROM_BASE_ADDR   0
#define CALIB_VALID_MAGIC_ADDR   25
#define CALIB_VALID_MAGIC_VALUE  192

void calibrationInit(uint8_t offsets[NUM_SERVOS], bool* isCalibrated);
void calibrationLoadDefaults(uint8_t offsets[NUM_SERVOS]);
bool calibrationSaveServo(uint8_t leg, uint8_t joint, uint8_t angleDeg, uint8_t offsets[NUM_SERVOS]);
void calibrationMarkValid(bool* isCalibrated);
bool calibrationCheckValid(void);

#endif  // ANTDROID_CALIBRATION_H
