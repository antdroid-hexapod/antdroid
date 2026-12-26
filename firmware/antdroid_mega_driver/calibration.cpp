#include "calibration.h"

#include <avr/eeprom.h>

static uint8_t defaultNeutralForChannel(uint8_t channel) {
    const uint8_t leg = channel / JOINTS_PER_LEG;
    const uint8_t joint = channel % JOINTS_PER_LEG;

    if (joint == 0) {
        return DEFAULT_COXA_NEUTRAL_DEG;
    }
    if (joint == 1) {
        // Legs 0 (LF), 2 (LM), 4 (LR) are Left side; 1 (RF), 3 (RM), 5 (RR) are Right side.
        return (leg % 2 == 0) ? DEFAULT_LEFT_FEMUR_NEUTRAL_DEG : DEFAULT_RIGHT_FEMUR_NEUTRAL_DEG;
    }
    return DEFAULT_TIBIA_NEUTRAL_DEG;
}

static uint8_t clampAngleDeg(uint8_t angleDeg) {
    if (angleDeg < SERVO_ANGLE_MIN_DEG) {
        return SERVO_ANGLE_MIN_DEG;
    }
    if (angleDeg > SERVO_ANGLE_MAX_DEG) {
        return SERVO_ANGLE_MAX_DEG;
    }
    return angleDeg;
}

void calibrationLoadDefaults(uint8_t offsets[NUM_SERVOS]) {
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        offsets[i] = defaultNeutralForChannel(i);
    }
}

bool calibrationCheckValid(void) {
    return eeprom_read_byte((const uint8_t*)CALIB_VALID_MAGIC_ADDR) == CALIB_VALID_MAGIC_VALUE;
}

void calibrationMarkValid(bool* isCalibrated) {
    if (eeprom_read_byte((const uint8_t*)CALIB_VALID_MAGIC_ADDR) != CALIB_VALID_MAGIC_VALUE) {
        eeprom_write_byte((uint8_t*)CALIB_VALID_MAGIC_ADDR, CALIB_VALID_MAGIC_VALUE);
    }
    if (isCalibrated != NULL) {
        *isCalibrated = true;
    }
}

void calibrationInit(uint8_t offsets[NUM_SERVOS], bool* isCalibrated) {
    const bool valid = calibrationCheckValid();
    if (isCalibrated != NULL) {
        *isCalibrated = valid;
    }

    if (valid) {
        for (uint8_t i = 0; i < NUM_SERVOS; i++) {
            const uint8_t raw = eeprom_read_byte((const uint8_t*)(CALIB_EEPROM_BASE_ADDR + i));
            if (raw >= SERVO_ANGLE_MIN_DEG && raw <= SERVO_ANGLE_MAX_DEG) {
                offsets[i] = raw;
            } else {
                offsets[i] = defaultNeutralForChannel(i);
            }
        }
    } else {
        calibrationLoadDefaults(offsets);
    }
}

bool calibrationSaveServo(uint8_t leg, uint8_t joint, uint8_t angleDeg, uint8_t offsets[NUM_SERVOS]) {
    if (leg >= NUM_LEGS || joint >= JOINTS_PER_LEG) {
        return false;
    }
    if (angleDeg < SERVO_ANGLE_MIN_DEG || angleDeg > SERVO_ANGLE_MAX_DEG) {
        return false;
    }

    const uint8_t channel = (uint8_t)(leg * JOINTS_PER_LEG + joint);
    const uint8_t clamped = clampAngleDeg(angleDeg);
    const uint8_t addr = (uint8_t)(CALIB_EEPROM_BASE_ADDR + channel);

    if (eeprom_read_byte((const uint8_t*)addr) != clamped) {
        eeprom_write_byte((uint8_t*)addr, clamped);
    }
    offsets[channel] = clamped;
    return true;
}
