/*
 * AntDroid Hexapod - Arduino Mega 2560 Servo & Telemetry Driver (ROS 2 Jazzy)
 *
 * Compatible with both Arduino IDE and PlatformIO (megaatmega2560).
 *
 * Safe Startup Behavior:
 *   1. On reset/boot, PIN_SERVO_ON (D13) is driven LOW immediately so the
 *      LM2678T-5.0 servo rails (+5VA / +5VD) stay de-energized.
 *   2. EEPROM calibration offsets (addresses 0..17, magic at address 25) are
 *      loaded, falling back to safe AntDroid defaults (Coxa 90, Femur 130L/50R,
 *      Tibia 90) if not yet calibrated.
 *   3. All 18 ServoEx instances are pre-loaded to their calibrated neutral
 *      pulse width and attached while servo power is still LOW.
 *   4. Only after receiving an explicit valid `P,1*E1\n` frame does the Mega
 *      enable D13 (HIGH), powering servos straight into neutral with zero jump.
 *   5. A 1500 ms watchdog halts motion and drops D13 LOW if valid frames cease.
 *      Receiving a valid `T`, `H`, or `P` clears the watchdog_tripped flag;
 *      explicit `P,1` is required to re-energize the servo rails.
 */

#include <Arduino.h>
#include <ServoEx.h>

#include "config.h"
#include "calibration.h"
#include "protocol.h"

// =============================================================================
// Global state (zero heap allocation)
// =============================================================================
static ServoEx g_servos[NUM_SERVOS];
static uint8_t g_calibOffsets[NUM_SERVOS];
static bool g_isCalibrated = false;
static bool g_servoPowerOn = false;
static bool g_watchdogTripped = false;

static unsigned long g_lastValidCmdMs = 0;
static unsigned long g_lastTelemetryMs = 0;
static unsigned long g_lastBatterySampleMs = 0;

static float g_batteryVoltsEma = 0.0f;
static bool g_batteryInitialized = false;

// Fixed RX line buffer
static char g_rxBuf[RX_LINE_BUFFER_SIZE];
static size_t g_rxLen = 0;
static bool g_rxOverflow = false;

// Fixed TX frame buffer
static char g_txBuf[TX_LINE_BUFFER_SIZE];

// =============================================================================
// Helpers
// =============================================================================
static inline uint8_t clampServoDeg(int16_t angleDeg) {
    if (angleDeg < SERVO_ANGLE_MIN_DEG) {
        return SERVO_ANGLE_MIN_DEG;
    }
    if (angleDeg > SERVO_ANGLE_MAX_DEG) {
        return SERVO_ANGLE_MAX_DEG;
    }
    return (uint8_t)angleDeg;
}

static inline int16_t roundTenthsToDeg(int16_t tenthsDeg) {
    if (tenthsDeg >= 0) {
        return (int16_t)((tenthsDeg + 5) / 10);
    }
    return (int16_t)((tenthsDeg - 5) / 10);
}

static void sendFrame(size_t len) {
    if (len > 0) {
        Serial.write((const uint8_t*)g_txBuf, len);
    }
}

static void sendAck(char cmdChar, const char* detail = NULL) {
    sendFrame(protocolFormatAck(cmdChar, detail, g_txBuf, sizeof(g_txBuf)));
}

static void sendError(uint8_t code, const char* msg) {
    sendFrame(protocolFormatError(code, msg, g_txBuf, sizeof(g_txBuf)));
}

static void setServoPowerRail(bool enable) {
    g_servoPowerOn = enable;
#if HAS_SERVO_POWER_ENABLE
    digitalWrite(PIN_SERVO_ON, enable ? HIGH : LOW);
#endif
#if HAS_STATUS_LEDS
    digitalWrite(PIN_LED_STATUS, enable ? HIGH : LOW);
#endif
}

// Immediately stop any active ServoGroupMove interpolation ramps.
static void stopAllMotion(void) {
    ServoGroupMove.abort();
    ServoGroupMove.start();
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        if (g_servos[i].attached()) {
            g_servos[i].writeMicroseconds(g_servos[i].readMicroseconds());
        }
    }
    ServoGroupMove.commit(0);
}

static void moveAllToNeutral(uint16_t durationMs) {
    ServoGroupMove.start();
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        g_servos[i].write(clampServoDeg((int16_t)g_calibOffsets[i]));
    }
    ServoGroupMove.commit(durationMs);
}

static void sampleBattery(unsigned long nowMs) {
#if HAS_BATTERY_SENSE
    if (!g_batteryInitialized || (nowMs - g_lastBatterySampleMs) >= BATTERY_SAMPLE_MS) {
        g_lastBatterySampleMs = nowMs;
        const int rawAdc = analogRead(PIN_BATTERY_ADC);
        const float instantVolts =
            ((float)rawAdc / BATTERY_ADC_MAX) * BATTERY_VREF_VOLTS * BATTERY_DIVIDER_RATIO;
        if (!g_batteryInitialized) {
            g_batteryVoltsEma = instantVolts;
            g_batteryInitialized = true;
        } else {
            g_batteryVoltsEma =
                BATTERY_EMA_ALPHA * instantVolts + (1.0f - BATTERY_EMA_ALPHA) * g_batteryVoltsEma;
        }
    }
#else
    (void)nowMs;
#endif
}

static uint16_t getBatteryMillivolts(void) {
#if HAS_BATTERY_SENSE
    const float mv = g_batteryVoltsEma * 1000.0f;
    if (mv <= 0.0f) {
        return 0;
    }
    if (mv >= 65535.0f) {
        return 65535U;
    }
    return (uint16_t)(mv + 0.5f);
#else
    return 0;
#endif
}

static void updateStatusLeds(void) {
#if HAS_STATUS_LEDS
    digitalWrite(PIN_LED_WARN, g_watchdogTripped ? HIGH : LOW);
#endif
}

static void handleCommand(const ParsedCommand& cmd, unsigned long nowMs) {
    switch (cmd.type) {
        case CMD_HEARTBEAT:
            g_lastValidCmdMs = nowMs;
            g_watchdogTripped = false;
            updateStatusLeds();
            sendAck('H');
            break;

        case CMD_POWER:
            g_lastValidCmdMs = nowMs;
            g_watchdogTripped = false;
            updateStatusLeds();
            if (cmd.powerOn == 1) {
                // Ensure servos hold safe neutral if re-enabling after power-off/E-STOP
                if (!g_servoPowerOn) {
                    moveAllToNeutral(0);
                }
                setServoPowerRail(true);
            } else {
                stopAllMotion();
                setServoPowerRail(false);
            }
            sendAck('P');
            break;

        case CMD_ESTOP:
            g_lastValidCmdMs = nowMs;
            stopAllMotion();
            setServoPowerRail(false);
            updateStatusLeds();
            sendAck('S');
            break;

        case CMD_TRAJECTORY: {
            g_lastValidCmdMs = nowMs;
            g_watchdogTripped = false;
            updateStatusLeds();

            if (!g_servoPowerOn) {
                sendError(ERR_SERVO_POWER_OFF, "power_off");
                return;
            }

            ServoGroupMove.start();
            for (uint8_t i = 0; i < NUM_SERVOS; i++) {
                const int16_t targetDeg =
                    (int16_t)g_calibOffsets[i] + roundTenthsToDeg(cmd.anglesTenths[i]);
                g_servos[i].write(clampServoDeg(targetDeg));
            }
            ServoGroupMove.commit(cmd.durationMs);
            sendAck('T');
            break;
        }

        case CMD_CALIBRATE: {
            g_lastValidCmdMs = nowMs;
            if (!calibrationSaveServo(cmd.leg, cmd.joint, cmd.angleDeg, g_calibOffsets)) {
                sendError(ERR_OUT_OF_RANGE, "calib_range");
                return;
            }
            calibrationMarkValid(&g_isCalibrated);
            if (cmd.moveFlag == 1 && g_servoPowerOn) {
                const uint8_t ch = (uint8_t)(cmd.leg * JOINTS_PER_LEG + cmd.joint);
                g_servos[ch].move(clampServoDeg((int16_t)g_calibOffsets[ch]), 250);
            }
            sendAck('C');
            break;
        }

        case CMD_READ_CALIB:
            g_lastValidCmdMs = nowMs;
            sendFrame(protocolFormatCalibrationDump(g_calibOffsets, g_txBuf, sizeof(g_txBuf)));
            break;

        case CMD_VERSION: {
            g_lastValidCmdMs = nowMs;
            char detail[48];
            snprintf(detail, sizeof(detail), "%s,%s", FW_VERSION, BOARD_NAME);
            sendAck('V', detail);
            break;
        }

        default:
            sendError(ERR_UNKNOWN_CMD, "unknown_cmd");
            break;
    }
}

static void processSerialInput(unsigned long nowMs) {
    while (Serial.available() > 0) {
        const char ch = (char)Serial.read();

        if (ch == '\r') {
            continue;
        }

        if (ch == '\n') {
            if (g_rxOverflow) {
                g_rxOverflow = false;
                g_rxLen = 0;
                sendError(ERR_LINE_OVERFLOW, "line_overflow");
                continue;
            }

            if (g_rxLen == 0) {
                continue;
            }

            g_rxBuf[g_rxLen] = '\0';
            g_rxLen = 0;

            ParsedCommand cmd;
            const uint8_t err = protocolParseLine(g_rxBuf, &cmd);
            if (err != ERR_NONE) {
                switch (err) {
                    case ERR_BAD_CRC:
                        sendError(ERR_BAD_CRC, "bad_crc");
                        break;
                    case ERR_UNKNOWN_CMD:
                        sendError(ERR_UNKNOWN_CMD, "unknown_cmd");
                        break;
                    case ERR_INVALID_ARGS:
                        sendError(ERR_INVALID_ARGS, "bad_args");
                        break;
                    case ERR_OUT_OF_RANGE:
                        sendError(ERR_OUT_OF_RANGE, "out_of_range");
                        break;
                    default:
                        sendError(ERR_MALFORMED_FRAME, "malformed");
                        break;
                }
                continue;
            }

            handleCommand(cmd, nowMs);
            continue;
        }

        if (g_rxOverflow) {
            continue;
        }

        if (g_rxLen + 1 >= RX_LINE_BUFFER_SIZE) {
            g_rxOverflow = true;
            g_rxLen = 0;
            continue;
        }

        g_rxBuf[g_rxLen++] = ch;
    }
}

static void checkWatchdog(unsigned long nowMs) {
    if (!g_watchdogTripped && (nowMs - g_lastValidCmdMs) > WATCHDOG_TIMEOUT_MS) {
        g_watchdogTripped = true;
        stopAllMotion();
        setServoPowerRail(false);
        updateStatusLeds();
        sendError(ERR_WATCHDOG_TIMEOUT, "watchdog_timeout");
    }
}

static void publishTelemetry(unsigned long nowMs) {
    if ((nowMs - g_lastTelemetryMs) >= TELEMETRY_PERIOD_MS) {
        g_lastTelemetryMs = nowMs;
        sendFrame(protocolFormatBattery(
            getBatteryMillivolts(),
            g_servoPowerOn,
            g_isCalibrated,
            g_watchdogTripped,
            g_txBuf,
            sizeof(g_txBuf)
        ));
    }
}

// =============================================================================
// Arduino entry points
// =============================================================================
void setup() {
    // Drive servo power enable LOW immediately before anything else.
#if HAS_SERVO_POWER_ENABLE
    pinMode(PIN_SERVO_ON, OUTPUT);
    digitalWrite(PIN_SERVO_ON, LOW);
#endif

#if HAS_STATUS_LEDS
    pinMode(PIN_LED_STATUS, OUTPUT);
    pinMode(PIN_LED_WARN, OUTPUT);
    digitalWrite(PIN_LED_STATUS, LOW);
    digitalWrite(PIN_LED_WARN, LOW);
#endif

#if HAS_BATTERY_SENSE
    pinMode(PIN_BATTERY_ADC, INPUT);
#endif

    Serial.begin(SERIAL_BAUD);

    // Load EEPROM offsets (or safe defaults if magic byte is unset).
    calibrationInit(g_calibOffsets, &g_isCalibrated);

    // Pre-position all 18 ServoEx channels to neutral while D13 is still LOW.
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        g_servos[i].attach(SERVO_PINS[i], SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
        g_servos[i].write(clampServoDeg((int16_t)g_calibOffsets[i]));
    }

    const unsigned long nowMs = millis();
    g_lastValidCmdMs = nowMs;
    g_lastTelemetryMs = nowMs;
    sampleBattery(nowMs);

    // Announce ready boot version frame
    char detail[48];
    snprintf(detail, sizeof(detail), "%s,%s", FW_VERSION, BOARD_NAME);
    sendAck('V', detail);
}

void loop() {
    const unsigned long nowMs = millis();
    sampleBattery(nowMs);
    processSerialInput(nowMs);
    checkWatchdog(nowMs);
    publishTelemetry(nowMs);
}
