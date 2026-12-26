#ifndef ANTDROID_PROTOCOL_H
#define ANTDROID_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include "config.h"

// =============================================================================
// Error codes emitted in E,<code>,<msg> frames
// =============================================================================
#define ERR_NONE              0
#define ERR_LINE_OVERFLOW     1
#define ERR_MALFORMED_FRAME   2
#define ERR_BAD_CRC           3
#define ERR_UNKNOWN_CMD       4
#define ERR_INVALID_ARGS      5
#define ERR_OUT_OF_RANGE      6
#define ERR_WATCHDOG_TIMEOUT  10
#define ERR_SERVO_POWER_OFF   11

// =============================================================================
// Parsed command types (RPi 4 -> Arduino Mega 2560)
// =============================================================================
enum CommandType : uint8_t {
    CMD_NONE = 0,
    CMD_TRAJECTORY,   // T,<dur_ms>,<a0>,...,<a17>
    CMD_POWER,        // P,<0|1>
    CMD_CALIBRATE,    // C,<leg>,<joint>,<angle_deg>,<move_flag>
    CMD_READ_CALIB,   // Q
    CMD_VERSION,      // V
    CMD_ESTOP,        // S
    CMD_HEARTBEAT     // H
};

struct ParsedCommand {
    CommandType type;
    char cmdChar;
    uint16_t durationMs;
    int16_t anglesTenths[NUM_SERVOS];
    uint8_t powerOn;
    uint8_t leg;
    uint8_t joint;
    uint8_t angleDeg;
    uint8_t moveFlag;
};

// =============================================================================
// CRC-8 (polynomial 0x07, init 0x00, no reflection, final XOR 0x00)
// Verified vectors:
//   "H"   -> 0xFF (H*FF\n)
//   "S"   -> 0xBE (S*BE\n)
//   "P,1" -> 0xE1 (P,1*E1\n)
//   "P,0" -> 0xE6 (P,0*E6\n)
// =============================================================================
uint8_t protocolCrc8(const uint8_t* data, size_t len);
uint8_t protocolCrc8Str(const char* str);

// Zero-heap line parser:
// Strips optional trailing '\r', validates *<HH> uppercase hex CRC-8, and parses
// into `outCmd`. Returns ERR_NONE on success, otherwise an ERR_* code.
uint8_t protocolParseLine(const char* line, ParsedCommand* outCmd);

// Zero-heap frame formatters (Mega -> RPi).
// Write "<PAYLOAD>*<HH>\n\0" into `outBuf`. Returns bytes written (excluding '\0'),
// or 0 if `bufSize` is insufficient.
size_t protocolWrapFrame(const char* payload, char* outBuf, size_t bufSize);
size_t protocolFormatBattery(
    uint16_t millivolts,
    bool servoPowerOn,
    bool calibrated,
    bool watchdogTripped,
    char* outBuf,
    size_t bufSize
);
size_t protocolFormatAck(char cmdChar, const char* detail, char* outBuf, size_t bufSize);
size_t protocolFormatError(uint8_t code, const char* msg, char* outBuf, size_t bufSize);
size_t protocolFormatCalibrationDump(const uint8_t offsets[NUM_SERVOS], char* outBuf, size_t bufSize);

#endif  // ANTDROID_PROTOCOL_H
