#include "protocol.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int hexNibbleUpper(char c) {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

static char nibbleToHexUpper(uint8_t nibble) {
    static const char HEX_DIGITS[] = "0123456789ABCDEF";
    return HEX_DIGITS[nibble & 0x0F];
}

// Parse a strict base-10 signed integer token (no leading/trailing junk).
static bool parseInt32(const char* token, int32_t* outValue) {
    if (token == NULL || token[0] == '\0') {
        return false;
    }

    size_t idx = 0;
    bool negative = false;
    if (token[idx] == '-') {
        negative = true;
        idx++;
    } else if (token[idx] == '+') {
        idx++;
    }

    if (token[idx] == '\0') {
        return false;
    }

    int32_t acc = 0;
    for (; token[idx] != '\0'; idx++) {
        const char c = token[idx];
        if (c < '0' || c > '9') {
            return false;
        }
        const int32_t digit = c - '0';
        // Guard against 32-bit overflow
        if (acc > 214748364L || (acc == 214748364L && digit > (negative ? 8 : 7))) {
            return false;
        }
        acc = acc * 10 + digit;
    }

    *outValue = negative ? -acc : acc;
    return true;
}

// Split a comma-separated payload in-place without heap allocation.
static uint8_t splitCsv(char* payload, char* fields[], uint8_t maxFields) {
    uint8_t count = 0;
    char* ptr = payload;

    while (count < maxFields) {
        fields[count++] = ptr;
        char* comma = strchr(ptr, ',');
        if (comma == NULL) {
            break;
        }
        *comma = '\0';
        ptr = comma + 1;
    }

    // If another comma still exists, report overflow by checking caller count.
    if (count == maxFields && strchr(fields[count - 1], ',') != NULL) {
        return (uint8_t)(maxFields + 1);
    }
    return count;
}

uint8_t protocolCrc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x80) {
                crc = (uint8_t)((crc << 1) ^ 0x07);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint8_t protocolCrc8Str(const char* str) {
    if (str == NULL) {
        return 0x00;
    }
    return protocolCrc8((const uint8_t*)str, strlen(str));
}

uint8_t protocolParseLine(const char* line, ParsedCommand* outCmd) {
    if (line == NULL || outCmd == NULL) {
        return ERR_MALFORMED_FRAME;
    }

    memset(outCmd, 0, sizeof(ParsedCommand));

    char buf[RX_LINE_BUFFER_SIZE];
    const size_t rawLen = strlen(line);
    if (rawLen == 0 || rawLen >= RX_LINE_BUFFER_SIZE) {
        return ERR_MALFORMED_FRAME;
    }

    memcpy(buf, line, rawLen + 1);

    // Strip trailing '\r' or '\n' if caller left them attached.
    size_t len = rawLen;
    while (len > 0 && (buf[len - 1] == '\r' || buf[len - 1] == '\n')) {
        buf[--len] = '\0';
    }

    // Minimum valid frame: "<c>*<HH>" -> 4 bytes.
    if (len < 4) {
        return ERR_MALFORMED_FRAME;
    }

    // Locate '*' separator (must be exactly 2 hex digits at the end).
    char* star = strchr(buf, '*');
    if (star == NULL || star == buf) {
        return ERR_MALFORMED_FRAME;
    }
    // Reject extra '*' inside payload or wrong checksum length.
    if ((size_t)(buf + len - star) != 3) {
        return ERR_MALFORMED_FRAME;
    }

    const int hi = hexNibbleUpper(star[1]);
    const int lo = hexNibbleUpper(star[2]);
    if (hi < 0 || lo < 0) {
        return ERR_MALFORMED_FRAME;
    }

    const uint8_t receivedCrc = (uint8_t)((hi << 4) | lo);
    *star = '\0';  // Terminate payload cleanly in place.

    const uint8_t computedCrc = protocolCrc8((const uint8_t*)buf, (size_t)(star - buf));
    if (receivedCrc != computedCrc) {
        return ERR_BAD_CRC;
    }

    // Max fields: T + dur_ms + 18 angles = 20 fields
    char* fields[20];
    const uint8_t fieldCount = splitCsv(buf, fields, 20);
    if (fieldCount == 0 || fieldCount > 20 || strlen(fields[0]) != 1) {
        return ERR_MALFORMED_FRAME;
    }

    const char cmd = fields[0][0];
    outCmd->cmdChar = cmd;

    switch (cmd) {
        case 'H':
            if (fieldCount != 1) {
                return ERR_INVALID_ARGS;
            }
            outCmd->type = CMD_HEARTBEAT;
            return ERR_NONE;

        case 'S':
            if (fieldCount != 1) {
                return ERR_INVALID_ARGS;
            }
            outCmd->type = CMD_ESTOP;
            return ERR_NONE;

        case 'V':
            if (fieldCount != 1) {
                return ERR_INVALID_ARGS;
            }
            outCmd->type = CMD_VERSION;
            return ERR_NONE;

        case 'Q':
            if (fieldCount != 1) {
                return ERR_INVALID_ARGS;
            }
            outCmd->type = CMD_READ_CALIB;
            return ERR_NONE;

        case 'P': {
            if (fieldCount != 2) {
                return ERR_INVALID_ARGS;
            }
            int32_t val = 0;
            if (!parseInt32(fields[1], &val) || (val != 0 && val != 1)) {
                return ERR_OUT_OF_RANGE;
            }
            outCmd->type = CMD_POWER;
            outCmd->powerOn = (uint8_t)val;
            return ERR_NONE;
        }

        case 'C': {
            if (fieldCount != 5) {
                return ERR_INVALID_ARGS;
            }
            int32_t leg = 0;
            int32_t joint = 0;
            int32_t angle = 0;
            int32_t moveFlag = 0;
            if (!parseInt32(fields[1], &leg) ||
                !parseInt32(fields[2], &joint) ||
                !parseInt32(fields[3], &angle) ||
                !parseInt32(fields[4], &moveFlag)) {
                return ERR_INVALID_ARGS;
            }
            if (leg < 0 || leg >= NUM_LEGS ||
                joint < 0 || joint >= JOINTS_PER_LEG ||
                angle < SERVO_ANGLE_MIN_DEG || angle > SERVO_ANGLE_MAX_DEG ||
                (moveFlag != 0 && moveFlag != 1)) {
                return ERR_OUT_OF_RANGE;
            }
            outCmd->type = CMD_CALIBRATE;
            outCmd->leg = (uint8_t)leg;
            outCmd->joint = (uint8_t)joint;
            outCmd->angleDeg = (uint8_t)angle;
            outCmd->moveFlag = (uint8_t)moveFlag;
            return ERR_NONE;
        }

        case 'T': {
            if (fieldCount != 2 + NUM_SERVOS) {
                return ERR_INVALID_ARGS;
            }
            int32_t dur = 0;
            if (!parseInt32(fields[1], &dur) || dur < 0 || dur > (int32_t)MAX_MOVE_DURATION_MS) {
                return ERR_OUT_OF_RANGE;
            }
            outCmd->durationMs = (uint16_t)dur;
            for (uint8_t i = 0; i < NUM_SERVOS; i++) {
                int32_t tenths = 0;
                if (!parseInt32(fields[2 + i], &tenths)) {
                    return ERR_INVALID_ARGS;
                }
                if (tenths < -1800 || tenths > 1800) {
                    return ERR_OUT_OF_RANGE;
                }
                outCmd->anglesTenths[i] = (int16_t)tenths;
            }
            outCmd->type = CMD_TRAJECTORY;
            return ERR_NONE;
        }

        default:
            return ERR_UNKNOWN_CMD;
    }
}

size_t protocolWrapFrame(const char* payload, char* outBuf, size_t bufSize) {
    if (payload == NULL || outBuf == NULL) {
        return 0;
    }
    const size_t payloadLen = strlen(payload);
    // Need payload + '*' + 2 hex chars + '\n' + '\0'
    if (payloadLen + 5 > bufSize) {
        return 0;
    }

    const uint8_t crc = protocolCrc8((const uint8_t*)payload, payloadLen);
    memcpy(outBuf, payload, payloadLen);
    outBuf[payloadLen] = '*';
    outBuf[payloadLen + 1] = nibbleToHexUpper((uint8_t)(crc >> 4));
    outBuf[payloadLen + 2] = nibbleToHexUpper((uint8_t)(crc & 0x0F));
    outBuf[payloadLen + 3] = '\n';
    outBuf[payloadLen + 4] = '\0';
    return payloadLen + 4;
}

size_t protocolFormatBattery(
    uint16_t millivolts,
    bool servoPowerOn,
    bool calibrated,
    bool watchdogTripped,
    char* outBuf,
    size_t bufSize
) {
    char payload[48];
    const int n = snprintf(
        payload,
        sizeof(payload),
        "B,%u,%u,%u,%u",
        (unsigned)millivolts,
        servoPowerOn ? 1U : 0U,
        calibrated ? 1U : 0U,
        watchdogTripped ? 1U : 0U
    );
    if (n <= 0 || (size_t)n >= sizeof(payload)) {
        return 0;
    }
    return protocolWrapFrame(payload, outBuf, bufSize);
}

size_t protocolFormatAck(char cmdChar, const char* detail, char* outBuf, size_t bufSize) {
    char payload[64];
    int n;
    if (detail != NULL && detail[0] != '\0') {
        n = snprintf(payload, sizeof(payload), "K,%c,%s", cmdChar, detail);
    } else {
        n = snprintf(payload, sizeof(payload), "K,%c", cmdChar);
    }
    if (n <= 0 || (size_t)n >= sizeof(payload)) {
        return 0;
    }
    return protocolWrapFrame(payload, outBuf, bufSize);
}

size_t protocolFormatError(uint8_t code, const char* msg, char* outBuf, size_t bufSize) {
    char payload[80];
    const char* safeMsg = (msg != NULL) ? msg : "err";
    const int n = snprintf(payload, sizeof(payload), "E,%u,%s", (unsigned)code, safeMsg);
    if (n <= 0 || (size_t)n >= sizeof(payload)) {
        return 0;
    }
    return protocolWrapFrame(payload, outBuf, bufSize);
}

size_t protocolFormatCalibrationDump(const uint8_t offsets[NUM_SERVOS], char* outBuf, size_t bufSize) {
    char payload[96];
    size_t pos = 0;
    payload[pos++] = 'D';
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        const int n = snprintf(payload + pos, sizeof(payload) - pos, ",%u", (unsigned)offsets[i]);
        if (n <= 0 || pos + (size_t)n >= sizeof(payload)) {
            return 0;
        }
        pos += (size_t)n;
    }
    payload[pos] = '\0';
    return protocolWrapFrame(payload, outBuf, bufSize);
}
