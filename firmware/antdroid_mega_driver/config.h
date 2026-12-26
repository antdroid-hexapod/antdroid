#ifndef ANTDROID_CONFIG_H
#define ANTDROID_CONFIG_H

#include <Arduino.h>

// =============================================================================
// Firmware identification
// =============================================================================
#define FW_VERSION "2.0.0"

// =============================================================================
// Board selection
// Default is the custom antdroid-board shield.
// Define BOARD_PROTO_SHIELD (via -DBOARD_PROTO_SHIELD or uncommenting below)
// for the legacy hand-wired prototype shield (pins 35-53).
// =============================================================================
#if !defined(BOARD_ANTDROID_SHIELD) && !defined(BOARD_PROTO_SHIELD)
#define BOARD_ANTDROID_SHIELD
#endif

// =============================================================================
// Servo channel ordering (must match docs/protocol_serial.md and ROS 2 bridge)
//   Leg 0: LF (a0,  a1,  a2)  = Coxa, Femur, Tibia
//   Leg 1: RF (a3,  a4,  a5)
//   Leg 2: LM (a6,  a7,  a8)
//   Leg 3: RM (a9,  a10, a11)
//   Leg 4: LR (a12, a13, a14)
//   Leg 5: RR (a15, a16, a17)
// =============================================================================
#define NUM_LEGS          6
#define JOINTS_PER_LEG    3
#define NUM_SERVOS        (NUM_LEGS * JOINTS_PER_LEG)

#if defined(BOARD_ANTDROID_SHIELD)

#define BOARD_NAME "antdroid-board"

// Left side (+5VA rail - LM2678T-5.0 U1)
#define PIN_LFC 22
#define PIN_LFF 23
#define PIN_LFT 24

#define PIN_LMC 25
#define PIN_LMF 26
#define PIN_LMT 27

#define PIN_LRC 28
#define PIN_LRF 29
#define PIN_LRT 30

// Right side (+5VD rail - LM2678T-5.0 U2)
#define PIN_RFC 53
#define PIN_RFF 52
#define PIN_RFT 51

#define PIN_RMC 50
#define PIN_RMF 49
#define PIN_RMT 48

#define PIN_RRC 47
#define PIN_RRF 46
#define PIN_RRT 45

// Auxiliary servo channel (camera / gripper / accessory)
#define PIN_AUX 34

// Servo rail power enable (D13, active-HIGH enable on LM2678T-5.0 U1 & U2)
#define HAS_SERVO_POWER_ENABLE 1
#define PIN_SERVO_ON           13

// Battery voltage sense (A0, divider R1=33kOhm / R2=10kOhm)
// V_bat = (adc / 1023.0) * V_REF_VOLTS * ((R1 + R2) / R2)
#define HAS_BATTERY_SENSE      1
#define PIN_BATTERY_ADC        A0
#define BATTERY_R1_OHMS        33000.0f
#define BATTERY_R2_OHMS        10000.0f
#define BATTERY_VREF_VOLTS     5.0f
#define BATTERY_ADC_MAX        1023.0f
#define BATTERY_DIVIDER_RATIO  ((BATTERY_R1_OHMS + BATTERY_R2_OHMS) / BATTERY_R2_OHMS)
// Exponential moving average smoothing factor (0..1, higher = faster response)
#define BATTERY_EMA_ALPHA      0.15f

// Optional status LEDs on antdroid-board (D4 / D5)
#define HAS_STATUS_LEDS        1
#define PIN_LED_STATUS         4
#define PIN_LED_WARN           5

#elif defined(BOARD_PROTO_SHIELD)

#define BOARD_NAME "BOARD_PROTO_SHIELD"

// Legacy hand-wired prototype shield (antdroid-indigo-devel/Configuration.h)
// Note: LF coxa/femur were 52/53 on the legacy proto shield.
#define PIN_LFC 52
#define PIN_LFF 53
#define PIN_LFT 51

#define PIN_RFC 49
#define PIN_RFF 48
#define PIN_RFT 47

#define PIN_LMC 46
#define PIN_LMF 45
#define PIN_LMT 44

#define PIN_RMC 43
#define PIN_RMF 42
#define PIN_RMT 41

#define PIN_LRC 40
#define PIN_LRF 39
#define PIN_LRT 38

#define PIN_RRC 37
#define PIN_RRF 36
#define PIN_RRT 35

#define HAS_SERVO_POWER_ENABLE 0
#define HAS_BATTERY_SENSE      0
#define HAS_STATUS_LEDS        0

#else
#error "No board profile defined."
#endif

// Ordered pin lookup table matching channel indices a0..a17
static const uint8_t SERVO_PINS[NUM_SERVOS] = {
    PIN_LFC, PIN_LFF, PIN_LFT,  // 0: LF
    PIN_RFC, PIN_RFF, PIN_RFT,  // 1: RF
    PIN_LMC, PIN_LMF, PIN_LMT,  // 2: LM
    PIN_RMC, PIN_RMF, PIN_RMT,  // 3: RM
    PIN_LRC, PIN_LRF, PIN_LRT,  // 4: LR
    PIN_RRC, PIN_RRF, PIN_RRT   // 5: RR
};

// =============================================================================
// Serial protocol, safety limits & timing parameters
// =============================================================================
#define SERIAL_BAUD             115200UL
#define WATCHDOG_TIMEOUT_MS     1500UL
#define TELEMETRY_PERIOD_MS     500UL   // 2 Hz B,... status frame
#define BATTERY_SAMPLE_MS       50UL    // 20 Hz ADC sampling for smooth EMA

// Absolute servo angle clamping limits (degrees)
#define SERVO_ANGLE_MIN_DEG     10
#define SERVO_ANGLE_MAX_DEG     170

// Default MG996R pulse widths (microseconds)
#define SERVO_MIN_PULSE_US      544
#define SERVO_MAX_PULSE_US      2400

// Maximum duration accepted for a single interpolated move (ms)
#define MAX_MOVE_DURATION_MS    10000U

// Fixed zero-heap serial frame buffer size
#define RX_LINE_BUFFER_SIZE     192
#define TX_LINE_BUFFER_SIZE     160

// Default neutral calibration angles (degrees)
// Coxa: 90, Femur: 130 (Left) / 50 (Right), Tibia: 90
#define DEFAULT_COXA_NEUTRAL_DEG       90
#define DEFAULT_LEFT_FEMUR_NEUTRAL_DEG 130
#define DEFAULT_RIGHT_FEMUR_NEUTRAL_DEG 50
#define DEFAULT_TIBIA_NEUTRAL_DEG      90

#endif  // ANTDROID_CONFIG_H
