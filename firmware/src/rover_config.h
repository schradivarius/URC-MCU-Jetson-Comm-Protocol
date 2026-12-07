#ifndef ROVER_CONFIG_H
#define ROVER_CONFIG_H

#include <stdint.h>

namespace rover {
static const uint8_t PROTOCOL_VERSION = 10;

static const uint32_t SERIAL_BAUD_HZ = 115200;

static const uint32_t DEFAULT_WATCHDOG_TIMEOUT_MS = 300;
static const uint32_t DEFAULT_TELEMETRY_PERIOD_MS = 50;
static const uint32_t HW_WATCHDOG_MS              = 1000;

static const uint32_t LINK_DEGRADED_HOLD_MS = 1000;

enum : uint32_t {
    CAN_ID_CONTROL        = 0x100,
    CAN_ID_TELEM_DRIVE_L  = 0x200,
    CAN_ID_TELEM_DRIVE_R  = 0x201,
    CAN_ID_TELEM_POWER    = 0x202,
    CAN_ID_TELEM_STATE    = 0x203,
    CAN_ID_TELEM_CMD_ECHO = 0x204,
    CAN_ID_TELEM_FEEDBACK = 0x205,
    CAN_ID_TELEM_SAFETY   = 0x206,  // NEW (Task 6 E): overall safety status
};

enum : uint8_t {
    FRAME_DLC        = 8,
    FRAME_PAYLOAD    = 6,
    FRAME_SEQ_OFFSET = 6,
    FRAME_CRC_OFFSET = 7,
};

enum : uint8_t {
    MODE_SAFE       = 0,
    MODE_TELEOP     = 1,
    MODE_AUTONOMOUS = 2,
    MODE_FAULT      = 3,
    MODE_ESTOP      = 4,
};
static const uint8_t MODE_MAX = MODE_AUTONOMOUS;

static const int16_t OVER_CURRENT_CA = 4000;
static const int16_t UNDERVOLTAGE_CV = 2000;

static const uint32_t FEEDBACK_STALE_MS = 150;
static const uint32_t ESTOP_DEBOUNCE_MS = 15;

// NEW (Task 6 E): base-station link lost while AUTONOMOUS. The rover keeps
// driving either way; this only decides what the safety status reports.
// WAITING ON SYSTEMS (follow-up 2). The default follows their answer as given.
//   HOLD_UNTIL_SAFE  status stays FAULT until the operator commands SAFE
//   CLEAR_WITH_LINK  status is FAULT only while the link is down
enum : uint8_t {
    C2_FAULT_HOLD_UNTIL_SAFE = 0,
    C2_FAULT_CLEAR_WITH_LINK = 1,
};
static const uint8_t C2_AUTONOMY_FAULT_POLICY = C2_FAULT_HOLD_UNTIL_SAFE;

// ---------------------------------------------------------------------------
// NEW (Task 7 part 5): settings for the rover health snapshot (rover_health.h).
// All numbers here are PROVISIONAL: picked as sensible starting points, not
// measured on the real rover.
// ---------------------------------------------------------------------------

// WAITING ON SYSTEMS (question 1): what turns a device from STALE ("its data
// is late") into DISCONNECTED ("it is gone")?
//   DISCONNECT_BY_TIME    a second, longer time limit (the *_DISCONNECT_MS below)
//   DISCONNECT_BY_LINK    only a signal from the link itself, for example the
//                         Jetson's USB port being closed
//   DISCONNECT_BY_EITHER  whichever of the two happens first
// Until Systems answers we use EITHER, because it never says DISCONNECTED
// later than either of the other two answers would.
enum : uint8_t {
    DISCONNECT_BY_TIME   = 0,
    DISCONNECT_BY_LINK   = 1,
    DISCONNECT_BY_EITHER = 2,
};
static const uint8_t DISCONNECT_RULE = DISCONNECT_BY_EITHER;

// How long each device may go without sending good data.
// It becomes STALE after the first limit and DISCONNECTED after the second.
// The Jetson goes STALE when the command watchdog trips
// (DEFAULT_WATCHDOG_TIMEOUT_MS); encoders and steering go STALE after
// FEEDBACK_STALE_MS. Both of those limits already existed.
static const uint32_t JETSON_DISCONNECT_MS   = 1000;
static const uint32_t ENCODER_DISCONNECT_MS  = 1000;
static const uint32_t STEERING_DISCONNECT_MS = 1000;
static const uint32_t GNSS_STALE_MS          = 2000;  // GPS updates only 1-10 times a second
static const uint32_t GNSS_DISCONNECT_MS     = 5000;
static const uint32_t POWER_STALE_MS         = 500;
static const uint32_t POWER_DISCONNECT_MS    = 2000;
static const uint32_t ARM_STALE_MS           = 500;
static const uint32_t ARM_DISCONNECT_MS      = 2000;
static const uint32_t SCIENCE_STALE_MS       = 500;
static const uint32_t SCIENCE_DISCONNECT_MS  = 2000;

// Which of the newer devices are actually on the rover today. If a device is
// fitted but has never sent anything, that counts as a problem. If it is not
// fitted, it simply shows NOT_INITIALIZED. Set one to true once its real or
// simulated driver is connected.
static const bool GNSS_FITTED    = false;
static const bool POWER_FITTED   = false;
static const bool ARM_FITTED     = false;
static const bool SCIENCE_FITTED = false;

static const uint16_t PWM_NEUTRAL_US = 1500;
static const uint16_t PWM_SPAN_US    = 500;

static const int16_t CMD_MIN = -1000;
static const int16_t CMD_MAX =  1000;
}

#endif
