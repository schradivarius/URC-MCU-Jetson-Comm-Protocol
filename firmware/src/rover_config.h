#ifndef ROVER_CONFIG_H
#define ROVER_CONFIG_H

#include <stdint.h>

namespace rover {
static const uint8_t PROTOCOL_VERSION = 11;

static const uint32_t SERIAL_BAUD_HZ = 115200;

static const uint32_t COMMAND_TIMEOUT_MS          = 300;  // motion command goes stale
static const uint32_t JETSON_LINK_TIMEOUT_MS      = 500;  // Jetson declared lost
static const uint32_t DEFAULT_WATCHDOG_TIMEOUT_MS = COMMAND_TIMEOUT_MS;
static const uint32_t DEFAULT_TELEMETRY_PERIOD_MS = 50;
static const uint32_t HW_WATCHDOG_MS              = 1000;

static const uint32_t LINK_DEGRADED_HOLD_MS = 1000;

// How long a "rejected command" fault stays on after the last bad command,
// so the base station has time to see it.
static const uint32_t REJECT_REPORT_HOLD_MS = 1000;

// What to do when a bad command arrives while the rover is moving.
// DECIDED BY SYSTEMS: RIDE_OUT (Task 6 A6).
//   RIDE_OUT  ignore it; keep the last good command until the timeout (300 ms)
//   STOP      ignore it and stop right away
// Damaged frames (bad CRC) are always just ignored.
enum : uint8_t {
    INVALID_CMD_RIDE_OUT = 0,
    INVALID_CMD_STOP     = 1,
};
static const uint8_t INVALID_COMMAND_POLICY = INVALID_CMD_RIDE_OUT;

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
// ---------------------------------------------------------------------------

// How long each device may go without NEW data before we look closer.
// What happens then depends on what stopped (CONFIRMED by Systems):
//   * it still answers, but with old or repeated data   -> STALE
//   * nothing at all is getting through                 -> DISCONNECTED
// So there is one time limit per device. STALE and DISCONNECTED differ in
// what stopped, not in how long it has been.
// The Jetson uses the command watchdog (DEFAULT_WATCHDOG_TIMEOUT_MS), and
// encoders and steering use FEEDBACK_STALE_MS; both already existed.
// The numbers below are PROVISIONAL: sensible starting points, not measured.
static const uint32_t GNSS_STALE_MS    = 2000;  // GPS updates only 1-10 times a second
static const uint32_t POWER_STALE_MS   = 500;
static const uint32_t ARM_STALE_MS     = 500;
static const uint32_t SCIENCE_STALE_MS = 500;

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
