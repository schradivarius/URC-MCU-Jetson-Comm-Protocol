#ifndef ROVER_HEALTH_H
#define ROVER_HEALTH_H

// NEW (Task 7 part 5): one shared picture of how healthy the rover is.
//
// In plain words:
//   * Every device and link (Jetson, base station, motors, steering, encoders,
//     GPS, power, Arm, Science) gets ONE health state, picked from the same
//     short list for all of them.
//   * Every problem the rover can notice has its own on/off flag. Any number
//     of flags can be on at the same time.
//   * RoverHealth is a snapshot: a copy of all of the above at one moment,
//     plus the mode, who is driving, and how old the last command is.
//
// Safety, telemetry and diagnostics should all read this one snapshot, so
// they can never disagree about what is wrong.
//
// Nothing in this file changes what the rover does. It only describes it.

#include <stdint.h>
#include <stddef.h>

#include "rover_config.h"
#include "rover_protocol.h"

namespace rover {

// ---------------------------------------------------------------------------
// 1. Health states: the same list for every device
// ---------------------------------------------------------------------------
enum : uint8_t {
    HEALTH_NOT_INITIALIZED = 0,  // nothing heard from it since power-on
    HEALTH_HEALTHY         = 1,  // recent data, and the data makes sense
    HEALTH_STALE           = 2,  // its data has stopped arriving for a little while
    HEALTH_DISCONNECTED    = 3,  // its data has been missing a long time, or the link says it is gone
    HEALTH_DEGRADED        = 4,  // still working, but not fully (for example, some messages lost)
    HEALTH_FAULT           = 5,  // it sends data that makes no sense, or says it is broken
    HEALTH_MAX             = HEALTH_FAULT,
};

const char* healthStateName(uint8_t state);

// ---------------------------------------------------------------------------
// 2. The devices and links we keep track of
// ---------------------------------------------------------------------------
enum : uint8_t {
    DEVICE_JETSON   = 0,  // the onboard computer, over USB serial
    DEVICE_C2       = 1,  // the base-station radio link (the Jetson tells us about it)
    DEVICE_DRIVE    = 2,  // the motor output stage
    DEVICE_STEERING = 3,  // steering position feedback
    DEVICE_ENCODER  = 4,  // wheel encoders
    DEVICE_GNSS     = 5,  // GPS receiver
    DEVICE_POWER    = 6,  // battery / power monitor
    DEVICE_ARM      = 7,  // robotic arm module
    DEVICE_SCIENCE  = 8,  // science module
    DEVICE_COUNT    = 9,
};

const char* deviceName(uint8_t device);

// What a device's driver tells us each time it checks on the device.
// Encoders and steering report through RoverController::updateFeedback();
// GNSS, power, Arm and Science report through RoverController::reportDevice().
struct DeviceReport {
    uint32_t last_update_ms;  // when the device last sent data that passed its checks
    bool     data_valid;      // does its newest data make sense (in range, not garbage)?
    bool     link_up;         // can the driver still see the device? Use true if it has no way to tell.
    bool     device_fault;    // does the device itself say it is broken? Use false if it can't say.
};

// The time limits for one device (the numbers live in rover_config.h).
struct DeviceLimits {
    uint32_t stale_ms;       // no good data for this long: STALE
    uint32_t disconnect_ms;  // no good data for this long: DISCONNECTED (when the rule uses time)
    bool     fitted;         // is it on the rover today? If so, never hearing from it is a problem.
};

// The limits for devices that are judged by time: Jetson, steering, encoder,
// GNSS, power, Arm and Science. The base-station link and the drive stage are
// not judged by time (the Jetson and the drive stage tell us their state
// directly), so they get all zeros.
DeviceLimits deviceLimits(uint8_t device);

// Turns a device's latest report into a health state. Checked in this order,
// so the first one that matches wins:
//   1. never reported                                  NOT_INITIALIZED
//   2. the link says it is gone (if the rule allows)    DISCONNECTED
//   3. silent longer than disconnect_ms (if allowed)    DISCONNECTED
//   4. silent longer than stale_ms                      STALE
//   5. data makes no sense, or it says it is broken     FAULT
//   6. otherwise                                        HEALTHY
// Missing data is checked first: if data stopped arriving, whatever the
// device said earlier is out of date anyway.
// `rule` is one of the DISCONNECT_BY_* values in rover_config.h.
uint8_t classifyDevice(bool ever_reported, const DeviceReport& report,
                       const DeviceLimits& limits, uint32_t now_ms, uint8_t rule);

// True when we are not hearing from a device: STALE, DISCONNECTED, or never
// heard from at all even though it is fitted.
bool healthMeansMissing(uint8_t state, bool fitted);

// ---------------------------------------------------------------------------
// 3. Problem flags
// ---------------------------------------------------------------------------
// The full list is 32 bits wide.
//
// Bits 0-15 are the SAME flags the Jetson already gets today, in the 16-bit
// fault word of TELEM_POWER (the FAULT_* list in rover_protocol.h). Their
// meaning does not change.
//
// Bits 16 and up are new. For now they stay inside the firmware and are NOT
// sent to the Jetson, because the 16-bit word only has 3 free bits left and
// this list needs 9.
//
// WAITING ON SYSTEMS (question 2): is a wider fault word OK on the Jetson
// side, or should the per-device detail live in each device's health state?
//   (a) wider word:        send all 32 bits of this list.
//   (b) per-device states: keep the 16-bit word and send the device[] states
//                          of RoverHealth instead.
// Either way only the telemetry frame changes; this list stays as it is.
//
// The fault list Task 7 part 5 asks for, and the flag that covers each item:
//   command timeout      FAULT_COMM_TIMEOUT       (existing)
//   invalid command      FAULT_PROTOCOL_ERROR     (existing; damaged frames: FAULT_CRC_ERROR)
//   Jetson link lost     FAULT_JETSON_LINK_LOST   (new)
//   C2 link lost         FAULT_C2_LINK_LOST       (existing)
//   encoder stale        FAULT_ENCODER_STALE      (new; the old FAULT_STALE_FEEDBACK covers both)
//   steering stale       FAULT_STEERING_STALE     (new)
//   GNSS stale           FAULT_GNSS_STALE         (new)
//   invalid feedback     FAULT_INVALID_FEEDBACK   (new, any device; also FAULT_ENCODER_FAULT
//                                                  and FAULT_STEERING_FAULT, existing)
//   mode conflict        FAULT_CMD_SOURCE         (existing: a command from the side that
//                                                  does not own the current mode)
//   E-stop               FAULT_ESTOP_ACTIVE       (existing)
//   Arm link lost        FAULT_ARM_LINK_LOST      (new)
//   Science link lost    FAULT_SCIENCE_LINK_LOST  (new)
//   power fault          FAULT_POWER_SYSTEM       (new; also FAULT_OVER_CURRENT and
//                                                  FAULT_UNDERVOLTAGE, existing)
enum : uint32_t {
    FAULT_JETSON_LINK_LOST  = 0x00010000,  // not hearing from the Jetson
    FAULT_ENCODER_STALE     = 0x00020000,  // encoder data is late or missing
    FAULT_STEERING_STALE    = 0x00040000,  // steering data is late or missing
    FAULT_GNSS_STALE        = 0x00080000,  // GPS data is late or missing
    FAULT_INVALID_FEEDBACK  = 0x00100000,  // a device sent nonsense or says it is broken
    FAULT_ARM_LINK_LOST     = 0x00200000,  // not hearing from the Arm
    FAULT_SCIENCE_LINK_LOST = 0x00400000,  // not hearing from the Science module
    FAULT_POWER_SYSTEM      = 0x00800000,  // power monitor missing, broken, or sending nonsense
    FAULT_DRIVE_STAGE       = 0x01000000,  // the motor output stage says it is broken
};

// The part of the list the Jetson gets today.
static const uint32_t WIRE_FAULT_MASK = 0x0000FFFF;

// How serious each flag is, using Systems' levels from Task 6 E:
//   DEGRADED  something is off, but the rover still works
//   FAULT     the rover is stopped, or something it needs is gone
// Bits 0-15 keep the split Systems already agreed (DEGRADED_LEVEL_BITS in
// rover_protocol.h). For the new bits, the ones below are DEGRADED and the
// rest (Jetson lost, power, drive stage) are FAULT. That matches what the
// status already did for the Jetson and the drive stage; GNSS, Arm, Science
// and power are PROVISIONAL until Systems confirms.
// "Do not stop the rover for every minor issue": losing the Arm or Science
// module only makes the rover DEGRADED.
static const uint32_t NEW_DEGRADED_LEVEL_BITS =
    FAULT_ENCODER_STALE | FAULT_STEERING_STALE | FAULT_GNSS_STALE |
    FAULT_INVALID_FEEDBACK | FAULT_ARM_LINK_LOST | FAULT_SCIENCE_LINK_LOST;

static const uint32_t ALL_DEGRADED_LEVEL_BITS =
    static_cast<uint32_t>(DEGRADED_LEVEL_BITS) | NEW_DEGRADED_LEVEL_BITS;

// The part of the list that fits in today's 16-bit fault word.
uint16_t wireFaultWord(uint32_t faults);

// The worst level among the flags that are on: SAFETY_STATUS_SAFE, _DEGRADED
// or _FAULT. A flag that is in no DEGRADED list counts as FAULT, so a new
// flag is never under-reported.
uint8_t faultSetStatus(uint32_t faults);

// Writes the name of every flag that is on into `out` (up to `cap` names) and
// returns how many it wrote. Used for printing and in tests.
size_t healthFaultNames(uint32_t faults, const char** out, size_t cap);

// ---------------------------------------------------------------------------
// 4. E-stop, as the snapshot reports it
// ---------------------------------------------------------------------------
enum : uint8_t {
    ESTOP_STATE_CLEAR   = 0,  // not pressed, nothing to clear
    ESTOP_STATE_PRESSED = 1,  // the button is pressed right now
    ESTOP_STATE_LATCHED = 2,  // released, but the operator has not sent SAFE yet
};

const char* estopStateName(uint8_t state);

// ---------------------------------------------------------------------------
// 5. The snapshot itself
// ---------------------------------------------------------------------------
// Build one with RoverController::health(). It is a plain copy, so it does not
// change after it is made.
struct RoverHealth {
    uint8_t  mode;                         // MODE_*: the mode the rover is really in
    uint8_t  cmd_source;                   // CMD_SOURCE_*: who is driving right now
    uint16_t cmd_age_ms;                   // ms since the last accepted command (CMD_AGE_UNKNOWN if none yet)
    uint8_t  status;                       // SAFETY_STATUS_*: SAFE, DEGRADED or FAULT (same as TELEM_SAFETY)
    uint8_t  estop;                        // ESTOP_STATE_*
    uint8_t  device[DEVICE_COUNT];         // HEALTH_* for each device, indexed by DEVICE_*
    uint16_t device_age_ms[DEVICE_COUNT];  // how old each device's newest good data is
                                           // (FEEDBACK_AGE_UNKNOWN if it has none, or no age applies)
    uint32_t warnings;                     // flags that are on at DEGRADED level
    uint32_t faults;                       // flags that are on at FAULT level

    // Every flag that is on, warnings and faults together.
    uint32_t active() const { return warnings | faults; }

    // Is this flag (or any of these flags) on?
    bool has(uint32_t flags) const { return (active() & flags) != 0; }
};
}

#endif
