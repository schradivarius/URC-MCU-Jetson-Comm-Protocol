#ifndef ROVER_HEALTH_H
#define ROVER_HEALTH_H

// NEW (Task 7 part 5): one shared picture of how healthy the rover is.
//
// In plain words:
//   * Every device and link (Jetson, base station, motors, rotation, encoders,
//     GPS, power, Arm, Science) gets ONE health state, picked from the same
//     short list for all of them. Anything wrong with one particular device
//     shows up here, in that device's state (Systems' answer: this is the
//     industry-standard place for per-device detail).
//   * Problems with the rover as a whole (command timeout, bad frames, E-stop,
//     wrong sender...) are on/off flags in the 16-bit fault word the Jetson
//     already gets. Any number of them can be on at the same time.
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
// STALE and DISCONNECTED as Systems defined them:
//   STALE         Data is still being sent and read, but it is old or
//                 repeated: we read it faster than the device updates it.
//   DISCONNECTED  A physical block: no data is being read or sent at all.
enum : uint8_t {
    HEALTH_NOT_INITIALIZED = 0,  // no good data from it yet since power-on
    HEALTH_HEALTHY         = 1,  // new data is arriving, and it makes sense
    HEALTH_STALE           = 2,  // still talking, but the data is old or repeated
    HEALTH_DISCONNECTED    = 3,  // nothing is getting through at all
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
    DEVICE_ROTATION = 3,  // rotation feedback from the wheel pair
    DEVICE_ENCODER  = 4,  // wheel encoders
    DEVICE_GNSS     = 5,  // GPS receiver
    DEVICE_POWER    = 6,  // battery / power monitor
    DEVICE_ARM      = 7,  // robotic arm module
    DEVICE_SCIENCE  = 8,  // science module
    DEVICE_COUNT    = 9,
};

const char* deviceName(uint8_t device);

// What a device's driver tells us each time it checks on the device.
// GNSS, power, Arm and Science report through RoverController::reportDevice().
// Encoders and rotation report through RoverController::updateFeedback()
// today; a real driver for them can use reportDevice() too.
struct DeviceReport {
    uint32_t last_update_ms;  // when NEW, valid data last arrived
    uint32_t last_heard_ms;   // when ANYTHING last came through from it, even old,
                              // repeated or rejected data
    bool     link_up;         // false if the hardware can tell the connection is
                              // physically broken; true if it has no way to tell
    bool     data_valid;      // does its newest data make sense (in range, not garbage)?
    bool     device_fault;    // does the device itself say it is broken? false if it can't say
};

// The settings for one device (the numbers live in rover_config.h).
struct DeviceLimits {
    uint32_t stale_ms;  // how long without new data (or without anything) before we act
    bool     fitted;    // is it on the rover today? If so, never hearing from it is a problem.
};

// The settings for the devices that report data: Jetson, rotation, encoder,
// GNSS, power, Arm and Science. The base-station link and the drive stage
// tell us their state directly, so they get all zeros.
DeviceLimits deviceLimits(uint8_t device);

// Turns a device's latest report into a health state. Checked in this order,
// so the first one that matches wins:
//   1. no good data yet since power-on                     NOT_INITIALIZED
//   2. link broken, or nothing heard for stale_ms          DISCONNECTED
//   3. still heard from, but no new data for stale_ms      STALE
//   4. data makes no sense, or it says it is broken        FAULT
//   5. otherwise                                           HEALTHY
// Missing data is checked before bad data: if nothing new is arriving,
// whatever the device said earlier is out of date anyway.
uint8_t classifyDevice(bool ever_reported, const DeviceReport& report,
                       const DeviceLimits& limits, uint32_t now_ms);

// True when we are not getting data from a device: STALE, DISCONNECTED, or no
// data yet even though it is fitted.
bool healthMeansMissing(uint8_t state, bool fitted);

// ---------------------------------------------------------------------------
// 3. How serious each device's problems are for the whole rover
// ---------------------------------------------------------------------------
// Uses Systems' levels from Task 6 E:
//   DEGRADED  something is off, but the rover still works
//   FAULT     the rover is stopped, or something it needs is gone
//
// When a device is missing or in FAULT, the rover is at this level:
//   Jetson, base station, drive stage   FAULT     (same as Task 6 E already did)
//   rotation, encoders                  DEGRADED  (same as Task 6 E already did)
//   GNSS, Arm, Science                  DEGRADED  (PROVISIONAL)
//   power                               FAULT     (PROVISIONAL)
// "Do not stop the rover for every minor issue": losing the Arm or Science
// module only makes the rover DEGRADED.
uint8_t deviceProblemLevel(uint8_t device);

// The rover-wide level (SAFETY_STATUS_SAFE, _DEGRADED or _FAULT) that one
// device in one health state causes.
//   HEALTHY, or not fitted and never heard from     SAFE
//   DEGRADED                                         DEGRADED
//   missing (see healthMeansMissing) or FAULT        deviceProblemLevel()
uint8_t deviceStatus(uint8_t device, uint8_t state);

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
    uint16_t warnings;                     // fault-word flags that are on at DEGRADED level
    uint16_t faults;                       // fault-word flags that are on at FAULT level

    // The whole fault word: exactly what TELEM_POWER sends the Jetson.
    uint16_t faultWord() const { return static_cast<uint16_t>(warnings | faults); }

    // Is this flag (or any of these flags) on?
    bool has(uint16_t flags) const { return (faultWord() & flags) != 0; }
};
}

#endif
