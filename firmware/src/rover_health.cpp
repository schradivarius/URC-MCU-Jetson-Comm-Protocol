// NEW (Task 7 part 5): the rules behind rover_health.h. Short and pure: no
// clock, no hardware, so every rule can be tested on a laptop.

#include "rover_health.h"

namespace rover {

const char* healthStateName(uint8_t state) {
    switch (state) {
        case HEALTH_NOT_INITIALIZED: return "NOT_INITIALIZED";
        case HEALTH_HEALTHY:         return "HEALTHY";
        case HEALTH_STALE:           return "STALE";
        case HEALTH_DISCONNECTED:    return "DISCONNECTED";
        case HEALTH_DEGRADED:        return "DEGRADED";
        case HEALTH_FAULT:           return "FAULT";
    }
    return "UNKNOWN";
}

const char* deviceName(uint8_t device) {
    switch (device) {
        case DEVICE_JETSON:   return "JETSON";
        case DEVICE_C2:       return "C2";
        case DEVICE_DRIVE:    return "DRIVE";
        case DEVICE_STEERING: return "STEERING";
        case DEVICE_ENCODER:  return "ENCODER";
        case DEVICE_GNSS:     return "GNSS";
        case DEVICE_POWER:    return "POWER";
        case DEVICE_ARM:      return "ARM";
        case DEVICE_SCIENCE:  return "SCIENCE";
    }
    return "UNKNOWN";
}

const char* estopStateName(uint8_t state) {
    switch (state) {
        case ESTOP_STATE_CLEAR:   return "CLEAR";
        case ESTOP_STATE_PRESSED: return "PRESSED";
        case ESTOP_STATE_LATCHED: return "LATCHED";
    }
    return "UNKNOWN";
}

DeviceLimits deviceLimits(uint8_t device) {
    //                        time limit                   fitted?
    switch (device) {
        case DEVICE_JETSON:   return {DEFAULT_WATCHDOG_TIMEOUT_MS, true};
        case DEVICE_STEERING: return {FEEDBACK_STALE_MS,           true};
        case DEVICE_ENCODER:  return {FEEDBACK_STALE_MS,           true};
        case DEVICE_GNSS:     return {GNSS_STALE_MS,               GNSS_FITTED};
        case DEVICE_POWER:    return {POWER_STALE_MS,              POWER_FITTED};
        case DEVICE_ARM:      return {ARM_STALE_MS,                ARM_FITTED};
        case DEVICE_SCIENCE:  return {SCIENCE_STALE_MS,            SCIENCE_FITTED};
    }
    return {0, false};  // C2 and the drive stage tell us their state directly
}

uint8_t classifyDevice(bool ever_reported, const DeviceReport& report,
                       const DeviceLimits& limits, uint32_t now_ms) {
    if (!ever_reported) return HEALTH_NOT_INITIALIZED;

    // Subtracting works even when the millisecond clock wraps back to 0
    // (about every 49 days), because both numbers are unsigned 32-bit.
    const uint32_t since_heard_ms  = now_ms - report.last_heard_ms;
    const uint32_t since_update_ms = now_ms - report.last_update_ms;

    // Nothing is getting through at all: the hardware says the link is
    // broken, or we have not heard a single thing for the whole time limit.
    if (!report.link_up || since_heard_ms >= limits.stale_ms) return HEALTH_DISCONNECTED;

    // It is still talking, but nothing new has arrived: old or repeated data.
    if (since_update_ms >= limits.stale_ms) return HEALTH_STALE;

    if (!report.data_valid || report.device_fault) return HEALTH_FAULT;
    return HEALTH_HEALTHY;
}

bool healthMeansMissing(uint8_t state, bool fitted) {
    if (state == HEALTH_STALE || state == HEALTH_DISCONNECTED) return true;
    return state == HEALTH_NOT_INITIALIZED && fitted;
}

uint8_t deviceProblemLevel(uint8_t device) {
    switch (device) {
        case DEVICE_STEERING:
        case DEVICE_ENCODER:
        case DEVICE_GNSS:
        case DEVICE_ARM:
        case DEVICE_SCIENCE:
            return SAFETY_STATUS_DEGRADED;
    }
    // Jetson, base station, drive stage, power, and any device added later
    // without a decision: FAULT, so a new device is never under-reported.
    return SAFETY_STATUS_FAULT;
}

uint8_t deviceStatus(uint8_t device, uint8_t state) {
    if (state == HEALTH_FAULT) return deviceProblemLevel(device);
    if (healthMeansMissing(state, deviceLimits(device).fitted)) return deviceProblemLevel(device);
    if (state == HEALTH_DEGRADED) return SAFETY_STATUS_DEGRADED;
    return SAFETY_STATUS_SAFE;
}
}
