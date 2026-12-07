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
    //                        STALE after                  DISCONNECTED after      fitted?
    switch (device) {
        case DEVICE_JETSON:   return {DEFAULT_WATCHDOG_TIMEOUT_MS, JETSON_DISCONNECT_MS,   true};
        case DEVICE_STEERING: return {FEEDBACK_STALE_MS,           STEERING_DISCONNECT_MS, true};
        case DEVICE_ENCODER:  return {FEEDBACK_STALE_MS,           ENCODER_DISCONNECT_MS,  true};
        case DEVICE_GNSS:     return {GNSS_STALE_MS,               GNSS_DISCONNECT_MS,     GNSS_FITTED};
        case DEVICE_POWER:    return {POWER_STALE_MS,              POWER_DISCONNECT_MS,    POWER_FITTED};
        case DEVICE_ARM:      return {ARM_STALE_MS,                ARM_DISCONNECT_MS,      ARM_FITTED};
        case DEVICE_SCIENCE:  return {SCIENCE_STALE_MS,            SCIENCE_DISCONNECT_MS,  SCIENCE_FITTED};
    }
    return {0, 0, false};  // C2 and the drive stage are not judged by time
}

uint8_t classifyDevice(bool ever_reported, const DeviceReport& report,
                       const DeviceLimits& limits, uint32_t now_ms, uint8_t rule) {
    if (!ever_reported) return HEALTH_NOT_INITIALIZED;

    const bool use_link = (rule == DISCONNECT_BY_LINK || rule == DISCONNECT_BY_EITHER);
    const bool use_time = (rule == DISCONNECT_BY_TIME || rule == DISCONNECT_BY_EITHER);

    // Subtracting works even when the millisecond clock wraps back to 0
    // (about every 49 days), because both numbers are unsigned 32-bit.
    const uint32_t age_ms = now_ms - report.last_update_ms;

    if (use_link && !report.link_up)                 return HEALTH_DISCONNECTED;
    if (use_time && age_ms >= limits.disconnect_ms)  return HEALTH_DISCONNECTED;
    if (age_ms >= limits.stale_ms)                   return HEALTH_STALE;
    if (!report.data_valid || report.device_fault)   return HEALTH_FAULT;
    return HEALTH_HEALTHY;
}

bool healthMeansMissing(uint8_t state, bool fitted) {
    if (state == HEALTH_STALE || state == HEALTH_DISCONNECTED) return true;
    return state == HEALTH_NOT_INITIALIZED && fitted;
}

uint16_t wireFaultWord(uint32_t faults) {
    return static_cast<uint16_t>(faults & WIRE_FAULT_MASK);
}

uint8_t faultSetStatus(uint32_t faults) {
    if ((faults & ~ALL_DEGRADED_LEVEL_BITS) != 0) return SAFETY_STATUS_FAULT;
    if (faults != 0)                              return SAFETY_STATUS_DEGRADED;
    return SAFETY_STATUS_SAFE;
}

size_t healthFaultNames(uint32_t faults, const char** out, size_t cap) {
    // The first 16 flags already have names in rover_protocol.cpp.
    size_t n = faultNames(wireFaultWord(faults), out, cap);

    static const uint32_t bits[] = {
        FAULT_JETSON_LINK_LOST, FAULT_ENCODER_STALE, FAULT_STEERING_STALE,
        FAULT_GNSS_STALE, FAULT_INVALID_FEEDBACK, FAULT_ARM_LINK_LOST,
        FAULT_SCIENCE_LINK_LOST, FAULT_POWER_SYSTEM, FAULT_DRIVE_STAGE,
    };
    static const char* names[] = {
        "JETSON_LINK_LOST", "ENCODER_STALE", "STEERING_STALE",
        "GNSS_STALE", "INVALID_FEEDBACK", "ARM_LINK_LOST",
        "SCIENCE_LINK_LOST", "POWER_SYSTEM", "DRIVE_STAGE",
    };
    static_assert(sizeof(bits) / sizeof(bits[0]) == sizeof(names) / sizeof(names[0]),
                  "every new flag needs a name");
    for (size_t i = 0; i < sizeof(bits) / sizeof(bits[0]) && n < cap; ++i) {
        if (faults & bits[i]) out[n++] = names[i];
    }
    return n;
}
}
