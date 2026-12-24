#include "rover_devices.h"

#include "rover_encoder.h"

namespace rover {
namespace {
bool within(int32_t value, int32_t limit) { return value >= -limit && value <= limit; }
}

bool encoderValid(const EncoderReading& r) {
    return within(r.rpm_left, ENCODER_MAX_RPM) && within(r.rpm_right, ENCODER_MAX_RPM);
}

bool steeringValid(const SteeringReading& r) { return isValidCommand(r.position); }

bool gnssValid(const GnssReading& r) {
    // No fix is a normal report, not a bad one.
    return !r.has_fix || (within(r.lat_e7, 900000000) && within(r.lon_e7, 1800000000));
}

bool powerValid(const PowerReading& r) {
    return r.voltage_cv >= 0 && r.voltage_cv <= POWER_MAX_CV && within(r.current_ca, POWER_MAX_CA);
}

bool armValid(const ModuleReading& r) {
    return r.state == MODULE_READY || r.state == MODULE_BUSY || r.state == MODULE_FAULT;
}

bool scienceValid(const ModuleReading& r) {
    return armValid(r) || r.state == MODULE_DATA_READY;
}

uint16_t powerFaultBits(const PowerReading& r) {
    uint16_t bits = 0;
    if (r.current_ca > OVER_CURRENT_CA) bits |= FAULT_OVER_CURRENT;
    if (r.voltage_cv < UNDERVOLTAGE_CV) bits |= FAULT_UNDERVOLTAGE;
    return bits;
}

int16_t measuredDrive(const EncoderReading& r) {
    const int32_t rpm_sum = static_cast<int32_t>(r.rpm_left) + r.rpm_right;
    return static_cast<int16_t>(rpm_sum * CMD_MAX / (2 * ENCODER_MAX_RPM));
}
}
