#include "rover_sim_devices.h"

namespace rover {
namespace {
const DeviceLink NO_DATA = {false, 0, 0, true};

int32_t magnitude(int32_t v) { return v < 0 ? -v : v; }
}

SimEncoderDevice::SimEncoderDevice(uint32_t seed)
    : state_(SIM_ENCODER_NORMAL), plant_(seed), reading_{NO_DATA, 0, 0, 0, 0} {}

void SimEncoderDevice::setState(uint8_t state) {
    state_ = state;
    inject(state == SIM_ENCODER_STALE   ? FB_FAULT_ENCODER_FROZEN
         : state == SIM_ENCODER_INVALID ? FB_FAULT_ENCODER_IMPOSSIBLE
                                        : FB_FAULT_NONE);
}

void SimEncoderDevice::inject(uint8_t fb_fault) {
    fault_left_.arm(fb_fault);
    fault_right_.arm(fb_fault);
}

void SimEncoderDevice::update(const DriveOutputs& out, uint32_t now_ms) {
    plant_.update(out.left_effort, out.right_effort, out.energized, now_ms);
    const bool still = state_ == SIM_ENCODER_ZERO_MOTION;
    left_.update(still ? 0 : scaledFromMps(plant_.left().measured_mps), now_ms);
    right_.update(still ? 0 : scaledFromMps(plant_.right().measured_mps), now_ms);

    EncoderFeedback l = left_.feedback(now_ms);
    EncoderFeedback r = right_.feedback(now_ms);
    SteerFeedback unused = {};
    fault_left_.apply(l, unused, now_ms);
    fault_right_.apply(r, unused, now_ms);

    reading_.link        = {true, l.last_update_ms, now_ms, true};
    reading_.count_left  = l.count;
    reading_.count_right = r.count;
    reading_.rpm_left    = l.rpm;
    reading_.rpm_right   = r.rpm;
}

EncoderReading SimEncoderDevice::read(uint32_t) { return reading_; }

SimSteeringDevice::SimSteeringDevice() : reading_{NO_DATA, 0} {}

void SimSteeringDevice::setState(uint8_t state) {
    inject(state == SIM_STEERING_STALE   ? FB_FAULT_STEER_FROZEN
         : state == SIM_STEERING_INVALID ? FB_FAULT_STEER_IMPOSSIBLE
                                         : FB_FAULT_NONE);
}

void SimSteeringDevice::inject(uint8_t fb_fault) { fault_.arm(fb_fault); }

void SimSteeringDevice::update(const DriveOutputs& out, uint32_t now_ms) {
    plant_.update(out.steer_effort, now_ms);
    SteerFeedback s = plant_.feedback(now_ms);
    EncoderFeedback unused = {};
    fault_.apply(unused, s, now_ms);
    reading_.link     = {true, s.last_update_ms, now_ms, true};
    reading_.position = s.measured;
}

SteeringReading SimSteeringDevice::read(uint32_t) { return reading_; }

SimGnssDevice::SimGnssDevice() : state_(SIM_GNSS_FIX), reading_{NO_DATA, false, 0, 0, 0} {}

GnssReading SimGnssDevice::read(uint32_t now_ms) {
    // The receiver is still talking in every state.
    reading_.link.last_heard_ms = now_ms;
    if (state_ == SIM_GNSS_STALE) return reading_;
    if (state_ == SIM_GNSS_NO_FIX) {
        reading_.has_fix = false;
        reading_.satellites = 0;
        return reading_;
    }

    const bool due = !reading_.link.has_data || !reading_.has_fix
                  || now_ms - reading_.link.last_update_ms >= SIM_GNSS_PERIOD_MS;
    if (due) {
        reading_.link.has_data = true;
        reading_.link.last_update_ms = now_ms;
        reading_.has_fix = true;
        reading_.satellites = 12;
    }
    // 200 degrees north cannot exist.
    reading_.lat_e7 = state_ == SIM_GNSS_INVALID ? 2000000000 : 384063000;
    reading_.lon_e7 = -1107919000;
    return reading_;
}

SimPowerDevice::SimPowerDevice() : state_(SIM_POWER_NORMAL), load_(0) {}

void SimPowerDevice::update(const DriveOutputs& out) {
    load_ = (magnitude(out.left_effort) + magnitude(out.right_effort)) / 2;
}

PowerReading SimPowerDevice::read(uint32_t now_ms) {
    PowerReading r;
    r.link = {true, now_ms, now_ms, true};
    r.current_ca = static_cast<int16_t>(load_ * 3 / 2);
    r.voltage_cv = static_cast<int16_t>(2400 - load_ / 40);
    r.fault = state_ == SIM_POWER_FAULT;
    if (state_ == SIM_POWER_LOW_VOLTAGE) r.voltage_cv = UNDERVOLTAGE_CV - 100;
    if (state_ == SIM_POWER_INVALID)     r.voltage_cv = POWER_MAX_CV + 1;
    return r;
}

SimModuleDevice::SimModuleDevice()
    : state_(MODULE_READY), connected_(true), reading_{NO_DATA, MODULE_READY} {}

ModuleReading SimModuleDevice::read(uint32_t now_ms) {
    if (connected_) {
        reading_.link  = {true, now_ms, now_ms, true};
        reading_.state = state_;
    }
    return reading_;
}

void SimulatedRover::update(const DriveOutputs& out, uint32_t now_ms) {
    encoder.update(out, now_ms);
    steering.update(out, now_ms);
    power.update(out);
}

void SimulatedRover::inject(uint8_t fb_fault) {
    encoder.inject(fb_fault);
    steering.inject(fb_fault);
}

DeviceSet SimulatedRover::devices() {
    DeviceSet d;
    d.encoder  = &encoder;
    d.steering = &steering;
    d.gnss     = &gnss;
    d.power    = &power;
    d.arm      = &arm;
    d.science  = &science;
    return d;
}
}
