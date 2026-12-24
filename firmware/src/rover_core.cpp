#include "rover_core.h"

namespace rover {
RoverCore::RoverCore(MillisFn now_ms, const DeviceSet& devices, uint16_t boot_faults)
    : now_ms_(now_ms),
      devices_(devices),
      ctl_(now_ms),
      boot_faults_(boot_faults),
      power_faults_(0),
      drive_applied_(0),
      steer_applied_(0),
      encoder_(),
      steering_(),
      power_() {}

bool RoverCore::receive(uint32_t id, const uint8_t* buf, uint8_t len) {
    return ctl_.ingestFrame(id, buf, len);
}

const DriveOutputs& RoverCore::updateOutputs() {
    ctl_.commandedOutputs(drive_applied_, steer_applied_);
    return drive_stage_.update(drive_applied_, steer_applied_, !ctl_.effectiveStop());
}

void RoverCore::report(uint8_t device, const DeviceLink& link, bool valid, bool fault) {
    if (!link.has_data) return;
    ctl_.reportDevice(device, DeviceReport{link.last_update_ms, link.last_heard_ms,
                                           link.link_up, valid, fault});
}

void RoverCore::readDevices() {
    const uint32_t now = now_ms_();

    if (devices_.encoder != nullptr) {
        encoder_ = devices_.encoder->read(now);
        report(DEVICE_ENCODER, encoder_.link, encoderValid(encoder_), false);
    }
    if (devices_.steering != nullptr) {
        steering_ = devices_.steering->read(now);
        report(DEVICE_STEERING, steering_.link, steeringValid(steering_), false);
    }
    if (devices_.gnss != nullptr) {
        const GnssReading r = devices_.gnss->read(now);
        report(DEVICE_GNSS, r.link, gnssValid(r), false);
    }
    if (devices_.power != nullptr) {
        power_ = devices_.power->read(now);
        const bool valid = powerValid(power_);
        report(DEVICE_POWER, power_.link, valid, power_.fault);
        // A nonsense reading cannot raise or clear a power fault.
        if (power_.link.has_data && valid) power_faults_ = powerFaultBits(power_);
    }
    if (devices_.arm != nullptr) {
        const ModuleReading r = devices_.arm->read(now);
        report(DEVICE_ARM, r.link, armValid(r), r.state == MODULE_FAULT);
    }
    if (devices_.science != nullptr) {
        const ModuleReading r = devices_.science->read(now);
        report(DEVICE_SCIENCE, r.link, scienceValid(r), r.state == MODULE_FAULT);
    }

    ctl_.updateFaults(power_faults_, drive_stage_.health());
    ctl_.updateMeasured(measuredDrive(encoder_), steering_.position);
}

void RoverCore::sendTelemetry(FrameSink sink) const {
    const uint8_t seq = ctl_.telemetrySeq();
    uint8_t buf[FRAME_DLC];

    sink(CAN_ID_TELEM_DRIVE_L, buf,
         encodeTelemetryDriveL(ctl_.buildDriveL(encoder_.count_left, steering_.position), seq, buf));
    sink(CAN_ID_TELEM_DRIVE_R, buf,
         encodeTelemetryDriveR(ctl_.buildDriveR(encoder_.count_right), seq, buf));
    sink(CAN_ID_TELEM_POWER, buf,
         encodeTelemetryPower(ctl_.buildPower(power_.current_ca, power_.voltage_cv,
                                              power_faults_, boot_faults_), seq, buf));
    sink(CAN_ID_TELEM_STATE, buf,
         encodeTelemetryState(ctl_.buildState(drive_stage_.health()), seq, buf));
    sink(CAN_ID_TELEM_CMD_ECHO, buf,
         encodeTelemetryCmdEcho(ctl_.buildCmdEcho(drive_applied_, steer_applied_), seq, buf));
    sink(CAN_ID_TELEM_FEEDBACK, buf,
         encodeTelemetryFeedback(ctl_.buildFeedback(), seq, buf));
    sink(CAN_ID_TELEM_SAFETY, buf,
         encodeTelemetrySafety(ctl_.buildSafety(power_faults_, boot_faults_), seq, buf));
}
}
