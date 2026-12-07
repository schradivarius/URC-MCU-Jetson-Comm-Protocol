#include "rover_controller.h"
#include <cstdint>

namespace rover {
RoverController::RoverController(MillisFn now_ms,
                                 uint32_t watchdog_timeout_ms,
                                 uint32_t telemetry_period_ms)
    : now_ms_(now_ms),
      watchdog_timeout_ms_(watchdog_timeout_ms),
      telemetry_period_ms_(telemetry_period_ms),
      mode_(MODE_SAFE),
      latched_faults_(0),
      hw_faults_(0),
      hw_health_(CTRL_HEALTH_NOT_REPORTED),
      estop_active_(false),
      estop_latched_(false),
      have_control_(false),
      last_control_ms_(0),
      next_telemetry_ms_(now_ms ? now_ms() : 0),
      telemetry_seq_(0),
      have_seq_(false),
      last_seq_(0),
      last_decode_(DECODE_OK),
      protocol_error_(false),
      crc_error_(false),
      seq_gap_(false),
      last_degraded_ms_(0),
      ever_degraded_(false),
      control_frames_accepted_(0),
      frames_ignored_(0),
      seq_gaps_seen_(0),
      crc_errors_seen_(0),
      frames_lost_estimate_(0),
      measured_drive_(0),
      measured_steering_(0),
      jetson_port_open_(true),           // NEW (Task 7 part 5): assume open until told otherwise
      disconnect_rule_(DISCONNECT_RULE),
      c2_fault_policy_(C2_AUTONOMY_FAULT_POLICY),
      c2_fault_held_(false) {
    last_control_.drive_cmd         = 0;
    last_control_.steer_cmd         = 0;
    last_control_.mode              = MODE_SAFE;
    last_control_.stop              = true;
    last_control_.autonomy_abort    = false;
    last_control_.return_request    = false;
    last_control_.indicator_request = INDICATOR_OFF;
    last_control_.c2_lost           = true;
    last_control_.from_autonomy     = false;
    last_control_.seq               = 0;

    // NEW (Task 7 part 5): no device has reported yet.
    for (uint8_t d = 0; d < DEVICE_COUNT; ++d) {
        device_reported_[d] = false;
        device_report_[d]   = DeviceReport{0, false, true, false};
    }
}

bool RoverController::ingestFrame(uint32_t can_id, const uint8_t* buf, uint8_t len) {
    if (can_id != CAN_ID_CONTROL) { frames_ignored_++; return false; }

    ControlMsg msg;
    const DecodeResult r = decodeControl(can_id, buf, len, msg);

    latchIfFaulted();
    last_decode_ = r;

    if (r != DECODE_OK) {
        frames_ignored_++;
        if (r == DECODE_BAD_CRC) {
            crc_error_ = true;
            crc_errors_seen_++;
            last_degraded_ms_ = now_ms_();
            ever_degraded_ = true;
        } else {
            protocol_error_ = true;
        }
        return false;
    }

    if (have_seq_) {
        const uint8_t delta = seqDelta(last_seq_, msg.seq);
        if (delta != 1) {
            seq_gap_ = true;
            seq_gaps_seen_++;
            if (delta > 1) frames_lost_estimate_ += static_cast<uint32_t>(delta - 1);
            last_degraded_ms_ = now_ms_();
            ever_degraded_ = true;
        } else {
            seq_gap_ = false;
        }
    }
    last_seq_ = msg.seq;
    have_seq_ = true;

    protocol_error_  = false;
    crc_error_       = false;
    last_control_    = msg;
    have_control_    = true;
    last_control_ms_ = now_ms_();
    control_frames_accepted_++;
    requestMode(msg);
    // NEW (Task 6 E): remember a base-station loss seen while AUTONOMOUS.
    if (mode_ == MODE_AUTONOMOUS && msg.c2_lost) c2_fault_held_ = true;
    latchIfFaulted();
    return true;
}

void RoverController:: updateFaults(uint16_t hardware_faults, uint8_t controller_health) {
    hw_faults_ = hardware_faults;
    hw_health_ = controller_health;
    latchIfFaulted();
}

void RoverController::updateEstop(bool active) {
    estop_active_ = active;
    if(active)
        estop_latched_ = true;
}

void RoverController::requestMode(const ControlMsg& msg){
    if (msg.mode == MODE_SAFE && !msg.from_autonomy && !estop_active_) {
        estop_latched_ = false;
    }
    const uint8_t to = msg.mode;
    if(to == mode_) return;
    if(!transitionAllowed(mode_, to, msg.from_autonomy)) return;
    if(mode_ == MODE_FAULT && hardwareFaultActive()) return;
    if(to ==MODE_TELEOP && msg.c2_lost) return;
    mode_ = to;
    if(to == MODE_SAFE) {
        latched_faults_ = 0;
        c2_fault_held_ = false;  // NEW (Task 6 E): SAFE clears a held FAULT
    }
}

uint16_t RoverController::faultCauses()const{
    uint16_t causes = static_cast<uint16_t>(hw_faults_ & FAULT_CRITICAL_MASK);
    if(watchdogTripped()) causes |= FAULT_COMM_TIMEOUT;
    if(mode_ == MODE_TELEOP && last_control_.c2_lost) causes |= FAULT_C2_LINK_LOST;
    return causes;
}

bool RoverController::hardwareFaultActive()const{
    return (hw_faults_ & FAULT_CRITICAL_MASK) != 0 || hw_health_ == CTRL_HEALTH_FAULT;
}

bool RoverController::faultConditionPresent()const{
    if(!modePermitsMotion(mode_)) return false;
    return faultCauses() != 0 || hw_health_ == CTRL_HEALTH_FAULT;
}

void RoverController::latchIfFaulted(){
    if(!faultConditionPresent()) return;
    latched_faults_ = faultCauses();
    mode_ = MODE_FAULT;
}

uint32_t RoverController::elapsedSinceControl() const {
    return now_ms_() - last_control_ms_;
}

uint16_t RoverController::cmdAgeMs() const {
    if (!have_control_) return CMD_AGE_UNKNOWN;
    return clampCmdAgeMs(static_cast<int64_t>(elapsedSinceControl()));
}

bool RoverController::watchdogTripped() const {
    if (!have_control_) return true;
    return elapsedSinceControl() >= watchdog_timeout_ms_;
}

uint8_t RoverController::activeMode() const {
    if (estop_active_ || estop_latched_)
        return MODE_ESTOP;
    if(faultConditionPresent()) 
        return MODE_FAULT;
    return mode_;
}

bool RoverController::modeRefused() const{
    if(!have_control_ || watchdogTripped()) return false;
    return last_control_.mode != activeMode();
}

bool RoverController::effectiveStop() const {
    return estop_active_ || estop_latched_ || last_control_.stop || 
        !modePermitsMotion(activeMode()) || (last_control_.autonomy_abort 
        && activeMode() == MODE_AUTONOMOUS);
}

bool RoverController::commandAuthorized() const {
    if (!have_control_) return false;
    if(last_control_.mode != activeMode()) return false;
    return sourceOwnsMode(last_control_.from_autonomy, activeMode());
}

bool RoverController::sourceMismatch() const {
    if (!modePermitsMotion(activeMode())) return false;
    if(modeRefused() || last_control_.stop) return false;
    return !commandAuthorized();
}

uint8_t RoverController::commandStatus() const {
    if (!have_control_)       return CMD_STATUS_NO_COMMAND;
    if(modeRefused())         return CMD_STATUS_MODE_REFUSED;
    if (effectiveStop())      return CMD_STATUS_STOPPED;
    if (!commandAuthorized()) return CMD_STATUS_WRONG_SOURCE;
    return CMD_STATUS_APPLIED;
}

bool RoverController::returnRequestActive() const {
    if (!have_control_ || watchdogTripped()) return false;
    return last_control_.return_request && activeMode() == MODE_AUTONOMOUS;
}

void RoverController::commandedOutputs(int16_t& drive, int16_t& steer) const {
    if (effectiveStop() || !commandAuthorized()) { drive = 0; steer = 0; return; }
    drive = last_control_.drive_cmd;
    steer = last_control_.steer_cmd;
}

bool RoverController::telemetryDue() {
    const uint32_t now = now_ms_();
    const int32_t since_due = static_cast<int32_t>(now - next_telemetry_ms_);
    if (since_due < 0) return false;

    next_telemetry_ms_ += telemetry_period_ms_;
    if (static_cast<int32_t>(now - next_telemetry_ms_)
            > static_cast<int32_t>(telemetry_period_ms_)) {
        next_telemetry_ms_ = now + telemetry_period_ms_;
    }
    telemetry_seq_++;
    return true;
}

bool RoverController::recentlyDegraded() const {
    if (!ever_degraded_) return false;
    return (now_ms_() - last_degraded_ms_) < LINK_DEGRADED_HOLD_MS;
}

uint8_t RoverController::jetsonLinkState() const {
    if (watchdogTripped()) return LINK_LOST;
    if (recentlyDegraded()) return LINK_DEGRADED;
    return LINK_OK;
}

uint8_t RoverController::c2LinkState() const {
    if (!have_control_)    return LINK_NOT_REPORTED;
    if (watchdogTripped()) return LINK_NOT_REPORTED;
    return last_control_.c2_lost ? LINK_LOST : LINK_OK;
}

// NEW (Task 6 E2): ms since the last frame from the Jetson, CMD_AGE_UNKNOWN
// before the first one. Today this is the same clock as the command age.
uint16_t RoverController::jetsonAgeMs() const {
    if (!have_control_) return CMD_AGE_UNKNOWN;
    return clampCmdAgeMs(static_cast<int64_t>(elapsedSinceControl()));
}

// NEW (Task 6 E): a C2 loss seen in AUTONOMOUS keeps the status at FAULT
// until SAFE, under the HOLD_UNTIL_SAFE policy.
bool RoverController::faultHeld() const {
    return c2_fault_policy_ == C2_FAULT_HOLD_UNTIL_SAFE && c2_fault_held_;
}

// NEW (Task 6 E1): the one place the safety status is decided. Checked from
// worst to mildest, so the worst condition wins.
uint8_t RoverController::safetyStatus(uint16_t sensor_faults, uint16_t extra_faults) const {
    const uint8_t mode = activeMode();
    if (mode == MODE_FAULT || mode == MODE_ESTOP) return SAFETY_STATUS_FAULT;  // stopped by a fault or E-stop
    if (jetsonLinkState() == LINK_LOST)            return SAFETY_STATUS_FAULT;  // no Jetson, in any mode
    if (hardwareFaultActive())                      return SAFETY_STATUS_FAULT;  // over-current, drive stage fault
    if (faultHeld())                                return SAFETY_STATUS_FAULT;  // C2 lost in AUTONOMOUS, until SAFE

    // NEW (Task 7 part 5): reads the full 32-bit list, so problems that are
    // not on the wire yet (Arm, Science, GPS...) still count. For the first
    // 16 bits this gives exactly the same answer as before.
    const uint8_t from_bits = faultSetStatus(faultSet(sensor_faults, extra_faults));
    if (from_bits != SAFETY_STATUS_SAFE) return from_bits;

    if (jetsonLinkState() == LINK_DEGRADED || hw_health_ == CTRL_HEALTH_DEGRADED) {
        return SAFETY_STATUS_DEGRADED;  // recent gaps or CRC errors; drive stage saturating
    }
    return SAFETY_STATUS_SAFE;
}

// NEW (Task 7 part 5): the 16-bit word the Jetson gets is now just the first
// 16 bits of the full list, so the two can never disagree.
uint16_t RoverController::faultWord(uint16_t sensor_faults, uint16_t extra_faults) const {
    return wireFaultWord(faultSet(sensor_faults, extra_faults));
}

// NEW (Task 7 part 5): the one place every problem flag is decided. This used
// to be the body of faultWord(); the lines marked NEW below are added.
uint32_t RoverController::faultSet(uint16_t sensor_faults, uint16_t extra_faults) const {
    uint32_t faults = static_cast<uint16_t>(sensor_faults | extra_faults);
    faults |= hw_faults_;  // NEW: what the hardware reported, even if the caller didn't pass it again
    if (watchdogTripped()) faults |= FAULT_COMM_TIMEOUT;
    if (estop_active_ || estop_latched_) faults |= FAULT_ESTOP_ACTIVE;
    faults |= latched_faults_;
    if (encoderStale() || steerStale()) faults |= FAULT_STALE_FEEDBACK;
    if (encoderInvalid())               faults |= FAULT_ENCODER_FAULT;
    if (steerInvalid())                 faults |= FAULT_STEERING_FAULT;
    if (protocol_error_)   faults |= FAULT_PROTOCOL_ERROR;
    if (crc_error_)        faults |= FAULT_CRC_ERROR;
    if (seq_gap_)          faults |= FAULT_SEQ_GAP;
    if (c2LinkState() == LINK_LOST) faults |= FAULT_C2_LINK_LOST;
    if (sourceMismatch()) faults |= FAULT_CMD_SOURCE;

    // NEW (Task 7 part 5): flags that only exist in the full 32-bit list.
    if (deviceMissing(DEVICE_JETSON))    faults |= FAULT_JETSON_LINK_LOST;
    if (encoderStale())                  faults |= FAULT_ENCODER_STALE;
    if (steerStale())                    faults |= FAULT_STEERING_STALE;
    if (deviceMissing(DEVICE_GNSS))      faults |= FAULT_GNSS_STALE;
    if (deviceMissing(DEVICE_ARM))       faults |= FAULT_ARM_LINK_LOST;
    if (deviceMissing(DEVICE_SCIENCE))   faults |= FAULT_SCIENCE_LINK_LOST;
    if (deviceMissing(DEVICE_POWER) || deviceReportsFault(DEVICE_POWER)) {
        faults |= FAULT_POWER_SYSTEM;
    }
    if (hw_health_ == CTRL_HEALTH_FAULT) faults |= FAULT_DRIVE_STAGE;
    for (uint8_t d = 0; d < DEVICE_COUNT; ++d) {
        if (deviceReportsFault(d)) faults |= FAULT_INVALID_FEEDBACK;
    }
    return faults;
}

uint8_t RoverController::indicatorState() const {
    const uint8_t mode = activeMode();
    if (mode == MODE_ESTOP) return INDICATOR_FAULT;

    if (mode == MODE_FAULT) return INDICATOR_FAULT;

    if (mode == MODE_SAFE) return INDICATOR_OFF;

    if (mode == MODE_TELEOP) return INDICATOR_TELEOP;

    if (commandAuthorized()
            && last_control_.indicator_request == INDICATOR_ARRIVED) {
        return INDICATOR_ARRIVED;
    }
    return INDICATOR_AUTONOMOUS;
}

TelemetryDriveL RoverController::buildDriveL(int32_t enc_left, int16_t steer_fb) const {
    TelemetryDriveL m;
    m.enc_left = enc_left;
    m.steer_fb = steer_fb;
    return m;
}

TelemetryDriveR RoverController::buildDriveR(int32_t enc_right) const {
    TelemetryDriveR m;
    m.enc_right  = enc_right;
    m.cmd_age_ms = cmdAgeMs();
    return m;
}

TelemetryPower RoverController::buildPower(int16_t current_ca, int16_t voltage_cv,
                                           uint16_t sensor_faults,
                                           uint16_t extra_faults) const {
    TelemetryPower m;
    m.current_ca   = current_ca;
    m.voltage_cv   = voltage_cv;
    m.fault_status = faultWord(sensor_faults, extra_faults);
    return m;
}

TelemetryState RoverController::buildState(uint8_t controller_health) const {
    TelemetryState m;
    m.mode              = activeMode();
    m.jetson_link       = jetsonLinkState();
    m.c2_link           = c2LinkState();
    m.controller_health = controller_health;
    m.indicator_state   = indicatorState();
    m.reserved          = 0;
    return m;
}

TelemetryCmdEcho RoverController::buildCmdEcho(int16_t drive_applied,
                                               int16_t steer_applied) const {
    TelemetryCmdEcho m;
    m.drive_applied = drive_applied;
    m.steer_applied = steer_applied;
    m.ack_seq = last_control_.seq;
    m.status  = packCmdStatus(commandStatus(), last_decode_, returnRequestActive());
    return m;
}

int16_t RoverController::getCommandedDrive() const {
    int16_t drive, steer;
    commandedOutputs(drive, steer);
    return drive;
}

int16_t RoverController::getCommandedSteer() const {
    int16_t drive, steer;
    commandedOutputs(drive, steer);
    return steer;
}

void RoverController::updateMeasured(int16_t drive, int16_t steer) {
    measured_drive_    = drive;
    measured_steering_ = steer;
}

// NEW (Task 7 part 5): encoders and steering are now two entries in the same
// device table as everything else. The functions below keep their old names
// and give the same answers as before.
void RoverController::updateFeedback(uint32_t encoder_update_ms, bool encoder_sane,
                                     uint32_t steer_update_ms,  bool steer_sane) {
    reportDevice(DEVICE_ENCODER,  DeviceReport{encoder_update_ms, encoder_sane, true, false});
    reportDevice(DEVICE_STEERING, DeviceReport{steer_update_ms,   steer_sane,   true, false});
}

uint16_t RoverController::encoderAgeMs() const { return deviceAgeMs(DEVICE_ENCODER); }
uint16_t RoverController::steerAgeMs() const   { return deviceAgeMs(DEVICE_STEERING); }

bool RoverController::encoderStale() const { return deviceMissing(DEVICE_ENCODER); }
bool RoverController::steerStale() const   { return deviceMissing(DEVICE_STEERING); }

bool RoverController::encoderInvalid() const {
    return device_reported_[DEVICE_ENCODER] && !device_report_[DEVICE_ENCODER].data_valid;
}

bool RoverController::steerInvalid() const {
    return device_reported_[DEVICE_STEERING] && !device_report_[DEVICE_STEERING].data_valid;
}

// ---------------------------------------------------------------------------
// NEW (Task 7 part 5): device health and the health snapshot
// ---------------------------------------------------------------------------

void RoverController::reportDevice(uint8_t device, const DeviceReport& report) {
    if (device >= DEVICE_COUNT) return;
    // The controller tracks these three itself, so a report for them is ignored.
    if (device == DEVICE_JETSON || device == DEVICE_C2 || device == DEVICE_DRIVE) return;
    device_reported_[device] = true;
    device_report_[device]   = report;
}

uint8_t RoverController::deviceHealth(uint8_t device) const {
    switch (device) {
        case DEVICE_JETSON: {
            // The Jetson goes through the same rule as every other device.
            // It goes STALE when the command watchdog trips, and DEGRADED
            // while recent messages were lost or damaged.
            DeviceLimits limits = deviceLimits(DEVICE_JETSON);
            limits.stale_ms = watchdog_timeout_ms_;  // this controller's own watchdog
            const DeviceReport report{last_control_ms_, true, jetson_port_open_, false};
            const uint8_t state = classifyDevice(have_control_, report, limits,
                                                 now_ms_(), disconnect_rule_);
            if (state == HEALTH_HEALTHY && recentlyDegraded()) return HEALTH_DEGRADED;
            return state;
        }
        case DEVICE_C2:
            // We only know about the base station through the Jetson.
            if (!have_control_)        return HEALTH_NOT_INITIALIZED;
            if (watchdogTripped())     return HEALTH_STALE;         // our news about it is old
            if (last_control_.c2_lost) return HEALTH_DISCONNECTED;  // the Jetson says it is gone
            return HEALTH_HEALTHY;
        case DEVICE_DRIVE:
            // The drive stage tells us its own state every loop.
            switch (hw_health_) {
                case CTRL_HEALTH_OK:       return HEALTH_HEALTHY;
                case CTRL_HEALTH_DEGRADED: return HEALTH_DEGRADED;
                case CTRL_HEALTH_FAULT:    return HEALTH_FAULT;
            }
            return HEALTH_NOT_INITIALIZED;
        default:
            if (device >= DEVICE_COUNT) return HEALTH_NOT_INITIALIZED;
            return classifyDevice(device_reported_[device], device_report_[device],
                                  deviceLimits(device), now_ms_(), disconnect_rule_);
    }
}

uint16_t RoverController::deviceAgeMs(uint8_t device) const {
    // The base station's news arrives with the Jetson's, so it is just as old.
    if (device == DEVICE_JETSON || device == DEVICE_C2) return jetsonAgeMs();
    if (device >= DEVICE_COUNT || !device_reported_[device]) return FEEDBACK_AGE_UNKNOWN;
    return clampFeedbackAgeMs(
        static_cast<int64_t>(now_ms_() - device_report_[device].last_update_ms));
}

// We are not hearing from it: STALE, DISCONNECTED, or never heard from even
// though the rover has it.
bool RoverController::deviceMissing(uint8_t device) const {
    return healthMeansMissing(deviceHealth(device), deviceLimits(device).fitted);
}

// It reported, and either its data makes no sense or it says it is broken.
bool RoverController::deviceReportsFault(uint8_t device) const {
    if (device >= DEVICE_COUNT || !device_reported_[device]) return false;
    const DeviceReport& r = device_report_[device];
    return !r.data_valid || r.device_fault;
}

RoverHealth RoverController::health(uint16_t sensor_faults, uint16_t extra_faults) const {
    RoverHealth h;
    h.mode       = activeMode();
    h.cmd_source = commandSource();
    h.cmd_age_ms = cmdAgeMs();
    h.status     = safetyStatus(sensor_faults, extra_faults);

    if (estop_active_)       h.estop = ESTOP_STATE_PRESSED;
    else if (estop_latched_) h.estop = ESTOP_STATE_LATCHED;
    else                     h.estop = ESTOP_STATE_CLEAR;

    for (uint8_t d = 0; d < DEVICE_COUNT; ++d) {
        h.device[d]        = deviceHealth(d);
        h.device_age_ms[d] = deviceAgeMs(d);
    }

    // Split the flags into warnings (DEGRADED level) and faults (FAULT level).
    const uint32_t all = faultSet(sensor_faults, extra_faults);
    h.warnings = all & ALL_DEGRADED_LEVEL_BITS;
    h.faults   = all & ~ALL_DEGRADED_LEVEL_BITS;
    return h;
}

uint8_t RoverController::commandSource() const {
    if (!have_control_ || watchdogTripped())      return CMD_SOURCE_NONE;
    if (!modePermitsMotion(activeMode()))          return CMD_SOURCE_NONE;
    if (!commandAuthorized())                      return CMD_SOURCE_NONE;
    return last_control_.from_autonomy ? CMD_SOURCE_AUTONOMY : CMD_SOURCE_OPERATOR;
}

TelemetryFeedback RoverController::buildFeedback() const {
    TelemetryFeedback m;
    m.encoder_age_ms = encoderAgeMs();
    m.steer_age_ms   = steerAgeMs();
    m.cmd_source     = commandSource();
    uint8_t flags = 0;
    if (encoderStale())   flags |= FB_FLAG_ENCODER_STALE;
    if (steerStale())     flags |= FB_FLAG_STEER_STALE;
    if (encoderInvalid()) flags |= FB_FLAG_ENCODER_INVALID;
    if (steerInvalid())   flags |= FB_FLAG_STEER_INVALID;
    m.flags = flags;
    return m;
}

// NEW (Task 6 E2): builds the TELEM_SAFETY frame.
TelemetrySafety RoverController::buildSafety(uint16_t sensor_faults, uint16_t extra_faults) const {
    TelemetrySafety m;
    m.status        = safetyStatus(sensor_faults, extra_faults);
    m.jetson_age_ms = jetsonAgeMs();
    uint8_t flags = 0;
    if (stopActive())   flags |= SAFETY_FLAG_STOP;
    if (estop_active_)  flags |= SAFETY_FLAG_ESTOP_ACTIVE;
    if (estop_latched_) flags |= SAFETY_FLAG_ESTOP_LATCHED;
    // Held FAULT whose cause (the C2 loss) has already cleared: send SAFE.
    if (faultHeld() && c2LinkState() != LINK_LOST) flags |= SAFETY_FLAG_FAULT_HELD;
    m.flags = flags;
    return m;
}
}
