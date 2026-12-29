#include "rover_controller.h"
#include <cstdint>

namespace rover {
RoverController::RoverController(MillisFn now_ms,
                                 uint32_t watchdog_timeout_ms,
                                 uint32_t telemetry_period_ms,
                                 uint8_t invalid_command_policy)
    : now_ms_(now_ms),
      watchdog_timeout_ms_(watchdog_timeout_ms),
      telemetry_period_ms_(telemetry_period_ms),
      invalid_command_policy_(invalid_command_policy),
      mode_(MODE_SAFE),
      latched_faults_(0),
      hw_faults_(0),
      hw_health_(CTRL_HEALTH_NOT_REPORTED),
      estop_active_(false),
      estop_latched_(false),
      have_control_(false),
      last_rx_ms_(0),
      have_accepted_(false),
      last_accepted_ms_(0),
      stop_latched_(true),
      last_verdict_(VERDICT_NONE),
      ack_verdict_(VERDICT_NONE),
      ever_wrong_source_(false),
      last_wrong_source_ms_(0),
      ever_mode_conflict_(false),
      last_mode_conflict_ms_(0),
      frames_refused_(0),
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
      measured_rotation_(0),
      jetson_port_open_(true),           // NEW (Task 7 part 5): assume open until told otherwise
      jetson_heard_ms_(0),
      c2_fault_policy_(C2_AUTONOMY_FAULT_POLICY),
      c2_fault_held_(false) {
    last_control_.drive_cmd         = 0;
    last_control_.rotate_cmd        = 0;
    last_control_.mode              = MODE_SAFE;
    last_control_.stop              = true;
    last_control_.autonomy_abort    = false;
    last_control_.return_request    = false;
    last_control_.indicator_request = INDICATOR_OFF;
    last_control_.c2_lost           = true;
    last_control_.from_autonomy     = false;
    last_control_.seq               = 0;
    clearActiveCommand();

    // NEW (Task 7 part 5): no device has reported yet.
    for (uint8_t d = 0; d < DEVICE_COUNT; ++d) {
        device_reported_[d] = false;
        device_report_[d]   = DeviceReport{0, 0, true, false, false};
    }
}

bool RoverController::ingestFrame(uint32_t can_id, const uint8_t* buf, uint8_t len) {
    // NEW (Task 7 part 5): something came through from the Jetson, even if it
    // is rejected below. The health snapshot uses this to tell STALE (still
    // talking, nothing usable) from DISCONNECTED (nothing at all).
    jetson_heard_ms_ = now_ms_();
    if (can_id != CAN_ID_CONTROL) { frames_ignored_++; return false; }

    ControlMsg msg;
    const DecodeResult r = decodeControl(can_id, buf, len, msg);

    latchIfFaulted();
    last_decode_ = r;

    // Gates 1 and 2: did it arrive undamaged, and are all its values allowed?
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
        const bool corrupt = (r == DECODE_BAD_CRC || r == DECODE_BAD_DLC);
        last_verdict_ = corrupt ? VERDICT_REJECT_CORRUPT : VERDICT_REJECT_MALFORMED;
        if (!corrupt) applyInvalidCommandPolicy();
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

    protocol_error_ = false;
    crc_error_      = false;
    last_control_   = msg;
    have_control_   = true;
    last_rx_ms_     = now_ms_();

    // Gate 3: is this sender allowed to ask for this?
    const uint8_t verdict = arbitrate(msg);
    last_verdict_ = verdict;
    ack_verdict_  = verdict;
    if (verdictIsRejection(verdict)) {
        refuse(verdict);
        holdC2Fault();
        latchIfFaulted();
        return false;
    }

    // STOP never changes the mode. A mode change in the same frame must
    // still be allowed on its own.
    if (modeChangeAllowed(msg)) applyMode(msg.mode);

    if (verdict == VERDICT_STOP) {
        stop_latched_ = true;
        clearActiveCommand();
    } else {
        setActiveCommand(msg);
        // Only the OPERATOR can turn STOP off (Systems decision, Task 6 A),
        // and only with a neutral command (drive 0, rotate 0), so the rover
        // can never restart by surprise. The autonomy stack can't release it.
        const bool neutral = msg.drive_cmd == 0 && msg.rotate_cmd == 0;
        if (neutral && !msg.from_autonomy) stop_latched_ = false;
    }

    have_accepted_    = true;
    last_accepted_ms_ = now_ms_();
    control_frames_accepted_++;
    if (msg.mode == MODE_SAFE && !msg.from_autonomy && !estop_active_) {
        estop_latched_ = false;
    }
    holdC2Fault();
    latchIfFaulted();
    return true;
}

uint8_t RoverController::arbitrate(const ControlMsg& msg) const {
    // STOP beats every mode and every sender.
    // In AUTONOMOUS, an abort counts as a STOP.
    if (msg.stop) return VERDICT_STOP;
    if (msg.autonomy_abort && mode_ == MODE_AUTONOMOUS) return VERDICT_STOP;

    if (!modeChangeAllowed(msg)) return VERDICT_REJECT_MODE_REFUSED;

    const bool motion = msg.drive_cmd != 0 || msg.rotate_cmd != 0;
    if (!modePermitsMotion(msg.mode)) {
        return motion ? VERDICT_REJECT_MODE_CONFLICT : VERDICT_ACCEPTED;
    }
    if (sourceOwnsMode(msg.from_autonomy, msg.mode)) return VERDICT_ACCEPTED;

    // A sender may switch the rover into a mode it doesn't own (the operator
    // handing over to AUTONOMOUS), but may not drive in that mode.
    if (msg.mode != mode_ && !motion) return VERDICT_ACCEPTED;
    return VERDICT_REJECT_WRONG_SOURCE;
}

void RoverController::setActiveCommand(const ControlMsg& msg) {
    if (!sourceOwnsMode(msg.from_autonomy, mode_)) {
        clearActiveCommand();
        return;
    }
    active_.drive         = msg.drive_cmd;
    active_.rotate         = msg.rotate_cmd;
    active_.mode          = mode_;
    active_.from_autonomy = msg.from_autonomy;
    active_.valid         = true;
}

void RoverController::clearActiveCommand() {
    active_.drive         = 0;
    active_.rotate         = 0;
    active_.mode          = MODE_SAFE;
    active_.from_autonomy = false;
    active_.valid         = false;
}

void RoverController::refuse(uint8_t verdict) {
    frames_refused_++;
    const uint32_t now = now_ms_();
    if (verdict == VERDICT_REJECT_WRONG_SOURCE) {
        ever_wrong_source_    = true;
        last_wrong_source_ms_ = now;
    } else {
        ever_mode_conflict_    = true;
        last_mode_conflict_ms_ = now;
    }
    applyInvalidCommandPolicy();
}

void RoverController::applyInvalidCommandPolicy() {
    if (invalid_command_policy_ != INVALID_CMD_STOP) return;
    stop_latched_ = true;
    clearActiveCommand();
}

bool RoverController::activeCommandValid() const {
    if (!active_.valid) return false;
    if (active_.mode != activeMode()) return false;
    return sourceOwnsMode(active_.from_autonomy, active_.mode);
}

bool RoverController::heldWithin(bool ever, uint32_t since_ms) const {
    if (!ever) return false;
    return (now_ms_() - since_ms) < REJECT_REPORT_HOLD_MS;
}

bool RoverController::rxFresh() const {
    if (!have_control_) return false;
    return elapsedSinceRx() < watchdog_timeout_ms_;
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

bool RoverController::modeChangeAllowed(const ControlMsg& msg) const {
    const uint8_t to = msg.mode;
    if (to == mode_) return true;
    if (!transitionAllowed(mode_, to, msg.from_autonomy)) return false;
    if (mode_ == MODE_FAULT && hardwareFaultActive()) return false;
    if (to == MODE_TELEOP && msg.c2_lost) return false;
    return true;
}

void RoverController::applyMode(uint8_t to) {
    if (to == mode_) return;
    mode_ = to;
    if (to == MODE_SAFE) {
        // Going to SAFE is the reset button: clear all stored faults.
        latched_faults_     = 0;
        ever_wrong_source_  = false;
        ever_mode_conflict_ = false;
        c2_fault_held_      = false;  // NEW (Task 6 E): SAFE clears a held FAULT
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

// NEW (Task 6 E): remember a base-station loss seen while AUTONOMOUS.
void RoverController::holdC2Fault() {
    if (mode_ == MODE_AUTONOMOUS && last_control_.c2_lost) c2_fault_held_ = true;
}

uint32_t RoverController::elapsedSinceRx() const {
    return now_ms_() - last_rx_ms_;
}

uint32_t RoverController::elapsedSinceAccepted() const {
    return now_ms_() - last_accepted_ms_;
}

uint16_t RoverController::cmdAgeMs() const {
    if (!have_accepted_) return CMD_AGE_UNKNOWN;
    return clampCmdAgeMs(static_cast<int64_t>(elapsedSinceAccepted()));
}

bool RoverController::watchdogTripped() const {
    if (!have_accepted_) return true;
    return elapsedSinceAccepted() >= watchdog_timeout_ms_;
}

bool RoverController::jetsonLinkLost() const {
    if (!have_control_) return true;
    return elapsedSinceRx() >= JETSON_LINK_TIMEOUT_MS;
}

uint8_t RoverController::activeMode() const {
    if (estop_active_ || estop_latched_)
        return MODE_ESTOP;
    if(faultConditionPresent()) 
        return MODE_FAULT;
    return mode_;
}

bool RoverController::modeRefused() const {
    return rxFresh() && ack_verdict_ == VERDICT_REJECT_MODE_REFUSED;
}

bool RoverController::modeConflict() const {
    return heldWithin(ever_mode_conflict_, last_mode_conflict_ms_);
}

// Gate 4, checked every loop: is the rover allowed to move at all right now?
bool RoverController::effectiveStop() const {
    return estop_active_ || estop_latched_ || stop_latched_ ||
        !modePermitsMotion(activeMode());
}

bool RoverController::commandAuthorized() const {
    if (!have_control_) return false;
    if(last_control_.mode != activeMode()) return false;
    return sourceOwnsMode(last_control_.from_autonomy, activeMode());
}

bool RoverController::sourceMismatch() const {
    return heldWithin(ever_wrong_source_, last_wrong_source_ms_);
}

uint8_t RoverController::commandStatus() const {
    if (!have_control_) return CMD_STATUS_NO_COMMAND;
    if (rxFresh()) {
        switch (ack_verdict_) {
            case VERDICT_REJECT_MODE_REFUSED:  return CMD_STATUS_MODE_REFUSED;
            case VERDICT_REJECT_MODE_CONFLICT: return CMD_STATUS_MODE_CONFLICT;
            case VERDICT_REJECT_WRONG_SOURCE:  return CMD_STATUS_WRONG_SOURCE;
        }
    }
    if (effectiveStop()) return CMD_STATUS_STOPPED;
    // Also covers a handover the new owner hasn't followed up yet: the motors
    // are handed 0. NO_COMMAND is kept for "nothing received yet".
    return CMD_STATUS_APPLIED;
}

bool RoverController::returnRequestActive() const {
    if (!have_control_ || watchdogTripped()) return false;
    return last_control_.return_request && activeMode() == MODE_AUTONOMOUS;
}

void RoverController::commandedOutputs(int16_t& drive, int16_t& rotate) const {
    if (watchdogTripped() || effectiveStop() || !activeCommandValid()) {
        drive = 0; rotate = 0; return;
    }
    drive = active_.drive;
    rotate = active_.rotate;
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

// Is the Jetson still talking? Separate from the command timeout: a Jetson
// sending only rejected commands is alive, but has no valid command.
uint8_t RoverController::jetsonLinkState() const {
    if (jetsonLinkLost()) return LINK_LOST;
    if (!rxFresh() || recentlyDegraded()) return LINK_DEGRADED;
    return LINK_OK;
}

// CHANGED: c2_lost is read from every readable frame, so it counts as current
// while readable frames are arriving, even if the commands are being rejected.
uint8_t RoverController::c2LinkState() const {
    if (!rxFresh()) return LINK_NOT_REPORTED;
    return last_control_.c2_lost ? LINK_LOST : LINK_OK;
}

// NEW (Task 6 E2): ms since the last readable frame from the Jetson,
// CMD_AGE_UNKNOWN before the first one. A rejected command counts here but
// does not reset the command age.
uint16_t RoverController::jetsonAgeMs() const {
    if (!have_control_) return CMD_AGE_UNKNOWN;
    return clampCmdAgeMs(static_cast<int64_t>(elapsedSinceRx()));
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

    // NEW (Task 7 part 5): a problem with one device lives in that device's
    // health state, not in the fault word, so check both and keep the worse.
    // For the devices the rover has today this gives the same answer as before.
    const uint8_t from_bits    = faultWordStatus(faultWord(sensor_faults, extra_faults));
    const uint8_t from_devices = devicesStatus();
    const uint8_t worst = from_bits > from_devices ? from_bits : from_devices;
    if (worst != SAFETY_STATUS_SAFE) return worst;

    if (jetsonLinkState() == LINK_DEGRADED || hw_health_ == CTRL_HEALTH_DEGRADED) {
        return SAFETY_STATUS_DEGRADED;  // recent gaps or CRC errors; drive stage saturating
    }
    return SAFETY_STATUS_SAFE;
}

uint16_t RoverController::faultWord(uint16_t sensor_faults, uint16_t extra_faults) const {
    uint16_t faults = static_cast<uint16_t>(sensor_faults | extra_faults);
    // NEW (Task 7 part 5): what the hardware reported in updateFaults(), even
    // if the caller didn't pass it again (the Teensy always passes the same bits).
    faults |= hw_faults_;
    if (watchdogTripped()) faults |= FAULT_COMM_TIMEOUT;
    if (estop_active_ || estop_latched_) faults |= FAULT_ESTOP_ACTIVE;
    if (jetsonLinkLost())  faults |= FAULT_JETSON_LINK_LOST;
    faults |= latched_faults_;
    if (encoderStale() || rotationStale()) faults |= FAULT_STALE_FEEDBACK;
    if (encoderInvalid())                  faults |= FAULT_ENCODER_FAULT;
    if (rotationInvalid())                 faults |= FAULT_ROTATION_FAULT;
    if (protocol_error_)   faults |= FAULT_PROTOCOL_ERROR;
    if (crc_error_)        faults |= FAULT_CRC_ERROR;
    if (seq_gap_)          faults |= FAULT_SEQ_GAP;
    if (c2LinkState() == LINK_LOST) faults |= FAULT_C2_LINK_LOST;
    if (sourceMismatch()) faults |= FAULT_CMD_SOURCE;
    if (modeConflict())   faults |= FAULT_MODE_CONFLICT;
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

TelemetryDriveL RoverController::buildDriveL(int32_t enc_left,
                                             int16_t rotation_fb) const {
    TelemetryDriveL m;
    m.enc_left = enc_left;
    m.rotation_fb = rotation_fb;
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
                                               int16_t rotate_applied) const {
    TelemetryCmdEcho m;
    m.drive_applied = drive_applied;
    m.rotate_applied = rotate_applied;
    m.ack_seq = last_control_.seq;
    m.status  = packCmdStatus(commandStatus(), last_decode_, returnRequestActive());
    return m;
}

int16_t RoverController::getCommandedDrive() const {
    int16_t drive, rotate;
    commandedOutputs(drive, rotate);
    return drive;
}

int16_t RoverController::getCommandedRotation() const {
    int16_t drive, rotate;
    commandedOutputs(drive, rotate);
    return rotate;
}

void RoverController::updateMeasured(int16_t drive, int16_t rotate) {
    measured_drive_    = drive;
    measured_rotation_ = rotate;
}

// NEW (Task 7 part 5): encoders and rotation are now two entries in the same
// device table as everything else. The functions below keep their old names
// and give the same answers as before.
void RoverController::updateFeedback(uint32_t encoder_update_ms, bool encoder_sane,
                                     uint32_t rotation_update_ms, bool rotation_sane) {
    // The readings were taken just now, so we "heard" both devices now, even
    // if the values themselves are old (that is exactly what STALE means).
    const uint32_t now = now_ms_();
    reportDevice(DEVICE_ENCODER,  DeviceReport{encoder_update_ms, now, true, encoder_sane, false});
    reportDevice(DEVICE_ROTATION, DeviceReport{rotation_update_ms, now, true, rotation_sane, false});
}

uint16_t RoverController::encoderAgeMs() const { return deviceAgeMs(DEVICE_ENCODER); }
uint16_t RoverController::rotationAgeMs() const   { return deviceAgeMs(DEVICE_ROTATION); }

// "Stale" here keeps its old meaning: no fresh data, for whatever reason
// (STALE, DISCONNECTED, or never reported).
bool RoverController::encoderStale() const {
    return healthMeansMissing(deviceHealth(DEVICE_ENCODER), true);
}
bool RoverController::rotationStale() const {
    return healthMeansMissing(deviceHealth(DEVICE_ROTATION), true);
}

bool RoverController::encoderInvalid() const {
    return device_reported_[DEVICE_ENCODER] && !device_report_[DEVICE_ENCODER].data_valid;
}

bool RoverController::rotationInvalid() const {
    return device_reported_[DEVICE_ROTATION] && !device_report_[DEVICE_ROTATION].data_valid;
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
            // The Jetson goes through the same rule as every other device,
            // with the command watchdog as its time limit:
            //   frames still arriving, but none readable    STALE
            //   no frames at all, or the USB port closed     DISCONNECTED
            // It is DEGRADED while recent messages were lost or damaged.
            DeviceLimits limits = deviceLimits(DEVICE_JETSON);
            limits.stale_ms = watchdog_timeout_ms_;  // this controller's own watchdog
            const DeviceReport report{last_rx_ms_, jetson_heard_ms_,
                                      jetson_port_open_, true, false};
            const uint8_t state = classifyDevice(have_control_, report, limits, now_ms_());
            if (state == HEALTH_HEALTHY && recentlyDegraded()) return HEALTH_DEGRADED;
            return state;
        }
        case DEVICE_C2:
            // We only know about the base station through the Jetson.
            if (!have_control_)        return HEALTH_NOT_INITIALIZED;
            if (!rxFresh())            return HEALTH_STALE;         // our news about it is old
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
                                  deviceLimits(device), now_ms_());
    }
}

uint16_t RoverController::deviceAgeMs(uint8_t device) const {
    // The base station's news arrives with the Jetson's, so it is just as old.
    if (device == DEVICE_JETSON || device == DEVICE_C2) return jetsonAgeMs();
    if (device >= DEVICE_COUNT || !device_reported_[device]) return FEEDBACK_AGE_UNKNOWN;
    return clampFeedbackAgeMs(
        static_cast<int64_t>(now_ms_() - device_report_[device].last_update_ms));
}

// The worst level (SAFE, DEGRADED or FAULT) that any device's state causes.
uint8_t RoverController::devicesStatus() const {
    uint8_t worst = SAFETY_STATUS_SAFE;
    for (uint8_t d = 0; d < DEVICE_COUNT; ++d) {
        const uint8_t level = deviceStatus(d, deviceHealth(d));
        if (level > worst) worst = level;
    }
    return worst;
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

    // Split the fault word into warnings (DEGRADED level) and faults (FAULT
    // level), using the split Systems agreed in Task 6 E.
    const uint16_t word = faultWord(sensor_faults, extra_faults);
    h.warnings = static_cast<uint16_t>(word & DEGRADED_LEVEL_BITS);
    h.faults   = static_cast<uint16_t>(word & ~DEGRADED_LEVEL_BITS);
    return h;
}

uint8_t RoverController::commandSource() const {
    if (watchdogTripped() || effectiveStop()) return CMD_SOURCE_NONE;
    if (!activeCommandValid())                return CMD_SOURCE_NONE;
    return active_.from_autonomy ? CMD_SOURCE_AUTONOMY : CMD_SOURCE_OPERATOR;
}

TelemetryFeedback RoverController::buildFeedback() const {
    TelemetryFeedback m;
    m.encoder_age_ms  = encoderAgeMs();
    m.rotation_age_ms = rotationAgeMs();
    m.cmd_source      = commandSource();
    uint8_t flags = 0;
    if (encoderStale())    flags |= FB_FLAG_ENCODER_STALE;
    if (rotationStale())   flags |= FB_FLAG_ROTATION_STALE;
    if (encoderInvalid())  flags |= FB_FLAG_ENCODER_INVALID;
    if (rotationInvalid()) flags |= FB_FLAG_ROTATION_INVALID;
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
