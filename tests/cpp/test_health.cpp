// NEW (Task 7 part 5): tests for the rover health snapshot.
//
// Part A tests the rules on their own (rover_health.cpp).
// Part B builds a real RoverController with a fake clock, puts it in a
// situation, and checks what the snapshot says.

#include "../../firmware/src/rover_controller.h"
#include "../../firmware/src/rover_health.h"
#include "test_framework.h"

using namespace rover;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static uint32_t g_now = 0;
static uint32_t fakeMillis() { return g_now; }
static void advance(uint32_t ms) { g_now += ms; }

static RoverController freshController(uint32_t start_ms = 1000) {
    g_now = start_ms;
    return RoverController(fakeMillis, DEFAULT_WATCHDOG_TIMEOUT_MS,
                           DEFAULT_TELEMETRY_PERIOD_MS);
}

// One command frame from the operator, through the real decoder.
static uint8_t g_seq = 0;
static bool sendFrame(RoverController& ctl, uint8_t mode, int16_t drive = 0,
                      bool stop = false, bool c2_lost = false) {
    ControlMsg m;
    m.drive_cmd = drive; m.steer_cmd = 0; m.mode = mode; m.stop = stop;
    m.autonomy_abort = false; m.return_request = false;
    m.indicator_request = INDICATOR_OFF; m.c2_lost = c2_lost;
    m.from_autonomy = false; m.seq = ++g_seq;
    uint8_t buf[8] = {0};
    return ctl.ingestFrame(CAN_ID_CONTROL, buf, encodeControl(m, buf));
}

// The drive stage, encoders and steering all report "fine, up to date".
static void allFresh(RoverController& ctl) {
    ctl.updateFaults(0, CTRL_HEALTH_OK);
    ctl.updateFeedback(g_now, true, g_now, true);
}

// Driving forward in TELEOP with everything working.
static void drivingHealthy(RoverController& ctl) {
    sendFrame(ctl, MODE_TELEOP, 500);
    allFresh(ctl);
}

// Let `ms` pass in 50 ms steps while the Jetson and the sensors keep talking.
// Anything else (GNSS, Arm...) goes quiet during this time.
static void keepTalking(RoverController& ctl, uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 50) {
        advance(50);
        sendFrame(ctl, MODE_TELEOP, 500);
        allFresh(ctl);
    }
}

// A report saying "good data, just now".
static DeviceReport goodReport() { return DeviceReport{g_now, true, true, false}; }

// The flag, but only if the device is fitted (see rover_config.h).
static uint32_t ifFitted(bool fitted, uint32_t flag) { return fitted ? flag : 0u; }

// Every flag in the list, old and new.
static const uint32_t OLD_FLAGS[] = {
    FAULT_COMM_TIMEOUT, FAULT_OVER_CURRENT, FAULT_ESTOP_ACTIVE, FAULT_ENCODER_FAULT,
    FAULT_UNDERVOLTAGE, FAULT_FIRMWARE_FAULT, FAULT_PROTOCOL_ERROR, FAULT_C2_LINK_LOST,
    FAULT_SEQ_GAP, FAULT_CRC_ERROR, FAULT_CMD_SOURCE, FAULT_STALE_FEEDBACK,
    FAULT_STEERING_FAULT,
};
static const uint32_t NEW_FLAGS[] = {
    FAULT_JETSON_LINK_LOST, FAULT_ENCODER_STALE, FAULT_STEERING_STALE,
    FAULT_GNSS_STALE, FAULT_INVALID_FEEDBACK, FAULT_ARM_LINK_LOST,
    FAULT_SCIENCE_LINK_LOST, FAULT_POWER_SYSTEM, FAULT_DRIVE_STAGE,
};

// The devices that are judged by time.
static const uint8_t TIMED_DEVICES[] = {
    DEVICE_JETSON, DEVICE_STEERING, DEVICE_ENCODER, DEVICE_GNSS,
    DEVICE_POWER, DEVICE_ARM, DEVICE_SCIENCE,
};

// The snapshot must say the same thing as every telemetry frame and accessor.
// Called from many tests, after setting up different situations.
static void checkAgreesWithTelemetry(const RoverController& ctl, uint16_t sensor = 0) {
    const RoverHealth h = ctl.health(sensor);
    CHECK_EQ(h.status, ctl.safetyStatus(sensor));
    CHECK_EQ(h.status, ctl.buildSafety(sensor).status);
    CHECK_EQ(h.active(), ctl.faultSet(sensor));
    CHECK_EQ(wireFaultWord(h.active()), ctl.buildPower(0, 2400, sensor).fault_status);
    CHECK_EQ(h.mode, ctl.buildState().mode);
    CHECK_EQ(h.cmd_source, ctl.buildFeedback().cmd_source);
    CHECK_EQ(h.cmd_age_ms, ctl.buildDriveR(0).cmd_age_ms);
    CHECK_EQ(h.device_age_ms[DEVICE_ENCODER], ctl.buildFeedback().encoder_age_ms);
    CHECK_EQ(h.device_age_ms[DEVICE_STEERING], ctl.buildFeedback().steer_age_ms);
    CHECK_EQ(h.device_age_ms[DEVICE_JETSON], ctl.buildSafety().jetson_age_ms);

    // A flag is a warning or a fault, never both.
    CHECK_EQ(h.warnings & h.faults, 0u);
    // Any fault means the status is FAULT; any warning means it isn't SAFE.
    if (h.faults != 0)   CHECK_EQ(h.status, SAFETY_STATUS_FAULT);
    if (h.warnings != 0) CHECK(h.status != SAFETY_STATUS_SAFE);
}

// ===========================================================================
// Part A: the rules on their own
// ===========================================================================

static const DeviceLimits TEST_LIMITS = {100, 400, true};  // STALE at 100 ms, DISCONNECTED at 400 ms

static void a_device_that_never_reported_is_not_initialized() {
    const DeviceReport r = {0, true, true, false};
    CHECK_EQ(classifyDevice(false, r, TEST_LIMITS, 5000, DISCONNECT_BY_EITHER),
             HEALTH_NOT_INITIALIZED);
}

static void fresh_good_data_is_healthy() {
    const DeviceReport r = {1000, true, true, false};
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1000, DISCONNECT_BY_EITHER), HEALTH_HEALTHY);
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1099, DISCONNECT_BY_EITHER), HEALTH_HEALTHY);
}

static void late_data_is_stale_and_then_disconnected() {
    const DeviceReport r = {1000, true, true, false};
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1100, DISCONNECT_BY_TIME), HEALTH_STALE);
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1399, DISCONNECT_BY_TIME), HEALTH_STALE);
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1400, DISCONNECT_BY_TIME), HEALTH_DISCONNECTED);
}

// Question 1, answer "a signal from the link": time alone only makes it STALE.
static void under_the_link_rule_only_the_link_can_disconnect() {
    DeviceReport r = {1000, true, true, false};
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 999999, DISCONNECT_BY_LINK), HEALTH_STALE);
    r.link_up = false;
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1000, DISCONNECT_BY_LINK), HEALTH_DISCONNECTED);
}

// Question 1, answer "a longer time limit": the link signal is ignored.
static void under_the_time_rule_the_link_signal_is_ignored() {
    const DeviceReport r = {1000, true, false, false};
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1000, DISCONNECT_BY_TIME), HEALTH_HEALTHY);
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1400, DISCONNECT_BY_TIME), HEALTH_DISCONNECTED);
}

// The rule we use until Systems answers: whichever happens first.
static void under_the_either_rule_whichever_comes_first() {
    DeviceReport r = {1000, true, true, false};
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1400, DISCONNECT_BY_EITHER), HEALTH_DISCONNECTED);
    r.link_up = false;
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1000, DISCONNECT_BY_EITHER), HEALTH_DISCONNECTED);
}

static void nonsense_data_or_a_broken_device_is_a_fault() {
    DeviceReport r = {1000, false, true, false};
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1000, DISCONNECT_BY_EITHER), HEALTH_FAULT);
    r = DeviceReport{1000, true, true, true};
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1000, DISCONNECT_BY_EITHER), HEALTH_FAULT);
}

// If data stopped arriving, that is what we report, because whatever the
// device said before is out of date.
static void missing_data_is_reported_before_bad_data() {
    const DeviceReport r = {1000, false, true, true};
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1100, DISCONNECT_BY_EITHER), HEALTH_STALE);
}

// The millisecond clock wraps back to 0 about every 49 days.
static void ages_survive_the_clock_wrapping_around() {
    const DeviceReport r = {0xFFFFFFF0u, true, true, false};
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 0x00000010u, DISCONNECT_BY_EITHER),
             HEALTH_HEALTHY);   // only 32 ms later
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 0x00000060u, DISCONNECT_BY_EITHER),
             HEALTH_STALE);     // 112 ms later
}

static void missing_means_stale_disconnected_or_fitted_but_never_heard() {
    CHECK(healthMeansMissing(HEALTH_STALE, false));
    CHECK(healthMeansMissing(HEALTH_DISCONNECTED, false));
    CHECK(healthMeansMissing(HEALTH_NOT_INITIALIZED, true));
    CHECK(!healthMeansMissing(HEALTH_NOT_INITIALIZED, false));
    CHECK(!healthMeansMissing(HEALTH_HEALTHY, true));
    CHECK(!healthMeansMissing(HEALTH_DEGRADED, true));
    CHECK(!healthMeansMissing(HEALTH_FAULT, true));
}

static void every_timed_device_goes_stale_before_it_disconnects() {
    for (uint8_t d : TIMED_DEVICES) {
        const DeviceLimits l = deviceLimits(d);
        CHECK(l.stale_ms > 0);
        CHECK(l.stale_ms < l.disconnect_ms);
    }
    // The rover always has a Jetson, encoders and steering.
    CHECK(deviceLimits(DEVICE_JETSON).fitted);
    CHECK(deviceLimits(DEVICE_ENCODER).fitted);
    CHECK(deviceLimits(DEVICE_STEERING).fitted);
    // The limits that already existed are reused, not copied.
    CHECK_EQ(deviceLimits(DEVICE_JETSON).stale_ms, DEFAULT_WATCHDOG_TIMEOUT_MS);
    CHECK_EQ(deviceLimits(DEVICE_ENCODER).stale_ms, FEEDBACK_STALE_MS);
    CHECK_EQ(deviceLimits(DEVICE_STEERING).stale_ms, FEEDBACK_STALE_MS);
}

static void every_state_device_and_estop_value_has_a_name() {
    for (uint8_t s = 0; s <= HEALTH_MAX; ++s)   CHECK(std::strcmp(healthStateName(s), "UNKNOWN") != 0);
    for (uint8_t d = 0; d < DEVICE_COUNT; ++d)  CHECK(std::strcmp(deviceName(d), "UNKNOWN") != 0);
    for (uint8_t e = ESTOP_STATE_CLEAR; e <= ESTOP_STATE_LATCHED; ++e) {
        CHECK(std::strcmp(estopStateName(e), "UNKNOWN") != 0);
    }
    CHECK_STREQ(healthStateName(HEALTH_MAX + 1), "UNKNOWN");
    CHECK_STREQ(deviceName(DEVICE_COUNT), "UNKNOWN");
}

// ---- Problem flags ----

static void the_first_16_flags_are_the_wire_word_and_the_new_ones_are_above_it() {
    uint32_t all_new = 0;
    for (uint32_t f : NEW_FLAGS) all_new |= f;
    CHECK_EQ(all_new & WIRE_FAULT_MASK, 0u);
    for (uint32_t f : OLD_FLAGS) CHECK_EQ(f & ~WIRE_FAULT_MASK, 0u);

    CHECK_EQ(wireFaultWord(all_new), 0);
    CHECK_EQ(wireFaultWord(all_new | FAULT_CRC_ERROR), FAULT_CRC_ERROR);
}

static void every_flag_is_its_own_bit_and_has_its_own_name() {
    uint32_t every = 0;
    size_t count = 0;
    for (uint32_t f : OLD_FLAGS) { CHECK_EQ(every & f, 0u); every |= f; ++count; }
    for (uint32_t f : NEW_FLAGS) { CHECK_EQ(every & f, 0u); every |= f; ++count; }

    const char* names[40];
    CHECK_EQ(healthFaultNames(every, names, 40), count);
    for (size_t i = 0; i < count; ++i) {
        for (size_t j = i + 1; j < count; ++j) CHECK(std::strcmp(names[i], names[j]) != 0);
    }
    // One flag in, one name out.
    for (uint32_t f : NEW_FLAGS) CHECK_EQ(healthFaultNames(f, names, 40), 1u);
    healthFaultNames(FAULT_ARM_LINK_LOST, names, 40);
    CHECK_STREQ(names[0], "ARM_LINK_LOST");
}

// For the first 16 bits, the new status rule must give exactly the answer
// Task 6 E's rule gives. Checked for every possible 16-bit value.
static void the_new_status_rule_matches_the_old_one_for_every_16_bit_word() {
    bool all_match = true;
    for (uint32_t w = 0; w <= 0xFFFF; ++w) {
        if (faultSetStatus(w) != faultWordStatus(static_cast<uint16_t>(w))) all_match = false;
    }
    CHECK(all_match);
}

static void each_new_flag_has_the_agreed_level() {
    CHECK_EQ(faultSetStatus(0), SAFETY_STATUS_SAFE);
    // DEGRADED: the rover still works.
    CHECK_EQ(faultSetStatus(FAULT_ENCODER_STALE),     SAFETY_STATUS_DEGRADED);
    CHECK_EQ(faultSetStatus(FAULT_STEERING_STALE),    SAFETY_STATUS_DEGRADED);
    CHECK_EQ(faultSetStatus(FAULT_GNSS_STALE),        SAFETY_STATUS_DEGRADED);
    CHECK_EQ(faultSetStatus(FAULT_INVALID_FEEDBACK),  SAFETY_STATUS_DEGRADED);
    CHECK_EQ(faultSetStatus(FAULT_ARM_LINK_LOST),     SAFETY_STATUS_DEGRADED);
    CHECK_EQ(faultSetStatus(FAULT_SCIENCE_LINK_LOST), SAFETY_STATUS_DEGRADED);
    // FAULT: something the rover needs is gone or broken.
    CHECK_EQ(faultSetStatus(FAULT_JETSON_LINK_LOST),  SAFETY_STATUS_FAULT);
    CHECK_EQ(faultSetStatus(FAULT_POWER_SYSTEM),      SAFETY_STATUS_FAULT);
    CHECK_EQ(faultSetStatus(FAULT_DRIVE_STAGE),       SAFETY_STATUS_FAULT);
    // A flag nobody has put in a list yet counts as FAULT, never less.
    CHECK_EQ(faultSetStatus(0x80000000u), SAFETY_STATUS_FAULT);
    // The worst one wins.
    CHECK_EQ(faultSetStatus(FAULT_ARM_LINK_LOST | FAULT_POWER_SYSTEM), SAFETY_STATUS_FAULT);
}

// ===========================================================================
// Part B: the snapshot from a real controller
// ===========================================================================

static void the_snapshot_just_after_power_on() {
    RoverController ctl = freshController();
    const RoverHealth h = ctl.health();

    CHECK_EQ(h.mode, MODE_SAFE);
    CHECK_EQ(h.cmd_source, CMD_SOURCE_NONE);
    CHECK_EQ(h.cmd_age_ms, CMD_AGE_UNKNOWN);
    CHECK_EQ(h.estop, ESTOP_STATE_CLEAR);
    CHECK_EQ(h.status, SAFETY_STATUS_FAULT);  // no Jetson yet (Task 6 E rule)

    // Nothing has reported yet, so every device is NOT_INITIALIZED.
    for (uint8_t d = 0; d < DEVICE_COUNT; ++d) {
        CHECK_EQ(h.device[d], HEALTH_NOT_INITIALIZED);
        CHECK_EQ(h.device_age_ms[d], FEEDBACK_AGE_UNKNOWN);
    }

    // What is missing: the Jetson (a fault) and the sensors (warnings).
    // Devices the rover does not have yet (GNSS, power, Arm, Science) raise
    // nothing, unless rover_config.h says they are fitted.
    const uint32_t expect_faults =
        FAULT_JETSON_LINK_LOST | ifFitted(POWER_FITTED, FAULT_POWER_SYSTEM);
    const uint32_t expect_warnings =
        FAULT_COMM_TIMEOUT | FAULT_STALE_FEEDBACK |
        FAULT_ENCODER_STALE | FAULT_STEERING_STALE |
        ifFitted(GNSS_FITTED,    FAULT_GNSS_STALE) |
        ifFitted(ARM_FITTED,     FAULT_ARM_LINK_LOST) |
        ifFitted(SCIENCE_FITTED, FAULT_SCIENCE_LINK_LOST);
    CHECK_EQ(h.faults, expect_faults);
    CHECK_EQ(h.warnings, expect_warnings);
    checkAgreesWithTelemetry(ctl);
}

static void the_snapshot_of_a_healthy_rover_driving_in_teleop() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);
    const RoverHealth h = ctl.health();

    CHECK_EQ(h.mode, MODE_TELEOP);
    CHECK_EQ(h.cmd_source, CMD_SOURCE_OPERATOR);
    CHECK_EQ(h.cmd_age_ms, 0);
    CHECK_EQ(h.status, SAFETY_STATUS_SAFE);
    CHECK_EQ(h.warnings, 0u);
    CHECK_EQ(h.faults, 0u);

    CHECK_EQ(h.device[DEVICE_JETSON],   HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_C2],       HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_DRIVE],    HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_STEERING], HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_ENCODER],  HEALTH_HEALTHY);
    // Not on the rover yet, so nothing has reported:
    CHECK_EQ(h.device[DEVICE_GNSS],     HEALTH_NOT_INITIALIZED);
    CHECK_EQ(h.device[DEVICE_POWER],    HEALTH_NOT_INITIALIZED);
    CHECK_EQ(h.device[DEVICE_ARM],      HEALTH_NOT_INITIALIZED);
    CHECK_EQ(h.device[DEVICE_SCIENCE],  HEALTH_NOT_INITIALIZED);

    advance(40);
    const RoverHealth later = ctl.health();
    CHECK_EQ(later.device_age_ms[DEVICE_JETSON], 40);
    CHECK_EQ(later.device_age_ms[DEVICE_C2], 40);   // C2 news comes with the Jetson's
    CHECK_EQ(later.device_age_ms[DEVICE_ENCODER], 40);
    CHECK_EQ(later.device_age_ms[DEVICE_DRIVE], FEEDBACK_AGE_UNKNOWN);  // part of the Teensy, no age
    checkAgreesWithTelemetry(ctl);
}

// The task's "done" test: the snapshot tells what is healthy, what is stale,
// what is missing, and what faults are active.
static void the_snapshot_says_what_is_healthy_stale_and_missing() {
    RoverController ctl = freshController();
    ctl.setDisconnectRule(DISCONNECT_BY_EITHER);
    drivingHealthy(ctl);
    const uint32_t encoder_froze_at = g_now;

    // The encoder stops updating; everything else keeps going.
    for (uint32_t t = 0; t < FEEDBACK_STALE_MS; t += 50) {
        advance(50);
        sendFrame(ctl, MODE_TELEOP, 500);
        ctl.updateFeedback(encoder_froze_at, true, g_now, true);
    }
    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_STALE);
    CHECK_EQ(h.device[DEVICE_STEERING], HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_JETSON], HEALTH_HEALTHY);
    CHECK(h.warnings & FAULT_ENCODER_STALE);
    CHECK(!h.has(FAULT_STEERING_STALE));
    CHECK_EQ(h.device_age_ms[DEVICE_ENCODER], FEEDBACK_STALE_MS);
    CHECK_EQ(h.status, SAFETY_STATUS_DEGRADED);
    checkAgreesWithTelemetry(ctl);

    // Long enough later it counts as gone.
    for (uint32_t t = FEEDBACK_STALE_MS; t < ENCODER_DISCONNECT_MS; t += 50) {
        advance(50);
        sendFrame(ctl, MODE_TELEOP, 500);
        ctl.updateFeedback(encoder_froze_at, true, g_now, true);
    }
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_DISCONNECTED);
    CHECK(h.warnings & FAULT_ENCODER_STALE);
    checkAgreesWithTelemetry(ctl);

    // Good data again: back to HEALTHY, and the warning clears by itself.
    allFresh(ctl);
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_HEALTHY);
    CHECK(!h.has(FAULT_ENCODER_STALE));
    CHECK_EQ(h.status, SAFETY_STATUS_SAFE);
}

static void several_problems_show_at_the_same_time() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);
    const uint32_t encoder_froze_at = g_now;

    sendFrame(ctl, MODE_TELEOP, 500, false, /*c2_lost=*/true);  // base station lost
    ctl.updateEstop(true);                                       // E-stop pressed
    advance(FEEDBACK_STALE_MS);
    ctl.updateFeedback(encoder_froze_at, true, g_now, true);     // encoder stopped
    const RoverHealth h = ctl.health(FAULT_UNDERVOLTAGE);        // and the battery is low

    CHECK(h.faults & FAULT_ESTOP_ACTIVE);
    CHECK(h.faults & FAULT_C2_LINK_LOST);
    CHECK(h.warnings & FAULT_ENCODER_STALE);
    CHECK(h.warnings & FAULT_UNDERVOLTAGE);
    CHECK(!h.has(FAULT_STEERING_STALE));

    CHECK_EQ(h.estop, ESTOP_STATE_PRESSED);
    CHECK_EQ(h.mode, MODE_ESTOP);
    CHECK_EQ(h.status, SAFETY_STATUS_FAULT);
    CHECK_EQ(h.device[DEVICE_C2], HEALTH_DISCONNECTED);
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_STALE);
    CHECK_EQ(h.device[DEVICE_STEERING], HEALTH_HEALTHY);

    const char* names[40];
    CHECK(healthFaultNames(h.active(), names, 40) >= 5);
    checkAgreesWithTelemetry(ctl, FAULT_UNDERVOLTAGE);
}

// "Do not stop the rover for every minor issue." Losing the Arm or the
// Science module is a warning: the rover keeps driving.
static void losing_a_module_is_a_warning_and_the_rover_keeps_driving() {
    struct Module { uint8_t device; uint32_t flag; uint32_t stale_ms; uint32_t disconnect_ms; };
    const Module modules[] = {
        {DEVICE_ARM,     FAULT_ARM_LINK_LOST,     ARM_STALE_MS,     ARM_DISCONNECT_MS},
        {DEVICE_SCIENCE, FAULT_SCIENCE_LINK_LOST, SCIENCE_STALE_MS, SCIENCE_DISCONNECT_MS},
    };
    for (const Module& m : modules) {
        RoverController ctl = freshController();
        ctl.setDisconnectRule(DISCONNECT_BY_EITHER);
        drivingHealthy(ctl);
        ctl.reportDevice(m.device, goodReport());
        CHECK_EQ(ctl.health().device[m.device], HEALTH_HEALTHY);
        CHECK_EQ(ctl.health().status, SAFETY_STATUS_SAFE);

        keepTalking(ctl, m.stale_ms);  // the module goes quiet
        RoverHealth h = ctl.health();
        CHECK_EQ(h.device[m.device], HEALTH_STALE);
        CHECK(h.warnings & m.flag);
        CHECK(!(h.faults & m.flag));
        CHECK_EQ(h.status, SAFETY_STATUS_DEGRADED);
        CHECK_EQ(h.mode, MODE_TELEOP);
        CHECK_EQ(ctl.getCommandedDrive(), 500);  // still driving
        checkAgreesWithTelemetry(ctl);

        keepTalking(ctl, m.disconnect_ms - m.stale_ms);
        CHECK_EQ(ctl.health().device[m.device], HEALTH_DISCONNECTED);
        CHECK_EQ(ctl.getCommandedDrive(), 500);

        ctl.reportDevice(m.device, goodReport());  // it comes back
        h = ctl.health();
        CHECK_EQ(h.device[m.device], HEALTH_HEALTHY);
        CHECK(!h.has(m.flag));
        CHECK_EQ(h.status, SAFETY_STATUS_SAFE);  // DEGRADED clears by itself
    }
}

static void a_gps_that_stops_updating_is_stale() {
    RoverController ctl = freshController();
    ctl.setDisconnectRule(DISCONNECT_BY_EITHER);
    drivingHealthy(ctl);
    ctl.reportDevice(DEVICE_GNSS, goodReport());
    CHECK(!ctl.health().has(FAULT_GNSS_STALE));

    keepTalking(ctl, GNSS_STALE_MS);
    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_GNSS], HEALTH_STALE);
    CHECK(h.warnings & FAULT_GNSS_STALE);
    CHECK_EQ(h.device_age_ms[DEVICE_GNSS], GNSS_STALE_MS);

    keepTalking(ctl, GNSS_DISCONNECT_MS - GNSS_STALE_MS);
    CHECK_EQ(ctl.health().device[DEVICE_GNSS], HEALTH_DISCONNECTED);
    checkAgreesWithTelemetry(ctl);
}

static void nonsense_from_any_device_is_invalid_feedback() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);

    ctl.reportDevice(DEVICE_GNSS, DeviceReport{g_now, false, true, false});  // nonsense position
    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_GNSS], HEALTH_FAULT);
    CHECK(h.warnings & FAULT_INVALID_FEEDBACK);
    CHECK_EQ(h.status, SAFETY_STATUS_DEGRADED);

    ctl.reportDevice(DEVICE_GNSS, goodReport());
    ctl.reportDevice(DEVICE_ARM, DeviceReport{g_now, true, true, true});  // Arm says it is broken
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_GNSS], HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_ARM], HEALTH_FAULT);
    CHECK(h.warnings & FAULT_INVALID_FEEDBACK);
    CHECK_EQ(ctl.getCommandedDrive(), 500);

    // Encoders and steering raise it too, as well as their own old flags.
    ctl.reportDevice(DEVICE_ARM, goodReport());
    ctl.updateFeedback(g_now, false, g_now, true);
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_FAULT);
    CHECK(h.warnings & FAULT_INVALID_FEEDBACK);
    CHECK(h.warnings & FAULT_ENCODER_FAULT);
    checkAgreesWithTelemetry(ctl);
}

static void a_power_problem_is_a_fault() {
    RoverController ctl = freshController();
    ctl.setDisconnectRule(DISCONNECT_BY_EITHER);
    drivingHealthy(ctl);
    ctl.reportDevice(DEVICE_POWER, goodReport());
    CHECK(!ctl.health().has(FAULT_POWER_SYSTEM));

    ctl.reportDevice(DEVICE_POWER, DeviceReport{g_now, true, true, true});  // power board flags a fault
    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_POWER], HEALTH_FAULT);
    CHECK(h.faults & FAULT_POWER_SYSTEM);
    CHECK_EQ(h.status, SAFETY_STATUS_FAULT);
    checkAgreesWithTelemetry(ctl);

    ctl.reportDevice(DEVICE_POWER, goodReport());
    keepTalking(ctl, POWER_STALE_MS);  // power monitor goes quiet
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_POWER], HEALTH_STALE);
    CHECK(h.faults & FAULT_POWER_SYSTEM);
}

// Task 7 part 4: Jetson loss and command timeout are different failures and
// are kept apart. Here the port closes while the last command is still fresh.
static void jetson_link_lost_is_kept_apart_from_command_timeout() {
    RoverController ctl = freshController();
    ctl.setDisconnectRule(DISCONNECT_BY_EITHER);
    drivingHealthy(ctl);
    ctl.updateJetsonPort(false);

    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_JETSON], HEALTH_DISCONNECTED);
    CHECK(h.faults & FAULT_JETSON_LINK_LOST);
    CHECK(!h.has(FAULT_COMM_TIMEOUT));
    checkAgreesWithTelemetry(ctl);

    // Under the "time only" answer, the port signal is ignored.
    ctl.setDisconnectRule(DISCONNECT_BY_TIME);
    CHECK_EQ(ctl.health().device[DEVICE_JETSON], HEALTH_HEALTHY);

    // Port open again: healthy under any rule.
    ctl.setDisconnectRule(DISCONNECT_BY_EITHER);
    ctl.updateJetsonPort(true);
    CHECK_EQ(ctl.health().device[DEVICE_JETSON], HEALTH_HEALTHY);
    CHECK(!ctl.health().has(FAULT_JETSON_LINK_LOST));
}

// The Jetson goes STALE when the command watchdog trips, then DISCONNECTED
// later, unless the rule only listens to the link.
static void the_jetson_goes_stale_then_disconnected() {
    const uint8_t rules[] = {DISCONNECT_BY_TIME, DISCONNECT_BY_LINK, DISCONNECT_BY_EITHER};
    for (uint8_t rule : rules) {
        RoverController ctl = freshController();
        ctl.setDisconnectRule(rule);
        drivingHealthy(ctl);

        advance(DEFAULT_WATCHDOG_TIMEOUT_MS - 1);
        CHECK_EQ(ctl.health().device[DEVICE_JETSON], HEALTH_HEALTHY);
        advance(1);
        RoverHealth h = ctl.health();
        CHECK_EQ(h.device[DEVICE_JETSON], HEALTH_STALE);
        CHECK(h.faults & FAULT_JETSON_LINK_LOST);
        CHECK(h.warnings & FAULT_COMM_TIMEOUT);
        CHECK_EQ(h.device[DEVICE_C2], HEALTH_STALE);  // our news about C2 is old too

        advance(JETSON_DISCONNECT_MS - DEFAULT_WATCHDOG_TIMEOUT_MS);
        CHECK_EQ(ctl.health().device[DEVICE_JETSON],
                 rule == DISCONNECT_BY_LINK ? HEALTH_STALE : HEALTH_DISCONNECTED);
        checkAgreesWithTelemetry(ctl);
    }
}

static void lost_or_damaged_messages_make_the_jetson_degraded() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);
    g_seq += 5;  // pretend 5 frames went missing
    sendFrame(ctl, MODE_TELEOP, 500);
    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_JETSON], HEALTH_DEGRADED);
    CHECK(h.warnings & FAULT_SEQ_GAP);
    checkAgreesWithTelemetry(ctl);
}

static void the_base_station_link_state() {
    RoverController ctl = freshController();
    CHECK_EQ(ctl.deviceHealth(DEVICE_C2), HEALTH_NOT_INITIALIZED);
    sendFrame(ctl, MODE_SAFE);
    CHECK_EQ(ctl.deviceHealth(DEVICE_C2), HEALTH_HEALTHY);
    sendFrame(ctl, MODE_SAFE, 0, false, /*c2_lost=*/true);
    CHECK_EQ(ctl.deviceHealth(DEVICE_C2), HEALTH_DISCONNECTED);
    CHECK(ctl.health().faults & FAULT_C2_LINK_LOST);
    sendFrame(ctl, MODE_SAFE);
    CHECK_EQ(ctl.deviceHealth(DEVICE_C2), HEALTH_HEALTHY);
}

static void the_drive_stage_state() {
    RoverController ctl = freshController();
    CHECK_EQ(ctl.deviceHealth(DEVICE_DRIVE), HEALTH_NOT_INITIALIZED);
    ctl.updateFaults(0, CTRL_HEALTH_OK);
    CHECK_EQ(ctl.deviceHealth(DEVICE_DRIVE), HEALTH_HEALTHY);
    ctl.updateFaults(0, CTRL_HEALTH_DEGRADED);
    CHECK_EQ(ctl.deviceHealth(DEVICE_DRIVE), HEALTH_DEGRADED);
    ctl.updateFaults(0, CTRL_HEALTH_FAULT);
    CHECK_EQ(ctl.deviceHealth(DEVICE_DRIVE), HEALTH_FAULT);
    CHECK(ctl.health().faults & FAULT_DRIVE_STAGE);
    checkAgreesWithTelemetry(ctl);
}

static void the_estop_state() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);
    CHECK_EQ(ctl.health().estop, ESTOP_STATE_CLEAR);
    ctl.updateEstop(true);
    CHECK_EQ(ctl.health().estop, ESTOP_STATE_PRESSED);
    ctl.updateEstop(false);
    CHECK_EQ(ctl.health().estop, ESTOP_STATE_LATCHED);  // released, not cleared yet
    sendFrame(ctl, MODE_SAFE);                          // the operator clears it
    CHECK_EQ(ctl.health().estop, ESTOP_STATE_CLEAR);
}

static void a_report_for_a_device_that_does_not_exist_is_ignored() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);
    ctl.reportDevice(DEVICE_COUNT, goodReport());
    ctl.reportDevice(200, goodReport());
    CHECK_EQ(ctl.deviceHealth(DEVICE_COUNT), HEALTH_NOT_INITIALIZED);
    CHECK_EQ(ctl.deviceAgeMs(DEVICE_COUNT), FEEDBACK_AGE_UNKNOWN);
    CHECK_EQ(ctl.health().status, SAFETY_STATUS_SAFE);
}

// The Jetson, the base station and the drive stage are tracked by the
// controller itself; a stray report about them must not change anything.
static void reports_about_devices_the_controller_tracks_itself_are_ignored() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);
    const DeviceReport broken = {g_now - 5000, false, false, true};
    ctl.reportDevice(DEVICE_JETSON, broken);
    ctl.reportDevice(DEVICE_C2, broken);
    ctl.reportDevice(DEVICE_DRIVE, broken);
    const RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_JETSON], HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_C2], HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_DRIVE], HEALTH_HEALTHY);
    CHECK_EQ(h.active(), 0u);
}

int main() {
    std::printf("test_health\n");
    // Part A
    RUN_TEST(a_device_that_never_reported_is_not_initialized);
    RUN_TEST(fresh_good_data_is_healthy);
    RUN_TEST(late_data_is_stale_and_then_disconnected);
    RUN_TEST(under_the_link_rule_only_the_link_can_disconnect);
    RUN_TEST(under_the_time_rule_the_link_signal_is_ignored);
    RUN_TEST(under_the_either_rule_whichever_comes_first);
    RUN_TEST(nonsense_data_or_a_broken_device_is_a_fault);
    RUN_TEST(missing_data_is_reported_before_bad_data);
    RUN_TEST(ages_survive_the_clock_wrapping_around);
    RUN_TEST(missing_means_stale_disconnected_or_fitted_but_never_heard);
    RUN_TEST(every_timed_device_goes_stale_before_it_disconnects);
    RUN_TEST(every_state_device_and_estop_value_has_a_name);
    RUN_TEST(the_first_16_flags_are_the_wire_word_and_the_new_ones_are_above_it);
    RUN_TEST(every_flag_is_its_own_bit_and_has_its_own_name);
    RUN_TEST(the_new_status_rule_matches_the_old_one_for_every_16_bit_word);
    RUN_TEST(each_new_flag_has_the_agreed_level);
    // Part B
    RUN_TEST(the_snapshot_just_after_power_on);
    RUN_TEST(the_snapshot_of_a_healthy_rover_driving_in_teleop);
    RUN_TEST(the_snapshot_says_what_is_healthy_stale_and_missing);
    RUN_TEST(several_problems_show_at_the_same_time);
    RUN_TEST(losing_a_module_is_a_warning_and_the_rover_keeps_driving);
    RUN_TEST(a_gps_that_stops_updating_is_stale);
    RUN_TEST(nonsense_from_any_device_is_invalid_feedback);
    RUN_TEST(a_power_problem_is_a_fault);
    RUN_TEST(jetson_link_lost_is_kept_apart_from_command_timeout);
    RUN_TEST(the_jetson_goes_stale_then_disconnected);
    RUN_TEST(lost_or_damaged_messages_make_the_jetson_degraded);
    RUN_TEST(the_base_station_link_state);
    RUN_TEST(the_drive_stage_state);
    RUN_TEST(the_estop_state);
    RUN_TEST(a_report_for_a_device_that_does_not_exist_is_ignored);
    RUN_TEST(reports_about_devices_the_controller_tracks_itself_are_ignored);
    return testing::summary("test_health");
}
