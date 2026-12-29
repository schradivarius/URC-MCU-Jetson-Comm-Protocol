// NEW (Task 7 part 5): tests for the rover health snapshot.
//
// Part A tests the rules on their own (rover_health.cpp).
// Part B builds a real RoverController with a fake clock, puts it in a
// situation, and checks what the snapshot says.
//
// STALE and DISCONNECTED follow Systems' answer:
//   STALE         data is still being sent and read, but it is old or repeated
//   DISCONNECTED  a physical block: nothing is being read or sent at all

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

// Builds one command frame from the operator, the way the Jetson would.
static uint8_t g_seq = 0;
static uint8_t buildFrame(uint8_t* buf, uint8_t mode, int16_t drive,
                          bool stop, bool c2_lost) {
    ControlMsg m;
    m.drive_cmd = drive; m.rotate_cmd = 0; m.mode = mode; m.stop = stop;
    m.autonomy_abort = false; m.return_request = false;
    m.indicator_request = INDICATOR_OFF; m.c2_lost = c2_lost;
    m.from_autonomy = false; m.seq = ++g_seq;
    return encodeControl(m, buf);
}

// Sends a good command frame through the real decoder.
static bool sendFrame(RoverController& ctl, uint8_t mode, int16_t drive = 0,
                      bool stop = false, bool c2_lost = false) {
    uint8_t buf[8] = {0};
    const uint8_t len = buildFrame(buf, mode, drive, stop, c2_lost);
    return ctl.ingestFrame(CAN_ID_CONTROL, buf, len);
}

// Sends a frame that got damaged on the way (its checksum no longer matches).
// It still arrives, so the Jetson is still "talking", but it can't be used.
static bool sendDamagedFrame(RoverController& ctl) {
    uint8_t buf[8] = {0};
    const uint8_t len = buildFrame(buf, MODE_TELEOP, 500, false, false);
    buf[0] ^= 0xFF;
    return ctl.ingestFrame(CAN_ID_CONTROL, buf, len);
}

// The drive stage, encoders and rotation all report "fine, up to date".
static void allFresh(RoverController& ctl) {
    ctl.updateFaults(0, CTRL_HEALTH_OK);
    ctl.updateFeedback(g_now, true, g_now, true);
}

// Driving forward in TELEOP with everything working.
static void drivingHealthy(RoverController& ctl) {
    if (ctl.stopLatched()) sendFrame(ctl, MODE_TELEOP);
    sendFrame(ctl, MODE_TELEOP, 500);
    allFresh(ctl);
}

// Let `ms` pass in 50 ms steps while the Jetson and the sensors keep talking.
// Anything else (GNSS, Arm...) hears nothing during this time.
static void keepTalking(RoverController& ctl, uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 50) {
        advance(50);
        sendFrame(ctl, MODE_TELEOP, 500);
        allFresh(ctl);
    }
}

// Like keepTalking(), but `device` also keeps answering, every 50 ms, with
// the same old data from `data_from_ms`. This is Systems' STALE example: we
// read it faster than it updates, so we keep getting the same value.
static void keepTalkingWithOldData(RoverController& ctl, uint32_t ms,
                                   uint8_t device, uint32_t data_from_ms) {
    for (uint32_t t = 0; t < ms; t += 50) {
        keepTalking(ctl, 50);
        ctl.reportDevice(device, DeviceReport{data_from_ms, g_now, true, true, false});
    }
}

// A report saying "new, good data, just now".
static DeviceReport goodReport() { return DeviceReport{g_now, g_now, true, true, false}; }

// The devices that send us data, so each one has a time limit.
static const uint8_t TIMED_DEVICES[] = {
    DEVICE_JETSON, DEVICE_ROTATION, DEVICE_ENCODER, DEVICE_GNSS,
    DEVICE_POWER, DEVICE_ARM, DEVICE_SCIENCE,
};

// The snapshot must say the same thing as every telemetry frame and accessor.
// Called from many tests, after setting up different situations.
static void checkAgreesWithTelemetry(const RoverController& ctl, uint16_t sensor = 0) {
    const RoverHealth h = ctl.health(sensor);
    CHECK_EQ(h.status, ctl.safetyStatus(sensor));
    CHECK_EQ(h.status, ctl.buildSafety(sensor).status);
    CHECK_EQ(h.faultWord(), ctl.faultWord(sensor));
    CHECK_EQ(h.faultWord(), ctl.buildPower(0, 2400, sensor).fault_status);
    CHECK_EQ(h.mode, ctl.buildState().mode);
    CHECK_EQ(h.cmd_source, ctl.buildFeedback().cmd_source);
    CHECK_EQ(h.cmd_age_ms, ctl.buildDriveR(0).cmd_age_ms);
    CHECK_EQ(h.device_age_ms[DEVICE_ENCODER], ctl.buildFeedback().encoder_age_ms);
    CHECK_EQ(h.device_age_ms[DEVICE_ROTATION], ctl.buildFeedback().rotation_age_ms);
    CHECK_EQ(h.device_age_ms[DEVICE_JETSON], ctl.buildSafety().jetson_age_ms);

    // A flag is a warning or a fault, never both, and warnings are only the
    // flags Systems put at DEGRADED level.
    CHECK_EQ(h.warnings & h.faults, 0);
    CHECK_EQ(h.warnings & ~DEGRADED_LEVEL_BITS, 0);
    // Any fault means the status is FAULT; any warning means it isn't SAFE.
    if (h.faults != 0)   CHECK_EQ(h.status, SAFETY_STATUS_FAULT);
    if (h.warnings != 0) CHECK(h.status != SAFETY_STATUS_SAFE);
    // The status is never better than what any one device's state calls for.
    for (uint8_t d = 0; d < DEVICE_COUNT; ++d) {
        CHECK(h.status >= deviceStatus(d, h.device[d]));
    }
}

// ===========================================================================
// Part A: the rules on their own
// ===========================================================================

static const DeviceLimits TEST_LIMITS = {100, true};  // a 100 ms time limit

static void a_device_that_never_reported_is_not_initialized() {
    const DeviceReport r = {0, 0, true, true, false};
    CHECK_EQ(classifyDevice(false, r, TEST_LIMITS, 5000), HEALTH_NOT_INITIALIZED);
}

static void fresh_good_data_is_healthy() {
    const DeviceReport r = {1000, 1000, true, true, false};
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1000), HEALTH_HEALTHY);
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1099), HEALTH_HEALTHY);
}

// Systems' example: the processor reads every 10 ms, but the device stopped
// updating at 1000 ms, so every read returns the same old value.
static void still_answering_with_old_data_is_stale() {
    for (uint32_t now = 1000; now <= 1300; now += 10) {
        const DeviceReport r = {1000, now, true, true, false};  // heard just now, data from 1000
        const uint8_t expect = (now - 1000 < 100) ? HEALTH_HEALTHY : HEALTH_STALE;
        CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, now), expect);
    }
}

// Nothing at all is coming through: a physical block.
static void nothing_coming_through_is_disconnected() {
    const DeviceReport r = {1000, 1000, true, true, false};  // last heard at 1000
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1099), HEALTH_HEALTHY);
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1100), HEALTH_DISCONNECTED);
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 999999), HEALTH_DISCONNECTED);
}

// If the hardware can tell the connection is broken (cable out, port
// closed), there is no need to wait for the time limit.
static void a_broken_link_is_disconnected_straight_away() {
    const DeviceReport r = {1000, 1000, false, true, false};
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1000), HEALTH_DISCONNECTED);
}

// STALE and DISCONNECTED use the SAME time limit. What decides between them
// is what stopped: the new data only, or everything.
static void what_stopped_decides_stale_or_disconnected_not_how_long() {
    const DeviceReport still_answering = {1000, 1100, true, true, false};
    const DeviceReport gone_quiet      = {1000, 1000, true, true, false};
    CHECK_EQ(classifyDevice(true, still_answering, TEST_LIMITS, 1100), HEALTH_STALE);
    CHECK_EQ(classifyDevice(true, gone_quiet,      TEST_LIMITS, 1100), HEALTH_DISCONNECTED);
    // Waiting longer never turns STALE into DISCONNECTED on its own: only
    // the device going quiet does.
    const DeviceReport still_answering_later = {1000, 9000, true, true, false};
    CHECK_EQ(classifyDevice(true, still_answering_later, TEST_LIMITS, 9000), HEALTH_STALE);
}

static void nonsense_data_or_a_broken_device_is_a_fault() {
    DeviceReport r = {1000, 1000, true, false, false};  // data makes no sense
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1000), HEALTH_FAULT);
    r = DeviceReport{1000, 1000, true, true, true};      // device says it is broken
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 1000), HEALTH_FAULT);
}

// If data stopped arriving, that is what we report, because whatever the
// device said before is out of date.
static void missing_data_is_reported_before_bad_data() {
    const DeviceReport answering = {1000, 1100, true, false, true};
    CHECK_EQ(classifyDevice(true, answering, TEST_LIMITS, 1100), HEALTH_STALE);
    const DeviceReport quiet = {1000, 1000, true, false, true};
    CHECK_EQ(classifyDevice(true, quiet, TEST_LIMITS, 1100), HEALTH_DISCONNECTED);
}

// The millisecond clock wraps back to 0 about every 49 days.
static void ages_survive_the_clock_wrapping_around() {
    const DeviceReport r = {0xFFFFFFF0u, 0xFFFFFFF0u, true, true, false};
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 0x00000010u), HEALTH_HEALTHY);       // 32 ms later
    CHECK_EQ(classifyDevice(true, r, TEST_LIMITS, 0x00000060u), HEALTH_DISCONNECTED);  // 112 ms later
    const DeviceReport answering = {0xFFFFFFF0u, 0x00000050u, true, true, false};
    CHECK_EQ(classifyDevice(true, answering, TEST_LIMITS, 0x00000060u), HEALTH_STALE);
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

static void every_device_that_sends_data_has_a_time_limit() {
    for (uint8_t d : TIMED_DEVICES) CHECK(deviceLimits(d).stale_ms > 0);
    // The rover always has a Jetson, encoders and rotation.
    CHECK(deviceLimits(DEVICE_JETSON).fitted);
    CHECK(deviceLimits(DEVICE_ENCODER).fitted);
    CHECK(deviceLimits(DEVICE_ROTATION).fitted);
    // The limits that already existed are reused, not copied.
    CHECK_EQ(deviceLimits(DEVICE_JETSON).stale_ms, DEFAULT_WATCHDOG_TIMEOUT_MS);
    CHECK_EQ(deviceLimits(DEVICE_ENCODER).stale_ms, FEEDBACK_STALE_MS);
    CHECK_EQ(deviceLimits(DEVICE_ROTATION).stale_ms, FEEDBACK_STALE_MS);
    // The newer devices use their own settings from rover_config.h.
    CHECK_EQ(deviceLimits(DEVICE_GNSS).stale_ms, GNSS_STALE_MS);
    CHECK_EQ(deviceLimits(DEVICE_POWER).stale_ms, POWER_STALE_MS);
    CHECK_EQ(deviceLimits(DEVICE_ARM).stale_ms, ARM_STALE_MS);
    CHECK_EQ(deviceLimits(DEVICE_SCIENCE).stale_ms, SCIENCE_STALE_MS);
    CHECK_EQ(deviceLimits(DEVICE_GNSS).fitted, GNSS_FITTED);
    CHECK_EQ(deviceLimits(DEVICE_POWER).fitted, POWER_FITTED);
    CHECK_EQ(deviceLimits(DEVICE_ARM).fitted, ARM_FITTED);
    CHECK_EQ(deviceLimits(DEVICE_SCIENCE).fitted, SCIENCE_FITTED);
    // The base station and the drive stage tell us their state directly.
    CHECK_EQ(deviceLimits(DEVICE_C2).stale_ms, 0u);
    CHECK_EQ(deviceLimits(DEVICE_DRIVE).stale_ms, 0u);
}

static void every_state_device_and_estop_value_has_a_name() {
    for (uint8_t s = 0; s <= HEALTH_MAX; ++s)   CHECK(std::strcmp(healthStateName(s), "UNKNOWN") != 0);
    for (uint8_t d = 0; d < DEVICE_COUNT; ++d)  CHECK(std::strcmp(deviceName(d), "UNKNOWN") != 0);
    for (uint8_t e = ESTOP_STATE_CLEAR; e <= ESTOP_STATE_LATCHED; ++e) {
        CHECK(std::strcmp(estopStateName(e), "UNKNOWN") != 0);
    }
    CHECK_STREQ(healthStateName(HEALTH_MAX + 1), "UNKNOWN");
    CHECK_STREQ(deviceName(DEVICE_COUNT), "UNKNOWN");
    CHECK_STREQ(healthStateName(HEALTH_STALE), "STALE");
    CHECK_STREQ(deviceName(DEVICE_ARM), "ARM");
}

// ---- How serious each device's problems are ----

static void each_device_has_the_agreed_level() {
    // FAULT: the rover can't do its job without it.
    CHECK_EQ(deviceProblemLevel(DEVICE_JETSON),   SAFETY_STATUS_FAULT);
    CHECK_EQ(deviceProblemLevel(DEVICE_C2),       SAFETY_STATUS_FAULT);
    CHECK_EQ(deviceProblemLevel(DEVICE_DRIVE),    SAFETY_STATUS_FAULT);
    CHECK_EQ(deviceProblemLevel(DEVICE_POWER),    SAFETY_STATUS_FAULT);
    // DEGRADED: the rover still works without it.
    CHECK_EQ(deviceProblemLevel(DEVICE_ROTATION), SAFETY_STATUS_DEGRADED);
    CHECK_EQ(deviceProblemLevel(DEVICE_ENCODER),  SAFETY_STATUS_DEGRADED);
    CHECK_EQ(deviceProblemLevel(DEVICE_GNSS),     SAFETY_STATUS_DEGRADED);
    CHECK_EQ(deviceProblemLevel(DEVICE_ARM),      SAFETY_STATUS_DEGRADED);
    CHECK_EQ(deviceProblemLevel(DEVICE_SCIENCE),  SAFETY_STATUS_DEGRADED);
    // A device added later without a decision counts as FAULT, never less.
    CHECK_EQ(deviceProblemLevel(DEVICE_COUNT),    SAFETY_STATUS_FAULT);
}

static void what_each_device_state_means_for_the_rover() {
    for (uint8_t d = 0; d < DEVICE_COUNT; ++d) {
        const uint8_t level = deviceProblemLevel(d);
        CHECK_EQ(deviceStatus(d, HEALTH_HEALTHY),      SAFETY_STATUS_SAFE);
        CHECK_EQ(deviceStatus(d, HEALTH_DEGRADED),     SAFETY_STATUS_DEGRADED);
        CHECK_EQ(deviceStatus(d, HEALTH_STALE),        level);
        CHECK_EQ(deviceStatus(d, HEALTH_DISCONNECTED), level);
        CHECK_EQ(deviceStatus(d, HEALTH_FAULT),        level);
        // Never heard from: only a problem if it is supposed to be there.
        const uint8_t never_heard =
            deviceLimits(d).fitted ? level : static_cast<uint8_t>(SAFETY_STATUS_SAFE);
        CHECK_EQ(deviceStatus(d, HEALTH_NOT_INITIALIZED), never_heard);
    }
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

    // The same flags Task 6 E already sent: no command yet, no sensor data yet.
    CHECK_EQ(h.faults, FAULT_JETSON_LINK_LOST);
    CHECK_EQ(h.warnings, FAULT_COMM_TIMEOUT | FAULT_STALE_FEEDBACK);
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
    CHECK_EQ(h.device[DEVICE_ROTATION], HEALTH_HEALTHY);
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
    drivingHealthy(ctl);
    const uint32_t encoder_froze_at = g_now;

    // The encoder keeps being read, but its value stops changing.
    // Everything else keeps going.
    for (uint32_t t = 0; t < FEEDBACK_STALE_MS; t += 50) {
        advance(50);
        sendFrame(ctl, MODE_TELEOP, 500);
        ctl.updateFeedback(encoder_froze_at, true, g_now, true);
    }
    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_STALE);
    CHECK_EQ(h.device[DEVICE_ROTATION], HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_JETSON], HEALTH_HEALTHY);
    CHECK_EQ(h.device_age_ms[DEVICE_ENCODER], FEEDBACK_STALE_MS);
    CHECK(h.warnings & FAULT_STALE_FEEDBACK);  // the flag Task 6 E already had
    CHECK_EQ(h.status, SAFETY_STATUS_DEGRADED);
    CHECK_EQ(h.mode, MODE_TELEOP);
    checkAgreesWithTelemetry(ctl);

    // Then its cable is pulled, and the encoder driver can tell.
    ctl.reportDevice(DEVICE_ENCODER, DeviceReport{encoder_froze_at, g_now, false, true, false});
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_DISCONNECTED);
    CHECK(h.warnings & FAULT_STALE_FEEDBACK);
    CHECK_EQ(h.status, SAFETY_STATUS_DEGRADED);
    checkAgreesWithTelemetry(ctl);

    // Good data again: back to HEALTHY, and the warning clears by itself.
    allFresh(ctl);
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_HEALTHY);
    CHECK(!h.has(FAULT_STALE_FEEDBACK));
    CHECK_EQ(h.status, SAFETY_STATUS_SAFE);
}

// The feedback stops arriving at all, then comes back in two steps.
static void feedback_that_stops_completely_is_disconnected() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);
    const uint32_t last_data = g_now;

    // The Jetson keeps talking; nothing at all comes from the sensors.
    for (uint32_t t = 0; t < FEEDBACK_STALE_MS; t += 50) {
        advance(50);
        sendFrame(ctl, MODE_TELEOP, 500);
    }
    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_DISCONNECTED);
    CHECK_EQ(h.device[DEVICE_ROTATION], HEALTH_DISCONNECTED);
    CHECK(h.warnings & FAULT_STALE_FEEDBACK);
    CHECK_EQ(h.status, SAFETY_STATUS_DEGRADED);
    checkAgreesWithTelemetry(ctl);

    // They answer again, but only with the same old values: STALE.
    ctl.updateFeedback(last_data, true, last_data, true);
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_STALE);
    CHECK_EQ(h.device[DEVICE_ROTATION], HEALTH_STALE);

    // New values: HEALTHY.
    allFresh(ctl);
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_ROTATION], HEALTH_HEALTHY);
    CHECK_EQ(h.status, SAFETY_STATUS_SAFE);
}

static void several_problems_show_at_the_same_time() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);
    const uint32_t encoder_froze_at = g_now;

    sendFrame(ctl, MODE_TELEOP, 500, false, /*c2_lost=*/true);  // base station lost
    ctl.updateEstop(true);                                       // E-stop pressed
    advance(FEEDBACK_STALE_MS);
    ctl.updateFeedback(encoder_froze_at, true, g_now, true);     // encoder value frozen
    const RoverHealth h = ctl.health(FAULT_UNDERVOLTAGE);        // and the battery is low

    CHECK(h.faults & FAULT_ESTOP_ACTIVE);
    CHECK(h.faults & FAULT_C2_LINK_LOST);
    CHECK(h.warnings & FAULT_STALE_FEEDBACK);
    CHECK(h.warnings & FAULT_UNDERVOLTAGE);

    CHECK_EQ(h.estop, ESTOP_STATE_PRESSED);
    CHECK_EQ(h.mode, MODE_ESTOP);
    CHECK_EQ(h.status, SAFETY_STATUS_FAULT);
    CHECK_EQ(h.device[DEVICE_C2], HEALTH_DISCONNECTED);
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_STALE);
    CHECK_EQ(h.device[DEVICE_ROTATION], HEALTH_HEALTHY);

    const char* names[16];
    CHECK_EQ(faultNames(h.faultWord(), names, 16), 4u);
    checkAgreesWithTelemetry(ctl, FAULT_UNDERVOLTAGE);
}

// "Do not stop the rover for every minor issue." A problem with the Arm or
// the Science module makes the rover DEGRADED, and it keeps driving.
// The problem shows in that module's own state, so the fault word the Jetson
// gets today does not change.
static void a_module_problem_is_degraded_and_the_rover_keeps_driving() {
    struct Module { uint8_t device; uint32_t stale_ms; };
    const Module modules[] = {
        {DEVICE_ARM,     ARM_STALE_MS},
        {DEVICE_SCIENCE, SCIENCE_STALE_MS},
    };
    for (const Module& m : modules) {
        RoverController ctl = freshController();
        drivingHealthy(ctl);
        ctl.reportDevice(m.device, goodReport());
        CHECK_EQ(ctl.health().device[m.device], HEALTH_HEALTHY);
        CHECK_EQ(ctl.health().status, SAFETY_STATUS_SAFE);

        // It keeps answering, but with the same old data: STALE.
        keepTalkingWithOldData(ctl, m.stale_ms, m.device, g_now);
        RoverHealth h = ctl.health();
        CHECK_EQ(h.device[m.device], HEALTH_STALE);
        CHECK_EQ(h.device_age_ms[m.device], m.stale_ms);
        CHECK_EQ(h.status, SAFETY_STATUS_DEGRADED);
        CHECK_EQ(h.faultWord(), 0u);
        CHECK_EQ(h.mode, MODE_TELEOP);
        CHECK_EQ(ctl.getCommandedDrive(), 500);  // still driving
        checkAgreesWithTelemetry(ctl);

        // Then it goes completely quiet: DISCONNECTED.
        keepTalking(ctl, m.stale_ms);
        h = ctl.health();
        CHECK_EQ(h.device[m.device], HEALTH_DISCONNECTED);
        CHECK_EQ(h.status, SAFETY_STATUS_DEGRADED);
        CHECK_EQ(h.faultWord(), 0u);
        CHECK_EQ(ctl.getCommandedDrive(), 500);
        checkAgreesWithTelemetry(ctl);

        // It comes back: HEALTHY, and DEGRADED clears by itself.
        ctl.reportDevice(m.device, goodReport());
        h = ctl.health();
        CHECK_EQ(h.device[m.device], HEALTH_HEALTHY);
        CHECK_EQ(h.status, SAFETY_STATUS_SAFE);
    }
}

static void gps_stale_and_disconnected() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);
    ctl.reportDevice(DEVICE_GNSS, goodReport());
    CHECK_EQ(ctl.health().device[DEVICE_GNSS], HEALTH_HEALTHY);

    // The receiver keeps sending, but the same position every time.
    keepTalkingWithOldData(ctl, GNSS_STALE_MS, DEVICE_GNSS, g_now);
    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_GNSS], HEALTH_STALE);
    CHECK_EQ(h.device_age_ms[DEVICE_GNSS], GNSS_STALE_MS);
    CHECK_EQ(h.status, SAFETY_STATUS_DEGRADED);
    checkAgreesWithTelemetry(ctl);

    // The GPS driver sees its serial line is dead: DISCONNECTED right away.
    ctl.reportDevice(DEVICE_GNSS, DeviceReport{g_now, g_now, false, true, false});
    CHECK_EQ(ctl.health().device[DEVICE_GNSS], HEALTH_DISCONNECTED);

    // Back, then silent with no link signal: DISCONNECTED after the time limit.
    ctl.reportDevice(DEVICE_GNSS, goodReport());
    keepTalking(ctl, GNSS_STALE_MS - 50);
    CHECK_EQ(ctl.health().device[DEVICE_GNSS], HEALTH_HEALTHY);
    keepTalking(ctl, 50);
    CHECK_EQ(ctl.health().device[DEVICE_GNSS], HEALTH_DISCONNECTED);
    CHECK_EQ(ctl.getCommandedDrive(), 500);
    checkAgreesWithTelemetry(ctl);
}

static void nonsense_from_a_device_puts_that_device_in_fault() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);

    ctl.reportDevice(DEVICE_GNSS, DeviceReport{g_now, g_now, true, false, false});  // nonsense position
    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_GNSS], HEALTH_FAULT);
    CHECK_EQ(h.status, SAFETY_STATUS_DEGRADED);
    CHECK_EQ(h.faultWord(), 0u);  // the detail is in the GNSS state
    checkAgreesWithTelemetry(ctl);

    ctl.reportDevice(DEVICE_GNSS, goodReport());
    ctl.reportDevice(DEVICE_ARM, DeviceReport{g_now, g_now, true, true, true});  // Arm says it is broken
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_GNSS], HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_ARM], HEALTH_FAULT);
    CHECK_EQ(h.status, SAFETY_STATUS_DEGRADED);
    CHECK_EQ(ctl.getCommandedDrive(), 500);

    // Encoders and rotation also keep the flags Task 6 E already sent.
    ctl.reportDevice(DEVICE_ARM, goodReport());
    ctl.updateFeedback(g_now, false, g_now, true);
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_FAULT);
    CHECK(h.warnings & FAULT_ENCODER_FAULT);
    ctl.updateFeedback(g_now, true, g_now, false);
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_ENCODER], HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_ROTATION], HEALTH_FAULT);
    CHECK(h.warnings & FAULT_ROTATION_FAULT);
    checkAgreesWithTelemetry(ctl);
}

// Power is at FAULT level (PROVISIONAL): any problem with it makes the
// status FAULT.
static void a_power_problem_is_a_fault() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);
    ctl.reportDevice(DEVICE_POWER, goodReport());
    CHECK_EQ(ctl.health().status, SAFETY_STATUS_SAFE);

    ctl.reportDevice(DEVICE_POWER, DeviceReport{g_now, g_now, true, true, true});  // power board flags a fault
    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_POWER], HEALTH_FAULT);
    CHECK_EQ(h.status, SAFETY_STATUS_FAULT);
    checkAgreesWithTelemetry(ctl);

    ctl.reportDevice(DEVICE_POWER, goodReport());
    keepTalking(ctl, POWER_STALE_MS);  // power monitor goes quiet
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_POWER], HEALTH_DISCONNECTED);
    CHECK_EQ(h.status, SAFETY_STATUS_FAULT);
    checkAgreesWithTelemetry(ctl);
}

// Task 7 part 4: Jetson loss and command timeout are different failures and
// are kept apart. Here the USB port closes while the last command is fresh.
static void a_closed_jetson_port_is_disconnected_not_a_command_timeout() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);
    ctl.updateJetsonPort(false);

    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_JETSON], HEALTH_DISCONNECTED);
    CHECK(!h.has(FAULT_COMM_TIMEOUT));
    CHECK_EQ(h.status, SAFETY_STATUS_FAULT);
    checkAgreesWithTelemetry(ctl);

    ctl.updateJetsonPort(true);
    h = ctl.health();
    CHECK_EQ(h.device[DEVICE_JETSON], HEALTH_HEALTHY);
    CHECK_EQ(h.status, SAFETY_STATUS_SAFE);
}

// The Jetson stops sending anything: DISCONNECTED when the command watchdog
// trips, the same moment Task 6 E already raised COMM_TIMEOUT.
static void a_silent_jetson_is_disconnected() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);

    advance(DEFAULT_WATCHDOG_TIMEOUT_MS - 1);
    CHECK_EQ(ctl.health().device[DEVICE_JETSON], HEALTH_HEALTHY);
    advance(1);
    const RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_JETSON], HEALTH_DISCONNECTED);
    CHECK(h.warnings & FAULT_COMM_TIMEOUT);
    CHECK_EQ(h.device[DEVICE_C2], HEALTH_STALE);  // our news about C2 is old now
    CHECK_EQ(h.status, SAFETY_STATUS_FAULT);
    checkAgreesWithTelemetry(ctl);
}

// The Jetson is still sending, but every frame arrives damaged, so none can
// be used: STALE (talking, but nothing new), not DISCONNECTED.
static void a_jetson_sending_only_damaged_frames_is_stale() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);

    for (uint32_t t = 0; t < DEFAULT_WATCHDOG_TIMEOUT_MS; t += 50) {
        advance(50);
        CHECK(!sendDamagedFrame(ctl));
    }
    RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_JETSON], HEALTH_STALE);
    CHECK(h.warnings & FAULT_COMM_TIMEOUT);
    CHECK(h.warnings & FAULT_CRC_ERROR);
    CHECK_EQ(h.status, SAFETY_STATUS_FAULT);
    checkAgreesWithTelemetry(ctl);

    // Good frames again: DEGRADED for a while (recent damage), then HEALTHY.
    sendFrame(ctl, MODE_SAFE);
    CHECK_EQ(ctl.health().device[DEVICE_JETSON], HEALTH_DEGRADED);
    for (uint32_t t = 0; t < LINK_DEGRADED_HOLD_MS; t += 50) {
        advance(50);
        sendFrame(ctl, MODE_SAFE);
    }
    CHECK_EQ(ctl.health().device[DEVICE_JETSON], HEALTH_HEALTHY);
}

static void lost_messages_make_the_jetson_degraded() {
    RoverController ctl = freshController();
    drivingHealthy(ctl);
    g_seq += 5;  // pretend 5 frames went missing
    sendFrame(ctl, MODE_TELEOP, 500);
    const RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_JETSON], HEALTH_DEGRADED);
    CHECK(h.warnings & FAULT_SEQ_GAP);
    CHECK_EQ(h.status, SAFETY_STATUS_DEGRADED);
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
    CHECK_EQ(ctl.health().status, SAFETY_STATUS_FAULT);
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
    const DeviceReport broken = {g_now - 5000, g_now - 5000, false, false, true};
    ctl.reportDevice(DEVICE_JETSON, broken);
    ctl.reportDevice(DEVICE_C2, broken);
    ctl.reportDevice(DEVICE_DRIVE, broken);
    const RoverHealth h = ctl.health();
    CHECK_EQ(h.device[DEVICE_JETSON], HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_C2], HEALTH_HEALTHY);
    CHECK_EQ(h.device[DEVICE_DRIVE], HEALTH_HEALTHY);
    CHECK_EQ(h.faultWord(), 0u);
    CHECK_EQ(h.status, SAFETY_STATUS_SAFE);
}

int main() {
    std::printf("test_health\n");
    // Part A
    RUN_TEST(a_device_that_never_reported_is_not_initialized);
    RUN_TEST(fresh_good_data_is_healthy);
    RUN_TEST(still_answering_with_old_data_is_stale);
    RUN_TEST(nothing_coming_through_is_disconnected);
    RUN_TEST(a_broken_link_is_disconnected_straight_away);
    RUN_TEST(what_stopped_decides_stale_or_disconnected_not_how_long);
    RUN_TEST(nonsense_data_or_a_broken_device_is_a_fault);
    RUN_TEST(missing_data_is_reported_before_bad_data);
    RUN_TEST(ages_survive_the_clock_wrapping_around);
    RUN_TEST(missing_means_stale_disconnected_or_fitted_but_never_heard);
    RUN_TEST(every_device_that_sends_data_has_a_time_limit);
    RUN_TEST(every_state_device_and_estop_value_has_a_name);
    RUN_TEST(each_device_has_the_agreed_level);
    RUN_TEST(what_each_device_state_means_for_the_rover);
    // Part B
    RUN_TEST(the_snapshot_just_after_power_on);
    RUN_TEST(the_snapshot_of_a_healthy_rover_driving_in_teleop);
    RUN_TEST(the_snapshot_says_what_is_healthy_stale_and_missing);
    RUN_TEST(feedback_that_stops_completely_is_disconnected);
    RUN_TEST(several_problems_show_at_the_same_time);
    RUN_TEST(a_module_problem_is_degraded_and_the_rover_keeps_driving);
    RUN_TEST(gps_stale_and_disconnected);
    RUN_TEST(nonsense_from_a_device_puts_that_device_in_fault);
    RUN_TEST(a_power_problem_is_a_fault);
    RUN_TEST(a_closed_jetson_port_is_disconnected_not_a_command_timeout);
    RUN_TEST(a_silent_jetson_is_disconnected);
    RUN_TEST(a_jetson_sending_only_damaged_frames_is_stale);
    RUN_TEST(lost_messages_make_the_jetson_degraded);
    RUN_TEST(the_base_station_link_state);
    RUN_TEST(the_drive_stage_state);
    RUN_TEST(the_estop_state);
    RUN_TEST(a_report_for_a_device_that_does_not_exist_is_ignored);
    RUN_TEST(reports_about_devices_the_controller_tracks_itself_are_ignored);
    return testing::summary("test_health");
}
