// The whole control loop (RoverCore) run against the simulated devices.

#include <initializer_list>

#include "../../firmware/src/rover_core.h"
#include "../../firmware/src/rover_sim_devices.h"
#include "test_framework.h"

using namespace rover;

static uint32_t g_now = 0;
static uint32_t fakeMillis() { return g_now; }

static uint32_t g_frames[8];
static uint8_t  g_payload[8][FRAME_DLC];
static int      g_frame_count = 0;
static void captureFrame(uint32_t id, const uint8_t* buf, uint8_t len) {
    if (g_frame_count >= 8) return;
    g_frames[g_frame_count] = id;
    for (uint8_t i = 0; i < len && i < FRAME_DLC; ++i) g_payload[g_frame_count][i] = buf[i];
    g_frame_count++;
}

struct Rig {
    SimulatedRover sim;
    RoverCore core;
    DriveOutputs out;
    uint8_t mode;
    int16_t drive, steer;
    bool from_autonomy;

    Rig() : Rig(true) {}
    explicit Rig(bool with_devices)
        : core((g_now = 1000, fakeMillis), with_devices ? sim.devices() : DeviceSet()),
          out(), mode(MODE_SAFE), drive(0), steer(0), from_autonomy(false), seq_(0) {}

    void send(uint8_t m, int16_t d, int16_t s, bool autonomy) {
        ControlMsg c;
        c.drive_cmd = d; c.steer_cmd = s; c.mode = m; c.stop = false;
        c.autonomy_abort = false; c.return_request = false; c.c2_lost = false;
        c.indicator_request = INDICATOR_OFF; c.from_autonomy = autonomy; c.seq = ++seq_;
        uint8_t buf[FRAME_DLC];
        core.receive(CAN_ID_CONTROL, buf, encodeControl(c, buf));
    }

    // One pass of the loop, in the same order as the firmware.
    void cycle() {
        g_now += 10;
        send(mode, drive, steer, from_autonomy);
        out = core.updateOutputs();
        sim.update(out, g_now);
        core.readDevices();
    }
    void run(uint32_t ms) { for (uint32_t t = 0; t < ms; t += 10) cycle(); }

    void driveIn(uint8_t m, int16_t d, int16_t s = 0) {
        send(m, 0, 0, false);  // the operator grants the mode
        mode = m; drive = d; steer = s; from_autonomy = m == MODE_AUTONOMOUS;
        run(600);
    }

    uint8_t device(uint8_t d) const { return core.health().device[d]; }
    uint8_t status() const { return core.health().status; }

private:
    uint8_t seq_;
};

// --- Task 1: the command and feedback paths -------------------------------

static void both_command_sources_use_the_same_path() {
    const uint8_t modes[] = {MODE_TELEOP, MODE_AUTONOMOUS};
    for (uint8_t m : modes) {
        Rig r;
        r.driveIn(m, 400, 100);
        CHECK(r.out.energized);
        CHECK_EQ(r.out.left_effort, 500);
        CHECK_EQ(r.out.right_effort, 300);
        CHECK_EQ(r.out.steer_effort, 100);
    }
}

static void a_refused_command_never_reaches_the_outputs() {
    Rig safe;
    safe.drive = 500;
    safe.run(200);
    CHECK_EQ(safe.out.left_effort, 0);
    CHECK_EQ(safe.out.left_pwm_us, PWM_NEUTRAL_US);

    Rig wrong_source;
    wrong_source.driveIn(MODE_TELEOP, 400);
    wrong_source.from_autonomy = true;
    wrong_source.cycle();
    CHECK_EQ(wrong_source.out.left_effort, 0);
}

static void an_estop_zeroes_the_outputs() {
    Rig r;
    r.driveIn(MODE_TELEOP, 400);
    r.core.controller().updateEstop(true);
    r.cycle();
    CHECK(!r.out.energized);
    CHECK_EQ(r.out.left_pwm_us, PWM_NEUTRAL_US);
}

static void a_sensor_fault_reaches_health_then_telemetry() {
    Rig r;
    r.driveIn(MODE_TELEOP, 400);
    CHECK_EQ(r.status(), SAFETY_STATUS_SAFE);
    r.sim.encoder.setState(SIM_ENCODER_INVALID);
    r.cycle();
    CHECK_EQ(r.device(DEVICE_ENCODER), HEALTH_FAULT);
    CHECK(r.core.health().has(FAULT_ENCODER_FAULT));

    g_frame_count = 0;
    r.core.sendTelemetry(captureFrame);
    CHECK_EQ(g_frame_count, 7);
    TelemetryPower p;
    uint8_t seq = 0;
    CHECK_EQ(g_frames[2], static_cast<uint32_t>(CAN_ID_TELEM_POWER));
    CHECK_EQ(decodeTelemetryPower(g_frames[2], g_payload[2], FRAME_DLC, p, seq), DECODE_OK);
    CHECK_EQ(p.fault_status, r.core.health().faultWord());
}

static void with_no_drivers_nothing_claims_to_be_healthy() {
    Rig r(false);
    r.driveIn(MODE_TELEOP, 400);
    for (uint8_t d : {DEVICE_ENCODER, DEVICE_STEERING, DEVICE_GNSS,
                      DEVICE_POWER, DEVICE_ARM, DEVICE_SCIENCE}) {
        CHECK_EQ(r.device(d), HEALTH_NOT_INITIALIZED);
    }
    CHECK_EQ(r.status(), SAFETY_STATUS_DEGRADED);
}

// A stand-in for a real driver: same interface, not one of ours.
class BenchPowerMonitor : public PowerDevice {
public:
    int16_t current_ca = 100;
    PowerReading read(uint32_t now_ms) override {
        return PowerReading{{true, now_ms, now_ms, true}, 2400, current_ca, false};
    }
};

static void a_real_driver_swaps_in_without_other_changes() {
    BenchPowerMonitor monitor;
    SimulatedRover sim;
    DeviceSet set = sim.devices();
    set.power = &monitor;
    g_now = 1000;
    RoverCore core(fakeMillis, set);
    core.readDevices();
    CHECK_EQ(core.health().device[DEVICE_POWER], HEALTH_HEALTHY);
    monitor.current_ca = OVER_CURRENT_CA + 1;
    core.readDevices();
    CHECK(core.health().has(FAULT_OVER_CURRENT));
}

// --- Task 7: every simulated state ----------------------------------------

static void every_device_starts_healthy() {
    Rig r;
    r.run(300);
    for (uint8_t d = 0; d < DEVICE_COUNT; ++d) CHECK_EQ(r.device(d), HEALTH_HEALTHY);
    CHECK_EQ(r.status(), SAFETY_STATUS_SAFE);
}

static void encoder_states() {
    Rig r;
    r.driveIn(MODE_TELEOP, 400);
    CHECK(r.sim.encoder.read(g_now).rpm_left > 0);
    CHECK(r.core.controller().getMeasuredDrive() > 300);

    r.sim.encoder.setState(SIM_ENCODER_ZERO_MOTION);
    r.cycle();
    const int32_t count = r.sim.encoder.read(g_now).count_left;
    r.run(300);
    CHECK_EQ(r.sim.encoder.read(g_now).count_left, count);
    CHECK_EQ(r.device(DEVICE_ENCODER), HEALTH_HEALTHY);

    r.sim.encoder.setState(SIM_ENCODER_STALE);
    r.run(FEEDBACK_STALE_MS + 20);
    CHECK_EQ(r.device(DEVICE_ENCODER), HEALTH_STALE);
    r.sim.encoder.setState(SIM_ENCODER_INVALID);
    r.cycle();
    CHECK_EQ(r.device(DEVICE_ENCODER), HEALTH_FAULT);
    r.sim.encoder.setState(SIM_ENCODER_NORMAL);
    r.cycle();
    CHECK_EQ(r.device(DEVICE_ENCODER), HEALTH_HEALTHY);
    CHECK(r.out.energized);
}

static void steering_states() {
    Rig r;
    r.mode = MODE_TELEOP; r.steer = 500;
    r.cycle();
    r.run(50);
    const int16_t moving = r.sim.steering.read(g_now).position;
    CHECK(moving > 0 && moving < 500);
    r.run(600);
    CHECK_EQ(r.sim.steering.read(g_now).position, 500);

    r.sim.steering.setState(SIM_STEERING_STALE);
    r.run(FEEDBACK_STALE_MS + 20);
    CHECK_EQ(r.device(DEVICE_STEERING), HEALTH_STALE);
    r.sim.steering.setState(SIM_STEERING_INVALID);
    r.cycle();
    CHECK_EQ(r.device(DEVICE_STEERING), HEALTH_FAULT);
    r.sim.steering.setState(SIM_STEERING_NORMAL);
    r.cycle();
    CHECK_EQ(r.device(DEVICE_STEERING), HEALTH_HEALTHY);
}

static void gnss_states() {
    Rig r;
    r.run(500);
    CHECK(r.sim.gnss.read(g_now).has_fix);
    for (uint8_t bad : {SIM_GNSS_STALE, SIM_GNSS_NO_FIX}) {
        r.sim.gnss.setState(bad);
        r.run(GNSS_STALE_MS + SIM_GNSS_PERIOD_MS);
        CHECK_EQ(r.device(DEVICE_GNSS), HEALTH_STALE);
        CHECK_EQ(r.sim.gnss.read(g_now).has_fix, bad == SIM_GNSS_STALE);
        r.sim.gnss.setState(SIM_GNSS_FIX);
        r.cycle();
        CHECK_EQ(r.device(DEVICE_GNSS), HEALTH_HEALTHY);
    }
    r.sim.gnss.setState(SIM_GNSS_INVALID);
    r.cycle();
    CHECK_EQ(r.device(DEVICE_GNSS), HEALTH_FAULT);
}

static void gnss_that_never_had_a_fix_is_not_initialized() {
    Rig r;
    r.sim.gnss.setState(SIM_GNSS_NO_FIX);
    r.run(300);
    CHECK_EQ(r.device(DEVICE_GNSS), HEALTH_NOT_INITIALIZED);
}

static void power_states() {
    Rig r;
    r.driveIn(MODE_TELEOP, 400);
    const PowerReading normal = r.sim.power.read(g_now);
    CHECK(normal.current_ca > 0);
    CHECK(normal.voltage_cv > UNDERVOLTAGE_CV);

    r.sim.power.setState(SIM_POWER_LOW_VOLTAGE);
    r.cycle();
    CHECK_EQ(r.device(DEVICE_POWER), HEALTH_HEALTHY);
    CHECK((r.core.health().warnings & FAULT_UNDERVOLTAGE) != 0);
    CHECK_EQ(r.status(), SAFETY_STATUS_DEGRADED);

    r.sim.power.setState(SIM_POWER_NORMAL);
    r.cycle();
    CHECK(!r.core.health().has(FAULT_UNDERVOLTAGE));

    r.sim.power.setState(SIM_POWER_INVALID);
    r.cycle();
    CHECK_EQ(r.device(DEVICE_POWER), HEALTH_FAULT);
    CHECK(!r.core.health().has(FAULT_UNDERVOLTAGE | FAULT_OVER_CURRENT));

    r.sim.power.setState(SIM_POWER_FAULT);
    r.cycle();
    CHECK_EQ(r.device(DEVICE_POWER), HEALTH_FAULT);
    r.sim.power.setState(SIM_POWER_NORMAL);
    r.cycle();
    CHECK_EQ(r.device(DEVICE_POWER), HEALTH_HEALTHY);
}

static void checkModule(uint8_t device, SimModuleDevice SimulatedRover::* module) {
    Rig r;
    r.driveIn(MODE_TELEOP, 400);
    SimModuleDevice& m = r.sim.*module;

    m.setState(MODULE_BUSY);
    r.cycle();
    CHECK_EQ(r.device(device), HEALTH_HEALTHY);
    m.setState(MODULE_DATA_READY);  // only Science has data to offer
    r.cycle();
    CHECK_EQ(r.device(device), device == DEVICE_SCIENCE ? HEALTH_HEALTHY : HEALTH_FAULT);
    m.setState(MODULE_FAULT);
    r.cycle();
    CHECK_EQ(r.device(device), HEALTH_FAULT);

    m.setState(MODULE_READY);
    m.setConnected(false);
    r.run(ARM_STALE_MS + 20);
    CHECK_EQ(r.device(device), HEALTH_DISCONNECTED);
    CHECK_EQ(r.status(), SAFETY_STATUS_DEGRADED);
    CHECK(r.out.energized);  // losing a module does not stop the rover

    m.setConnected(true);
    r.cycle();
    CHECK_EQ(r.device(device), HEALTH_HEALTHY);
}

static void arm_states()     { checkModule(DEVICE_ARM, &SimulatedRover::arm); }
static void science_states() { checkModule(DEVICE_SCIENCE, &SimulatedRover::science); }

int main() {
    std::printf("test_core\n");
    RUN_TEST(both_command_sources_use_the_same_path);
    RUN_TEST(a_refused_command_never_reaches_the_outputs);
    RUN_TEST(an_estop_zeroes_the_outputs);
    RUN_TEST(a_sensor_fault_reaches_health_then_telemetry);
    RUN_TEST(with_no_drivers_nothing_claims_to_be_healthy);
    RUN_TEST(a_real_driver_swaps_in_without_other_changes);
    RUN_TEST(every_device_starts_healthy);
    RUN_TEST(encoder_states);
    RUN_TEST(steering_states);
    RUN_TEST(gnss_states);
    RUN_TEST(gnss_that_never_had_a_fix_is_not_initialized);
    RUN_TEST(power_states);
    RUN_TEST(arm_states);
    RUN_TEST(science_states);
    return testing::summary("test_core");
}
