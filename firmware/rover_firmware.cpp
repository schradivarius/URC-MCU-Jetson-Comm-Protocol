#include <Arduino.h>

#include <Watchdog_t4.h>

#include "src/rover_controller.h"
#include "src/rover_drive.h"
#include "src/rover_drive_sim.h"
#include "src/rover_encoder.h"
#include "src/rover_estop.h"
#include "src/rover_feedback_faults.h"
#include "src/rover_protocol.h"
#include "src/rover_rotation.h"
#include "src/rover_serial.h"

using namespace rover;

static const int LED_PIN = 13;

static const int PIN_DRIVE_L = 2;
static const int PIN_DRIVE_R = 3;
static const int PIN_ESTOP   = 5;

static const int PWM_FREQUENCY_HZ = 50;
static const int PWM_RESOLUTION_BITS = 12;
static const bool SIMULATE_SENSORS = true;
static const bool ESTOP_ACTIVE_LOW = true;

static SerialFrameReader link_reader;
WDT_T4<WDT1> wdt;

static RoverController* ctl = nullptr;
static DriveModule drive_stage;
static RotationTracker rotation;
static uint16_t g_boot_faults = 0;
static EstopInput estop_input;

static DriveSim sim_plant;
static SimulatedEncoder sim_enc_l, sim_enc_r;
static FeedbackFaultInjector sim_faults;

static const uint8_t SIMULATED_FEEDBACK_FAULT = FB_FAULT_NONE;

struct SensorReading {
    int32_t  enc_left;
    int32_t  enc_right;
    int16_t  rotation_fb;
    int16_t  measured_drive;
    uint32_t encoder_update_ms;
    uint32_t rotation_update_ms;
    bool     encoder_sane;
    bool     rotation_sane;
    int16_t  current_ca;
    int16_t  voltage_cv;
    uint16_t fault_bits;
    uint8_t  controller_health;
    int16_t  drive_applied;
    int16_t  rotate_applied;
};

static SensorReading readSensors(const DriveOutputs& out) {
    SensorReading r;
    if (!SIMULATE_SENSORS) {
        r.enc_left = 0; r.enc_right = 0; r.rotation_fb = 0; r.measured_drive = 0;
        r.encoder_update_ms = millis(); r.rotation_update_ms = millis();
        r.encoder_sane = true; r.rotation_sane = true;
        r.current_ca = 0; r.voltage_cv = 0; r.fault_bits = 0;
        r.controller_health = drive_stage.health();
        r.drive_applied = 0; r.rotate_applied = 0;
        return r;
    }

    const uint32_t now_ms = millis();
    sim_plant.update(out.left_effort, out.right_effort, out.energized, now_ms);
    const int16_t left_measured  = scaledFromMps(sim_plant.left().measured_mps);
    const int16_t right_measured = scaledFromMps(sim_plant.right().measured_mps);
    sim_enc_l.update(left_measured, now_ms);
    sim_enc_r.update(right_measured, now_ms);
    rotation.update(out.rotate_effort, left_measured, right_measured, now_ms);

    const int32_t effort_mag =
        (abs(out.left_effort) + abs(out.right_effort)) / 2;

    EncoderFeedback  ef = sim_enc_l.feedback(now_ms);
    RotationFeedback rf = rotation.feedback(now_ms);
    sim_faults.arm(SIMULATED_FEEDBACK_FAULT);
    sim_faults.apply(ef, rf, now_ms);

    r.enc_left       = ef.count;
    r.enc_right      = sim_enc_r.feedback(now_ms).count;
    r.rotation_fb    = rf.measured;
    r.measured_drive = driveFromWheels(left_measured, right_measured);

    r.encoder_update_ms  = ef.last_update_ms;
    r.rotation_update_ms = rf.last_update_ms;
    r.encoder_sane  = ef.rpm >= -ENCODER_MAX_RPM && ef.rpm <= ENCODER_MAX_RPM;
    r.rotation_sane = isValidCommand(rf.measured);
    r.current_ca = out.energized ? static_cast<int16_t>(effort_mag * 3 / 2) : 0;
    r.voltage_cv = static_cast<int16_t>(2400 - effort_mag / 40);
    r.fault_bits = 0;
    if (r.current_ca > OVER_CURRENT_CA) r.fault_bits |= FAULT_OVER_CURRENT;
    if (r.voltage_cv < UNDERVOLTAGE_CV) r.fault_bits |= FAULT_UNDERVOLTAGE;
    r.controller_health = drive_stage.health();
    r.drive_applied = 0;
    r.rotate_applied = 0;
    return r;
}

static uint32_t pulseToDuty(uint16_t pulse_us) {
    const uint32_t full_scale = (1u << PWM_RESOLUTION_BITS) - 1u;
    const uint32_t period_us = 1000000u / PWM_FREQUENCY_HZ;
    return (static_cast<uint32_t>(pulse_us) * full_scale) / period_us;
}

static void setMotorOutputs(const DriveOutputs& out) {
    analogWrite(PIN_DRIVE_L, pulseToDuty(out.left_pwm_us));
    analogWrite(PIN_DRIVE_R, pulseToDuty(out.right_pwm_us));
}

static bool estopRawActive() {
    const int level = digitalRead(PIN_ESTOP);
    return ESTOP_ACTIVE_LOW ? (level == LOW) : (level == HIGH);
}

static uint16_t detectBootFault() {
    const uint32_t srsr = SRC_SRSR;
    SRC_SRSR = srsr;
    const uint32_t WDOG_BITS = (1u << 4) | (1u << 7);
    return (srsr & WDOG_BITS) ? FAULT_FIRMWARE_FAULT : 0;
}

static void linkPoll() {
    int pending = Serial.available();
    while (pending-- > 0) {
        const int in = Serial.read();
        if (in < 0) break;
        if (link_reader.feed(static_cast<uint8_t>(in))) {
            ctl->ingestFrame(link_reader.frameId(), link_reader.framePayload(),
                             static_cast<uint8_t>(link_reader.framePayloadLen()));
        }
    }
}

static void linkSend(uint32_t id, const uint8_t* buf, uint8_t len) {
    uint8_t encoded[SERIAL_ENCODED_MAX];
    const size_t n = encodeSerialFrame(id, buf, len, encoded, sizeof(encoded));
    if (n == 0) return;
    if (Serial.availableForWrite() < static_cast<int>(n)) return;
    Serial.write(encoded, n);
}

static void sendTelemetry(const SensorReading& s) {
    const uint8_t seq = ctl->telemetrySeq();
    uint8_t buf[FRAME_DLC];

    TelemetryDriveL dl = ctl->buildDriveL(s.enc_left, s.rotation_fb);
    linkSend(CAN_ID_TELEM_DRIVE_L, buf, encodeTelemetryDriveL(dl, seq, buf));

    TelemetryDriveR dr = ctl->buildDriveR(s.enc_right);
    linkSend(CAN_ID_TELEM_DRIVE_R, buf, encodeTelemetryDriveR(dr, seq, buf));

    TelemetryPower pw =
        ctl->buildPower(s.current_ca, s.voltage_cv, s.fault_bits, g_boot_faults);
    linkSend(CAN_ID_TELEM_POWER, buf, encodeTelemetryPower(pw, seq, buf));

    TelemetryState st = ctl->buildState(s.controller_health);
    linkSend(CAN_ID_TELEM_STATE, buf, encodeTelemetryState(st, seq, buf));

    TelemetryCmdEcho ce = ctl->buildCmdEcho(s.drive_applied, s.rotate_applied);
    linkSend(CAN_ID_TELEM_CMD_ECHO, buf, encodeTelemetryCmdEcho(ce, seq, buf));

    TelemetryFeedback fb = ctl->buildFeedback();
    linkSend(CAN_ID_TELEM_FEEDBACK, buf, encodeTelemetryFeedback(fb, seq, buf));

    // NEW (Task 6 E2): the safety status, from the same fault bits as POWER.
    TelemetrySafety sf =
        ctl->buildSafety(s.fault_bits, g_boot_faults);
    linkSend(CAN_ID_TELEM_SAFETY, buf, encodeTelemetrySafety(sf, seq, buf));
}

void setup() {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    analogWriteResolution(PWM_RESOLUTION_BITS);
    for (int pin : {PIN_DRIVE_L, PIN_DRIVE_R}) {
        pinMode(pin, OUTPUT);
        analogWriteFrequency(pin, PWM_FREQUENCY_HZ);
        analogWrite(pin, pulseToDuty(PWM_NEUTRAL_US));
    }

    pinMode(PIN_ESTOP, ESTOP_ACTIVE_LOW ? INPUT_PULLUP : INPUT);
    Serial.begin(SERIAL_BAUD_HZ);
    g_boot_faults = detectBootFault();

    static RoverController controller(millis, DEFAULT_WATCHDOG_TIMEOUT_MS,
                                      DEFAULT_TELEMETRY_PERIOD_MS);
    ctl = &controller;
    estop_input.update(estopRawActive(), millis());
    ctl->updateEstop(estop_input.active());

    WDT_timings_t wdt_config;
    wdt_config.trigger = (HW_WATCHDOG_MS / 1000.0) / 2.0;
    wdt_config.timeout = HW_WATCHDOG_MS / 1000.0;
    wdt.begin(wdt_config);
}

void loop() {
    wdt.feed();

    linkPoll();
    // NEW (Task 7 part 5): tell the health snapshot whether the Jetson's
    // program has the USB port open (true while it does).
    ctl->updateJetsonPort(static_cast<bool>(Serial));
    estop_input.update(estopRawActive(), millis());
    ctl->updateEstop(estop_input.active());

    int16_t drive, rotate;
    ctl->commandedOutputs(drive, rotate);
    const bool stopped = ctl->effectiveStop();
    const DriveOutputs& out = drive_stage.update(drive, rotate, !stopped);

    SensorReading s = readSensors(out);
    ctl->updateFaults(s.fault_bits, s.controller_health);
    ctl->updateMeasured(s.measured_drive, s.rotation_fb);
    ctl->updateFeedback(s.encoder_update_ms, s.encoder_sane,
                        s.rotation_update_ms, s.rotation_sane);
    s.drive_applied = drive;
    s.rotate_applied = rotate;
    setMotorOutputs(out);

    if (ctl->telemetryDue()) {
        if (Serial) sendTelemetry(s);
        digitalWriteFast(LED_PIN, !digitalReadFast(LED_PIN));
    }
}
