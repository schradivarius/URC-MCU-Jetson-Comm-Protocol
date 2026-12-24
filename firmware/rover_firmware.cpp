#include <Arduino.h>

#include <Watchdog_t4.h>

#include "src/rover_core.h"
#include "src/rover_estop.h"
#include "src/rover_serial.h"
#include "src/rover_sim_devices.h"

using namespace rover;

static const int LED_PIN = 13;

static const int PIN_DRIVE_L = 2;
static const int PIN_DRIVE_R = 3;
static const int PIN_STEER   = 4;
static const int PIN_ESTOP   = 5;

static const int PWM_FREQUENCY_HZ = 50;
static const int PWM_RESOLUTION_BITS = 12;
static const bool SIMULATE_SENSORS = true;
static const bool ESTOP_ACTIVE_LOW = true;

static SerialFrameReader link_reader;
WDT_T4<WDT1> wdt;

static RoverCore* core = nullptr;
static EstopInput estop_input;
static SimulatedRover sim_rover;
static const uint8_t SIMULATED_FEEDBACK_FAULT = FB_FAULT_NONE;

// Put real drivers in this set as they are written.
static DeviceSet connectedDevices() {
    return SIMULATE_SENSORS ? sim_rover.devices() : DeviceSet();
}

static uint32_t pulseToDuty(uint16_t pulse_us) {
    const uint32_t full_scale = (1u << PWM_RESOLUTION_BITS) - 1u;
    const uint32_t period_us = 1000000u / PWM_FREQUENCY_HZ;
    return (static_cast<uint32_t>(pulse_us) * full_scale) / period_us;
}

static void setMotorOutputs(const DriveOutputs& out) {
    analogWrite(PIN_DRIVE_L, pulseToDuty(out.left_pwm_us));
    analogWrite(PIN_DRIVE_R, pulseToDuty(out.right_pwm_us));
    analogWrite(PIN_STEER,   pulseToDuty(out.steer_pwm_us));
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
            core->receive(link_reader.frameId(), link_reader.framePayload(),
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

void setup() {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    analogWriteResolution(PWM_RESOLUTION_BITS);
    for (int pin : {PIN_DRIVE_L, PIN_DRIVE_R, PIN_STEER}) {
        pinMode(pin, OUTPUT);
        analogWriteFrequency(pin, PWM_FREQUENCY_HZ);
        analogWrite(pin, pulseToDuty(PWM_NEUTRAL_US));
    }

    pinMode(PIN_ESTOP, ESTOP_ACTIVE_LOW ? INPUT_PULLUP : INPUT);
    Serial.begin(SERIAL_BAUD_HZ);

    sim_rover.inject(SIMULATED_FEEDBACK_FAULT);
    static RoverCore rover_core(millis, connectedDevices(), detectBootFault());
    core = &rover_core;
    estop_input.update(estopRawActive(), millis());
    core->controller().updateEstop(estop_input.active());

    WDT_timings_t wdt_config;
    wdt_config.trigger = (HW_WATCHDOG_MS / 1000.0) / 2.0;
    wdt_config.timeout = HW_WATCHDOG_MS / 1000.0;
    wdt.begin(wdt_config);
}

void loop() {
    wdt.feed();

    linkPoll();
    RoverController& ctl = core->controller();
    ctl.updateJetsonPort(static_cast<bool>(Serial));
    estop_input.update(estopRawActive(), millis());
    ctl.updateEstop(estop_input.active());

    const DriveOutputs& out = core->updateOutputs();
    setMotorOutputs(out);

    if (SIMULATE_SENSORS) sim_rover.update(out, millis());
    core->readDevices();

    if (ctl.telemetryDue()) {
        if (Serial) core->sendTelemetry(linkSend);
        digitalWriteFast(LED_PIN, !digitalReadFast(LED_PIN));
    }
}
