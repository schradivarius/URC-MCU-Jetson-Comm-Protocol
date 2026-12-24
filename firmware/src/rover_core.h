#ifndef ROVER_CORE_H
#define ROVER_CORE_H

// The rover's control loop. The Teensy and the simulator both run this one.
//
//   command:  receive() -> controller (validate, authority, safety)
//             -> updateOutputs() -> drive stage -> caller writes the pins
//   feedback: device -> readDevices() -> controller health -> sendTelemetry()

#include <stdint.h>

#include "rover_controller.h"
#include "rover_devices.h"
#include "rover_drive.h"

namespace rover {
typedef void (*FrameSink)(uint32_t id, const uint8_t* buf, uint8_t len);

class RoverCore {
public:
    RoverCore(MillisFn now_ms, const DeviceSet& devices, uint16_t boot_faults = 0);

    // Hands one incoming frame to the controller.
    bool receive(uint32_t id, const uint8_t* buf, uint8_t len);

    // Turns the allowed command into motor outputs. The only path to them.
    const DriveOutputs& updateOutputs();

    // Reads every device and reports it to the controller.
    void readDevices();

    // Sends one full set of telemetry frames.
    void sendTelemetry(FrameSink sink) const;

    RoverHealth health() const { return ctl_.health(power_faults_, boot_faults_); }

    RoverController&       controller()       { return ctl_; }
    const RoverController& controller() const { return ctl_; }

private:
    void report(uint8_t device, const DeviceLink& link, bool valid, bool fault);

    MillisFn now_ms_;
    DeviceSet devices_;
    RoverController ctl_;
    DriveModule drive_stage_;
    uint16_t boot_faults_;
    uint16_t power_faults_;
    int16_t drive_applied_;
    int16_t steer_applied_;
    EncoderReading  encoder_;
    SteeringReading steering_;
    PowerReading    power_;
};
}

#endif
