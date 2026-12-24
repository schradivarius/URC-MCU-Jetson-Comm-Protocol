#ifndef ROVER_SIM_DEVICES_H
#define ROVER_SIM_DEVICES_H

// Simulated drivers for hardware that is not ready. Each setState() only
// changes what the device reports; the normal health logic does the rest.

#include <stdint.h>

#include "rover_devices.h"
#include "rover_drive.h"
#include "rover_drive_sim.h"
#include "rover_encoder.h"
#include "rover_feedback_faults.h"
#include "rover_steer_sim.h"

namespace rover {
static const uint32_t SIM_GNSS_PERIOD_MS = 200;

enum : uint8_t { SIM_ENCODER_NORMAL, SIM_ENCODER_ZERO_MOTION, SIM_ENCODER_STALE, SIM_ENCODER_INVALID };
enum : uint8_t { SIM_STEERING_NORMAL, SIM_STEERING_STALE, SIM_STEERING_INVALID };
enum : uint8_t { SIM_GNSS_FIX, SIM_GNSS_STALE, SIM_GNSS_NO_FIX, SIM_GNSS_INVALID };
enum : uint8_t { SIM_POWER_NORMAL, SIM_POWER_LOW_VOLTAGE, SIM_POWER_INVALID, SIM_POWER_FAULT };

class SimEncoderDevice : public EncoderDevice {
public:
    explicit SimEncoderDevice(uint32_t seed = 1);

    void setState(uint8_t state);
    void inject(uint8_t fb_fault);  // FB_FAULT_*

    // Moves the simulated drivetrain by one step.
    void update(const DriveOutputs& out, uint32_t now_ms);
    EncoderReading read(uint32_t now_ms) override;

    const DriveSim& plant() const { return plant_; }

private:
    uint8_t state_;
    DriveSim plant_;
    SimulatedEncoder left_, right_;
    FeedbackFaultInjector fault_left_, fault_right_;
    EncoderReading reading_;
};

class SimSteeringDevice : public SteeringDevice {
public:
    SimSteeringDevice();

    void setState(uint8_t state);
    void inject(uint8_t fb_fault);  // FB_FAULT_*

    // Moves the simulated steering toward the requested position.
    void update(const DriveOutputs& out, uint32_t now_ms);
    SteeringReading read(uint32_t now_ms) override;

private:
    SteerSim plant_;
    FeedbackFaultInjector fault_;
    SteeringReading reading_;
};

class SimGnssDevice : public GnssDevice {
public:
    SimGnssDevice();

    void setState(uint8_t state) { state_ = state; }
    GnssReading read(uint32_t now_ms) override;

private:
    uint8_t state_;
    GnssReading reading_;
};

class SimPowerDevice : public PowerDevice {
public:
    SimPowerDevice();

    void setState(uint8_t state) { state_ = state; }

    // Works out the load from the motor outputs.
    void update(const DriveOutputs& out);
    PowerReading read(uint32_t now_ms) override;

private:
    uint8_t state_;
    int32_t load_;
};

// Used for both the Arm and Science.
class SimModuleDevice : public ModuleDevice {
public:
    SimModuleDevice();

    void setState(uint8_t state) { state_ = state; }  // MODULE_*
    void setConnected(bool connected) { connected_ = connected; }
    ModuleReading read(uint32_t now_ms) override;

private:
    uint8_t state_;
    bool connected_;
    ModuleReading reading_;
};

// Every simulated device, moved together.
class SimulatedRover {
public:
    explicit SimulatedRover(uint32_t seed = 1) : encoder(seed) {}

    void update(const DriveOutputs& out, uint32_t now_ms);
    void inject(uint8_t fb_fault);
    DeviceSet devices();

    SimEncoderDevice  encoder;
    SimSteeringDevice steering;
    SimGnssDevice     gnss;
    SimPowerDevice    power;
    SimModuleDevice   arm;
    SimModuleDevice   science;
};
}

#endif
