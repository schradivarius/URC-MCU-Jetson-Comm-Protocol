#ifndef ROVER_DEVICES_H
#define ROVER_DEVICES_H

// One interface per device. Real and simulated drivers implement the same one,
// so nothing above this file can tell which it is talking to.

#include <stdint.h>

#include "rover_protocol.h"

namespace rover {
// What every driver reports about its connection.
struct DeviceLink {
    bool     has_data;        // any usable data since power-on
    uint32_t last_update_ms;  // when new data last arrived
    uint32_t last_heard_ms;   // when anything last came through
    bool     link_up;         // false only if the hardware can see it is broken
};

struct EncoderReading {
    DeviceLink link;
    int32_t count_left;
    int32_t count_right;
    int16_t rpm_left;
    int16_t rpm_right;
};

struct SteeringReading {
    DeviceLink link;
    int16_t position;  // same scale as steer_cmd
};

struct GnssReading {
    DeviceLink link;
    bool    has_fix;
    int32_t lat_e7;  // degrees x 10^7
    int32_t lon_e7;
    uint8_t satellites;
};

struct PowerReading {
    DeviceLink link;
    int16_t voltage_cv;
    int16_t current_ca;
    bool    fault;  // the power monitor says it is broken
};

enum : uint8_t {
    MODULE_READY      = 0,
    MODULE_BUSY       = 1,
    MODULE_DATA_READY = 2,  // Science only
    MODULE_FAULT      = 3,
};

struct ModuleReading {
    DeviceLink link;
    uint8_t state;  // MODULE_*
};

template <typename Reading>
class Device {
public:
    virtual Reading read(uint32_t now_ms) = 0;

protected:
    ~Device() = default;
};

typedef Device<EncoderReading>  EncoderDevice;
typedef Device<SteeringReading> SteeringDevice;
typedef Device<GnssReading>     GnssDevice;
typedef Device<PowerReading>    PowerDevice;
typedef Device<ModuleReading>   ModuleDevice;

// nullptr means no driver yet: the device shows NOT_INITIALIZED.
struct DeviceSet {
    EncoderDevice*  encoder  = nullptr;
    SteeringDevice* steering = nullptr;
    GnssDevice*     gnss     = nullptr;
    PowerDevice*    power    = nullptr;
    ModuleDevice*   arm      = nullptr;
    ModuleDevice*   science  = nullptr;
};

// Does the newest reading make sense? The same rules for real and simulated.
bool encoderValid(const EncoderReading& r);
bool steeringValid(const SteeringReading& r);
bool gnssValid(const GnssReading& r);
bool powerValid(const PowerReading& r);
bool armValid(const ModuleReading& r);
bool scienceValid(const ModuleReading& r);

// Over-current and low-voltage flags for a valid power reading.
uint16_t powerFaultBits(const PowerReading& r);

// Average wheel speed on the drive_cmd scale.
int16_t measuredDrive(const EncoderReading& r);
}

#endif
