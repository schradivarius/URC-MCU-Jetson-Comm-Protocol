#ifndef ROVER_ROTATION_H
#define ROVER_ROTATION_H

#include <stdint.h>

#include "rover_drive.h"
#include "rover_protocol.h"

// Rotation feedback: the drive mix of rover_drive.* read backwards, so the
// measured wheel pair says how fast the rover is actually turning.

namespace rover {
static const uint32_t ROTATION_STALE_MS = 100;

struct RotationFeedback {
    int16_t  commanded;
    int16_t  measured;
    int16_t  error;
    uint32_t last_update_ms;
    bool     valid;
};

class RotationTracker {
public:
    RotationTracker();

    void update(int16_t rotate_effort, int16_t left_measured,
                int16_t right_measured, uint32_t now_ms);

    RotationFeedback feedback(uint32_t now_ms) const;

    int16_t  measured() const     { return measured_; }
    uint32_t lastUpdateMs() const { return last_update_ms_; }

private:
    bool     has_update_;
    int16_t  commanded_;
    int16_t  measured_;
    uint32_t last_update_ms_;
};
}

#endif
