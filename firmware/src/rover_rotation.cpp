#include "rover_rotation.h"

namespace rover {
RotationTracker::RotationTracker()
    : has_update_(false),
      commanded_(0),
      measured_(0),
      last_update_ms_(0) {}

void RotationTracker::update(int16_t rotate_effort, int16_t left_measured,
                             int16_t right_measured, uint32_t now_ms) {
    commanded_      = rotate_effort;
    measured_       = rotationFromWheels(left_measured, right_measured);
    last_update_ms_ = now_ms;
    has_update_     = true;
}

RotationFeedback RotationTracker::feedback(uint32_t now_ms) const {
    RotationFeedback f;
    f.commanded      = commanded_;
    f.measured       = measured_;
    f.error          = static_cast<int16_t>(commanded_ - measured_);
    f.last_update_ms = last_update_ms_;
    f.valid = has_update_ && (now_ms - last_update_ms_) <= ROTATION_STALE_MS;
    return f;
}
}
