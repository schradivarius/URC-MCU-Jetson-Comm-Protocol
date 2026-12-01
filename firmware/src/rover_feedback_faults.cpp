#include "rover_feedback_faults.h"

namespace rover {
namespace {
struct FaultName { uint8_t fault; const char* name; };

const FaultName FAULT_NAMES[] = {
    {FB_FAULT_NONE,                "none"},
    {FB_FAULT_ENCODER_FROZEN,      "encoder-frozen"},
    {FB_FAULT_ROTATION_FROZEN,     "rotation-frozen"},
    {FB_FAULT_ENCODER_IMPOSSIBLE,  "encoder-impossible"},
    {FB_FAULT_ROTATION_IMPOSSIBLE, "rotation-impossible"},
    {FB_FAULT_DELAYED,             "delayed"},
};

bool sameName(const char* a, const char* b) {
    while (*a && *b) { if (*a++ != *b++) return false; }
    return *a == *b;
}
}

const char* feedbackFaultName(uint8_t fault) {
    for (const FaultName& f : FAULT_NAMES) {
        if (f.fault == fault) return f.name;
    }
    return "unknown";
}

bool parseFeedbackFault(const char* name, uint8_t& out) {
    if (name == nullptr) return false;
    for (const FaultName& f : FAULT_NAMES) {
        if (sameName(name, f.name)) { out = f.fault; return true; }
    }
    return false;
}

FeedbackFaultInjector::FeedbackFaultInjector()
    : fault_(FB_FAULT_NONE),
      have_frozen_(false),
      count_(0),
      next_(0) {
    frozen_encoder_.count = 0;
    frozen_encoder_.rpm = 0;
    frozen_encoder_.last_update_ms = 0;
    frozen_encoder_.valid = false;
    frozen_rotation_.commanded = 0;
    frozen_rotation_.measured = 0;
    frozen_rotation_.error = 0;
    frozen_rotation_.last_update_ms = 0;
    frozen_rotation_.valid = false;
}

void FeedbackFaultInjector::arm(uint8_t fault) {
    if (fault == fault_) return;
    fault_ = (fault > FB_FAULT_MAX) ? static_cast<uint8_t>(FB_FAULT_NONE) : fault;
    have_frozen_ = false;
}

void FeedbackFaultInjector::record(const EncoderFeedback& e,
                                   const RotationFeedback& r, uint32_t now_ms) {
    if (count_ > 0) {
        const uint8_t last =
            static_cast<uint8_t>((next_ + FB_FAULT_HISTORY - 1) % FB_FAULT_HISTORY);
        if ((now_ms - history_[last].taken_ms) < FB_FAULT_SAMPLE_MS) return;
    }
    history_[next_].taken_ms = now_ms;
    history_[next_].encoder  = e;
    history_[next_].rotation = r;
    next_ = static_cast<uint8_t>((next_ + 1) % FB_FAULT_HISTORY);
    if (count_ < FB_FAULT_HISTORY) count_++;
}

const FeedbackFaultInjector::Sample*
FeedbackFaultInjector::due(uint32_t now_ms) const {
    const Sample* oldest = nullptr;
    for (uint8_t i = 0; i < count_; ++i) {
        const uint8_t idx =
            static_cast<uint8_t>((next_ + FB_FAULT_HISTORY - 1 - i) % FB_FAULT_HISTORY);
        const Sample& s = history_[idx];
        if ((now_ms - s.taken_ms) >= FB_FAULT_DELAY_MS) return &s;
        oldest = &s;
    }
    return oldest;
}

void FeedbackFaultInjector::apply(EncoderFeedback& encoder, RotationFeedback& rotation,
                                  uint32_t now_ms) {
    record(encoder, rotation, now_ms);

    switch (fault_) {
        case FB_FAULT_NONE:
            return;

        case FB_FAULT_ENCODER_FROZEN:
            if (!have_frozen_) {
                frozen_encoder_ = encoder;
                have_frozen_ = true;
            }
            encoder = frozen_encoder_;
            return;

        case FB_FAULT_ROTATION_FROZEN:
            if (!have_frozen_) {
                frozen_rotation_ = rotation;
                have_frozen_ = true;
            }
            rotation = frozen_rotation_;
            return;

        case FB_FAULT_ENCODER_IMPOSSIBLE:
            encoder.rpm = static_cast<int16_t>(ENCODER_MAX_RPM * 10);
            return;

        case FB_FAULT_ROTATION_IMPOSSIBLE:
            rotation.measured = static_cast<int16_t>(CMD_MAX * 2);
            rotation.error =
                static_cast<int16_t>(rotation.commanded - rotation.measured);
            return;

        case FB_FAULT_DELAYED: {
            const Sample* s = due(now_ms);
            if (s != nullptr) {
                encoder  = s->encoder;
                rotation = s->rotation;
            }
            return;
        }

        default:
            return;
    }
}
}
