#include "rover_protocol.h"

namespace rover {
namespace {
inline void putU16(uint8_t* b, uint16_t v) {
    b[0] = static_cast<uint8_t>(v & 0xFF);
    b[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

inline void putU32(uint8_t* b, uint32_t v) {
    b[0] = static_cast<uint8_t>(v & 0xFF);
    b[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
    b[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
    b[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}

inline uint16_t getU16(const uint8_t* b) {
    return static_cast<uint16_t>(b[0]) | (static_cast<uint16_t>(b[1]) << 8);
}

inline uint32_t getU32(const uint8_t* b) {
    return static_cast<uint32_t>(b[0])
         | (static_cast<uint32_t>(b[1]) << 8)
         | (static_cast<uint32_t>(b[2]) << 16)
         | (static_cast<uint32_t>(b[3]) << 24);
}

inline void putI16(uint8_t* b, int16_t v) { putU16(b, static_cast<uint16_t>(v)); }
inline void putI32(uint8_t* b, int32_t v) { putU32(b, static_cast<uint32_t>(v)); }

inline int16_t getI16(const uint8_t* b) {
    uint16_t u = getU16(b);
    return (u & 0x8000u) ? static_cast<int16_t>(static_cast<int32_t>(u) - 65536)
                         : static_cast<int16_t>(u);
}

inline int32_t getI32(const uint8_t* b) {
    uint32_t u = getU32(b);
    return (u & 0x80000000u)
        ? static_cast<int32_t>(static_cast<int64_t>(u) - 4294967296LL)
        : static_cast<int32_t>(u);
}

inline uint8_t sealFrame(uint32_t can_id, uint8_t seq, uint8_t* buf) {
    buf[FRAME_SEQ_OFFSET] = seq;
    buf[FRAME_CRC_OFFSET] = frameCrc8(can_id, buf, FRAME_SEQ_OFFSET + 1);
    return FRAME_DLC;
}

inline DecodeResult openFrame(uint32_t can_id, const uint8_t* buf, uint8_t len,
                              uint8_t& seq_out) {
    if (len != FRAME_DLC) return DECODE_BAD_DLC;
    if (frameCrc8(can_id, buf, FRAME_SEQ_OFFSET + 1) != buf[FRAME_CRC_OFFSET]) {
        return DECODE_BAD_CRC;
    }
    seq_out = buf[FRAME_SEQ_OFFSET];
    return DECODE_OK;
}
}

uint8_t crc8Update(uint8_t crc, const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x1D)
                               : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}

uint8_t crc8(const uint8_t* data, size_t len) {
    return static_cast<uint8_t>(crc8Update(0xFF, data, len) ^ 0xFF);
}

uint8_t frameCrc8(uint32_t can_id, const uint8_t* payload, size_t len) {
    const uint8_t id_bytes[4] = {
        static_cast<uint8_t>(can_id & 0xFF),
        static_cast<uint8_t>((can_id >> 8) & 0xFF),
        static_cast<uint8_t>((can_id >> 16) & 0xFF),
        static_cast<uint8_t>((can_id >> 24) & 0xFF),
    };
    uint8_t crc = crc8Update(0xFF, id_bytes, 4);
    crc = crc8Update(crc, payload, len);
    return static_cast<uint8_t>(crc ^ 0xFF);
}

bool isCommandableMode(uint8_t mode) {
    return mode == MODE_SAFE || mode == MODE_TELEOP || mode == MODE_AUTONOMOUS;
}

bool modePermitsMotion(uint8_t mode) {
    return mode == MODE_TELEOP || mode == MODE_AUTONOMOUS;
}

bool sourceOwnsMode(bool from_autonomy, uint8_t mode) {
    if (!modePermitsMotion(mode)) return true;
    return from_autonomy == (mode == MODE_AUTONOMOUS);
}

namespace {
    enum Rule : uint8_t {DENY, ANYONE, OPERATOR};

    const Rule TRANSITIONS[MODE_FAULT + 1][MODE_MAX + 1] = {
               {ANYONE,   OPERATOR,  OPERATOR},
             {ANYONE,   ANYONE,    OPERATOR},
         {ANYONE,   OPERATOR,  ANYONE},
              {ANYONE,   DENY,      DENY},
};
}

bool transitionAllowed(uint8_t from, uint8_t to, bool from_autonomy) {
    if (from > MODE_FAULT || !isCommandableMode(to)) return false;
    switch (TRANSITIONS[from][to]) {
        case ANYONE:   return true;
        case OPERATOR: return !from_autonomy;
        case DENY:     return false;
    }
    return false;
}

bool isValidCommand(int16_t value) {
    return value >= CMD_MIN && value <= CMD_MAX;
}

bool isKnownIndicator(uint8_t indicator) {
    return indicator <= INDICATOR_FAULT;
}

int32_t wrapI32(int64_t value) {
    const int64_t span = 4294967296LL;
    int64_t shifted = (value - INT32_MIN_V) % span;
    if (shifted < 0) shifted += span;
    return static_cast<int32_t>(shifted + INT32_MIN_V);
}

uint16_t clampCmdAgeMs(int64_t age_ms) {
    if (age_ms < 0) return 0;
    if (age_ms >= static_cast<int64_t>(CMD_AGE_MAX)) return CMD_AGE_MAX;
    return static_cast<uint16_t>(age_ms);
}

uint16_t clampFeedbackAgeMs(int64_t age_ms) {
    if (age_ms < 0) return 0;
    if (age_ms >= static_cast<int64_t>(FEEDBACK_AGE_MAX)) return FEEDBACK_AGE_MAX;
    return static_cast<uint16_t>(age_ms);
}

const char* cmdSourceName(uint8_t source) {
    switch (source) {
        case CMD_SOURCE_NONE:     return "NONE";
        case CMD_SOURCE_OPERATOR: return "OPERATOR";
        case CMD_SOURCE_AUTONOMY: return "AUTONOMY";
    }
    return "UNKNOWN";
}

uint8_t seqDelta(uint8_t previous, uint8_t current) {
    return static_cast<uint8_t>(current - previous);
}

size_t faultNames(uint16_t bitmask, const char** out, size_t cap) {
    static const uint16_t bits[] = {
        FAULT_COMM_TIMEOUT, FAULT_OVER_CURRENT, FAULT_ESTOP_ACTIVE,
        FAULT_ENCODER_FAULT, FAULT_UNDERVOLTAGE, FAULT_FIRMWARE_FAULT,
        FAULT_PROTOCOL_ERROR, FAULT_C2_LINK_LOST, FAULT_SEQ_GAP, FAULT_CRC_ERROR,
        FAULT_CMD_SOURCE, FAULT_STALE_FEEDBACK, FAULT_ROTATION_FAULT,
        FAULT_MODE_CONFLICT,
        FAULT_JETSON_LINK_LOST,
    };
    static const char* names[] = {
        "COMM_TIMEOUT", "OVER_CURRENT", "ESTOP_ACTIVE",
        "ENCODER_FAULT", "UNDERVOLTAGE", "FIRMWARE_FAULT",
        "PROTOCOL_ERROR", "C2_LINK_LOST", "SEQ_GAP", "CRC_ERROR",
        "CMD_SOURCE", "STALE_FEEDBACK", "ROTATION_FAULT",
        "MODE_CONFLICT",
        "JETSON_LINK_LOST",
    };
    size_t n = 0;
    for (size_t i = 0; i < sizeof(bits) / sizeof(bits[0]) && n < cap; ++i) {
        if (bitmask & bits[i]) out[n++] = names[i];
    }
    return n;
}

const char* decodeResultName(DecodeResult r) {
    switch (r) {
        case DECODE_OK:            return "OK";
        case DECODE_BAD_DLC:       return "BAD_DLC";
        case DECODE_BAD_CRC:       return "BAD_CRC";
        case DECODE_BAD_MODE:      return "BAD_MODE";
        case DECODE_BAD_FLAGS:     return "BAD_FLAGS";
        case DECODE_BAD_INDICATOR: return "BAD_INDICATOR";
        case DECODE_BAD_RANGE:     return "BAD_RANGE";
    }
    return "UNKNOWN";
}

const char* verdictName(uint8_t verdict) {
    switch (verdict) {
        case VERDICT_NONE:                 return "NONE";
        case VERDICT_ACCEPTED:             return "ACCEPTED";
        case VERDICT_STOP:                 return "STOP";
        case VERDICT_REJECT_CORRUPT:       return "REJECT_CORRUPT";
        case VERDICT_REJECT_MALFORMED:     return "REJECT_MALFORMED";
        case VERDICT_REJECT_MODE_REFUSED:  return "REJECT_MODE_REFUSED";
        case VERDICT_REJECT_WRONG_SOURCE:  return "REJECT_WRONG_SOURCE";
        case VERDICT_REJECT_MODE_CONFLICT: return "REJECT_MODE_CONFLICT";
    }
    return "UNKNOWN";
}

bool verdictIsRejection(uint8_t verdict) {
    return verdict >= VERDICT_REJECT_CORRUPT && verdict <= VERDICT_MAX;
}

uint8_t verdictGate(uint8_t verdict) {
    switch (verdict) {
        case VERDICT_REJECT_CORRUPT:       return 1;
        case VERDICT_REJECT_MALFORMED:     return 2;
        case VERDICT_REJECT_MODE_REFUSED:
        case VERDICT_REJECT_WRONG_SOURCE:
        case VERDICT_REJECT_MODE_CONFLICT: return 3;
    }
    return 0;
}

uint8_t encodeControl(const ControlMsg& msg, uint8_t* buf) {
    putI16(buf + 0, msg.drive_cmd);
    putI16(buf + 2, msg.rotate_cmd);
    buf[4] = msg.mode;
    uint8_t flags = 0;
    if (msg.stop)            flags |= CTRL_FLAG_STOP;
    if (msg.autonomy_abort)  flags |= CTRL_FLAG_AUTONOMY_ABORT;
    if (msg.return_request)  flags |= CTRL_FLAG_RETURN_REQUEST;
    if (msg.c2_lost)         flags |= CTRL_FLAG_C2_LOST;
    if (msg.from_autonomy)   flags |= CTRL_FLAG_FROM_AUTONOMY;
    flags |= static_cast<uint8_t>((msg.indicator_request << CTRL_INDICATOR_SHIFT)
                                  & CTRL_INDICATOR_MASK);
    buf[5] = flags;
    return sealFrame(CAN_ID_CONTROL, msg.seq, buf);
}

DecodeResult decodeControl(uint32_t can_id, const uint8_t* buf, uint8_t len,
                           ControlMsg& out) {
    uint8_t seq = 0;
    DecodeResult r = openFrame(can_id, buf, len, seq);
    if (r != DECODE_OK) return r;

    const uint8_t mode  = buf[4];
    const uint8_t flags = buf[5];

    if (!isCommandableMode(mode)) return DECODE_BAD_MODE;

    const uint8_t indicator =
        static_cast<uint8_t>((flags & CTRL_INDICATOR_MASK) >> CTRL_INDICATOR_SHIFT);
    if (!isKnownIndicator(indicator)) return DECODE_BAD_INDICATOR;

    const int16_t drive = getI16(buf + 0);
    const int16_t rotate = getI16(buf + 2);
    if (!isValidCommand(drive) || !isValidCommand(rotate)) return DECODE_BAD_RANGE;

    out.drive_cmd        = drive;
    out.rotate_cmd       = rotate;
    out.mode             = mode;
    out.stop             = (flags & CTRL_FLAG_STOP) != 0;
    out.autonomy_abort   = (flags & CTRL_FLAG_AUTONOMY_ABORT) != 0;
    out.return_request   = (flags & CTRL_FLAG_RETURN_REQUEST) != 0;
    out.c2_lost          = (flags & CTRL_FLAG_C2_LOST) != 0;
    out.from_autonomy    = (flags & CTRL_FLAG_FROM_AUTONOMY) != 0;
    out.indicator_request = indicator;
    out.seq              = seq;
    return DECODE_OK;
}

uint8_t encodeTelemetryDriveL(const TelemetryDriveL& msg, uint8_t seq, uint8_t* buf) {
    putI32(buf + 0, msg.enc_left);
    putI16(buf + 4, msg.rotation_fb);
    return sealFrame(CAN_ID_TELEM_DRIVE_L, seq, buf);
}

DecodeResult decodeTelemetryDriveL(uint32_t can_id, const uint8_t* buf, uint8_t len,
                                   TelemetryDriveL& out, uint8_t& seq_out) {
    DecodeResult r = openFrame(can_id, buf, len, seq_out);
    if (r != DECODE_OK) return r;
    out.enc_left    = getI32(buf + 0);
    out.rotation_fb = getI16(buf + 4);
    return DECODE_OK;
}

uint8_t encodeTelemetryDriveR(const TelemetryDriveR& msg, uint8_t seq, uint8_t* buf) {
    putI32(buf + 0, msg.enc_right);
    putU16(buf + 4, msg.cmd_age_ms);
    return sealFrame(CAN_ID_TELEM_DRIVE_R, seq, buf);
}

DecodeResult decodeTelemetryDriveR(uint32_t can_id, const uint8_t* buf, uint8_t len,
                                   TelemetryDriveR& out, uint8_t& seq_out) {
    DecodeResult r = openFrame(can_id, buf, len, seq_out);
    if (r != DECODE_OK) return r;
    out.enc_right   = getI32(buf + 0);
    out.cmd_age_ms  = getU16(buf + 4);
    return DECODE_OK;
}

uint8_t encodeTelemetryPower(const TelemetryPower& msg, uint8_t seq, uint8_t* buf) {
    putI16(buf + 0, msg.current_ca);
    putI16(buf + 2, msg.voltage_cv);
    putU16(buf + 4, msg.fault_status);
    return sealFrame(CAN_ID_TELEM_POWER, seq, buf);
}

DecodeResult decodeTelemetryPower(uint32_t can_id, const uint8_t* buf, uint8_t len,
                                  TelemetryPower& out, uint8_t& seq_out) {
    DecodeResult r = openFrame(can_id, buf, len, seq_out);
    if (r != DECODE_OK) return r;
    out.current_ca   = getI16(buf + 0);
    out.voltage_cv   = getI16(buf + 2);
    out.fault_status = getU16(buf + 4);
    return DECODE_OK;
}

static_assert(DECODE_BAD_RANGE <= 7, "DecodeResult no longer fits in 3 bits");
static_assert(CMD_STATUS_NO_COMMAND <= 7, "CMD_STATUS_* no longer fits in 3 bits");

uint8_t packCmdStatus(uint8_t status, DecodeResult decode, bool return_active) {
    uint8_t packed = static_cast<uint8_t>(status & CMD_ECHO_STATUS_MASK);
    packed = static_cast<uint8_t>(
        packed | ((static_cast<uint8_t>(decode) << CMD_ECHO_DECODE_SHIFT)
                  & CMD_ECHO_DECODE_MASK));
    if (return_active) packed = static_cast<uint8_t>(packed | CMD_ECHO_RETURN_ACTIVE);
    return packed;
}

uint8_t cmdStatusOf(uint8_t packed) {
    return static_cast<uint8_t>(packed & CMD_ECHO_STATUS_MASK);
}

DecodeResult decodeResultOf(uint8_t packed) {
    return static_cast<DecodeResult>(
        (packed & CMD_ECHO_DECODE_MASK) >> CMD_ECHO_DECODE_SHIFT);
}

bool returnActiveOf(uint8_t packed) {
    return (packed & CMD_ECHO_RETURN_ACTIVE) != 0;
}

const char* cmdStatusName(uint8_t status) {
    switch (status) {
        case CMD_STATUS_APPLIED:      return "APPLIED";
        case CMD_STATUS_STOPPED:      return "STOPPED";
        case CMD_STATUS_WRONG_SOURCE: return "WRONG_SOURCE";
        case CMD_STATUS_NO_COMMAND:   return "NO_COMMAND";
        case CMD_STATUS_MODE_REFUSED: return "MODE_REFUSED";
        case CMD_STATUS_MODE_CONFLICT: return "MODE_CONFLICT";
    }
    return "UNKNOWN";
}

uint8_t encodeTelemetryState(const TelemetryState& msg, uint8_t seq, uint8_t* buf) {
    buf[0] = msg.mode;
    buf[1] = msg.jetson_link;
    buf[2] = msg.c2_link;
    buf[3] = msg.controller_health;
    buf[4] = msg.indicator_state;
    buf[5] = msg.reserved;
    return sealFrame(CAN_ID_TELEM_STATE, seq, buf);
}

DecodeResult decodeTelemetryState(uint32_t can_id, const uint8_t* buf, uint8_t len,
                                  TelemetryState& out, uint8_t& seq_out) {
    DecodeResult r = openFrame(can_id, buf, len, seq_out);
    if (r != DECODE_OK) return r;
    out.mode              = buf[0];
    out.jetson_link       = buf[1];
    out.c2_link           = buf[2];
    out.controller_health = buf[3];
    out.indicator_state   = buf[4];
    out.reserved          = buf[5];
    return DECODE_OK;
}

uint8_t encodeTelemetryCmdEcho(const TelemetryCmdEcho& msg, uint8_t seq, uint8_t* buf) {
    putI16(buf + 0, msg.drive_applied);
    putI16(buf + 2, msg.rotate_applied);
    buf[4] = msg.ack_seq;
    buf[5] = msg.status;
    return sealFrame(CAN_ID_TELEM_CMD_ECHO, seq, buf);
}

DecodeResult decodeTelemetryCmdEcho(uint32_t can_id, const uint8_t* buf, uint8_t len,
                                    TelemetryCmdEcho& out, uint8_t& seq_out) {
    DecodeResult r = openFrame(can_id, buf, len, seq_out);
    if (r != DECODE_OK) return r;
    out.drive_applied  = getI16(buf + 0);
    out.rotate_applied = getI16(buf + 2);
    out.ack_seq        = buf[4];
    out.status         = buf[5];
    return DECODE_OK;
}

uint8_t encodeTelemetryFeedback(const TelemetryFeedback& msg, uint8_t seq, uint8_t* buf) {
    putU16(buf + 0, msg.encoder_age_ms);
    putU16(buf + 2, msg.rotation_age_ms);
    buf[4] = msg.cmd_source;
    buf[5] = static_cast<uint8_t>(msg.flags & FB_FLAGS_MASK);
    return sealFrame(CAN_ID_TELEM_FEEDBACK, seq, buf);
}

DecodeResult decodeTelemetryFeedback(uint32_t can_id, const uint8_t* buf, uint8_t len,
                                     TelemetryFeedback& out, uint8_t& seq_out) {
    DecodeResult r = openFrame(can_id, buf, len, seq_out);
    if (r != DECODE_OK) return r;
    out.encoder_age_ms  = getU16(buf + 0);
    out.rotation_age_ms = getU16(buf + 2);
    out.cmd_source      = buf[4];
    out.flags           = static_cast<uint8_t>(buf[5] & FB_FLAGS_MASK);
    return DECODE_OK;
}

// NEW (Task 6 E1): the worst level among the bits that are set.
uint8_t faultWordStatus(uint16_t faults) {
    const uint16_t not_degraded = static_cast<uint16_t>(faults & ~DEGRADED_LEVEL_BITS);
    if (not_degraded != 0) return SAFETY_STATUS_FAULT;
    if (faults != 0)       return SAFETY_STATUS_DEGRADED;
    return SAFETY_STATUS_SAFE;
}

const char* safetyStatusName(uint8_t status) {
    switch (status) {
        case SAFETY_STATUS_SAFE:     return "SAFE";
        case SAFETY_STATUS_DEGRADED: return "DEGRADED";
        case SAFETY_STATUS_FAULT:    return "FAULT";
    }
    return "UNKNOWN";
}

// NEW (Task 6 E2): TELEM_SAFETY, bytes 0 status, 1 flags, 2-3 Jetson age.
uint8_t encodeTelemetrySafety(const TelemetrySafety& msg, uint8_t seq, uint8_t* buf) {
    buf[0] = msg.status;
    buf[1] = static_cast<uint8_t>(msg.flags & SAFETY_FLAGS_MASK);
    putU16(buf + 2, msg.jetson_age_ms);
    buf[4] = 0;
    buf[5] = 0;
    return sealFrame(CAN_ID_TELEM_SAFETY, seq, buf);
}

// Rejects values this protocol version can't mean, like gate 2 does for commands.
DecodeResult decodeTelemetrySafety(uint32_t can_id, const uint8_t* buf, uint8_t len,
                                   TelemetrySafety& out, uint8_t& seq_out) {
    DecodeResult r = openFrame(can_id, buf, len, seq_out);
    if (r != DECODE_OK) return r;
    if (buf[0] > SAFETY_STATUS_MAX) return DECODE_BAD_RANGE;
    if ((buf[1] & ~SAFETY_FLAGS_MASK) != 0 || buf[4] != 0 || buf[5] != 0) {
        return DECODE_BAD_FLAGS;
    }
    out.status        = buf[0];
    out.flags         = buf[1];
    out.jetson_age_ms = getU16(buf + 2);
    return DECODE_OK;
}
}
