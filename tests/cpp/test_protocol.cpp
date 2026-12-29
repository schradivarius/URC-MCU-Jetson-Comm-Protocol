#include <cstring>

#include "../../firmware/src/rover_protocol.h"
#include "test_framework.h"

using namespace rover;

static void crc8_known_answer_vector() {
    const char* v = "123456789";
    CHECK_EQ(crc8(reinterpret_cast<const uint8_t*>(v), 9), 0x4B);
}

static void crc8_is_not_a_different_variant() {
    const char* v = "123456789";
    uint8_t ours = crc8(reinterpret_cast<const uint8_t*>(v), 9);
    CHECK(ours != 0xDF);
    CHECK(ours != 0xF4);
    CHECK(ours != 0xA1);
}

static void crc8_of_nothing_is_the_init_xored() {
    CHECK_EQ(crc8(nullptr, 0), 0x00);
}

static void crc8_detects_every_single_bit_flip() {
    uint8_t base[6] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC};
    const uint8_t want = crc8(base, 6);
    for (int byte = 0; byte < 6; ++byte) {
        for (int bit = 0; bit < 8; ++bit) {
            uint8_t mutated[6];
            for (int i = 0; i < 6; ++i) mutated[i] = base[i];
            mutated[byte] ^= static_cast<uint8_t>(1u << bit);
            CHECK(crc8(mutated, 6) != want);
        }
    }
}

static void frame_crc_is_seeded_with_the_can_id() {
    const uint8_t payload[6] = {1, 2, 3, 4, 5, 6};
    const uint8_t a = frameCrc8(CAN_ID_CONTROL, payload, 6);
    const uint8_t b = frameCrc8(CAN_ID_TELEM_DRIVE_L, payload, 6);
    const uint8_t c = frameCrc8(CAN_ID_TELEM_POWER, payload, 6);
    CHECK(a != b);
    CHECK(a != c);
    CHECK(b != c);
}

static void frame_crc_is_stable_for_the_same_inputs() {
    const uint8_t payload[6] = {9, 8, 7, 6, 5, 4};
    CHECK_EQ(frameCrc8(CAN_ID_CONTROL, payload, 6),
             frameCrc8(CAN_ID_CONTROL, payload, 6));
}

static void seq_delta_is_correct_across_the_wrap() {
    CHECK_EQ(seqDelta(0, 1), 1);
    CHECK_EQ(seqDelta(254, 255), 1);
    CHECK_EQ(seqDelta(255, 0), 1);
    CHECK_EQ(seqDelta(254, 1), 3);
    CHECK_EQ(seqDelta(1, 1), 0);
    CHECK_EQ(seqDelta(0, 255), 255);
}

static ControlMsg makeControl(int16_t d, int16_t s, uint8_t mode, bool stop,
                              bool abort, bool ret, uint8_t ind, uint8_t seq,
                              bool c2_lost = false, bool from_autonomy = false) {
    ControlMsg m;
    m.drive_cmd = d; m.rotate_cmd = s; m.mode = mode;
    m.stop = stop; m.autonomy_abort = abort; m.return_request = ret;
    m.c2_lost = c2_lost; m.from_autonomy = from_autonomy;
    m.indicator_request = ind; m.seq = seq;
    return m;
}

static void command_range_predicate_holds_at_the_boundaries() {
    CHECK(isValidCommand(0));
    CHECK(isValidCommand(CMD_MIN));
    CHECK(isValidCommand(CMD_MAX));
    CHECK(!isValidCommand(CMD_MIN - 1));
    CHECK(!isValidCommand(CMD_MAX + 1));
    CHECK(!isValidCommand(-32768));
    CHECK(!isValidCommand(32767));
}

static void out_of_range_commands_are_rejected_at_decode() {
    const int16_t bad[] = {-32768, CMD_MIN - 1, CMD_MAX + 1, 32767};
    for (int16_t v : bad) {
        uint8_t buf[8] = {0};
        ControlMsg out;
        encodeControl(makeControl(v, 0, MODE_TELEOP, false, false, false,
                                  INDICATOR_OFF, 0), buf);
        CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out),
                 DECODE_BAD_RANGE);
        encodeControl(makeControl(0, v, MODE_TELEOP, false, false, false,
                                  INDICATOR_OFF, 0), buf);
        CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out),
                 DECODE_BAD_RANGE);
    }
}

static void the_encoder_still_writes_any_int16() {
    uint8_t buf[8] = {0};
    CHECK_EQ(encodeControl(makeControl(-32768, 32767, MODE_TELEOP, false,
                                       false, false, INDICATOR_OFF, 0), buf),
             FRAME_DLC);
    CHECK_EQ(buf[0], 0x00); CHECK_EQ(buf[1], 0x80);
    CHECK_EQ(buf[2], 0xFF); CHECK_EQ(buf[3], 0x7F);
}

static void control_round_trips_every_field() {
    const ControlMsg cases[] = {
        makeControl(0, 0, MODE_SAFE, true, false, false, INDICATOR_OFF, 0),
        makeControl(1000, -1000, MODE_AUTONOMOUS, false, false, false,
                    INDICATOR_AUTONOMOUS, 1),
        makeControl(-1000, 1000, MODE_TELEOP, true, true, true,
                    INDICATOR_ARRIVED, 255),
        makeControl(-999, 999, MODE_TELEOP, false, true, false,
                    INDICATOR_FAULT, 128),
        makeControl(250, -50, MODE_AUTONOMOUS, false, false, false,
                    INDICATOR_AUTONOMOUS, 64, true),
        makeControl(0, 0, MODE_TELEOP, true, true, true,
                    INDICATOR_ARRIVED, 65, true),
    };
    for (const ControlMsg& in : cases) {
        uint8_t buf[8] = {0};
        CHECK_EQ(encodeControl(in, buf), FRAME_DLC);
        ControlMsg out;
        CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out), DECODE_OK);
        CHECK_EQ(out.drive_cmd, in.drive_cmd);
        CHECK_EQ(out.rotate_cmd, in.rotate_cmd);
        CHECK_EQ(out.mode, in.mode);
        CHECK_EQ(out.stop ? 1 : 0, in.stop ? 1 : 0);
        CHECK_EQ(out.autonomy_abort ? 1 : 0, in.autonomy_abort ? 1 : 0);
        CHECK_EQ(out.return_request ? 1 : 0, in.return_request ? 1 : 0);
        CHECK_EQ(out.c2_lost ? 1 : 0, in.c2_lost ? 1 : 0);
        CHECK_EQ(out.indicator_request, in.indicator_request);
        CHECK_EQ(out.seq, in.seq);
    }
}

static void control_flags_are_independent() {
    for (int which = 0; which < 4; ++which) {
        ControlMsg in = makeControl(0, 0, MODE_TELEOP,
                                    which == 0, which == 1, which == 2,
                                    INDICATOR_OFF, 0, which == 3);
        uint8_t buf[8] = {0};
        encodeControl(in, buf);
        ControlMsg out;
        CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out), DECODE_OK);
        CHECK_EQ(out.stop ? 1 : 0, which == 0 ? 1 : 0);
        CHECK_EQ(out.autonomy_abort ? 1 : 0, which == 1 ? 1 : 0);
        CHECK_EQ(out.return_request ? 1 : 0, which == 2 ? 1 : 0);
        CHECK_EQ(out.c2_lost ? 1 : 0, which == 3 ? 1 : 0);
        CHECK_EQ(out.indicator_request, INDICATOR_OFF);
    }
}

static void indicator_request_survives_alongside_flags() {
    for (uint8_t ind = 0; ind <= INDICATOR_FAULT; ++ind) {
        ControlMsg in = makeControl(0, 0, MODE_TELEOP, true, true, true, ind, 0);
        uint8_t buf[8] = {0};
        encodeControl(in, buf);
        ControlMsg out;
        CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out), DECODE_OK);
        CHECK_EQ(out.indicator_request, ind);
        CHECK(out.stop && out.autonomy_abort && out.return_request);
    }
}

static void telemetry_drive_l_round_trips() {
    TelemetryDriveL in; in.enc_left = -123456; in.rotation_fb = -1000;
    uint8_t buf[8] = {0};
    CHECK_EQ(encodeTelemetryDriveL(in, 7, buf), FRAME_DLC);
    TelemetryDriveL out; uint8_t seq = 0;
    CHECK_EQ(decodeTelemetryDriveL(CAN_ID_TELEM_DRIVE_L, buf, FRAME_DLC, out, seq),
             DECODE_OK);
    CHECK_EQ(out.enc_left, in.enc_left);
    CHECK_EQ(out.rotation_fb, in.rotation_fb);
    CHECK_EQ(seq, 7);
}

static void telemetry_drive_r_round_trips() {
    TelemetryDriveR in; in.enc_right = INT32_MAX_V; in.cmd_age_ms = CMD_AGE_UNKNOWN;
    uint8_t buf[8] = {0};
    encodeTelemetryDriveR(in, 200, buf);
    TelemetryDriveR out; uint8_t seq = 0;
    CHECK_EQ(decodeTelemetryDriveR(CAN_ID_TELEM_DRIVE_R, buf, FRAME_DLC, out, seq),
             DECODE_OK);
    CHECK_EQ(out.enc_right, INT32_MAX_V);
    CHECK_EQ(out.cmd_age_ms, CMD_AGE_UNKNOWN);
    CHECK_EQ(seq, 200);
}

static void telemetry_power_round_trips_signed_and_wide_faults() {
    TelemetryPower in;
    in.current_ca = -10000;
    in.voltage_cv = 2400;
    in.fault_status = static_cast<uint16_t>(FAULT_SEQ_GAP | FAULT_CRC_ERROR
                                            | FAULT_COMM_TIMEOUT);
    uint8_t buf[8] = {0};
    encodeTelemetryPower(in, 3, buf);
    TelemetryPower out; uint8_t seq = 0;
    CHECK_EQ(decodeTelemetryPower(CAN_ID_TELEM_POWER, buf, FRAME_DLC, out, seq),
             DECODE_OK);
    CHECK_EQ(out.current_ca, -10000);
    CHECK_EQ(out.voltage_cv, 2400);
    CHECK_EQ(out.fault_status, in.fault_status);
    CHECK(out.fault_status > 0xFF);
}

static void telemetry_state_round_trips() {
    TelemetryState in;
    in.mode = MODE_AUTONOMOUS; in.jetson_link = LINK_DEGRADED;
    in.c2_link = LINK_LOST; in.controller_health = CTRL_HEALTH_FAULT;
    in.indicator_state = INDICATOR_ARRIVED; in.reserved = 0;
    uint8_t buf[8] = {0};
    encodeTelemetryState(in, 42, buf);
    TelemetryState out; uint8_t seq = 0;
    CHECK_EQ(decodeTelemetryState(CAN_ID_TELEM_STATE, buf, FRAME_DLC, out, seq),
             DECODE_OK);
    CHECK_EQ(out.mode, MODE_AUTONOMOUS);
    CHECK_EQ(out.jetson_link, LINK_DEGRADED);
    CHECK_EQ(out.c2_link, LINK_LOST);
    CHECK_EQ(out.controller_health, CTRL_HEALTH_FAULT);
    CHECK_EQ(out.indicator_state, INDICATOR_ARRIVED);
    CHECK_EQ(seq, 42);
}

static void wrong_dlc_is_rejected() {
    uint8_t buf[8] = {0};
    encodeControl(makeControl(100, 0, MODE_TELEOP, false, false, false,
                              INDICATOR_OFF, 0), buf);
    ControlMsg out;
    for (uint8_t len = 0; len <= 8; ++len) {
        if (len == FRAME_DLC) continue;
        CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, len, out), DECODE_BAD_DLC);
    }
    CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out), DECODE_OK);
}

static void a_corrupted_byte_is_caught_by_the_app_layer_crc() {
    uint8_t good[8] = {0};
    encodeControl(makeControl(500, -200, MODE_TELEOP, false, false, false,
                              INDICATOR_TELEOP, 11), good);
    ControlMsg out;
    for (int byte = 0; byte < 7; ++byte) {
        for (int bit = 0; bit < 8; ++bit) {
            uint8_t bad[8];
            for (int i = 0; i < 8; ++i) bad[i] = good[i];
            bad[byte] ^= static_cast<uint8_t>(1u << bit);
            DecodeResult r = decodeControl(CAN_ID_CONTROL, bad, FRAME_DLC, out);
            CHECK(r != DECODE_OK);
        }
    }
}

static void a_frame_on_the_wrong_can_id_fails() {
    uint8_t buf[8] = {0};
    encodeControl(makeControl(900, 0, MODE_TELEOP, false, false, false,
                              INDICATOR_OFF, 5), buf);
    ControlMsg out;
    CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out), DECODE_OK);
    CHECK_EQ(decodeControl(CAN_ID_TELEM_POWER, buf, FRAME_DLC, out), DECODE_BAD_CRC);
    CHECK_EQ(decodeControl(0x321, buf, FRAME_DLC, out), DECODE_BAD_CRC);
}

static void mode_predicates_cover_all_256_values() {
    for (int m = 0; m <= 255; ++m) {
        const uint8_t mode = static_cast<uint8_t>(m);
        const bool commandable = (m == MODE_SAFE || m == MODE_TELEOP || m == MODE_AUTONOMOUS);
        const bool drivable = (m == MODE_TELEOP || m == MODE_AUTONOMOUS);
        CHECK_EQ(isCommandableMode(mode), commandable);
        CHECK_EQ(modePermitsMotion(mode), drivable);
    }
}

static void safe_is_commandable_but_not_drivable() {
    CHECK(isCommandableMode(MODE_SAFE));
    CHECK(!modePermitsMotion(MODE_SAFE));
}

static void fault_is_never_commanded_or_driven() {
    CHECK(!isCommandableMode(MODE_FAULT));
    CHECK(!modePermitsMotion(MODE_FAULT));
    ControlMsg out;
    uint8_t buf[8] = {0};
    encodeControl(makeControl(100, 0, MODE_FAULT, false, false, false,
                              INDICATOR_OFF, 0), buf);
    CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out), DECODE_BAD_MODE);
}

static void mode_values_are_fixed_on_the_wire() {
    CHECK_EQ(MODE_SAFE, 0);
    CHECK_EQ(MODE_TELEOP, 1);
    CHECK_EQ(MODE_AUTONOMOUS, 2);
    CHECK_EQ(MODE_FAULT, 3);
}

static void undefined_mode_is_rejected_at_decode() {
    ControlMsg out;
    for (int m = 3; m <= 255; ++m) {
        uint8_t buf[8] = {0};
        encodeControl(makeControl(1000, 500, static_cast<uint8_t>(m), false,
                                  false, false, INDICATOR_OFF, 0), buf);
        CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out), DECODE_BAD_MODE);
    }
}

static void every_flags_byte_value_now_decodes() {
    ControlMsg out;
    for (int f = 0; f <= 255; ++f) {
        uint8_t buf[8] = {0};
        encodeControl(makeControl(0, 0, MODE_TELEOP, false, false, false,
                                  INDICATOR_OFF, 0), buf);
        buf[5] = static_cast<uint8_t>(f);
        buf[FRAME_CRC_OFFSET] = frameCrc8(CAN_ID_CONTROL, buf, FRAME_SEQ_OFFSET + 1);
        const uint8_t ind =
            static_cast<uint8_t>((buf[5] & CTRL_INDICATOR_MASK) >> CTRL_INDICATOR_SHIFT);
        const DecodeResult want =
            isKnownIndicator(ind) ? DECODE_OK : DECODE_BAD_INDICATOR;
        CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out), want);
    }
}

static void the_c2_and_source_bits_are_fields_not_reserved_bits() {
    ControlMsg out;
    uint8_t buf[8] = {0};
    encodeControl(makeControl(0, 0, MODE_AUTONOMOUS, false, false, false,
                              INDICATOR_OFF, 0, true,
                              true), buf);
    CHECK_EQ(buf[5] & CTRL_FLAG_C2_LOST, CTRL_FLAG_C2_LOST);
    CHECK_EQ(buf[5] & CTRL_FLAG_FROM_AUTONOMY, CTRL_FLAG_FROM_AUTONOMY);
    CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out), DECODE_OK);
    CHECK(out.c2_lost);
    CHECK(out.from_autonomy);
}

static void the_source_bit_survives_a_round_trip_independently() {
    ControlMsg out;
    for (int src = 0; src <= 1; ++src) {
        for (int c2 = 0; c2 <= 1; ++c2) {
            uint8_t buf[8] = {0};
            ControlMsg in = makeControl(250, -250, MODE_AUTONOMOUS, true, true,
                                        true, INDICATOR_ARRIVED, 9, c2 != 0,
                                        src != 0);
            encodeControl(in, buf);
            CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out), DECODE_OK);
            CHECK_EQ(out.from_autonomy, src != 0);
            CHECK_EQ(out.c2_lost, c2 != 0);
            CHECK(out.stop); CHECK(out.autonomy_abort); CHECK(out.return_request);
            CHECK_EQ(out.indicator_request, INDICATOR_ARRIVED);
        }
    }
}

static void authority_is_a_whitelist_over_every_mode_and_source() {
    for (int m = 0; m <= 255; ++m) {
        const uint8_t mode = static_cast<uint8_t>(m);
        const bool motion = modePermitsMotion(mode);
        CHECK_EQ(sourceOwnsMode(true, mode),
                 motion ? (mode == MODE_AUTONOMOUS) : true);
        CHECK_EQ(sourceOwnsMode(false, mode),
                 motion ? (mode == MODE_TELEOP) : true);
    }
}

static void the_transition_table_matches_the_spec() {
    struct Cell { bool op, aut; };
    const Cell expected[4][3] = {
         {{true, true},  {true, false},  {true, false}},
         {{true, true},  {true, true},   {true, false}},
         {{true, true},  {true, false},  {true, true}},
         {{true, true},  {false, false}, {false, false}},
    };
    for (uint8_t from = 0; from <= MODE_FAULT; ++from) {
        for (uint8_t to = 0; to <= MODE_MAX; ++to) {
            CHECK_EQ(transitionAllowed(from, to, false), expected[from][to].op);
            CHECK_EQ(transitionAllowed(from, to, true), expected[from][to].aut);
        }
    }
}

static void transitions_fail_closed_outside_the_table() {
    for (int from = 0; from <= 255; ++from) {
        for (int to = 0; to <= 255; ++to) {
            if (from <= MODE_FAULT && to <= MODE_MAX) continue;
            for (int src = 0; src <= 1; ++src) {
                CHECK(!transitionAllowed(static_cast<uint8_t>(from),
                                         static_cast<uint8_t>(to), src != 0));
            }
        }
    }
}

static void fault_has_no_owner() {
    CHECK(sourceOwnsMode(true, MODE_FAULT));
    CHECK(sourceOwnsMode(false, MODE_FAULT));
}

static void the_command_status_byte_packs_and_unpacks() {
    const uint8_t statuses[] = {CMD_STATUS_APPLIED, CMD_STATUS_STOPPED,
                                CMD_STATUS_WRONG_SOURCE, CMD_STATUS_NO_COMMAND,
                                CMD_STATUS_MODE_REFUSED,
                                CMD_STATUS_MODE_CONFLICT};
    const DecodeResult decodes[] = {DECODE_OK, DECODE_BAD_DLC, DECODE_BAD_CRC,
                                    DECODE_BAD_MODE, DECODE_BAD_FLAGS,
                                    DECODE_BAD_INDICATOR, DECODE_BAD_RANGE};
    for (uint8_t st : statuses) {
        for (DecodeResult dr : decodes) {
            for (int ret = 0; ret <= 1; ++ret) {
                const uint8_t packed = packCmdStatus(st, dr, ret != 0);
                CHECK_EQ(cmdStatusOf(packed), st);
                CHECK_EQ(decodeResultOf(packed), dr);
                CHECK_EQ(returnActiveOf(packed), ret != 0);
                CHECK_EQ(packed & CMD_ECHO_RESERVED_MASK, 0);
            }
        }
    }
}

static void the_cmd_echo_frame_round_trips() {
    const struct { int16_t d, s; uint8_t ack, st; } cases[] = {
        {0, 0, 0, CMD_STATUS_NO_COMMAND},
        {1000, -1000, 255, CMD_STATUS_APPLIED},
        {-1000, 1000, 128, CMD_STATUS_WRONG_SOURCE},
        {0, 0, 42, CMD_STATUS_STOPPED},
    };
    for (const auto& c : cases) {
        TelemetryCmdEcho in;
        in.drive_applied = c.d; in.rotate_applied = c.s; in.ack_seq = c.ack;
        in.status = packCmdStatus(c.st, DECODE_OK, false);
        uint8_t buf[8] = {0};
        CHECK_EQ(encodeTelemetryCmdEcho(in, 77, buf), FRAME_DLC);

        TelemetryCmdEcho out; uint8_t seq = 0;
        CHECK_EQ(decodeTelemetryCmdEcho(CAN_ID_TELEM_CMD_ECHO, buf, FRAME_DLC,
                                        out, seq), DECODE_OK);
        CHECK_EQ(out.drive_applied, c.d);
        CHECK_EQ(out.rotate_applied, c.s);
        CHECK_EQ(out.ack_seq, c.ack);
        CHECK_EQ(cmdStatusOf(out.status), c.st);
        CHECK_EQ(seq, 77);

        CHECK_EQ(decodeTelemetryCmdEcho(CAN_ID_TELEM_STATE, buf, FRAME_DLC,
                                        out, seq), DECODE_BAD_CRC);
    }
}

static void indicator_predicate_covers_all_256_values() {
    for (int i = 0; i <= 255; ++i) {
        CHECK_EQ(isKnownIndicator(static_cast<uint8_t>(i)), i <= INDICATOR_FAULT);
    }
}

static void undefined_indicator_request_is_rejected() {
    ControlMsg out;
    for (uint8_t ind = 5; ind <= 7; ++ind) {
        uint8_t buf[8] = {0};
        encodeControl(makeControl(0, 0, MODE_TELEOP, false, false, false, ind, 0), buf);
        CHECK_EQ(decodeControl(CAN_ID_CONTROL, buf, FRAME_DLC, out),
                 DECODE_BAD_INDICATOR);
    }
}

static void every_frame_is_exactly_eight_bytes() {
    CHECK_EQ(FRAME_DLC, 8);
    CHECK_EQ(FRAME_PAYLOAD + 2, FRAME_DLC);
    uint8_t buf[8] = {0};
    CHECK_EQ(encodeControl(makeControl(0,0,MODE_TELEOP,0,0,0,0,0), buf), 8);
    TelemetryDriveL dl = {0, 0};
    CHECK_EQ(encodeTelemetryDriveL(dl, 0, buf), 8);
    TelemetryDriveR dr = {0, 0};
    CHECK_EQ(encodeTelemetryDriveR(dr, 0, buf), 8);
    TelemetryPower pw = {0, 0, 0};
    CHECK_EQ(encodeTelemetryPower(pw, 0, buf), 8);
    TelemetryState st = {0, 0, 0, 0, 0, 0};
    CHECK_EQ(encodeTelemetryState(st, 0, buf), 8);
}

static void control_outranks_telemetry_on_the_bus() {
    CHECK(CAN_ID_CONTROL < CAN_ID_TELEM_DRIVE_L);
    CHECK(CAN_ID_CONTROL < CAN_ID_TELEM_DRIVE_R);
    CHECK(CAN_ID_CONTROL < CAN_ID_TELEM_POWER);
    CHECK(CAN_ID_CONTROL < CAN_ID_TELEM_STATE);
    CHECK(CAN_ID_CONTROL >= 0x100);
}

static void telemetry_ids_are_distinct() {
    CHECK(CAN_ID_TELEM_DRIVE_L != CAN_ID_TELEM_DRIVE_R);
    CHECK(CAN_ID_TELEM_DRIVE_R != CAN_ID_TELEM_POWER);
    CHECK(CAN_ID_TELEM_POWER   != CAN_ID_TELEM_STATE);
}

static void encoder_wrap_avoids_undefined_behaviour() {
    CHECK_EQ(wrapI32(static_cast<int64_t>(INT32_MAX_V) + 1), INT32_MIN_V);
    CHECK_EQ(wrapI32(static_cast<int64_t>(INT32_MIN_V) - 1), INT32_MAX_V);
    CHECK_EQ(wrapI32(0), 0);
    CHECK_EQ(wrapI32(123456), 123456);
    CHECK_EQ(wrapI32(4294967296LL), 0);
}

static void cmd_age_sentinel_is_distinct_from_saturation() {
    CHECK(CMD_AGE_UNKNOWN != CMD_AGE_MAX);
    CHECK_EQ(clampCmdAgeMs(1000000000LL), CMD_AGE_MAX);
    CHECK(clampCmdAgeMs(1000000000LL) < CMD_AGE_UNKNOWN);
    CHECK_EQ(clampCmdAgeMs(-5), 0);
    CHECK_EQ(clampCmdAgeMs(250), 250);
}

static void fault_names_includes_the_new_wide_bits() {
    const char* names[16];
    size_t n = faultNames(static_cast<uint16_t>(FAULT_SEQ_GAP | FAULT_CRC_ERROR),
                          names, 16);
    CHECK_EQ(n, static_cast<size_t>(2));
    CHECK_STREQ(names[0], "SEQ_GAP");
    CHECK_STREQ(names[1], "CRC_ERROR");
    CHECK_EQ(faultNames(0, names, 16), static_cast<size_t>(0));
}

static void the_c2_fault_bit_is_named() {
    CHECK_EQ(static_cast<unsigned>(FAULT_C2_LINK_LOST), 0x0080u);
    const char* names[16];
    CHECK_EQ(faultNames(FAULT_C2_LINK_LOST, names, 16), static_cast<size_t>(1));
    CHECK(std::strcmp(names[0], "C2_LINK_LOST") == 0);
}

static void every_verdict_is_named_and_gated() {
    CHECK_STREQ(verdictName(VERDICT_ACCEPTED), "ACCEPTED");
    CHECK_STREQ(verdictName(VERDICT_STOP), "STOP");
    CHECK_STREQ(verdictName(VERDICT_REJECT_MODE_CONFLICT), "REJECT_MODE_CONFLICT");
    CHECK_STREQ(verdictName(VERDICT_MAX + 1), "UNKNOWN");
    for (uint8_t v = VERDICT_NONE; v <= VERDICT_MAX; ++v) {
        CHECK(std::strcmp(verdictName(v), "UNKNOWN") != 0);
        CHECK_EQ(verdictIsRejection(v), verdictGate(v) != 0);
    }
    CHECK_EQ(verdictGate(VERDICT_REJECT_CORRUPT), 1);
    CHECK_EQ(verdictGate(VERDICT_REJECT_MALFORMED), 2);
    CHECK_EQ(verdictGate(VERDICT_REJECT_WRONG_SOURCE), 3);
    CHECK_EQ(verdictGate(VERDICT_STOP), 0);
}

static void the_mode_conflict_fault_is_named() {
    const char* names[16];
    CHECK_EQ(faultNames(FAULT_MODE_CONFLICT, names, 16), static_cast<size_t>(1));
    CHECK_STREQ(names[0], "MODE_CONFLICT");
    CHECK_STREQ(cmdStatusName(CMD_STATUS_MODE_CONFLICT), "MODE_CONFLICT");
}

// ===========================================================================
// NEW (Task 6 E): the TELEM_SAFETY frame and the fault-bit levels.
// ===========================================================================

static void telemetry_safety_round_trips() {
    TelemetrySafety in;
    in.status = SAFETY_STATUS_DEGRADED;
    in.flags = SAFETY_FLAG_STOP | SAFETY_FLAG_FAULT_HELD;
    in.jetson_age_ms = 1234;
    uint8_t buf[8] = {0};
    CHECK_EQ(encodeTelemetrySafety(in, 9, buf), FRAME_DLC);
    TelemetrySafety out; uint8_t seq = 0;
    CHECK_EQ(decodeTelemetrySafety(CAN_ID_TELEM_SAFETY, buf, FRAME_DLC, out, seq),
             DECODE_OK);
    CHECK_EQ(out.status, SAFETY_STATUS_DEGRADED);
    CHECK_EQ(out.flags, in.flags);
    CHECK_EQ(out.jetson_age_ms, 1234);
    CHECK_EQ(seq, 9);
}

static void a_safety_frame_on_another_id_is_rejected() {
    TelemetrySafety in;
    in.status = SAFETY_STATUS_SAFE; in.flags = 0; in.jetson_age_ms = 0;
    uint8_t buf[8] = {0};
    encodeTelemetrySafety(in, 1, buf);
    TelemetrySafety out; uint8_t seq = 0;
    CHECK_EQ(decodeTelemetrySafety(CAN_ID_TELEM_STATE, buf, FRAME_DLC, out, seq),
             DECODE_BAD_CRC);
}

// Change one byte and re-seal it, so only the value is wrong, not the CRC.
static DecodeResult decodeWithByte(int index, uint8_t value) {
    TelemetrySafety in;
    in.status = SAFETY_STATUS_SAFE; in.flags = 0; in.jetson_age_ms = 5;
    uint8_t buf[8] = {0};
    encodeTelemetrySafety(in, 3, buf);
    buf[index] = value;
    buf[FRAME_CRC_OFFSET] = frameCrc8(CAN_ID_TELEM_SAFETY, buf, FRAME_SEQ_OFFSET + 1);
    TelemetrySafety out; uint8_t seq = 0;
    return decodeTelemetrySafety(CAN_ID_TELEM_SAFETY, buf, FRAME_DLC, out, seq);
}

static void a_safety_frame_this_version_cannot_mean_is_rejected() {
    CHECK_EQ(decodeWithByte(0, SAFETY_STATUS_MAX + 1), DECODE_BAD_RANGE);
    CHECK_EQ(decodeWithByte(1, 0x10), DECODE_BAD_FLAGS);
    CHECK_EQ(decodeWithByte(4, 1), DECODE_BAD_FLAGS);
    CHECK_EQ(decodeWithByte(5, 1), DECODE_BAD_FLAGS);
    CHECK_EQ(decodeWithByte(0, SAFETY_STATUS_FAULT), DECODE_OK);
}

// The safety net for later changes: a new fault bit must be given a level.
static void every_named_fault_bit_has_a_level() {
    CHECK_EQ(FAULT_LEVEL_BITS & DEGRADED_LEVEL_BITS, 0);
    for (int i = 0; i < 16; ++i) {
        const uint16_t bit = static_cast<uint16_t>(1u << i);
        const char* name[1];
        if (faultNames(bit, name, 1) == 0) continue;
        const bool sorted = (bit & (FAULT_LEVEL_BITS | DEGRADED_LEVEL_BITS)) != 0;
        if (!sorted) std::printf("        fault bit with no level: %s\n", name[0]);
        CHECK(sorted);
    }
}

static void the_fault_word_reports_its_worst_bit() {
    CHECK_EQ(faultWordStatus(0), SAFETY_STATUS_SAFE);
    CHECK_EQ(faultWordStatus(FAULT_STALE_FEEDBACK), SAFETY_STATUS_DEGRADED);
    CHECK_EQ(faultWordStatus(FAULT_COMM_TIMEOUT | FAULT_SEQ_GAP), SAFETY_STATUS_DEGRADED);
    CHECK_EQ(faultWordStatus(FAULT_C2_LINK_LOST), SAFETY_STATUS_FAULT);
    CHECK_EQ(faultWordStatus(FAULT_STALE_FEEDBACK | FAULT_OVER_CURRENT),
             SAFETY_STATUS_FAULT);
    CHECK_EQ(faultWordStatus(0x8000), SAFETY_STATUS_FAULT);
}

static void every_safety_status_is_named() {
    CHECK_STREQ(safetyStatusName(SAFETY_STATUS_SAFE), "SAFE");
    CHECK_STREQ(safetyStatusName(SAFETY_STATUS_DEGRADED), "DEGRADED");
    CHECK_STREQ(safetyStatusName(SAFETY_STATUS_FAULT), "FAULT");
    CHECK_STREQ(safetyStatusName(SAFETY_STATUS_MAX + 1), "UNKNOWN");
}

int main() {
    std::printf("test_protocol\n");
    RUN_TEST(crc8_known_answer_vector);
    RUN_TEST(crc8_is_not_a_different_variant);
    RUN_TEST(crc8_of_nothing_is_the_init_xored);
    RUN_TEST(crc8_detects_every_single_bit_flip);
    RUN_TEST(frame_crc_is_seeded_with_the_can_id);
    RUN_TEST(frame_crc_is_stable_for_the_same_inputs);
    RUN_TEST(seq_delta_is_correct_across_the_wrap);
    RUN_TEST(control_round_trips_every_field);
    RUN_TEST(command_range_predicate_holds_at_the_boundaries);
    RUN_TEST(out_of_range_commands_are_rejected_at_decode);
    RUN_TEST(the_encoder_still_writes_any_int16);
    RUN_TEST(control_flags_are_independent);
    RUN_TEST(indicator_request_survives_alongside_flags);
    RUN_TEST(telemetry_drive_l_round_trips);
    RUN_TEST(telemetry_drive_r_round_trips);
    RUN_TEST(telemetry_power_round_trips_signed_and_wide_faults);
    RUN_TEST(telemetry_state_round_trips);
    RUN_TEST(wrong_dlc_is_rejected);
    RUN_TEST(a_corrupted_byte_is_caught_by_the_app_layer_crc);
    RUN_TEST(a_frame_on_the_wrong_can_id_fails);
    RUN_TEST(mode_predicates_cover_all_256_values);
    RUN_TEST(safe_is_commandable_but_not_drivable);
    RUN_TEST(fault_is_never_commanded_or_driven);
    RUN_TEST(mode_values_are_fixed_on_the_wire);
    RUN_TEST(undefined_mode_is_rejected_at_decode);
    RUN_TEST(every_flags_byte_value_now_decodes);
    RUN_TEST(the_c2_and_source_bits_are_fields_not_reserved_bits);
    RUN_TEST(the_source_bit_survives_a_round_trip_independently);
    RUN_TEST(authority_is_a_whitelist_over_every_mode_and_source);
    RUN_TEST(fault_has_no_owner);
    RUN_TEST(the_transition_table_matches_the_spec);
    RUN_TEST(transitions_fail_closed_outside_the_table);
    RUN_TEST(the_command_status_byte_packs_and_unpacks);
    RUN_TEST(the_cmd_echo_frame_round_trips);
    RUN_TEST(indicator_predicate_covers_all_256_values);
    RUN_TEST(undefined_indicator_request_is_rejected);
    RUN_TEST(every_frame_is_exactly_eight_bytes);
    RUN_TEST(control_outranks_telemetry_on_the_bus);
    RUN_TEST(telemetry_ids_are_distinct);
    RUN_TEST(encoder_wrap_avoids_undefined_behaviour);
    RUN_TEST(cmd_age_sentinel_is_distinct_from_saturation);
    RUN_TEST(fault_names_includes_the_new_wide_bits);
    RUN_TEST(the_c2_fault_bit_is_named);
    RUN_TEST(every_verdict_is_named_and_gated);
    RUN_TEST(the_mode_conflict_fault_is_named);
    RUN_TEST(telemetry_safety_round_trips);
    RUN_TEST(a_safety_frame_on_another_id_is_rejected);
    RUN_TEST(a_safety_frame_this_version_cannot_mean_is_rejected);
    RUN_TEST(every_named_fault_bit_has_a_level);
    RUN_TEST(the_fault_word_reports_its_worst_bit);
    RUN_TEST(every_safety_status_is_named);
    return testing::summary("test_protocol");
}
