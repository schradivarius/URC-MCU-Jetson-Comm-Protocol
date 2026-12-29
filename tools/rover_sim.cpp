#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <chrono>
#include <string>
#include <poll.h>
#include <unistd.h>

#include "../firmware/src/rover_controller.h"
#include "../firmware/src/rover_drive.h"
#include "../firmware/src/rover_drive_sim.h"
#include "../firmware/src/rover_encoder.h"
#include "../firmware/src/rover_rotation.h"
#include "../firmware/src/rover_feedback_faults.h"

using namespace rover;

static std::chrono::steady_clock::time_point g_start;
static uint32_t realMillis() {
    using namespace std::chrono;
    return static_cast<uint32_t>(
        duration_cast<milliseconds>(steady_clock::now() - g_start).count());
}

// NEW (Task 7 part 5): the mode as a word, for the health line below.
static const char* modeText(uint8_t mode) {
    switch (mode) {
        case MODE_SAFE:       return "SAFE";
        case MODE_TELEOP:     return "TELEOP";
        case MODE_AUTONOMOUS: return "AUTONOMOUS";
        case MODE_FAULT:      return "FAULT";
        case MODE_ESTOP:      return "ESTOP";
    }
    return "UNKNOWN";
}

static void emitFrame(uint32_t id, const uint8_t* buf, uint8_t len) {
    std::printf("%03x ", id);
    for (uint8_t i = 0; i < len; ++i) std::printf("%02x", buf[i]);
    std::printf("\n");
    std::fflush(stdout);
}

int main(int argc, char** argv) {
    bool verbose = false;
    uint32_t seed = 1;
    uint8_t injected_fault = FB_FAULT_NONE;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "-v") == 0) verbose = true;
        if (std::strcmp(argv[i], "--seed") == 0 && i + 1 < argc) {
            seed = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        }
        if (std::strcmp(argv[i], "--inject") == 0 && i + 1 < argc) {
            if (!parseFeedbackFault(argv[++i], injected_fault)) {
                std::fprintf(stderr, "rover_sim: unknown --inject %s\n", argv[i]);
                return 2;
            }
        }
    }

    g_start = std::chrono::steady_clock::now();
    RoverController ctl(realMillis, DEFAULT_WATCHDOG_TIMEOUT_MS,
                        DEFAULT_TELEMETRY_PERIOD_MS);
    DriveModule drv;
    DriveSim feedback(seed);
    SimulatedEncoder enc_l, enc_r;
    RotationTracker rotation;
    FeedbackFaultInjector injector;
    injector.arm(injected_fault);
    std::string pending;
    char chunk[512];

    for (;;) {
        struct pollfd pfd = {STDIN_FILENO, POLLIN, 0};
        if (poll(&pfd, 1, 2) > 0 && (pfd.revents & (POLLIN | POLLHUP))) {
            ssize_t n = read(STDIN_FILENO, chunk, sizeof(chunk));
            if (n <= 0) break;
            pending.append(chunk, static_cast<size_t>(n));
            size_t nl;
            while ((nl = pending.find('\n')) != std::string::npos) {
                std::string line = pending.substr(0, nl);
                pending.erase(0, nl + 1);
                unsigned id = 0; char hex[32] = {0};
                if (std::sscanf(line.c_str(), "%x %31s", &id, hex) == 2) {
                    uint8_t rx[8] = {0};
                    size_t len = std::strlen(hex) / 2;
                    if (len > 8) len = 8;
                    for (size_t i = 0; i < len; ++i) {
                        unsigned byte = 0;
                        std::sscanf(hex + i * 2, "%2x", &byte);
                        rx[i] = static_cast<uint8_t>(byte);
                    }
                    ctl.ingestFrame(id, rx, static_cast<uint8_t>(len));
                }
            }
        }

        int16_t drive, rotate;
        ctl.commandedOutputs(drive, rotate);
        const bool stopped = ctl.effectiveStop();
        const DriveOutputs& out = drv.update(drive, rotate, !stopped);

        const uint32_t now_ms = realMillis();
        feedback.update(out.left_effort, out.right_effort, out.energized, now_ms);
        const int16_t left_measured  = scaledFromMps(feedback.left().measured_mps);
        const int16_t right_measured = scaledFromMps(feedback.right().measured_mps);
        enc_l.update(left_measured, now_ms);
        enc_r.update(right_measured, now_ms);
        rotation.update(out.rotate_effort, left_measured, right_measured, now_ms);

        EncoderFeedback  ef = enc_l.feedback(now_ms);
        RotationFeedback rf = rotation.feedback(now_ms);
        injector.apply(ef, rf, now_ms);

        const int32_t enc_left    = ef.count;
        const int32_t enc_right   = enc_r.feedback(now_ms).count;
        const int16_t rotation_fb = rf.measured;
        const int32_t effort_mag =
            (std::abs(out.left_effort) + std::abs(out.right_effort)) / 2;
        const int16_t current_ca =
            out.energized ? static_cast<int16_t>(effort_mag * 3 / 2) : 0;
        const int16_t voltage_cv = static_cast<int16_t>(2400 - effort_mag / 40);

        uint16_t hw_faults = 0;
        if (current_ca > OVER_CURRENT_CA) hw_faults |= FAULT_OVER_CURRENT;
        if (voltage_cv < UNDERVOLTAGE_CV) hw_faults |= FAULT_UNDERVOLTAGE;
        ctl.updateFaults(hw_faults, drv.health());
        ctl.updateMeasured(driveFromWheels(left_measured, right_measured),
                           rotation_fb);
        ctl.updateFeedback(
            ef.last_update_ms,
            ef.rpm >= -ENCODER_MAX_RPM && ef.rpm <= ENCODER_MAX_RPM,
            rf.last_update_ms,
            isValidCommand(rf.measured));

        if (ctl.telemetryDue()) {
            const uint8_t seq = ctl.telemetrySeq();
            uint8_t buf[8];

            TelemetryDriveL dl = ctl.buildDriveL(enc_left, rotation_fb);
            emitFrame(CAN_ID_TELEM_DRIVE_L, buf, encodeTelemetryDriveL(dl, seq, buf));

            TelemetryDriveR dr = ctl.buildDriveR(enc_right);
            emitFrame(CAN_ID_TELEM_DRIVE_R, buf, encodeTelemetryDriveR(dr, seq, buf));

            TelemetryPower pw = ctl.buildPower(current_ca, voltage_cv, hw_faults);
            emitFrame(CAN_ID_TELEM_POWER, buf, encodeTelemetryPower(pw, seq, buf));

            TelemetryState st = ctl.buildState(drv.health());
            emitFrame(CAN_ID_TELEM_STATE, buf, encodeTelemetryState(st, seq, buf));

            TelemetryCmdEcho ce = ctl.buildCmdEcho(drive, rotate);
            emitFrame(CAN_ID_TELEM_CMD_ECHO, buf, encodeTelemetryCmdEcho(ce, seq, buf));

            TelemetryFeedback fb = ctl.buildFeedback();
            emitFrame(CAN_ID_TELEM_FEEDBACK, buf, encodeTelemetryFeedback(fb, seq, buf));

            // NEW (Task 6 E2): same as the firmware's seventh frame.
            TelemetrySafety sf = ctl.buildSafety(hw_faults);
            emitFrame(CAN_ID_TELEM_SAFETY, buf, encodeTelemetrySafety(sf, seq, buf));

            if (verbose) {
                std::fprintf(stderr,
                             "drive: %-12s ack=%3u cmd=(%+5d,%+5d) "
                             "out=(L%+5d R%+5d rot%+5d) pwm=(%4u %4u) %s\n",
                             cmdStatusName(ctl.commandStatus()), ce.ack_seq,
                             drive, rotate, out.left_effort, out.right_effort,
                             out.rotate_effort, out.left_pwm_us, out.right_pwm_us,
                             out.energized ? "ENERGIZED" : "neutral");
                std::fprintf(stderr,
                             "feedback: t=%lums dt=%lums  "
                             "L cmd=%+.2f meas=%+.2f m/s enc=%ld (%+.0f t/s)  "
                             "R cmd=%+.2f meas=%+.2f m/s enc=%ld (%+.0f t/s)\n",
                             (unsigned long)feedback.lastUpdateMs(),
                             (unsigned long)feedback.lastDtMs(),
                             feedback.left().commanded_mps, feedback.left().measured_mps,
                             (long)feedback.left().encoder_ticks, feedback.left().ticks_per_s,
                             feedback.right().commanded_mps, feedback.right().measured_mps,
                             (long)feedback.right().encoder_ticks, feedback.right().ticks_per_s);

                // NEW (Task 7 part 5): the health snapshot, written out in words.
                const RoverHealth h = ctl.health(hw_faults);
                std::fprintf(stderr, "health: status=%s mode=%s source=%s estop=%s",
                             safetyStatusName(h.status), modeText(h.mode),
                             cmdSourceName(h.cmd_source), estopStateName(h.estop));
                for (uint8_t d = 0; d < DEVICE_COUNT; ++d) {
                    std::fprintf(stderr, " %s=%s", deviceName(d), healthStateName(h.device[d]));
                }
                const char* names[16];
                const size_t n = faultNames(h.faultWord(), names, 16);
                std::fprintf(stderr, " faults=");
                for (size_t i = 0; i < n; ++i) std::fprintf(stderr, "%s%s", i ? "," : "", names[i]);
                std::fprintf(stderr, "%s\n", n ? "" : "none");
            }
        }
    }
    return 0;
}
