import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import unittest

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, "host"))

import sim_link  # noqa: E402
import rover_config as cfg  # noqa: E402
import rover_protocol as rp  # noqa: E402
from jetson_test import JetsonLink  # noqa: E402


class RoverFixture(unittest.TestCase):
    def setUp(self):
        try:
            self.link = sim_link.SimLink()
        except RuntimeError as exc:
            self.skipTest(str(exc))
        self.jl = JetsonLink(self.link)

    def tearDown(self):
        self.link.close()

    def drive(self, seconds, send=True, **kw):
        kw.setdefault("drive_cmd", 400)
        kw.setdefault("rotate_cmd", 100)
        kw.setdefault("mode", rp.MODE_TELEOP)
        kw.setdefault("c2_lost", False)
        kw.setdefault("from_autonomy", kw["mode"] == rp.MODE_AUTONOMOUS)
        if send and kw["mode"] in rp.MOTION_MODES and self.mode() != kw["mode"]:
            self.grant(kw["mode"], c2_lost=kw["c2_lost"])
        self.send_frames(seconds, send=send, **kw)

    def grant(self, mode, c2_lost=False):
        # Switch modes like the Jetson does: the operator hands the mode over
        # at neutral, then the new owner sends one neutral command.
        # CHANGED: no STOP in the handover; only the operator can release STOP.
        # CHANGED: send the handover until telemetry shows the new mode, then
        # stop. Once in AUTONOMOUS, more operator frames are wrong-sender frames.
        deadline = time.monotonic() + 0.5
        next_send = 0.0
        while time.monotonic() < deadline and self.mode() != mode:
            if time.monotonic() >= next_send:
                self.jl.send_control(drive_cmd=0, rotate_cmd=0, mode=mode,
                                     c2_lost=c2_lost, from_autonomy=False)
                next_send = time.monotonic() + 0.15
            self.jl.poll()
            time.sleep(0.02)
        self.send_frames(0.06, drive_cmd=0, rotate_cmd=0, mode=mode,
                         c2_lost=c2_lost,
                         from_autonomy=mode == rp.MODE_AUTONOMOUS)

    def mode(self):
        if self.jl.snapshot is None:
            return rp.MODE_SAFE
        return self.jl.snapshot["mode"]

    def send_frames(self, seconds, send=True, **kw):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if send:
                self.jl.send_control(**kw)
            self.jl.poll()
            time.sleep(0.02)
        self.jl.poll()

    # A short burst of wrong-sender commands: long enough to get a reply,
    # short enough (under 300 ms) that the last good command hasn't timed out.
    ROGUE_BURST_S = 0.12

    def rogue(self, **kw):
        kw.setdefault("drive_cmd", 600)
        kw.setdefault("rotate_cmd", 0)
        kw.setdefault("c2_lost", False)
        self.send_frames(self.ROGUE_BURST_S, **kw)

    def send_raw(self, frame, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.link.send(rp.CAN_ID_CONTROL, frame)
            self.jl.poll()
            time.sleep(0.02)
        self.jl.poll()

    def snap(self):
        self.assertIsNotNone(self.jl.snapshot,
                             "no complete telemetry snapshot was assembled")
        return self.jl.snapshot

    def faults(self):
        return rp.fault_names(self.snap()["fault_status"])


class TestSnapshotAssembly(RoverFixture):
    def test_all_six_frames_arrive_and_assemble(self):
        self.drive(0.6)
        self.assertGreater(self.jl.tele.complete_count, 5)
        for can_id in rp.TELEM_IDS:
            self.assertGreater(self.jl.tele.frames_by_id[can_id], 5,
                               "no frames on id 0x%03x" % can_id)
        self.assertEqual(self.jl.tele.decode_errors, {})
        self.assertEqual(self.jl.unknown_frames, 0)

    def test_snapshots_are_not_torn(self):
        self.drive(1.0)
        self.assertEqual(self.jl.tele.torn_count, 0,
                         "snapshots were torn across cycles on a clean link")

    def test_the_snapshot_sequence_number_advances(self):
        self.drive(0.4)
        first = self.snap()["seq"]
        self.drive(0.4)
        self.assertNotEqual(self.snap()["seq"], first)

    def test_a_snapshot_carries_every_required_field(self):
        self.drive(0.6)
        s = self.snap()
        for field in ("seq", "enc_left", "enc_right", "rotation_fb", "current_ca",
                      "voltage_cv", "mode", "fault_status", "cmd_age_ms",
                      "jetson_link", "c2_link", "controller_health",
                      "indicator_state",
                      "drive_applied", "rotate_applied", "ack_seq",
                      "cmd_status", "last_decode", "return_active",
                      "cmd_source", "encoder_age_ms", "rotation_age_ms",
                      "feedback_flags", "encoder_stale", "rotation_stale",
                      "encoder_invalid", "rotation_invalid"):
            self.assertIn(field, s, "telemetry is missing %r" % field)

    def test_the_feedback_ages_are_real_measurements(self):
        self.drive(0.6)
        s = self.snap()
        for field in ("encoder_age_ms", "rotation_age_ms"):
            self.assertNotEqual(s[field], rp.FEEDBACK_AGE_UNKNOWN,
                                "%s never reported" % field)
            self.assertLess(s[field], rp.FEEDBACK_STALE_MS,
                            "%s is stale against a healthy plant" % field)
        self.assertFalse(s["encoder_stale"])
        self.assertFalse(s["rotation_stale"])
        self.assertFalse(s["encoder_invalid"])
        self.assertFalse(s["rotation_invalid"])
        self.assertNotIn("STALE_FEEDBACK", self.faults())

    def test_the_active_command_source_is_read_back(self):
        self.drive(0.6, mode=rp.MODE_TELEOP, from_autonomy=False)
        self.assertEqual(self.snap()["cmd_source"], rp.CMD_SOURCE_OPERATOR)
        self.rogue(mode=rp.MODE_TELEOP, from_autonomy=True)
        self.assertEqual(self.snap()["cmd_status"], rp.CMD_STATUS_WRONG_SOURCE)
        self.assertEqual(self.snap()["cmd_source"], rp.CMD_SOURCE_OPERATOR,
                         "a refused producer displaced the one in charge")


# NEW (Task 6 E): the seventh frame reaches the Jetson and says the right thing.
class TestSafetyStatus(RoverFixture):
    def test_a_healthy_driving_rover_reports_safe(self):
        self.drive(0.6)
        s = self.snap()
        self.assertEqual(s["safety_status"], rp.SAFETY_STATUS_SAFE)
        self.assertFalse(s["stop_active"])
        self.assertLess(s["jetson_age_ms"], 200)

    def test_a_silent_jetson_reports_fault_and_its_age_keeps_growing(self):
        self.drive(0.6)
        self.drive(0.5, send=False)
        first = self.snap()
        self.assertEqual(first["safety_status"], rp.SAFETY_STATUS_FAULT)
        self.assertGreaterEqual(first["jetson_age_ms"], cfg.WATCHDOG_TIMEOUT_MS)
        self.drive(0.3, send=False)
        self.assertGreater(self.snap()["jetson_age_ms"], first["jetson_age_ms"])

    def test_the_fault_stays_until_the_operator_commands_safe(self):
        self.drive(0.6)
        self.drive(0.5, send=False)
        self.drive(0.4)
        self.assertEqual(self.snap()["safety_status"], rp.SAFETY_STATUS_FAULT,
                         "the Jetson came back, but nobody commanded SAFE yet")
        self.drive(0.4, mode=rp.MODE_SAFE, drive_cmd=0, rotate_cmd=0)
        self.assertEqual(self.snap()["safety_status"], rp.SAFETY_STATUS_SAFE)

    def test_stop_is_reported(self):
        self.drive(0.4)
        self.drive(0.4, stop=True)
        self.assertTrue(self.snap()["stop_active"])
        self.assertTrue(self.snap()["safety_flags"] & rp.SAFETY_FLAG_STOP)

    def test_c2_loss_in_autonomy_is_a_fault_while_the_rover_keeps_driving(self):
        self.drive(0.6, mode=rp.MODE_AUTONOMOUS, drive_cmd=600, rotate_cmd=0)
        moving = self.snap()["enc_left"]
        self.drive(0.5, mode=rp.MODE_AUTONOMOUS, drive_cmd=600, rotate_cmd=0,
                   c2_lost=True)
        s = self.snap()
        self.assertEqual(s["safety_status"], rp.SAFETY_STATUS_FAULT)
        self.assertEqual(s["mode"], rp.MODE_AUTONOMOUS)
        self.assertGreater(s["enc_left"], moving, "a status change stopped the rover")


class TestEndToEnd(RoverFixture):
    def test_normal_operation(self):
        self.drive(0.6, indicator_request=rp.INDICATOR_TELEOP)
        s = self.snap()
        self.assertEqual(self.faults(), [])
        self.assertGreater(s["enc_left"], 0, "rover never moved")
        self.assertGreater(s["current_a"], 0)
        self.assertGreater(s["voltage_v"], 20.0)
        self.assertEqual(s["mode"], rp.MODE_TELEOP)
        self.assertEqual(s["jetson_link"], rp.LINK_OK)
        self.assertEqual(s["indicator_state"], rp.INDICATOR_TELEOP)

    def test_command_timeout_comes_before_jetson_loss(self):
        self.drive(0.6)
        seen = []
        end = time.monotonic() + 0.8
        while time.monotonic() < end:
            self.drive(0.02, send=False)
            s = self.snap()
            seen.append((s["jetson_link"], s["fault_status"], s["drive_applied"]))
        stale = [f for jl, f, _ in seen if jl == rp.LINK_DEGRADED]
        self.assertTrue(stale, "never saw the stale-command stage")
        self.assertTrue(all(f & rp.FAULT_COMM_TIMEOUT for f in stale))
        self.assertFalse(any(f & rp.FAULT_JETSON_LINK_LOST for f in stale))
        jl, faults, drive_applied = seen[-1]
        self.assertEqual(jl, rp.LINK_LOST)
        self.assertTrue(faults & rp.FAULT_JETSON_LINK_LOST)
        self.assertFalse(faults & rp.FAULT_C2_LINK_LOST)
        self.assertEqual(drive_applied, 0)

    def test_link_cut_latches_fault_until_safe_is_commanded(self):
        self.drive(0.6)
        self.assertEqual(self.faults(), [])
        moving = self.snap()["enc_left"]

        self.drive(0.7, send=False)
        self.assertIn("COMM_TIMEOUT", self.faults())
        self.assertEqual(self.snap()["current_ca"], 0)
        self.assertEqual(self.snap()["jetson_link"], rp.LINK_LOST)
        self.assertEqual(self.snap()["indicator_state"], rp.INDICATOR_FAULT)
        frozen = self.snap()["enc_left"]
        self.assertGreater(frozen, moving)

        self.drive(0.4, send=False)
        self.assertEqual(self.snap()["enc_left"], frozen,
                         "kept moving while commands were stale")

        self.drive(0.6)
        s = self.snap()
        self.assertEqual(s["mode"], rp.MODE_FAULT)
        self.assertEqual(s["cmd_status"], rp.CMD_STATUS_MODE_REFUSED)
        self.assertIn("MODE_CONFLICT", self.faults())
        self.assertEqual(s["jetson_link"], rp.LINK_OK)
        self.assertIn("COMM_TIMEOUT", self.faults())
        self.assertEqual(s["enc_left"], frozen, "drove out of a latched fault")

        self.drive(0.4, mode=rp.MODE_SAFE, drive_cmd=0, rotate_cmd=0)
        self.assertEqual(self.snap()["mode"], rp.MODE_SAFE)
        self.assertEqual(self.faults(), [])
        self.drive(0.6)
        self.assertGreater(self.snap()["enc_left"], frozen)

    def test_stop_flag_is_honoured(self):
        self.drive(0.5)
        running = self.snap()["enc_left"]
        self.drive(0.5, drive_cmd=1000, rotate_cmd=500, stop=True)
        halted = self.snap()["enc_left"]
        self.assertEqual(self.snap()["current_ca"], 0)
        self.drive(0.4, drive_cmd=1000, rotate_cmd=500, stop=True)
        self.assertEqual(self.snap()["enc_left"], halted,
                         "moved while stop was asserted")
        self.assertLess(halted - running, 500, "coasted far too long")

        self.drive(0.4)
        self.assertEqual(self.snap()["enc_left"], halted,
                         "a motion command released the STOP latch")
        self.drive(0.1, drive_cmd=0, rotate_cmd=0)
        self.drive(0.5)
        self.assertGreater(self.snap()["enc_left"], halted)

    def test_disabled_mode_never_moves(self):
        self.drive(0.6, drive_cmd=1000, rotate_cmd=1000, mode=rp.MODE_SAFE)
        self.assertEqual(self.snap()["enc_left"], 0)
        self.assertEqual(self.snap()["current_ca"], 0)
        self.assertEqual(self.snap()["mode"], rp.MODE_SAFE)
        # A2: driving in SAFE is rejected.
        self.assertEqual(self.snap()["cmd_status"], rp.CMD_STATUS_MODE_CONFLICT)
        self.assertIn("MODE_CONFLICT", self.faults())


class TestNewCommandFields(RoverFixture):
    def test_autonomy_abort_stops_an_autonomous_rover(self):
        self.drive(0.5, drive_cmd=800, mode=rp.MODE_AUTONOMOUS)
        moving = self.snap()["enc_left"]
        self.assertGreater(moving, 0)
        self.drive(0.5, drive_cmd=800, mode=rp.MODE_AUTONOMOUS,
                   autonomy_abort=True)
        halted = self.snap()["enc_left"]
        self.drive(0.4, drive_cmd=800, mode=rp.MODE_AUTONOMOUS,
                   autonomy_abort=True)
        self.assertEqual(self.snap()["enc_left"], halted,
                         "kept driving autonomously after an abort")
        self.assertEqual(self.snap()["current_ca"], 0)

    def test_autonomy_abort_does_not_stop_a_teleoperated_rover(self):
        self.drive(0.6, drive_cmd=600, mode=rp.MODE_TELEOP, autonomy_abort=True)
        self.assertGreater(self.snap()["enc_left"], 0)
        self.assertGreater(self.snap()["current_ca"], 0)

    def test_the_indicator_reports_what_the_rover_is_actually_doing(self):
        for requested in (rp.INDICATOR_TELEOP, rp.INDICATOR_AUTONOMOUS,
                          rp.INDICATOR_ARRIVED):
            self.drive(0.4, mode=rp.MODE_TELEOP, indicator_request=requested)
            self.assertEqual(self.snap()["indicator_state"], rp.INDICATOR_TELEOP,
                             "a teleoperated rover showed %d" % requested)

        self.drive(0.4, mode=rp.MODE_AUTONOMOUS,
                   indicator_request=rp.INDICATOR_TELEOP)
        self.assertEqual(self.snap()["indicator_state"], rp.INDICATOR_AUTONOMOUS)

        self.drive(0.4, mode=rp.MODE_AUTONOMOUS,
                   indicator_request=rp.INDICATOR_ARRIVED)
        self.assertEqual(self.snap()["indicator_state"], rp.INDICATOR_ARRIVED)

        self.drive(0.4, mode=rp.MODE_SAFE, drive_cmd=0, rotate_cmd=0,
                   indicator_request=rp.INDICATOR_AUTONOMOUS)
        self.assertEqual(self.snap()["indicator_state"], rp.INDICATOR_OFF)

    def test_mode_is_echoed_back(self):
        for mode in (rp.MODE_TELEOP, rp.MODE_AUTONOMOUS, rp.MODE_SAFE):
            motion = mode in rp.MOTION_MODES
            self.drive(0.4, mode=mode, drive_cmd=400 if motion else 0,
                       rotate_cmd=100 if motion else 0)
            self.assertEqual(self.snap()["mode"], mode)


class TestLinkSeparation(RoverFixture):
    def test_c2_link_is_reported_not_reported_before_any_frame(self):
        self.drive(0.3, send=False)
        snap = self.snap()
        self.assertEqual(snap["c2_link"], rp.LINK_NOT_REPORTED)

    def test_the_forwarded_c2_verdict_reaches_telemetry(self):
        self.drive(0.6, c2_lost=False)
        self.assertEqual(self.snap()["c2_link"], rp.LINK_OK)
        self.drive(0.6, mode=rp.MODE_AUTONOMOUS, c2_lost=True)
        self.assertEqual(self.snap()["c2_link"], rp.LINK_LOST)
        self.assertTrue(self.snap()["fault_status"] & rp.FAULT_C2_LINK_LOST)

    def test_a_healthy_jetson_link_does_not_imply_a_healthy_c2_link(self):
        self.drive(0.6, mode=rp.MODE_AUTONOMOUS, c2_lost=True)
        snap = self.snap()
        self.assertEqual(snap["jetson_link"], rp.LINK_OK)
        self.assertEqual(snap["c2_link"], rp.LINK_LOST,
                         "C2 was reported OK purely because the Jetson link was")

    def test_c2_loss_stops_teleop_but_not_autonomy(self):
        self.drive(0.6, drive_cmd=800, mode=rp.MODE_AUTONOMOUS, c2_lost=True)
        self.assertNotEqual(self.snap()["current_a"], 0.0,
                            "an autonomous rover was stopped by C2 loss alone")

        self.drive(0.4, drive_cmd=800, mode=rp.MODE_TELEOP, c2_lost=False)
        self.drive(0.6, drive_cmd=800, mode=rp.MODE_TELEOP, c2_lost=True)
        self.assertEqual(self.snap()["current_a"], 0.0,
                         "a teleoperated rover kept driving with C2 lost")
        self.assertEqual(self.snap()["mode"], rp.MODE_FAULT)

    def test_a_stale_c2_bit_is_reported_as_not_reported(self):
        self.drive(0.4, mode=rp.MODE_AUTONOMOUS, c2_lost=False)
        self.assertEqual(self.snap()["c2_link"], rp.LINK_OK)
        self.drive(0.6, send=False)
        snap = self.snap()
        self.assertTrue(snap["fault_status"] & rp.FAULT_COMM_TIMEOUT)
        self.assertEqual(snap["c2_link"], rp.LINK_NOT_REPORTED)
        self.assertFalse(snap["fault_status"] & rp.FAULT_C2_LINK_LOST,
                         "a stale C2 verdict was reported as a live fault")

    def test_the_two_link_fields_are_independent_on_the_wire(self):
        for jl in (rp.LINK_OK, rp.LINK_DEGRADED, rp.LINK_LOST):
            for c2 in (rp.LINK_OK, rp.LINK_DEGRADED, rp.LINK_LOST,
                       rp.LINK_NOT_REPORTED):
                frame = rp.encode_telemetry_state(
                    rp.MODE_TELEOP, jl, c2, rp.CTRL_HEALTH_OK,
                    rp.INDICATOR_TELEOP, seq=1)
                _, d = rp.decode_telemetry_state(frame)
                self.assertEqual(d["jetson_link"], jl)
                self.assertEqual(d["c2_link"], c2)


class TestBusHygiene(RoverFixture):
    def test_foreign_can_id_does_not_command_the_rover(self):
        self.drive(0.4)
        end = time.monotonic() + 0.7
        while time.monotonic() < end:
            self.link.send(0x321, rp.encode_control(1000, 0, rp.MODE_TELEOP, False))
            self.jl.poll()
            time.sleep(0.02)
        self.jl.poll()
        self.assertIn("COMM_TIMEOUT", self.faults(),
                      "a foreign id kept the command watchdog alive")
        self.assertEqual(self.snap()["current_ca"], 0)

    def test_a_corrupted_frame_is_rejected_and_reported(self):
        self.drive(0.4)
        good = rp.encode_control(900, 0, rp.MODE_TELEOP, False, seq=50)
        bad = bytearray(good)
        bad[0] ^= 0xFF
        self.send_raw(bytes(bad), 0.7)
        self.assertIn("CRC_ERROR", self.faults())
        self.assertIn("COMM_TIMEOUT", self.faults(),
                      "a CRC-invalid frame refreshed the command watchdog")
        self.assertEqual(self.snap()["current_ca"], 0)

    def test_undefined_mode_is_rejected_and_does_not_move_the_rover(self):
        payload = struct.pack(rp.CONTROL_FMT, 1000, 500, 7, 0)
        body = payload + bytes((1,))
        frame = body + bytes((rp.frame_crc8(rp.CAN_ID_CONTROL, body),))
        self.send_raw(frame, 0.7)
        self.assertEqual(self.snap()["enc_left"], 0,
                         "rover moved in an undefined mode")
        self.assertIn("COMM_TIMEOUT", self.faults())

    def test_a_sequence_gap_is_detected_and_reported(self):
        self.drive(0.4)
        for seq in (10, 60):
            self.link.send(rp.CAN_ID_CONTROL,
                           rp.encode_control(400, 0, rp.MODE_TELEOP, False, seq=seq))
            time.sleep(0.08)
            self.jl.poll()
        self.assertIn("SEQ_GAP", self.faults())
        self.assertEqual(self.snap()["jetson_link"], rp.LINK_DEGRADED,
                         "a sequence gap did not degrade the reported link")


class TestCommandAuthority(RoverFixture):
    def test_an_autonomy_command_is_not_acted_on_while_teleoperated(self):
        self.drive(0.3, drive_cmd=0, rotate_cmd=0, mode=rp.MODE_TELEOP)
        self.rogue(mode=rp.MODE_TELEOP, from_autonomy=True)
        s = self.snap()
        self.assertEqual(s["enc_left"], 0, "an unauthorised command drove the rover")
        self.assertEqual(s["drive_applied"], 0)
        self.assertEqual(s["cmd_status"], rp.CMD_STATUS_WRONG_SOURCE)
        self.assertIn("CMD_SOURCE", self.faults())
        self.assertNotIn("COMM_TIMEOUT", self.faults())
        self.assertEqual(s["jetson_link"], rp.LINK_OK)

    def test_the_same_command_drives_once_the_mode_matches(self):
        self.drive(0.3, drive_cmd=0, rotate_cmd=0, mode=rp.MODE_TELEOP)
        self.rogue(mode=rp.MODE_TELEOP, from_autonomy=True)
        refused = self.snap()["enc_left"]
        self.assertEqual(refused, 0)
        self.assertEqual(self.snap()["cmd_status"], rp.CMD_STATUS_WRONG_SOURCE)

        self.drive(0.6, drive_cmd=600, rotate_cmd=0, mode=rp.MODE_AUTONOMOUS,
                   from_autonomy=True)
        s = self.snap()
        self.assertGreater(s["enc_left"], 0, "the authorised command did not drive")
        self.assertEqual(s["drive_applied"], 600)
        self.assertEqual(s["cmd_status"], rp.CMD_STATUS_APPLIED)

    def test_a_teleop_command_is_not_acted_on_while_autonomous(self):
        self.drive(0.3, drive_cmd=0, rotate_cmd=0, mode=rp.MODE_AUTONOMOUS)
        self.rogue(mode=rp.MODE_AUTONOMOUS, from_autonomy=False)
        self.assertEqual(self.snap()["enc_left"], 0)
        self.assertEqual(self.snap()["cmd_status"], rp.CMD_STATUS_WRONG_SOURCE)

    def test_stop_still_overrides_an_authorised_autonomy_command(self):
        self.drive(0.5, drive_cmd=800, mode=rp.MODE_AUTONOMOUS)
        moving = self.snap()["enc_left"]
        self.assertGreater(moving, 0)
        self.drive(0.5, drive_cmd=800, mode=rp.MODE_AUTONOMOUS, stop=True)
        halted = self.snap()["enc_left"]
        self.drive(0.4, drive_cmd=800, mode=rp.MODE_AUTONOMOUS, stop=True)
        self.assertEqual(self.snap()["enc_left"], halted)
        self.assertEqual(self.snap()["cmd_status"], rp.CMD_STATUS_STOPPED)

    def test_a_stop_from_the_unauthorised_source_still_stops_the_rover(self):
        self.drive(0.5, drive_cmd=800, mode=rp.MODE_AUTONOMOUS)
        self.assertGreater(self.snap()["enc_left"], 0)
        self.drive(0.5, drive_cmd=800, mode=rp.MODE_AUTONOMOUS,
                   from_autonomy=False, stop=True)
        halted = self.snap()["enc_left"]
        self.drive(0.4, drive_cmd=800, mode=rp.MODE_AUTONOMOUS,
                   from_autonomy=False, stop=True)
        self.assertEqual(self.snap()["enc_left"], halted)
        self.assertEqual(self.snap()["cmd_status"], rp.CMD_STATUS_STOPPED)

    def test_the_refusal_does_not_latch(self):
        self.drive(0.3, drive_cmd=0, rotate_cmd=0, mode=rp.MODE_TELEOP)
        self.rogue(mode=rp.MODE_TELEOP, from_autonomy=True)
        self.assertIn("CMD_SOURCE", self.faults())
        self.drive(1.2, drive_cmd=600, mode=rp.MODE_TELEOP, from_autonomy=False)
        self.assertNotIn("CMD_SOURCE", self.faults())
        self.assertEqual(self.snap()["cmd_status"], rp.CMD_STATUS_APPLIED)
        self.assertGreater(self.snap()["enc_left"], 0)

    def test_an_unauthorised_arrival_claim_does_not_light_the_indicator(self):
        self.drive(0.3, drive_cmd=0, rotate_cmd=0, mode=rp.MODE_AUTONOMOUS)
        self.rogue(drive_cmd=0, mode=rp.MODE_AUTONOMOUS, from_autonomy=False,
                   indicator_request=rp.INDICATOR_ARRIVED)
        self.assertEqual(self.snap()["indicator_state"], rp.INDICATOR_AUTONOMOUS)
        self.drive(0.5, drive_cmd=0, mode=rp.MODE_AUTONOMOUS,
                   from_autonomy=True, indicator_request=rp.INDICATOR_ARRIVED)
        self.assertEqual(self.snap()["indicator_state"], rp.INDICATOR_ARRIVED)

    def test_only_wrong_source_frames_time_out_and_say_why(self):
        # A3: wrong-sender commands don't keep the rover alive.
        self.drive(0.3, drive_cmd=0, rotate_cmd=0, mode=rp.MODE_TELEOP)
        self.send_frames(0.7, drive_cmd=600, rotate_cmd=0, mode=rp.MODE_TELEOP,
                         c2_lost=False, from_autonomy=True)
        s = self.snap()
        self.assertEqual(s["mode"], rp.MODE_FAULT)
        self.assertEqual(s["enc_left"], 0)
        self.assertIn("COMM_TIMEOUT", self.faults())
        self.assertIn("CMD_SOURCE", self.faults(),
                      "the timeout hid its real cause")
        self.assertEqual(s["jetson_link"], rp.LINK_OK,
                         "a talking Jetson was reported lost")

        self.drive(1.2, send=False)
        self.assertIn("COMM_TIMEOUT", self.faults())
        self.assertNotIn("CMD_SOURCE", self.faults())


class TestAcknowledgement(RoverFixture):
    def test_the_controller_acknowledges_the_sequence_it_acted_on(self):
        self.drive(0.6, drive_cmd=400)
        s = self.snap()
        self.assertLessEqual(rp.seq_delta(s["ack_seq"], self.jl.tx_seq), 10,
                             "the acknowledged sequence number is far behind")
        self.assertEqual(s["cmd_status"], rp.CMD_STATUS_APPLIED)
        self.assertEqual(s["last_decode"], rp.DECODE_OK)

    def test_the_echo_reports_why_the_last_frame_was_rejected(self):
        self.drive(0.4, drive_cmd=400)
        good = rp.encode_control(400, 0, rp.MODE_TELEOP, False, seq=90)
        bad = bytearray(good)
        bad[0] ^= 0xFF
        self.send_raw(bytes(bad), 0.2)
        self.assertEqual(self.snap()["last_decode"], rp.DECODE_BAD_CRC)

    def test_the_echo_tracks_what_the_drive_stage_was_handed(self):
        for drive_cmd, rotate_cmd in ((0, 0), (250, -100), (1000, 0), (-700, 400)):
            self.drive(0.4, drive_cmd=drive_cmd, rotate_cmd=rotate_cmd)
            s = self.snap()
            self.assertEqual(s["drive_applied"], drive_cmd)
            self.assertEqual(s["rotate_applied"], rotate_cmd)

    def test_a_return_request_is_acknowledged_without_stopping_the_rover(self):
        self.drive(0.5, drive_cmd=500, mode=rp.MODE_AUTONOMOUS,
                   return_request=True)
        s = self.snap()
        self.assertTrue(s["return_active"])
        self.assertEqual(s["cmd_status"], rp.CMD_STATUS_APPLIED)
        self.assertEqual(s["drive_applied"], 500)
        self.assertGreater(s["enc_left"], 0, "the return request stopped the rover")
        self.assertEqual(s["indicator_state"], rp.INDICATOR_AUTONOMOUS)

    def test_controller_health_is_no_longer_a_constant(self):
        self.drive(0.6, drive_cmd=400, rotate_cmd=0)
        self.assertEqual(self.snap()["controller_health"], rp.CTRL_HEALTH_OK)

    def test_a_saturating_mix_is_reported_as_degraded(self):
        self.drive(0.6, drive_cmd=800, rotate_cmd=400, mode=rp.MODE_AUTONOMOUS)
        self.assertEqual(self.snap()["controller_health"],
                         rp.CTRL_HEALTH_DEGRADED)
        self.assertGreater(self.snap()["enc_left"], 0)
        self.assertEqual(self.faults(), [])


class TestDriveStage(RoverFixture):
    def test_rotation_splits_the_two_encoders(self):
        self.drive(0.6, drive_cmd=400, rotate_cmd=0)
        s = self.snap()
        self.assertEqual(s["enc_left"], s["enc_right"],
                         "the sides differ with no rotation commanded")

        self.drive(0.6, drive_cmd=400, rotate_cmd=300)
        s = self.snap()
        self.assertGreater(s["enc_left"], s["enc_right"],
                           "a right turn did not out-run the left side")

    def test_the_rotation_feedback_follows_the_command(self):
        self.drive(0.8, drive_cmd=0, rotate_cmd=500)
        self.assertAlmostEqual(self.snap()["rotation_fb"], 500, delta=25)
        self.drive(0.8, drive_cmd=0, rotate_cmd=-500)
        self.assertAlmostEqual(self.snap()["rotation_fb"], -500, delta=25)

    def test_a_turn_in_place_runs_the_sides_opposite(self):
        self.drive(0.8, drive_cmd=0, rotate_cmd=400)
        s = self.snap()
        self.assertGreater(s["enc_left"], 0, "the left side did not run forward")
        self.assertLess(s["enc_right"], 0, "the right side did not run backward")

    def test_nothing_is_energized_under_a_stop(self):
        self.drive(0.5, drive_cmd=1000, rotate_cmd=1000, stop=True)
        s = self.snap()
        self.assertEqual(s["drive_applied"], 0)
        self.assertEqual(s["rotate_applied"], 0)
        self.assertEqual(s["current_ca"], 0)


class TestProtocolRootOverride(unittest.TestCase):
    SNIPPET = ("import sys; sys.path.insert(0, %r);"
               " import sim_link; print(sim_link.REPO)")

    def _run(self, snippet, env_root=None, cwd=None, argv=None):
        env = dict(os.environ)
        env.pop("ROVER_PROTOCOL_ROOT", None)
        if env_root is not None:
            env["ROVER_PROTOCOL_ROOT"] = env_root
        return subprocess.run(argv or [sys.executable, "-c", snippet],
                              env=env, cwd=cwd, capture_output=True, text=True)

    def test_without_the_variable_the_root_is_the_enclosing_repository(self):
        done = self._run(self.SNIPPET % os.path.join(REPO, "host"), cwd="/")
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertEqual(done.stdout.strip(), os.path.realpath(REPO))

    def test_the_variable_moves_the_root_somewhere_else_entirely(self):
        snippet = (self.SNIPPET % os.path.join(REPO, "host")) + \
            "; print(sim_link.build_sim())"
        with tempfile.TemporaryDirectory() as elsewhere:
            for name in ("firmware", "tools"):
                os.symlink(os.path.join(REPO, name),
                           os.path.join(elsewhere, name))
            done = self._run(snippet, env_root=elsewhere, cwd="/")
            self.assertEqual(done.returncode, 0, done.stderr)
            root, binary = done.stdout.split()
            self.assertEqual(root, elsewhere)
            self.assertNotEqual(root, REPO)
            self.assertTrue(binary.startswith(elsewhere), binary)
            self.assertTrue(os.access(binary, os.X_OK))

    def test_a_wrong_root_fails_by_name_and_says_which_variable_is_wrong(self):
        snippet = (self.SNIPPET % os.path.join(REPO, "host")) + \
            "; sim_link.build_sim()"
        with tempfile.TemporaryDirectory() as empty:
            done = self._run(snippet, env_root=empty, cwd="/")
        self.assertNotEqual(done.returncode, 0)
        self.assertIn("RuntimeError", done.stderr)
        self.assertIn("rover_sim.cpp", done.stderr)
        self.assertIn("ROVER_PROTOCOL_ROOT", done.stderr)

    def test_the_pinning_follows_the_firmware_that_is_actually_compiled(self):
        with tempfile.TemporaryDirectory() as foreign:
            for name in ("firmware", "tools"):
                shutil.copytree(os.path.join(REPO, name),
                                os.path.join(foreign, name))
            header = os.path.join(foreign, "firmware", "src", "rover_config.h")
            with open(header) as fh:
                text = fh.read()
            bumped = text.replace("PROTOCOL_VERSION = %d" % rp.PROTOCOL_VERSION,
                                  "PROTOCOL_VERSION = %d" % (rp.PROTOCOL_VERSION + 90))
            self.assertNotEqual(bumped, text, "could not find the version to bump")
            with open(header, "w") as fh:
                fh.write(bumped)

            done = self._run(None, env_root=foreign, cwd=REPO, argv=[
                sys.executable, os.path.join(REPO, "tests", "host",
                                             "test_config_sync.py")])

        self.assertNotEqual(
            done.returncode, 0,
            "config sync passed against a firmware declaring a different "
            "PROTOCOL_VERSION, so the pinning is reading the wrong checkout")
        self.assertIn("PROTOCOL_VERSION differs", done.stderr)

    def test_an_already_built_binary_cannot_mask_a_wrong_root(self):
        snippet = (self.SNIPPET % os.path.join(REPO, "host")) + \
            "; sim_link.build_sim()"
        with tempfile.TemporaryDirectory() as fake:
            build = os.path.join(fake, "tests", "cpp", "build")
            os.makedirs(build)
            with open(os.path.join(build, "rover_sim"), "w") as fh:
                fh.write("not a real simulator")
            done = self._run(snippet, env_root=fake, cwd="/")
        self.assertNotEqual(done.returncode, 0,
                            "a leftover binary was accepted without its sources")
        self.assertIn("firmware sources missing", done.stderr)


if __name__ == "__main__":
    unittest.main()
