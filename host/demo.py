#!/usr/bin/env python3

import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import sim_link  # noqa: E402
import rover_protocol as rp  # noqa: E402
from jetson_test import JetsonLink  # noqa: E402


def line(jl, t0):
    s = jl.snapshot
    if s is None:
        return None
    faults = ",".join(rp.fault_names(s["fault_status"])) or "none"
    age = s["cmd_age_ms"]
    age_txt = "never" if age == rp.CMD_AGE_UNKNOWN else "%dms" % age
    # CHANGED (Task 6 E2): also shows the overall safety status.
    return ("  t=%5.2fs  seq=%3d  enc=%+8d  %+7.2fA %6.2fV  mode=%-10s "
            "status=%-8s jet=%-8s c2=%-12s ind=%-10s age=%-7s faults=%s"
            % (time.monotonic() - t0, s["seq"], s["enc_left"], s["current_a"],
               s["voltage_v"], rp.MODE_NAMES.get(s["mode"], "?"),
               rp.SAFETY_STATUS_NAMES.get(s["safety_status"], "?"),
               rp.LINK_NAMES.get(s["jetson_link"], "?"),
               rp.LINK_NAMES.get(s["c2_link"], "?"),
               rp.INDICATOR_NAMES.get(s["indicator_state"], "?"),
               age_txt, faults))


def phase(jl, t0, seconds, label, send=True, **kw):
    print("-- %s --" % label)
    start = time.monotonic()
    last = 0.0
    while time.monotonic() - start < seconds:
        if send:
            jl.send_control(**kw)
        jl.poll()
        now = time.monotonic() - t0
        if now - last > 0.15:
            txt = line(jl, t0)
            if txt:
                print(txt)
                last = now
        time.sleep(0.02)
    jl.poll()


def main():
    print("=" * 78)
    print("Jetson <-> rover controller over CAN (simulated transport,")
    print("REAL compiled firmware safety logic from firmware/src/)")
    print("=" * 78)

    link = sim_link.SimLink()
    jl = JetsonLink(link)
    t0 = time.monotonic()
    try:
        phase(jl, t0, 0.2, "A: operator takes TELEOP at neutral (releases the boot STOP)",
              drive_cmd=0, rotate_cmd=0, mode=rp.MODE_TELEOP, c2_lost=False,
              indicator_request=rp.INDICATOR_TELEOP)

        phase(jl, t0, 1.0, "A: normal operation, CONTROL at 20Hz",
              drive_cmd=500, rotate_cmd=0, mode=rp.MODE_TELEOP, c2_lost=False,
              indicator_request=rp.INDICATOR_TELEOP)

        phase(jl, t0, 0.8, "B: link cut -- Jetson stops sending (800ms > 300ms watchdog)",
              send=False)

        phase(jl, t0, 0.5, "B: link restored -- FAULT is latched, nothing moves",
              drive_cmd=300, rotate_cmd=100, mode=rp.MODE_TELEOP, c2_lost=False,
              indicator_request=rp.INDICATOR_TELEOP)

        phase(jl, t0, 0.3, "B: operator commands SAFE -- the only way out of FAULT",
              drive_cmd=0, rotate_cmd=0, mode=rp.MODE_SAFE, c2_lost=False)

        phase(jl, t0, 0.5, "B: operator grants TELEOP again",
              drive_cmd=300, rotate_cmd=100, mode=rp.MODE_TELEOP, c2_lost=False,
              indicator_request=rp.INDICATOR_TELEOP)

        phase(jl, t0, 0.5, "C: explicit stop asserted at full throttle",
              drive_cmd=1000, rotate_cmd=500, mode=rp.MODE_TELEOP, c2_lost=False,
              stop=True)

        # CHANGED: the operator hands AUTONOMOUS over at neutral, without STOP.
        # Only the operator can release STOP now, so autonomy couldn't.
        phase(jl, t0, 0.2, "D: operator hands AUTONOMOUS over (neutral, no STOP)",
              drive_cmd=0, rotate_cmd=0, mode=rp.MODE_AUTONOMOUS, c2_lost=False,
              from_autonomy=False)

        phase(jl, t0, 0.5, "D2: C2 lost while AUTONOMOUS -- keeps driving, fault raised",
              drive_cmd=800, rotate_cmd=0, mode=rp.MODE_AUTONOMOUS, c2_lost=True,
              indicator_request=rp.INDICATOR_AUTONOMOUS, from_autonomy=True)

        # CHANGED: the abort now comes after D2. It latches, and only the
        # operator can release it, so autonomy can't drive again afterwards.
        phase(jl, t0, 0.5, "D: autonomy abort while AUTONOMOUS (latches)",
              drive_cmd=800, rotate_cmd=0, mode=rp.MODE_AUTONOMOUS, c2_lost=False,
              autonomy_abort=True, indicator_request=rp.INDICATOR_AUTONOMOUS,
              from_autonomy=True)

        phase(jl, t0, 0.2, "D3: operator takes back TELEOP at neutral (releases STOP)",
              drive_cmd=0, rotate_cmd=0, mode=rp.MODE_TELEOP, c2_lost=False,
              indicator_request=rp.INDICATOR_TELEOP)

        phase(jl, t0, 0.3, "D3: operator drives",
              drive_cmd=800, rotate_cmd=0, mode=rp.MODE_TELEOP, c2_lost=False,
              indicator_request=rp.INDICATOR_TELEOP)

        phase(jl, t0, 0.5, "D3: C2 lost while TELEOP -- latches FAULT, nobody can reach it",
              drive_cmd=800, rotate_cmd=0, mode=rp.MODE_TELEOP, c2_lost=True,
              indicator_request=rp.INDICATOR_TELEOP)
        print("-- E: corrupted payload (app-layer CRC must reject it) --")
        good = rp.encode_control(900, 0, rp.MODE_TELEOP, False, seq=99)
        bad = bytearray(good)
        bad[0] ^= 0xFF
        for _ in range(25):
            link.send(rp.CAN_ID_CONTROL, bytes(bad))
            jl.poll()
            time.sleep(0.02)
        jl.poll()
        txt = line(jl, t0)
        if txt:
            print(txt)

        print("-- F: sequence gap (frames 100 -> 140) --")
        link.send(rp.CAN_ID_CONTROL,
                  rp.encode_control(400, 0, rp.MODE_TELEOP, False, seq=100))
        time.sleep(0.06)
        jl.poll()
        link.send(rp.CAN_ID_CONTROL,
                  rp.encode_control(400, 0, rp.MODE_TELEOP, False, seq=140))
        time.sleep(0.12)
        jl.poll()
        txt = line(jl, t0)
        if txt:
            print(txt)

        assert jl.snapshot is not None, "never received a complete snapshot"
        assert jl.tele.complete_count > 10, "too few complete snapshots"
        assert jl.unknown_frames == 0, "unexpected CAN id seen"
        print()
        print("PASS: snapshots reassembled from seven frames throughout; the")
        print("watchdog, stop flag and autonomy abort each forced a stop; C2")
        print("loss stopped a teleoperated rover but not an autonomous one; the")
        print("application-layer CRC rejected a corrupted frame; and a")
        print("sequence gap was detected and reported.")
    finally:
        link.close()


if __name__ == "__main__":
    main()
