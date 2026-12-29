# Rover Onboard Computer ↔ Embedded Controller Protocol (v0.12)

**Scope:** Onboard computer (Jetson Orin Nano, candidate) ↔ embedded controller
(**Teensy 4.1**, NXP i.MX RT1062, C++ / Teensyduino), over **USB serial (UART)**.

> **Transport change.** The Jetson link moved from CAN to serial. The frame
> contents, CRC, sequence numbers, watchdog and modes are unchanged; only the
> way a frame is carried changed (§2). CAN is now used only between the Teensy
> and the motor controllers, which this document does not cover.

> **v0.4 — structured command and telemetry packets.** Added a sequence number
> and an application-layer CRC-8 in both directions, plus the autonomy-abort,
> return-request and status-indicator fields, voltage, operating-mode echo,
> per-link health and low-level controller health. `fault_status` widened to
> `uint16`. Telemetry became **four frames** carrying one shared sequence
> number.
>
> **v0.5 — C2 and the status indicator, reconciled.** v0.4 was written against
> a `main` that predated two merged changes (PRs #13 and #15), so it left the
> C2 link as a placeholder and used its own indicator policy. v0.5 folds both
> in and nothing is a placeholder any more:
>
> * `c2_lost` is a real CONTROL field again, at **flags bit 6**, so the Jetson
>   forwards its verdict on a link the controller cannot see.
> * `FAULT_C2_LINK_LOST` claims the `0x0080` bit v0.4 had reserved for it.
> * `TELEM_STATE.c2_link` is populated from that bit, and goes
>   `LINK_NOT_REPORTED` when the value is stale. That replaces v0.3.1's
>   receiver-side `C2_UNKNOWN` convention: the staleness rule now lives in the
>   **sender**, so a receiver that forgets it cannot be misled (§3.5).
> * The indicator follows the controller's own mode, per v0.3.1's rule table,
>   with `INDICATOR_FAULT` added for the cases where nothing is driving the
>   rover (§3.5). v0.4 forced `FAULT` on *any* fault bit, which would have
>   taken the light away from red mid-autonomy over an undervoltage warning.
>
> **v0.6 — autonomy to the drive stage, and proof it arrived.** Task 3 proved a
> command can reach the controller intact. Task 4 is about it reaching the
> *drive stage*, and about the Jetson being able to prove that it did. Two
> things were missing for that, and v0.6 adds exactly those two:
>
> * **A command source.** `flags` **bit 7**, previously reserved, is
>   `from_autonomy`: did the onboard autonomy stack produce this frame's
>   drive/steer, or the human operator? The controller refuses *motion* from a
>   producer that does not own the current mode — a mux, deliberately on the
>   MCU (§3.1.5). `FAULT_CMD_SOURCE` (`0x0400`) reports the refusal.
> * **An acknowledgement frame.** `TELEM_CMD_ECHO` (`0x204`) carries the drive
>   and steer actually handed to the drive stage, the sequence number they came
>   from, and a verdict byte saying whether they are being applied, overridden
>   by a stop, or refused for lacking authority (§3.6). Telemetry is therefore
>   **five frames** per cycle, not four.
>
> Two consequences worth knowing before reading on. The flags byte now has **no
> reserved bits**, so `DECODE_BAD_FLAGS` is kept in the enum but no longer
> produced and the next field goes in the mode byte (§3.1.2). And
> `controller_health` is no longer a constant `NOT_REPORTED`: the new drive
> stage reports its own state (§3.5).
>
> **v0.7 — the controller owns the mode.** Up to v0.6 the controller ran in
> whatever mode the last `CONTROL` frame named. From v0.7 the Teensy keeps
> its own mode, and a frame's `mode` byte is a **request** that the controller
> can refuse. No byte moves on the wire. What changes is what some values
> *mean*:
>
> * **Checked transitions** (§3.1.7). Anyone may command `SAFE`. Only the
>   operator (`from_autonomy = 0`) may grant `TELEOP` or `AUTONOMOUS`, so the
>   autonomy stack cannot put itself in charge. A refused request is reported
>   as the new `cmd_status` value `MODE_REFUSED = 4` (§3.6).
> * **`FAULT` latches.** A comm timeout, C2 loss in `TELEOP`, or a critical
>   hardware fault while the rover is in a motion mode puts it in `FAULT`. It
>   stays there, even after the cause clears, until `SAFE` is commanded. The
>   cause bits stay set in `fault_status` for as long as the latch holds
>   (§3.4).
> * **Hardware faults are inputs.** `RoverController::updateFaults()` runs once
>   per loop. Over-current, a soft e-stop and a drive-stage `FAULT` are
>   *critical* and fault a moving rover. Every other hardware fault is only
>   reported, as before.
> * **`TELEM_STATE.mode` reports the actual mode**, `FAULT` included, rather
>   than echoing the request (§3.5).
>
> What the Jetson has to do differently: grant a motion mode with an operator
> frame first, and send `SAFE` after any fault before asking to move again
> (§3.1.7). `PROTOCOL_VERSION` is 7.
>
> **v0.8 — how old the feedback is, and who is actually driving.** Task 5 puts
> the rover in a closed loop, and a closed loop needs one thing this protocol
> did not carry: a way to tell a feedback value that is *current* from one that
> merely *exists*. An encoder reading of 120 RPM is not evidence of anything if
> the channel stopped updating nine seconds ago, and until now nothing on the
> wire could say so.
>
> One new frame, `TELEM_FEEDBACK` (`0x205`, §3.7), carrying three things:
>
> * **An age per feedback channel.** `encoder_age_ms` and `steer_age_ms`, the
>   same shape as the `cmd_age_ms` Task 3 already had, with the same two
>   reserved values so "never reported" stays distinguishable from "stopped
>   reporting a long time ago".
> * **Stale and invalid flags**, for each channel, kept apart because they
>   fail differently: a stale channel is reporting a value that was true once,
>   an invalid one is reporting a value that never was.
> * **The active command source.** `from_autonomy` travels Jetson → controller
>   only, so the Jetson could state a source but never read back which one the
>   controller settled on. After a refused mode change or a watchdog trip those
>   are different answers.
>
> **Detected and reported, deliberately not acted on.** Task 5 says so in as
> many words — the safe-state response is Task 6 — so stale and invalid
> feedback set fault bits and flags and leave `effectiveStop()` untouched. A
> test pins that (`stale_feedback_does_not_stop_the_rover`).
>
> Telemetry is therefore **six frames** per cycle, not five. `FAULT_STALE_FEEDBACK`
> (`0x0800`) and `FAULT_STEERING_FAULT` (`0x1000`) join the fault word, and
> `FAULT_ENCODER_FAULT` (`0x0008`), defined since v0.3 and never once set by
> anything, finally has a producer. `PROTOCOL_VERSION` is 8.
>
> **v0.9 — the rover knows when it has been E-stopped.** Task 6 Group C. The
> fault bit `ESTOP_ACTIVE` has existed since v0.3 and nothing ever set it; v0.9
> gives it a producer, and with it a fifth mode, `ESTOP` (4).
>
> The physical E-stop the rules mandate (2.a.v) cuts battery power and owes
> nothing to this firmware — that has not changed and must not. What is new is
> that **where the hardware offers a sense signal, the controller reads it**,
> and two things follow:
>
> * **Everything stops, and the operator is told which kind of stop it is.**
>   `ESTOP` is its own mode rather than another way into `FAULT`, because "a
>   human hit the button" and "the link died" call for different responses from
>   whoever is standing next to the rover.
> * **Releasing the button does not resume motion.** The assertion latches, and
>   only an operator-sourced `SAFE` command clears it (§5.5). A rover that
>   springs back to life when the button pops out is the specific hazard Group C
>   names, and it is a real one wherever logic power outlives actuator power.
>
> `ESTOP` is **not commandable**: `MODE_MAX` still stops at `AUTONOMOUS`, so a
> frame asking for mode 4 is rejected like any undefined mode. Only hardware
> asserts it. The wire layout is untouched — `TELEM_STATE.mode` has always been
> a whole byte with 252 values spare — so v0.9 adds no frame and changes no
> field width. `PROTOCOL_VERSION` is 9.
>
> **v0.10 — one status the base station can read at a glance.** Task 6 Group E.
> Every problem the rover detects is sorted into Systems' three levels:
>
> * **SAFE** — nothing is wrong. This is a status, not the `SAFE` mode: a
>   healthy rover driving in `TELEOP` reports mode `TELEOP`, status `SAFE`.
> * **DEGRADED** — something is off but the rover still works. Clears by itself.
> * **FAULT** — the rover is stopped, or something it needs is gone. Stays until
>   the operator commands `SAFE`.
>
> The status rides in a new seventh frame, `TELEM_SAFETY` (`0x206`, §3.8),
> together with the STOP and E-stop state and how long ago the Jetson was last
> heard. That completes Task 6 E2's list. Telemetry is therefore **seven
> frames** per cycle. The status only reports: it never changes what the rover
> does. `PROTOCOL_VERSION` is 10.
>
> **v0.11 — Task 6 Group A: command path and authority.** Every `CONTROL`
> frame now goes through one command arbiter and gets one verdict (§5.8).
> Three changes the Jetson will notice:
>
> * **A frame from the wrong producer is rejected, not just refused.** It no
>   longer refreshes the command watchdog and no longer replaces the command
>   being acted on (Task 6 A2, A3). This reverses the v0.6 "refused, not
>   rejected" rule. A stream of nothing but wrong-source frames now times out;
>   `FAULT_CMD_SOURCE` stays raised for a second so the timeout still names
>   its cause.
> * **STOP latches.** It is honoured from either producer in any mode once the
>   frame is intact and well formed, and it holds until an accepted *neutral*
>   command (drive 0, steer 0) **from the operator** re-arms it. A later motion
>   command never releases it, and the autonomy stack cannot release it at all.
>   The controller boots with STOP latched, and `autonomy_abort` while
>   `AUTONOMOUS` is now a STOP.
> * **The operator hands `AUTONOMOUS` over without STOP.** A grant with
>   `stop = 1` would latch a STOP that autonomy is not allowed to release.
> * **Motion in `SAFE` is rejected** (`CMD_STATUS_MODE_CONFLICT = 5`).
>   Refused mode requests and `SAFE`-plus-motion raise the new
>   `FAULT_MODE_CONFLICT` (`0x2000`).
>
> `jetson_link`, `JETSON_LINK_LOST` and `jetson_age_ms` are now measured from the
> last readable frame instead of the last accepted one, so a Jetson that is
> talking but sending only rejected frames reads `LINK_OK` while its command
> times out. No frame layout changed.
> `PROTOCOL_VERSION` is 11.
>
> **v0.12 — rotation replaces steering.** The rover turns the way a tank
> does. Each side of the drivetrain runs at its own speed, and the rover turns
> because the two differ; drive them opposite and it spins in place. There is no
> steering actuator, and up to v0.11 this protocol described one anyway — a
> steering command, and a steering *position* fed back from a simulated
> actuator. That described a vehicle this rover is not.
>
> **No byte moves, no frame is added and no field changes width.** What changes
> is what one field in each direction is called, what it means, and where the
> feedback comes from:
>
> | v0.11 | v0.12 | What changed beyond the name |
> |---|---|---|
> | `steer_cmd` (`CONTROL` 2–3) | `rotate_cmd` | How fast to turn, not which way the wheels point |
> | `steer_fb` (`TELEM_DRIVE_L` 4–5) | `rotation_fb` | Measured from the wheel pair, not from a steering sensor (§3.2) |
> | `steer_applied` (`TELEM_CMD_ECHO` 2–3) | `rotate_applied` | — |
> | `steer_age_ms` (`TELEM_FEEDBACK` 2–3) | `rotation_age_ms` | — |
> | `STEER_STALE`, `STEER_INVALID` | `ROTATION_STALE`, `ROTATION_INVALID` | — |
> | `FAULT_STEERING_FAULT` (`0x1000`) | `FAULT_ROTATION_FAULT` | A rotation the wheel pair could not have produced |
>
> Three consequences worth knowing before reading on:
>
> * **The command is a turn rate, not an angle.** ±1000 is still full scale,
>   positive is still a right turn, and the range check is unchanged — but
>   `rotate_cmd = 1000` with `drive_cmd = 0` now means "spin clockwise as fast as
>   you can", which is a thing this rover can do and a steering angle never was.
> * **The feedback is measured rather than simulated.** `rotation_fb` is the
>   drive mix run backwards over the two measured wheel speeds (§3.2, §5.4), so
>   it is a real measurement on real hardware instead of a sensor the rover does
>   not have. The same inversion gives the forward speed.
> * **One fewer output channel.** The drive stage emits two pulse widths, one
>   per side. v0.11's third channel for a steering actuator is gone, and so is
>   the "do not wire both" hazard that came with it (§5.4).
>
> `PROTOCOL_VERSION` is 12.
>
> Full field tables with types, units, ranges, meanings and update rates are in
> section 3.

---

## 1. Design goals

- **No hardware dependency for development.** The protocol, the safety logic
  and the full exchange run and are tested on a laptop with no board, no serial
  port and no drivers (section 7).
- **Fail-safe on silence**, and fail *closed* on anything unrecognized.
- **End-to-end protected**, not merely wire-protected (section 4).
- **One implementation of the safety rule**, with the codec pinned across the
  two languages that must both speak it (section 8).
## 2. Link basics

| Parameter | Value |
|---|---|
| Physical layer | USB serial (the Teensy 4.1's native USB port, `Serial`) |
| Baud rate | 115200 (`SERIAL_BAUD_HZ`). Native USB ignores it; a hardware UART must match |
| Framing | SLIP (RFC 1055) around `id_low, id_high, <8 frame bytes>` (§2.3) |
| Frame format | 11-bit message identifiers, **every frame 8 bytes** |
| CONTROL rate | 20 Hz (1 frame per cycle) |
| TELEMETRY rate | 20 Hz (7 frames per cycle = 140 frames/s) |
| Byte order | Little-endian, written byte-by-byte (not struct-punned) |

A framed message is at most 22 bytes on the wire, so eight per cycle (one
`CONTROL`, seven telemetry) is about 3,520 bytes/s, far below what the link
carries.

### 2.1 Identifiers

The ids date from when this link ran over CAN, where the lowest id won the
bus. On a point-to-point serial link they only name the message, and they
still seed the CRC (§4.1).

| ID | Message | Direction | DLC | Rate |
|---|---|---|---|---|
| `0x000`–`0x0FF` | *reserved* — headroom for a dedicated e-stop frame | — | — | — |
| **`0x100`** | `CONTROL` | Jetson → controller | 8 | 20 Hz |
| **`0x200`** | `TELEM_DRIVE_L` | controller → Jetson | 8 | 20 Hz |
| **`0x201`** | `TELEM_DRIVE_R` | controller → Jetson | 8 | 20 Hz |
| **`0x202`** | `TELEM_POWER` | controller → Jetson | 8 | 20 Hz |
| **`0x203`** | `TELEM_STATE` | controller → Jetson | 8 | 20 Hz |
| **`0x204`** | `TELEM_CMD_ECHO` | controller → Jetson | 8 | 20 Hz |
| **`0x205`** | `TELEM_FEEDBACK` | controller → Jetson | 8 | 20 Hz |
| **`0x206`** | `TELEM_SAFETY` *(v0.10)* | controller → Jetson | 8 | 20 Hz |

### 2.2 Frame envelope

Every frame, both directions, has the same shape:

```
 byte:  0    1    2    3    4    5      6      7
      +----+----+----+----+----+----+-------+-------+
      |     6-byte message payload     |  SEQ  | CRC8  |
      +----+----+----+----+----+----+-------+-------+
```

| Field | Type | Units | Range | Meaning |
|---|---|---|---|---|
| `seq` | uint8 | frames | 0–255, **wraps** | Increments once per transmitted cycle. Receiver uses the delta: 1 healthy, 0 duplicate, >1 frames lost. |
| `crc8` | uint8 | — | 0–255 | CRC-8/SAE-J1850 over the message id then bytes 0–6. See section 4. |

**Why seven 8-byte telemetry frames.** The 8-byte size is inherited from
Classic CAN. Serial has no such limit, and collapsing the seven frames into one
packet is planned as the next protocol revision.

**Snapshot tearing.** All seven telemetry frames of one cycle carry the **same
`seq`**. The Jetson therefore knows whether the seven frames it holds came from
one cycle or straddle two, and can discard or flag a torn snapshot instead of
silently mixing a fresh encoder reading with a stale fault word.
`host/jetson_test.py` counts torn snapshots; a clean link produces zero.

**There is no version field on the wire** (§6), so a controller running an
older revision simply sends fewer frames and the Jetson's snapshot never
completes. That is silent, so `TelemetryAssembler.missing_ids()` names the ids
nothing has ever arrived on and `jetson_test.py` prints them — which ids showed
up *is* the version diagnostic.

**Except between v0.6 and v0.7**, which send the same ids. v0.7 changed meaning
and kept the layout, so this diagnostic cannot tell them apart. The sign of a
v0.6 Jetson talking to a v0.7 controller is `cmd_status = 4` (`MODE_REFUSED`)
when it first asks for `AUTONOMOUS`, or a rover that stays in `FAULT` after a
timeout. §3.1.2 has the full skew table.

### 2.3 Serial framing

```
 0xC0 | id_low | id_high | 8 frame bytes | 0xC0
```

Inside the delimiters, `0xC0` is sent as `0xDB 0xDC` and `0xDB` as `0xDB 0xDD`.
A leading `0xC0` flushes whatever came before, so noise, a half-written frame
or a board reset costs one frame and the reader resynchronises on its own.
There is no second checksum: the CRC-8 inside the frame already covers it.
The firmware drops telemetry rather than block when the host is not reading.

`firmware/src/rover_serial.*` and `host/serial_link.py` implement this, and the
wire format is pinned in both languages to the same literal bytes
(`tests/cpp/test_serial.cpp`, `tests/host/test_serial_framing.py`).

## 3. Message definitions

### 3.0 Requirement coverage

Every field the Task 3 and Task 4 briefs enumerate, and where it lives.
Nothing in either direction is "to be added later".

**Jetson → MCU command packet** — one structured message, `CONTROL` (§3.1):

| Required field | Where | Type |
|---|---|---|
| sequence number | `CONTROL` byte 6 | uint8 |
| operating mode | `CONTROL` byte 4 | uint8 enum |
| desired drive command | `CONTROL` bytes 0–1 | int16 |
| desired rotation command | `CONTROL` bytes 2–3 | int16 |
| stop command | `flags` bit 0 | bool |
| autonomy-abort flag | `flags` bit 1 | bool |
| return-request flag | `flags` bit 2 | bool |
| status-indicator request | `flags` bits 3–5 | uint8 enum |
| command source (Task 4) | `flags` bit 7 | bool |
| checksum / CRC | `CONTROL` byte 7 | uint8 CRC-8 |

**MCU → Jetson telemetry packet** — one logical packet, sent as seven frames of
a shared cycle (§2.2, §3.2–3.8):

| Required field | Where | Type |
|---|---|---|
| sequence number | byte 6 of all seven frames | uint8 |
| encoder values | `TELEM_DRIVE_L` / `_R` bytes 0–3 | int32 ×2 |
| rotation feedback | `TELEM_DRIVE_L` bytes 4–5 | int16 |
| current status | `TELEM_POWER` bytes 0–1 | int16 |
| voltage status | `TELEM_POWER` bytes 2–3 | int16 |
| current operating mode | `TELEM_STATE` byte 0 | uint8 enum |
| fault flags | `TELEM_POWER` bytes 4–5 | uint16 bitfield |
| command age | `TELEM_DRIVE_R` bytes 4–5 | uint16 |
| Jetson-link health | `TELEM_STATE` byte 1 | uint8 enum |
| C2-link state (as forwarded) | `TELEM_STATE` byte 2 | uint8 enum |
| low-level controller health | `TELEM_STATE` byte 3 | uint8 enum |
| status-indicator state | `TELEM_STATE` byte 4 | uint8 enum |
| accepted drive command (Task 4) | `TELEM_CMD_ECHO` bytes 0–1 | int16 |
| accepted rotation command (Task 4) | `TELEM_CMD_ECHO` bytes 2–3 | int16 |
| acknowledged sequence number (Task 4) | `TELEM_CMD_ECHO` byte 4 | uint8 |
| command verdict (Task 4) | `TELEM_CMD_ECHO` byte 5, bits 0–2 | uint8 enum |
| active command source (Task 5) | `TELEM_FEEDBACK` byte 4 | uint8 enum |
| encoder feedback age (Task 5) | `TELEM_FEEDBACK` bytes 0–1 | uint16 |
| rotation feedback age (Task 5) | `TELEM_FEEDBACK` bytes 2–3 | uint16 |
| stale / invalid feedback (Task 5) | `TELEM_FEEDBACK` byte 5 | uint8 bitfield |
| overall safety status (Task 6 E) | `TELEM_SAFETY` byte 0 | uint8 enum |
| STOP and E-stop state (Task 6 E) | `TELEM_SAFETY` byte 1 | uint8 bitfield |
| Jetson heartbeat age (Task 6 E) | `TELEM_SAFETY` bytes 2–3 | uint16 |
| checksum / CRC | byte 7 of all seven frames | uint8 CRC-8 |

Task 4's feedback loop asks for six fields by name. Five were already here —
current mode, controller health, command age and fault state, plus the
sequence number that ties a cycle together. The two that were not are the
**accepted drive and rotation commands**, and their absence was the real gap:
encoders and rotation feedback say what the rover *did*, which an autonomy
stack cannot use to tell "my command got through" from "the rover happens to
be moving". `TELEM_CMD_ECHO` answers the second question.

Task 5's expanded feedback loop then asks for thirteen fields. Nine were
already here. The four that were not are the **active command source** and the
**two feedback ages** plus the **stale-data state**, and their absence had the
same shape as Task 4's: the Jetson could see every feedback value and still
could not tell which of them to believe, or which half of its own stack the
rover was taking orders from. `TELEM_FEEDBACK` (§3.7) answers both.

**Every field in both directions updates at 20 Hz**, the rate of its frame. The
rate is per frame, not per field: there is no slow-changing field sent less
often, because at 8 bytes a frame the bus is ~3% utilised (§2) and a second rate
would only add a staleness question nobody needs to ask.

### 3.1 `CONTROL` — `0x100`, DLC 8, 20 Hz, Jetson → controller

| Byte | Field | Type | Units | Valid range | Meaning |
|---|---|---|---|---|---|
| 0–1 | `drive_cmd` | int16 | 0.1 % of full drive effort | −1000 … +1000 | Desired drive. Positive is forward. A value outside the range **rejects the whole frame** — see 3.1.4. |
| 2–3 | `rotate_cmd` | int16 | 0.1 % of full turn rate | −1000 … +1000 | How fast to turn, and which way. Positive is right: the left side of the drivetrain runs faster than the right. With `drive_cmd = 0` the sides run opposite and the rover turns in place (§5.4). Range-checked exactly like `drive_cmd`. |
| 4 | `mode` | uint8 | enum | **0, 1, 2 only** | **Requested** mode: `0=SAFE, 1=TELEOP, 2=AUTONOMOUS`. Since v0.7 the controller may refuse it (§3.1.7). Any other value, including `3=FAULT`, **rejects the frame** — see 3.1.1. |
| 5 | `flags` | uint8 | bitfield | see below | Six fields packed, no spare bits; see 3.1.2. |
| 6 | `seq` | uint8 | frames | 0–255 wraps | See 2.2. |
| 7 | `crc8` | uint8 | — | 0–255 | See 4. |

#### 3.1.1 `mode` validation

`mode` is a uint8 carrying 256 possible values where five are defined and
three may be commanded. Two separate questions follow, and conflating them was
a real bug:

| Question | Answer |
|---|---|
| May the Jetson *send* this value? (`isCommandableMode`) | `0`, `1`, `2`. **`SAFE` is valid** — a legitimate command meaning "do not move". `3=FAULT` is not: only the controller enters it. Nor is `4=ESTOP` (v0.9): only hardware asserts it (§5.5). |
| May the rover *move*? (`modePermitsMotion`) | `TELEOP` or `AUTONOMOUS` only — a **whitelist**. |

**Requested mode vs. active mode.** `SAFE` means stopped *on purpose*.
`FAULT` means stopped because something the motion mode needs has failed. Since
v0.7 the controller keeps its own mode, which a frame can only *ask* to change
(§3.1.7). `RoverController::activeMode()` reports the mode the controller is
actually running:

| Situation | Active mode |
|---|---|
| The E-stop sense line is asserted, or its assertion is still latched (v0.9) | `ESTOP`, **latched** |
| Boot, before any operator grant | `SAFE` |
| In `TELEOP` or `AUTONOMOUS`, and no valid `CONTROL` for 300 ms (`COMM_TIMEOUT`) | `FAULT`, **latched** |
| In `TELEOP`, and a frame reports `c2_lost = 1` | `FAULT`, **latched** |
| In `TELEOP` or `AUTONOMOUS`, and a critical hardware fault is present (§3.4) | `FAULT`, **latched** |
| Latched in `FAULT`, until a `SAFE` request is accepted | `FAULT` |
| Anything else | the controller's own mode: the last request it **accepted** |

**`FAULT` is latched.** Restoring the link does not resume motion. The rover
stays in `FAULT` until `SAFE` is commanded, and only then may the operator grant
a motion mode again (§3.1.7). Before v0.7 `FAULT` cleared itself the moment its
cause went away, so the rover could start moving again with nobody having
looked at why it stopped.

**A silent Jetson in `SAFE` is not a fault.** The rover is not moving and was
not going to, so a comm timeout there is reported (`COMM_TIMEOUT`,
`jetson_link = LOST`) but leaves the mode `SAFE`. Boot is the same case: the
rover boots `SAFE` with the indicator `OFF`, where v0.6 showed `FAULT` until the
first frame arrived.

`effectiveStop()`, `indicatorState()` and `TELEM_STATE.mode` are all derived
from `activeMode()`, so the stop decision, the reported mode and the rear light
cannot disagree.

A non-commandable mode **rejects the whole frame**, exactly like a bad CRC: the
sender disagrees with us about the protocol. Deliberately **not**
forward-compatible — a newer peer sending a mode this firmware does not
implement must stop this rover. Adding a fourth mode means updating every
controller on the bus *before* a host may send it.

#### 3.1.2 `flags` byte (byte 5)

| Bits | Field | Type | Range | Meaning |
|---|---|---|---|---|
| 0 | `stop` | bool | 0/1 | Stop now, regardless of `mode` or producer. Takes effect on the cycle it arrives — no coast frame. **Latches since v0.11**: it holds until an accepted neutral frame (`drive_cmd = rotate_cmd = 0`, `stop = 0`) **from the operator** re-arms it, so the next motion command cannot undo it and the autonomy stack cannot release it (§5.8). Separate from `mode`, so it is asserted **and released** without a mode round trip. |
| 1 | `autonomy_abort` | bool | 0/1 | Abandon the current autonomous task. **Forces a stop while `mode == AUTONOMOUS`**, and since v0.11 latches exactly like `stop` (§5.8); in `TELEOP` the operator is already driving, so it has no autonomous task to abort and does not stop. ⚠️ *This behaviour is a judgement call, not spelled out by the requirement — flagged for review.* |
| 2 | `return_request` | bool | 0/1 | Begin the return-to-base behaviour. Carried, and since v0.6 **acknowledged** in `TELEM_CMD_ECHO` bit 6 while `mode == AUTONOMOUS`; the controller still takes no low-level action on it — see §3.1.6. |
| 3–5 | `indicator_request` | uint8 | **0–4** | Requested status-indicator state. `0=OFF, 1=TELEOP, 2=AUTONOMOUS, 3=ARRIVED, 4=FAULT`. 5–7 are reachable on the wire and **reject the frame**. The controller honours this only where it agrees with its own mode — see §3.5. |
| 6 | `c2_lost` | bool | 0/1 | `1` = the Jetson has lost the base-station (C2) link. The Jetson's report on a link the controller cannot see — see below. |
| 7 | `from_autonomy` | bool | 0/1 | **v0.6.** `1` = the onboard autonomy stack produced this frame's `drive_cmd`/`rotate_cmd`; `0` = the human operator did. Gates **motion and the arrival claim only** — see §3.1.5. Reserved before v0.6. |

**The flags byte is now full.** The next field to be added goes in the `mode`
byte, whose top five bits are unused (`MODE_MAX` is 2, and `MODE_FAULT` is 3) and which already
rejects anything that may not be commanded through `isCommandableMode()`. That is why
`DECODE_BAD_FLAGS` is **kept in the `DecodeResult` enum but no longer
produced**: a receiver still meets it from a v0.5 sender, and the next revision
to reserve a bit revives it. Renumbering a wire enum to close a gap is how two
ends come to disagree about what `5` means.

**Version skew in both directions fails safe**, which is worth stating because
there is no version field on the wire (§6):

| Pairing | What happens |
|---|---|
| v0.6 Jetson → v0.5 controller | A teleop frame (bit 7 clear) is accepted normally. An **autonomy** frame (bit 7 set) hits v0.5's reserved-bit check, is rejected as `DECODE_BAD_FLAGS`, does not refresh the watchdog, and the rover stops. |
| v0.5 Jetson → v0.6 controller | Every frame reads as teleop-sourced. `TELEOP` works; `AUTONOMOUS` refuses motion and raises `FAULT_CMD_SOURCE`, and the rover sits still. |
| v0.6 Jetson → v0.7 controller | The frames decode, but a v0.6 autonomy stack asks for `AUTONOMOUS` itself (`from_autonomy = 1`). That request is refused, so the rover stays in `SAFE` and reports `cmd_status = 4`, which a v0.6 Jetson decodes as an unknown status. After any timeout the rover latches `FAULT`, and a v0.6 Jetson never sends the `SAFE` that clears it. The rover sits still. `TELEOP` granted from the operator path still works until the first fault. |
| v0.7 Jetson → v0.6 controller | A v0.6 controller runs whatever mode each frame names. The v0.7 grant frame carries `stop = 1`, and the frames after it are ones a v0.6 controller already accepts, so the rover behaves as under v0.6. It loses the v0.7 protections without moving on anything it misunderstood. |

Neither direction moves a rover on a misunderstood command, which is the only
property that matters here.

#### 3.1.3 `c2_lost` — the one field the controller cannot determine itself

The controller detects a silent Jetson on its own (the command watchdog), but
it has **no radio** and therefore no view of the base station ↔ Jetson link. So
the Jetson watches that link (`C2Monitor` in `host/c2_link.py`: no base-station
heartbeat within `C2_timeout_s`, default 1.0 s) and forwards the verdict in
every `CONTROL` frame.

**The two link failures are deliberately not equivalent.** C2 loss with a
healthy Jetson is *expected* on the autonomy course. **Rule 1.e.xvi puts it
there on purpose:** the second route-finding target is *"intentionally placed
behind the hill out of radio communications line of sight with the C2
station."* Line of sight to the
base station drops while onboard autonomy keeps running.

| Mode | `c2_lost = 1` → | Why |
|---|---|---|
| `TELEOP` | **stop, and latch `FAULT`** (v0.7) | The operator's commands can no longer arrive, so nobody is driving |
| `AUTONOMOUS` | **keep driving** | The Jetson is driving, and is provably alive or the command watchdog would already have stopped the rover |
| `SAFE` | stopped anyway | — |

Since v0.7 C2 loss also blocks a **request** for `TELEOP`: a frame asking for
`TELEOP` with `c2_lost = 1` is refused (`MODE_REFUSED`), because granting it
would only fault the rover on the same frame. And because `FAULT` now latches,
a `TELEOP` rover that loses C2 stays stopped after the link comes back, until
`SAFE` is commanded (§3.1.7).

`FAULT_C2_LINK_LOST` is raised in **every** mode: during an autonomous run it
is the only sign that the rover is out of contact, which an operator needs
whether or not it changes the driving. The per-mode *stop* policy is an initial
choice and may be revised; the reporting is not negotiable.

Two implementation details that exist to stop this field lying:

- **`encode_control()` has no default for `c2_lost`.** A caller that forgot it
  would silently report the link as healthy, which is the one direction of
  error that lets a rover keep driving in `TELEOP` with nobody able to reach
  it. A missing argument is a loud failure instead.
- **The controller boots with `c2_lost = 1`** and holds it until a valid frame
  says otherwise, matching every other boot default (assume the worst). It is
  only ever *visible* through `c2LinkState()`, which reports
  `LINK_NOT_REPORTED` until a real frame arrives, so the boot default cannot
  masquerade as forwarded state.

#### 3.1.4 `drive_cmd` / `rotate_cmd` range validation

Both fields are int16 on the wire, so they can carry −32768…+32767 while only
−1000…+1000 means anything. A value outside that range is **not** "more than
full throttle" — it is a sender that disagrees with us about the scale or the
layout, the same class of fault as an undefined `mode` or a set reserved bit.

So the decoder **rejects the whole frame** (`DECODE_BAD_RANGE`) rather than
clamping it. Clamping is the dangerous option: it would quietly turn a
misunderstood command into full throttle. Rejecting is safe, because a rejected
frame does not refresh the command watchdog — the rover stops, and
`PROTOCOL_ERROR` says why (§4.2).

This does **not** replace clamping in the motor layer. That is a different job:
the motor layer protects the hardware from a command we understood, while this
protects the rover from a command we did not.

±1000 is full scale and **legal** — off by one here is the whole bug, so the
boundary is pinned on both sides by the `RANGE` table in
`tools/golden_vectors.cpp`.

#### 3.1.5 `from_autonomy` — keeping manual and autonomous commands apart

Both producers live inside the Jetson and both emit on `0x100`, so without a
tag the controller cannot tell an autonomy-generated command from a
teleoperated one. That is the mix-up Task 4 asks to be ruled out: a stale
autonomy command executing after the operator has taken over, or the reverse.

**The rule.** A producer may command *motion* only in the mode it owns:

| `mode` | Owner | A frame from the other producer |
|---|---|---|
| `AUTONOMOUS` | the autonomy stack (`from_autonomy = 1`) | **rejected** (`WRONG_SOURCE`, v0.11) |
| `TELEOP` | the human operator (`from_autonomy = 0`) | **rejected** (`WRONG_SOURCE`, v0.11) |
| `SAFE` | nobody — nothing may move, so there is nothing to own | no mismatch possible |

**Rejected, since v0.11.** Until v0.10 a mismatched frame was *refused*: it
decoded, refreshed the command watchdog and replaced the command, and only its
motion was dropped. Task 6 (A2, A3) reverses that. A readable frame is not
therefore a valid command, and a frame from the wrong producer is not a
heartbeat. It is rejected at gate 3 (§5.8): it does not refresh the watchdog
and does not replace the command being acted on, so the rightful producer
keeps driving without the outputs flapping between the two.

The cost v0.6 was guarding against — a mux bug turning into a comm timeout
that points the operator at the wrong fault — is now handled by reporting,
not by keeping the rover alive on bad frames. `FAULT_CMD_SOURCE` stays raised
for `REJECT_REPORT_HOLD_MS` after the last rejection, so it is still there
beside `COMM_TIMEOUT`, and `jetson_link` stays `OK` because the Jetson is still
talking. `CMD_STATUS_WRONG_SOURCE` names the verdict on the last frame.

Since v0.7 two cases are **not** reported as a mismatch, because neither asks
for motion from the wrong producer:

- **A frame with `stop = 1`.** STOP is honoured from either producer (§5.8).
  Until v0.11 this was also how the operator's grant frame worked; since v0.11
  the grant is a neutral hand-over without STOP instead (§3.1.7).
- **A frame whose mode request was refused.** Its verdict is `MODE_REFUSED`,
  which already names the problem, and since v0.11 it raises
  `FAULT_MODE_CONFLICT` instead.

**Safety flags are never gated by it.** `stop`, `autonomy_abort`,
`return_request` and `c2_lost` are honoured from either producer (`stop` and
`autonomy_abort` by skipping gate 3, §5.8; `return_request` and `c2_lost`
because they are read from every readable frame, accepted or not), because
anyone who can see the rover is in trouble must be able to stop it, and because
under rule 1.e.xi signalling a stop or a return is the *operator's* action
during an autonomous run. Only the two fields that assert what the rover is
*doing* — the motion command, and the arrival claim worth 25 points under
1.e.xvii — need the source to own the mode.

**The mux is on the MCU, and that is the point.** The Jetson could refuse to
emit an autonomy command while teleoperated, and it should. But then one
Jetson-side bug, one stale queue, or one mode change racing a command in
flight is enough to drive an autonomous rover from the teleop path. The
controller is the only place that sees the mode and the command *in the same
frame*, so it is the only place the two can be checked against each other.

**What this does not catch**, stated plainly. Up to v0.6 the check was between
two fields of one frame, so a stale *mode* sent alongside a stale command was
self-consistent and passed. v0.7 closes half of that. The mode is now the
controller's, and only the operator may move it into a motion mode (§3.1.7),
so a stale autonomy frame that still says `AUTONOMOUS` after the operator has
taken `TELEOP` is refused as `MODE_REFUSED` rather than obeyed. What is left is
a stale **operator** frame, which carries the authority to change the mode.
That case is still caught only one layer up, by `TELEM_STATE.mode` disagreeing
with what the operator set. The gate narrows the window; it does not close it,
and nothing inside one trusted sender can.

**Why a bit and not a second CAN id.** A dedicated id per producer would bind
the source to the frame through the CRC seed, which is strictly stronger. It
would also put `mode`, `stop`, `c2_lost` and `indicator_request` in two frames
at once and need a precedence table for every one of them — two sources of
truth for every field, where today there is one. The producers are both inside
one trusted node, so the weaker binding costs nothing real and the simpler
state machine is worth a great deal.

#### 3.1.6 `return_request` — acknowledged, deliberately not acted on

`return_request` is in Task 4's command list, so the Jetson must be able to
send it and see that it arrived. It is also one of the two items §9 leaves as a
**team decision**, because changing what it *does* changes `effectiveStop()`
and therefore safety behaviour.

v0.6 does the part that is unambiguous and nothing more: while `mode ==
AUTONOMOUS` and the frame is not stale, the controller reports the request in
`TELEM_CMD_ECHO` bit 6. `effectiveStop()` is untouched, the indicator stays red
(a returning rover is still under autonomous operation), and the drive stage
sees no difference.

That split is not a dodge. Driving back to a previously visited location is
**route planning**, which Task 4 explicitly places on the autonomy side — so
the behaviour belongs in the autonomy stack, which executes the return by
sending ordinary drive and rotation commands. What only the controller can do is
confirm the request arrived, and that is what it now does. The open question in
§9 — whether `return_request` should move the rover and whether
`autonomy_abort` should stop it — is unchanged and still Calb's call.

#### 3.1.7 Mode transitions — the controller owns the mode (v0.7)

The Teensy keeps the rover's mode itself. Every accepted `CONTROL` frame is a
**request** to change it, and `RoverController::requestMode()` decides whether
to grant it. A request for the mode the rover is already in is a no-op.

**The transition table** (`transitionAllowed()` in `rover_protocol.cpp`,
mirrored as `transition_allowed()` in `host/rover_protocol.py`):

| From ↓ / to → | `SAFE` | `TELEOP` | `AUTONOMOUS` |
|---|---|---|---|
| `SAFE` | anyone | **operator** | **operator** |
| `TELEOP` | anyone | — (no-op) | **operator** |
| `AUTONOMOUS` | anyone | **operator** | — (no-op) |
| `FAULT` | anyone, **once the fault is gone** | refused | refused |

"Operator" means `from_autonomy = 0`; "anyone" means either producer. A request
for an undefined mode never reaches this table, because the decoder has already
rejected the frame (§3.1.1), and the function fails closed on any value outside
it anyway.

The table encodes three rules:

1. **Anyone may stand the rover down.** `SAFE` is always reachable, from either
   producer, for the same reason `stop` is honoured from either (§3.1.5).
2. **Only the operator puts a producer in charge.** The autonomy stack cannot
   grant itself `AUTONOMOUS`, and cannot hand the rover to `TELEOP` either.
   Before v0.7 the autonomy stack could take the rover just by naming the mode
   in its own frame.
3. **`SAFE` is the only way out of `FAULT`.** `FAULT` → `TELEOP` or
   `AUTONOMOUS` directly is refused, so the operator always acknowledges a
   fault before the rover moves again.

Three further conditions refuse a request that the table would allow:

| Condition | Refused request | Why |
|---|---|---|
| A critical hardware fault is still present (over-current, soft e-stop, or the drive stage reporting `FAULT`) | `FAULT` → `SAFE` | Clearing the latch is a statement that the problem has been dealt with, and it has not been while it is still present |
| `c2_lost = 1` | → `TELEOP` | It would fault on the same frame (§3.1.3) |
| — | → `FAULT` | Not commandable; the frame is rejected before it gets here (§3.1.1) |

An accepted `SAFE` request also **clears the latched fault causes** from
`fault_status` (§3.4).

**What a refusal looks like.** The frame is *readable*, but since v0.11 it is
**rejected** (§5.8): it does not refresh the watchdog and does not replace the
command being acted on. Its mode request is ignored and its motion is not
applied. `TELEM_CMD_ECHO.cmd_status` reads `MODE_REFUSED`,
`FAULT_MODE_CONFLICT` is raised, and `TELEM_STATE.mode` shows the mode the
rover actually stayed in. The verdict stops being reported once no readable
frame has arrived for a watchdog period; it then falls back to `STOPPED`
(§3.6).

**`TELEOP` ↔ `AUTONOMOUS` is direct, operator only.** The Systems spec is not
clear on whether switching between the two motion modes must pass through
`SAFE`. v0.7 allows the direct switch, but only from the operator. That is a
single cell in the table, and it is listed in §9 until Systems confirms it.

**What the Jetson has to do differently:**

- **Grant a motion mode first.** The operator path sends the mode it wants with
  nothing to move:

  ```
  mode=AUTONOMOUS, from_autonomy=0, stop=0, drive_cmd=0, rotate_cmd=0
  ```

  The arbiter accepts this as a hand-over, not as the operator trying to drive
  in autonomy's mode (§5.8). **Since v0.11 it must not carry `stop = 1`:** only
  the operator can release a STOP, so a STOP in the grant would leave the
  autonomy stack unable to drive. Send the grant until `TELEM_STATE.mode` shows
  the new mode, then stop: once the rover is `AUTONOMOUS`, further operator
  frames are wrong-source frames and raise `FAULT_CMD_SOURCE`. The autonomy
  stack then sends ordinary `mode=AUTONOMOUS, from_autonomy=1` frames. `TELEOP`
  needs no separate grant: the operator both grants it and drives it, so the
  operator's first `TELEOP` frame may already carry motion.
- **Only the operator releases a STOP** (v0.11, Systems). A motion command never
  releases it, and nothing from the autonomy stack does. The operator sends one
  neutral frame. In `AUTONOMOUS` that means taking `TELEOP` (or `SAFE`) at
  neutral, then handing `AUTONOMOUS` back. The controller also boots with STOP
  latched; the first neutral `SAFE` frame from the operator releases it.
- **Send `SAFE` after any fault before driving again.** Once `TELEM_STATE.mode`
  reads `FAULT`, requests for `TELEOP` or `AUTONOMOUS` come back as
  `MODE_REFUSED` until a `SAFE` request has been accepted. Read `fault_status`
  first: it still holds the cause.
- **Read the verdict, not just the echo.** `MODE_REFUSED` means "I am not in
  the mode you asked for, and I am not going to be". A Jetson that keeps sending
  a refused request without reacting will sit still forever.

`host/autonomy_sim.py` and `host/demo.py` both do these three things, and are
the reference for how a v0.7 Jetson drives the rover (§7).

### 3.2 `TELEM_DRIVE_L` — `0x200`, DLC 8, 20 Hz

| Byte | Field | Type | Units | Valid range | Meaning |
|---|---|---|---|---|---|
| 0–3 | `enc_left` | int32 | encoder ticks | full int32, **wraps** | Left-side cumulative count. **Relative only** — difference consecutive readings and handle rollover. |
| 4–5 | `rotation_fb` | int16 | 0.1 % of full turn rate | −1000 … +1000 | Measured rotation, same scale and sign as `rotate_cmd`. |

**`rotation_fb` is not a sensor reading, and there is nothing to read.** A rover
that turns by rotation has no steering sensor. The value is the drive mix
(§5.4) inverted over the two **measured** wheel speeds, `(left − right) / 2`,
which on this drivetrain is what the rover's rotation *is*.
`firmware/src/rover_rotation.*` does that one sum and timestamps it, so
`TELEM_FEEDBACK` can age it and flag it like any other channel (§3.7). The
other half of the same inversion, `(left + right) / 2`, is the forward speed the
controller keeps as its measured drive. Both follow the wheels, so the lag in
them is the drivetrain's own and not a model's.

### 3.3 `TELEM_DRIVE_R` — `0x201`, DLC 8, 20 Hz

| Byte | Field | Type | Units | Valid range | Meaning |
|---|---|---|---|---|---|
| 0–3 | `enc_right` | int32 | encoder ticks | full int32, **wraps** | Right-side cumulative count. |
| 4–5 | `cmd_age_ms` | uint16 | milliseconds | 0 … 65533, plus 2 sentinels | Time since the last **valid** CONTROL frame. See below. |

| `cmd_age_ms` value | Meaning |
|---|---|
| 0 … 65533 | A real measurement |
| `0xFFFE` (`CMD_AGE_MAX`) | Saturation ceiling — "at least 65.534 s" |
| `0xFFFF` (`CMD_AGE_UNKNOWN`) | **No valid CONTROL frame has ever arrived** |

Two distinct values because "you have never spoken to me" is a wiring or
bus-config problem while "you stopped speaking 65 s ago" is something that died
mid-mission. Different diagnoses.

### 3.4 `TELEM_POWER` — `0x202`, DLC 8, 20 Hz

| Byte | Field | Type | Units | Valid range | Meaning |
|---|---|---|---|---|---|
| 0–1 | `current_ca` | **int16** | centiamps (1 cA = 10 mA) | −327.68 … +327.67 A | Motor current. **Signed**: a braking motor genuinely produces negative current, and unsigned would wrap it to a huge positive value — the worst kind of bad telemetry, because it looks plausible. |
| 2–3 | `voltage_cv` | **int16** | centivolts (1 cV = 10 mV) | −327.68 … +327.67 V | Pack voltage. Signed for symmetry and to make a mis-wired sense line obvious rather than enormous. |
| 4–5 | `fault_status` | **uint16** | bitfield | see below | Active faults. |

**`fault_status`** — widened from `uint8` in v0.4, which had exactly one bit
left. Bits `0x0001`–`0x0040` keep their v0.3 values.

| Bit | Name | Meaning |
|---|---|---|
| `0x0001` | `COMM_TIMEOUT` | No valid CONTROL frame within the watchdog. In `TELEOP` or `AUTONOMOUS` it also latches `FAULT`, and the bit then stays set until `SAFE` (v0.7) |
| `0x0002` | `OVER_CURRENT` | Current exceeded a threshold. **Critical** since v0.7: faults a moving rover, and blocks leaving `FAULT` while present |
| `0x0004` | `ESTOP_ACTIVE` | The E-stop sense line is asserted, or its assertion is still latched. **Produced since v0.9** — defined in v0.3 and set by nothing until then (§5.5). Deliberately *not* the rules-mandated E-stop itself — see below |
| `0x0008` | `ENCODER_FAULT` | Encoder reading invalid or stalled. **Produced since v0.8** — defined in v0.3 and set by nothing until then (§3.7) |
| `0x0010` | `UNDERVOLTAGE` | Supply voltage below threshold |
| `0x0020` | `FIRMWARE_FAULT` | This boot followed a watchdog reset (5.2) |
| `0x0040` | `PROTOCOL_ERROR` | A frame on our id was uninterpretable: wrong DLC, undefined mode, bad flags, bad indicator, or `drive_cmd`/`rotate_cmd` out of range |
| `0x0080` | `C2_LINK_LOST` | The last `CONTROL` frame reported the base-station link lost (`c2_lost = 1`). Raised in every mode; stops the rover only in `TELEOP` (§3.1.3). Cleared once the value goes stale (§3.5) **unless** it is the latched cause of a `FAULT`, see below |
| `0x0100` | `SEQ_GAP` | CONTROL frames were lost, duplicated or reordered |
| `0x0200` | `CRC_ERROR` | Application-layer CRC mismatch on our id |
| `0x0400` | `CMD_SOURCE` | A command arrived from the producer that does not own the current mode: an autonomy frame in `TELEOP`, or an operator frame in `AUTONOMOUS`. Since v0.11 the frame is **rejected** (§3.1.5, §5.8). Held for `REJECT_REPORT_HOLD_MS` after the last such frame, so an intermittent sender is visible at 20 Hz and the bit outlives the `COMM_TIMEOUT` it can cause. Cleared by an accepted `SAFE` request |
| `0x0800` | `STALE_FEEDBACK` | **v0.8.** A feedback channel has not been refreshed within `FEEDBACK_STALE_MS`, so the controller will not vouch for the value it is still reporting. Which channel is in `TELEM_FEEDBACK.flags` (§3.7). Self-clearing. **Reported only** — the safe-state response is Task 6 |
| `0x1000` | `ROTATION_FAULT` | **v0.8**, renamed from `STEERING_FAULT` in v0.12. Rotation feedback outside `CMD_MIN … CMD_MAX`, i.e. a turn rate the wheel pair could not have produced. Self-clearing. Reported only |
| `0x2000` | `MODE_CONFLICT` | **v0.11.** A readable frame conflicted with the mode state machine: it asked for a mode change the controller refused (`MODE_REFUSED`), or for motion in a mode that does not permit it (`SAFE` + drive, `MODE_CONFLICT`). The frame is rejected (§5.8). Held and cleared like `CMD_SOURCE` |
| `0x4000` | `JETSON_LINK_LOST` | No readable `CONTROL` frame for `JETSON_LINK_TIMEOUT_MS`, or none ever. Separate from `COMM_TIMEOUT` and `C2_LINK_LOST` (§5.7). Self-clearing |
| `0x8000` | *reserved* | |

`PROTOCOL_ERROR`, `CRC_ERROR` and `SEQ_GAP` all self-clear when a valid,
contiguous frame arrives, so fixing the sender clears the fault rather than
leaving it latched and misleading for the rest of the session. `C2_LINK_LOST`
clears the same way, and also clears when the value behind it goes stale (§3.5)
rather than asserting a link state the controller can no longer vouch for.

**Critical faults (v0.7).** `FAULT_CRITICAL_MASK` in `rover_protocol.h`, mirrored
in `host/rover_protocol.py`, is `OVER_CURRENT | ESTOP_ACTIVE`. A drive stage
reporting `controller_health = FAULT` (§3.5) counts as critical too. The
firmware passes both to `RoverController::updateFaults()` once per loop. A
critical fault in `TELEOP` or `AUTONOMOUS` latches `FAULT`. In `SAFE` it latches
nothing, because the rover is not moving, but a request to move while it is
present enters the mode and faults on the same frame. Every other hardware bit
(`ENCODER_FAULT`, `UNDERVOLTAGE`, …) is reported only, exactly as before v0.7.

**Latched causes (v0.7).** When the rover latches `FAULT`, the bits that caused
it (`COMM_TIMEOUT`, `C2_LINK_LOST` and any critical hardware bits) are recorded
and **ORed into `fault_status` until `SAFE` is accepted**, even after the
condition itself has cleared. This is deliberate. Otherwise a rover sitting in
`FAULT` after the link came back would report a fault with no cause.
`test_controller.cpp`'s `the_latched_reason_outlives_the_condition` pins it.
It is the one exception to the self-clearing rule above: a latched
`C2_LINK_LOST` can be set while `c2_link` reads `OK` or `NOT_REPORTED`. Read
`TELEM_STATE.c2_link` for the link's state now. A latched bit in `fault_status`
says why the rover stopped.

**`ESTOP_ACTIVE` cannot report the E-stop the rules require, and must not be
read as doing so.** Rule 2.a.v mandates a red push-button E-stop that *"shall
immediately stop the rover's movement and cease all power draw from any and all
batteries... All systems on the rover must have the power switched off by this
single E-stop."* When that button is pressed the Teensy loses power mid-cycle
and transmits nothing — there is no frame in which to set a bit. So the
mandated E-stop is visible to the Jetson only as telemetry stopping dead, and
this bit can only ever describe some *softer* stop: a commanded software stop,
or a secondary contactor that cuts the motors while leaving the logic powered.
Neither exists yet.

The same reasoning applies to the e-stop frame the `0x000`–`0x0FF` block is
reserved for (§2.1): any frame on this link is necessarily a **soft** stop, because the
hard one takes the link down with everything else. That is not an argument
against the frame — a fast soft stop that leaves the rover diagnosable is worth
having — but it is not the rules requirement, and nothing here substitutes for
the button.

### 3.5 `TELEM_STATE` — `0x203`, DLC 8, 20 Hz

| Byte | Field | Type | Units | Valid range | Meaning |
|---|---|---|---|---|---|
| 0 | `mode` | uint8 | enum | 0–3 | The mode the controller is **actually in**, `activeMode()`, including `3=FAULT`. Since v0.7 this is not an echo of the request: compare it with the mode you asked for, and read `cmd_status` (§3.6) to see whether the request was refused. Without it, a dropped, misread or refused mode change is invisible from outside the rover. |
| 1 | `jetson_link` | uint8 | enum | 0–3 | Health of the **Jetson ↔ controller** link. |
| 2 | `c2_link` | uint8 | enum | 0–3 | Health of the **base-station C2** link, as *forwarded by the Jetson* (§3.1.3). Never derived from `jetson_link`. |
| 3 | `controller_health` | uint8 | enum | 0–3 | Aggregate low-level motor-driver / ESC health. |
| 4 | `indicator_state` | uint8 | enum | 0–4 | What the status indicator is **actually displaying**. |
| 5 | *reserved* | uint8 | — | transmit as 0 | |

**Link health enum** (`jetson_link`, `c2_link`):

| Value | Name | Meaning |
|---|---|---|
| 0 | `LINK_OK` | Healthy |
| 1 | `LINK_DEGRADED` | Intermittent: losses, gaps or CRC errors seen within the last 1000 ms |
| 2 | `LINK_LOST` | Down |
| 3 | `LINK_NOT_REPORTED` | **We do not know** — nobody has told us, or what we were told has gone stale |

**The two link fields are independent and must never be collapsed.** The 2027
autonomy course deliberately includes areas with no C2 line-of-sight while
onboard autonomy keeps working normally — rule 1.e.xvi places a scored target
*"behind the hill out of radio communications line of sight with the C2
station."* Treating C2 loss as equivalent to Jetson loss would stop the rover
exactly where the rules require it to keep going, and forfeit the 25 points for
that target.

`jetson_link` the controller measures for itself, from the last *readable* frame
(one that passed gates 1 and 2, §5.8): `LINK_LOST` after
`JETSON_LINK_TIMEOUT_MS` (500 ms) without one, `LINK_DEGRADED` after 300 ms
without one or after a sequence gap or CRC error within the last
`LINK_DEGRADED_HOLD_MS`, otherwise `LINK_OK` (§5.7). Since v0.11 this is not the
command watchdog, which only *accepted* frames refresh: a Jetson sending nothing
but rejected frames is alive, but its command is stale.

`c2_link` it cannot measure at all — it has no radio — so the field is only
ever the `c2_lost` bit the Jetson forwarded, mapped by `c2LinkState()`:

| Condition | `c2_link` | `FAULT_C2_LINK_LOST` |
|---|---|---|
| No valid `CONTROL` frame has ever arrived | `LINK_NOT_REPORTED` | clear |
| `JETSON_HEARTBEAT_LOST` — no readable frame for a watchdog period, so the forwarded value is **stale** (v0.11: rejected frames still count as readable) | `LINK_NOT_REPORTED` | clear |
| Last frame said `c2_lost = 1` | `LINK_LOST` | **set** |
| Last frame said `c2_lost = 0` | `LINK_OK` | clear |

The `FAULT_C2_LINK_LOST` column is the live value. Since v0.7 the bit can also
stay set as the **latched cause** of a `FAULT` (§3.4) while `c2_link` reads
`OK` or `NOT_REPORTED`. `c2_link` always obeys the staleness rule below. A
latched cause records why the rover stopped and is not a claim about the link
now.

**The staleness rule lives in the sender, and that is the change from v0.3.1.**
The controller only knows C2 from the last `CONTROL` frame, so once the Jetson
goes silent that value is worthless: a clear bit from ten seconds ago does not
mean C2 is fine now, and a set bit does not mean it is still down. v0.3.1 put
that rule on the *receiver* — `describe_faults()` hid the stale bit and
substituted a `C2_UNKNOWN` label — which works only as long as every receiver
remembers to do it. A dashboard, a log parser or a second consumer that read
`fault_status` directly saw a stale claim as a live one. Now the controller
simply never transmits a value it cannot vouch for, so there is nothing for a
receiver to remember and nothing to get wrong. `LINK_NOT_REPORTED` is the
on-the-wire spelling of what `C2_UNKNOWN` used to mean.

#### 3.5.2 Placeholder: when the MCU gets its own radio

A radio on the controller is planned. **It changes no byte of either packet.**
`c2_link` is already a four-value enum in a byte of its own, and `jetson_link`
right beside it is already a *locally measured* link using those same four
values — so a `c2_link` that the controller measures for itself fits the field
exactly as a forwarded one does. `RoverController::c2LinkState()` is the single
swap point, and the table above is its current body. Nothing above it in §3.5
and nothing in §2.2 moves.

The Jetson-side seam already exists too: `host/c2_link.py` is written against
`is_connected()` / `recv()`, so a real radio drops in behind that interface
without touching `jetson_test.py`.

What the radio does change is three decisions nobody has made yet. They are
*policy*, not wire format, which is why this is a placeholder rather than a
field:

1. **Which observer decides the stop?** Two observers of one link disagree
   sooner or later. The controller's own measurement is both fresh and local,
   so it should win; the Jetson's forwarded `c2_lost` then becomes a
   cross-check rather than the source. Keep forwarding it — see (2).
2. **What does a disagreement mean?** It is information neither observer has
   alone. If the controller hears the base station and the Jetson does not, the
   *Jetson's* radio or software is broken, not the link. If the Jetson hears it
   and the controller does not, the controller's receiver is. Either is worth a
   fault bit from the reserved `0x0800`–`0x8000` range. **Do not pick the
   number until someone is building it** — v0.4 reserved `0x0080` for work that
   had not started, and reconciling that reservation is most of what v0.5 was.
3. **What is the debounce?** This is the one that will bite. Today the stop
   decision rests on a bit the Jetson has *already smoothed* — `C2Monitor`
   waits a full `C2_timeout_s` (1.0 s) before declaring loss. A raw local
   measurement polled at 20 Hz has no such smoothing, so marginal RF would stop
   and release a `TELEOP` rover over and over. Whatever feeds `c2LinkState()`
   locally needs its own hold-off; `LINK_DEGRADED_HOLD_MS` is the existing
   precedent in this file and 1.0 s is the number the Jetson already uses.

Note also that the **staleness rule's scope shrinks but does not vanish.** A
link the controller measures itself cannot go stale — it owns both the receiver
and the clock — so for that value `LINK_NOT_REPORTED` falls back to meaning
only "no reading yet", the boot case. But a forwarded bit kept as a cross-check
is still stale-able, and the rule above still governs it.

**First, establish which radio this is.** If it is a second path to the base
station, everything above applies. If it is a dedicated e-stop or RC-override
receiver, it is *not* `c2_link` at all: it is a third link needing its own
field, and almost certainly its own frame in the reserved `0x000`–`0x0FF`
block, which is empty for exactly this purpose (§2.1). The two readings lead to
different code, so the question is worth settling before anyone writes any.

**Controller health enum** (`controller_health`): `0=OK, 1=DEGRADED,
2=FAULT, 3=NOT_REPORTED`. **No longer a constant.** Since v0.6 it carries the
drive stage's own state (`DriveModule::health()`, §5.4), which is the layer
that actually knows:

| Value | When |
|---|---|
| `NOT_REPORTED` | the drive stage has never been updated — honestly "we do not know", not a misleading OK |
| `OK` | driving normally, or holding a stop at neutral |
| `DEGRADED` | the last mix **saturated** and was scaled down, so the rover is not delivering the commanded combination of speed and turn. Live, not latched, and a normal thing to see at full throttle in a tight turn |
| `FAULT` | **latched.** A command outside `CMD_MIN..CMD_MAX` reached the drive stage, which cannot happen while `decodeControl()` is doing its job — so something above it is broken. Since v0.7 it is a **critical** fault (§3.4): it faults a moving rover, and because the drive stage never clears it, the rover cannot leave `FAULT` again without a reboot |

This is still not real ESC telemetry. When motor drivers arrive on the bus with
their own messages, their aggregate health supersedes this and the field does
not change shape.

#### 3.5.1 The status indicator, and why request and state are two fields

**URC rule 1.e.ii** (2027): *"There must be an LED indicator on the back of the
rover, visible in bright daylight (e.g. LED array or high power LED), that will
signal: Red: Autonomous operation / Blue: Teleoperation (Manually driving) /
Flashing Green: Successful arrival at a target."*

The light is scored on what the rover is **actually doing**, which is why the
controller's own mode overrides the Jetson's request below. The enum is named
for the meanings rather than the colours, because the colour is a wiring
decision and the meaning is not:

| Value | Name | URC colour | Meaning |
|---|---|---|---|
| 0 | `INDICATOR_OFF` | off | Not operating. A legitimate idle state |
| 1 | `INDICATOR_TELEOP` | blue | Under operator control |
| 2 | `INDICATOR_AUTONOMOUS` | red | Driving itself |
| 3 | `INDICATOR_ARRIVED` | flashing green | Autonomous arrival at a target |
| 4 | `INDICATOR_FAULT` | **yellow** (placeholder) | Nothing is driving this rover |

**`INDICATOR_FAULT` is yellow, and the rules permit it.** 1.e.ii is a *minimum
signalling requirement* — it says what the indicator must signal, and attaches
no exclusivity: there is no "and no other colour" clause and no prohibition on
additional states. So a fourth indication is allowed. `INDICATOR_OFF` is the
same case. Yellow is the conventional "something is wrong" colour, cannot be
confused with any of the three mandated states, and on an RGB LED costs nothing
(red + green).

**Solid rather than flashing**, deliberately, and 1.e.xvii is why it matters:
arrival is scored on *"autonomously stopping within 1m of the target location
**and indicating its arrival**"*, so the flashing green is itself part of a
25-point criterion. A second flashing state would compete with a points-bearing
signal and leave the two distinguished by hue-while-blinking, which is the
hardest thing to read at distance or on competition video.

Two hardware constraints come from 1.e.ii directly and are easy to miss,
because neither is about colour:

- **On the back of the rover.** A placement requirement, not a suggestion.
- **Visible in bright daylight**, with *"LED array or high power LED"* given as
  the means. Every event runs in full daylight (3.d), so an indicator panel
  sized for an indoor bench test will not satisfy this.

Both are on the hardware item in §9, which is where the wiring work is tracked.

**The two fields differ on purpose.** The controller knows its own mode, so the
Jetson's request is honoured only where it agrees with that mode; otherwise the
controller overrides it. Checked top to bottom, first match wins
(`RoverController::indicatorState()`):

| # | Condition | Shown | Request |
|---|---|---|---|
| 0 | Active mode `ESTOP` (v0.9): the sense line is asserted or still latched (§5.5) | `FAULT` | ignored |
| 1 | Active mode `FAULT`: a comm timeout, C2 loss or a critical fault in a motion mode, or a `FAULT` still latched from one (§3.1.1) | `FAULT` | ignored |
| 2 | Mode `SAFE`, including at boot and with a silent Jetson | `OFF` | ignored |
| 3 | Mode `TELEOP` | `TELEOP` | ignored — a human-driven rover never shows red or green |
| 4 | Mode `AUTONOMOUS` | `ARRIVED` if `ARRIVED` was requested **by the autonomy stack**, else `AUTONOMOUS` | only `ARRIVED`, and only from the source that owns the mode |

"Mode" here is always the controller's own mode, never the one the last frame
asked for. A refused request therefore cannot change the light. Before v0.7
rows 1 and 2 were two rows, the watchdog and C2 loss in `TELEOP`. Both are now
ways into `FAULT`, which latches, so the light stays yellow until `SAFE` is
commanded.

**Rule 4 gained the authority test in v0.6** (§3.1.5). "I have arrived" is an
assertion about what the *autonomy* did, and under rule 1.e.xvii it is worth 25
points, so a teleop-path frame claiming it during an autonomous run is the one
mix-up that could put flashing green on a rover that has arrived nowhere. Every
other indicator request is already decided by the mode alone, so the gate
changes nothing else.

Rule 1 covers every way nothing can be driving the rover. It shows `FAULT`
rather than `OFF` because `OFF` reads as a legitimate idle state.

**A fault that does not stop the rover does not touch the light.** An
undervoltage warning, an encoder fault or one lost frame leaves an autonomous
rover showing red, which is what URC requires it to show; those conditions are
reported in `fault_status`, which is where an operator reads them. (Before v0.7
over-current was on that list too. It is now critical, so it stops the rover,
and the light goes to rule 1.) v0.4 forced `FAULT` on *any* set bit, so a single `SEQ_GAP` mid-course
would have blanked a correctly-operating autonomous rover's light.

`stop` also does not change the light: a paused autonomous rover is still under
autonomous operation, so it stays red.

Comparing `indicator_request` against `indicator_state` tells an operator
immediately whether the controller honoured the request, and rule 3 means a
disagreement is normal rather than alarming.

### 3.6 `TELEM_CMD_ECHO` — `0x204`, DLC 8, 20 Hz

The acknowledgement. Everything in it is about the **command**, not the plant:
what the controller accepted, which frame it came from, and why it is or is not
being acted on.

| Byte | Field | Type | Units | Valid range | Meaning |
|---|---|---|---|---|---|
| 0–1 | `drive_applied` | int16 | 0.1 % of full drive effort | −1000 … +1000 | The drive handed to the drive stage this cycle. **0** under any stop or authority refusal. |
| 2–3 | `rotate_applied` | int16 | 0.1 % of full turn rate | −1000 … +1000 | The rotation handed to the drive stage this cycle. |
| 4 | `ack_seq` | uint8 | frames | 0–255 wraps | The `seq` of the `CONTROL` frame those values came from. **Meaningless while `cmd_status` reads `NO_COMMAND`** — no frame has arrived to acknowledge, and 0 is an ordinary sequence number. |
| 5 | `status` | uint8 | bitfield | see below | Verdict, last decode result, return flag. |
| 6 | `seq` | uint8 | frames | 0–255 wraps | The telemetry cycle's own sequence number. See 2.2. |
| 7 | `crc8` | uint8 | — | 0–255 | See 4. |

**`status` byte (byte 5)**

| Bits | Field | Range | Meaning |
|---|---|---|---|
| 0–2 | `cmd_status` | 0–4 | What is being done with the last accepted command. |
| 3–5 | `last_decode` | 0–6 | `DecodeResult` for the **last frame seen on `0x100`**, or `DECODE_OK`. |
| 6 | `return_active` | 0/1 | The controller is holding a return request (§3.1.6). |
| 7 | *reserved* | **0** | The last reserved bit anywhere in this protocol. |

**`cmd_status`** — the single most important reason the drive stage is seeing
what it is. The controller checks, in order: `NO_COMMAND` if no readable frame
has arrived; then, while the last readable frame is fresh, its gate-3 verdict if
it was rejected (`MODE_REFUSED`, `MODE_CONFLICT`, `WRONG_SOURCE`); then
`STOPPED`; then `APPLIED`. The
first match wins (`RoverController::commandStatus()`):

| Value | Name | Meaning |
|---|---|---|
| 0 | `APPLIED` | the echoed drive and rotation are what the drive stage was handed. Right after a hand-over that is 0 and 0, until the new owner sends a command |
| 1 | `STOPPED` | a stop condition zeroed them: the command watchdog, the `stop` flag, a mode that does not permit motion (`SAFE` or `FAULT`), an autonomy abort, or C2 loss in `TELEOP`. *Which* one is in `fault_status` and `TELEM_STATE.mode` |
| 2 | `WRONG_SOURCE` | the last readable frame came from a producer that does not own the current mode, and was rejected (§3.1.5). Since v0.11 the echoed drive is the **previous accepted command**, which carries on until it is replaced or times out (§5.8) |
| 3 | `NO_COMMAND` | no valid `CONTROL` frame has ever arrived |
| 4 | `MODE_REFUSED` | **v0.7.** The last frame asked for a mode the controller is not in, and it was not granted: the transition is not allowed for that producer, the rover is latched in `FAULT`, or a condition in §3.1.7 refused it. `TELEM_STATE.mode` shows the mode the rover stayed in. Not reported once the frame is stale; the verdict then falls back to `STOPPED` |
| 5 | `MODE_CONFLICT` | **v0.11.** The last readable frame asked for motion in a mode that does not permit it (`SAFE` + drive) and was rejected. Stale the same way as `MODE_REFUSED` |

`MODE_REFUSED` ranks above `STOPPED` on purpose. A rover in `FAULT` that keeps
receiving `TELEOP` requests is stopped *because* those requests are refused, and
"send `SAFE`" is the action that verdict asks for. Values up to 7 fit in the 3-bit
field (`CMD_STATUS_MAX = 7`); 6 and 7 are unassigned.

**`last_decode` is a separate field from the verdict, on purpose.** A frame can
be rejected — a bad CRC, say — while an older accepted command is still being
applied; those are two different facts and collapsing them would lose one.
`fault_status` already says *that* something was rejected; this says *what*,
which is what an operator debugging a link at a competition actually needs.

**Why this is an acknowledgement and not a status.** `ack_seq` names the exact
frame the controller acted on, so the Jetson can match it against the `seq` it
sent and distinguish "my command got through" from "a command got through".
`host/autonomy_sim.py` is built on precisely that: every mission step ignores
any snapshot whose `ack_seq` predates the step's first frame, so a step can
never pass on telemetry caused by the previous one — the classic way an
integration test goes green while proving nothing.

**Why the accepted command rather than the drive stage's output.** They are the
same number today, because the drive stage applies no rate limiting (§9). If a
slew limiter is ever added, this field must keep reporting what was *accepted*:
the question it answers is whether the command survived validation, mode and
authority, and a ramp would blur that with how fast the drivetrain can respond.
The ramp would belong in `TELEM_DRIVE_L`'s feedback, beside `rotation_fb`.

### 3.7 `TELEM_FEEDBACK` — `0x205`, DLC 8, 20 Hz *(v0.8)*

How old each feedback channel is, whether the controller still believes it, and
which producer owns the command being acted on. `TELEM_CMD_ECHO` says what the
rover was **told**; this says how much to trust what it is **reporting back**.

| Byte | Field | Type | Units | Valid range | Meaning |
|---|---|---|---|---|---|
| 0–1 | `encoder_age_ms` | uint16 | ms | 0 … 65534, `0xFFFF` reserved | Time since the encoder channel last changed. `0xFFFF` = it has never reported. |
| 2–3 | `rotation_age_ms` | uint16 | ms | 0 … 65534, `0xFFFF` reserved | Same, for the rotation channel. |
| 4 | `cmd_source` | uint8 | enum | 0–2 | Which producer owns the command being acted on. |
| 5 | `flags` | uint8 | bitfield | bits 0–3, bits 4–7 **0** | Stale and invalid, per channel. |
| 6 | `seq` | uint8 | frames | 0–255 wraps | The telemetry cycle's own sequence number. See 2.2. |
| 7 | `crc8` | uint8 | — | 0–255 | See 4. |

**`cmd_source` (byte 4)**

| Value | Name | Meaning |
|---|---|---|
| 0 | `NONE` | nothing is driving from either producer |
| 1 | `OPERATOR` | the human operator's command is being acted on |
| 2 | `AUTONOMY` | the onboard autonomy stack's command is being acted on |

**This is not an echo of `from_autonomy`**, and the difference is the point of
the field. It reads `NONE` in four cases, all of which are states a Jetson that
simply remembered what it sent would get wrong:

- no `CONTROL` frame has ever arrived;
- the command watchdog has tripped — a stale frame's source is as stale as the
  rest of it, the same rule that stops `c2LinkState()` vouching for a value it
  can no longer see (§3.5);
- the active mode is `SAFE` or `FAULT`, which have no owner (§3.1.5);
- the producer does not own the mode, so its motion was refused — the Jetson
  sent `from_autonomy = 1` and *nothing autonomous is driving*.

The four are deliberately not distinguished here. `TELEM_STATE.mode`,
`fault_status` and `cmd_status` already say which, and a fifth field repeating
it is the ambiguity this document exists to prevent.

**`flags` (byte 5)**

| Bit | Name | Meaning |
|---|---|---|
| 0 | `ENCODER_STALE` | the encoder channel is older than `FEEDBACK_STALE_MS`, or has never reported |
| 1 | `ROTATION_STALE` | the same, for the rotation channel |
| 2 | `ENCODER_INVALID` | the encoder is reporting a value the hardware could not produce |
| 3 | `ROTATION_INVALID` | the same, for the rotation channel |
| 4–7 | *reserved* | **0** |

**Stale and invalid are separate bits on purpose.** They fail differently and
they are fixed differently: a stale channel is still reporting a value that was
true once — a frozen counter, a dead task, a sensor that stopped being polled —
while an invalid one is reporting a value that was never true, which is a
disconnected sensor reading full scale or a decode that lost sync. An operator
chasing a loose connector needs to know which of the two they have.

A channel that has **never** reported is stale and **not** invalid. There is no
value to call impossible, and saying both would send someone looking for a
broken sensor when the answer is that nothing is wired up yet.

**Where the staleness rule lives.** In the **sender**, like the C2 staleness
rule in §3.5, so a receiver that forgets it cannot be misled.
`FEEDBACK_STALE_MS` is 150 ms: longer than the 50 ms telemetry period, so a
channel is never flagged between two perfectly normal updates, and shorter than
the 300 ms command watchdog, so the rover is not already stopped for a comm
timeout before the feedback it is reporting is first doubted. A test pins both
inequalities (`test_feedback_staleness_sits_between_the_two_timeouts`).

**What the controller does about it: nothing, yet, and that is deliberate.**
Task 5 asks only that these conditions be detected, flagged and reported, and
places the safe-state response in Task 6. So the three bits reach
`fault_status` as `FAULT_STALE_FEEDBACK` (`0x0800`), `FAULT_ENCODER_FAULT`
(`0x0008`) and `FAULT_ROTATION_FAULT` (`0x1000`), and `effectiveStop()` is
untouched. `stale_feedback_does_not_stop_the_rover` in
`tests/cpp/test_controller.cpp` fails the moment someone moves that line early
by accident; when Task 6 moves it on purpose, that test is the one to change.

**How the four conditions are demonstrated, not just asserted.** A detector
tested only against the code that feeds it is a test of self-agreement. So the
failures are injected on the **simulated** side, at the sensor boundary, by
`firmware/src/rover_feedback_faults.*`: the firmware is byte-identical either
way and is told nothing, and the corrupted reading is wrong everywhere a real
broken sensor's would be — including the value echoed in `TELEM_DRIVE_L`.

| `rover_sim --inject` | The Task 5 condition |
|---|---|
| `encoder-frozen` | Encoder feedback stops updating |
| `rotation-frozen` | Rotation feedback stops updating |
| `encoder-impossible` | An encoder value the hardware cannot produce |
| `rotation-impossible` | A turn rate the wheel pair could not have produced |
| `delayed` | Real readings, `FB_FAULT_DELAY_MS` (250 ms) late |

`tests/cpp/test_feedback_faults.cpp` drives the controller through each of them
directly; `tests/host/test_feedback_failures.py` runs the same five through the
compiled firmware and asserts that the right flag and fault reach the Jetson's
own decoder. Frozen and delayed are deliberately kept distinguishable: a frozen
channel's age grows without limit, a delayed one settles at the delay. On the
Teensy the same injection is the `SIMULATED_FEEDBACK_FAULT` constant in
`firmware/rover_firmware.cpp` — a build-time choice, not a `CONTROL` field,
because a way to break the rover's own sensors from the Jetson is a weapon
rather than a feature.

**Why a sixth frame rather than spare bytes.** There are none. Every frame
above is full at DLC 8 — six payload bytes plus the sequence number and the
CRC — and the only unclaimed byte in the whole set is `TELEM_STATE` byte 5,
which cannot hold a source and two 16-bit ages. §2.1's priority ordering puts
`0x205` last, which is right: it is the least urgent frame in the cycle.

### 3.8 `TELEM_SAFETY` — `0x206`, DLC 8, 20 Hz *(v0.10)*

The rover's overall safety status in one byte, in Systems' SAFE / DEGRADED /
FAULT model, plus the STOP and E-stop state and how long ago the Jetson was
last heard. Task 6 Group E.

| Byte | Field | Type | Values | Meaning |
|---|---|---|---|---|
| 0 | `status` | uint8 | 0–2 | `0=SAFE` nothing is wrong, `1=DEGRADED` something is off but the rover still works, `2=FAULT` the rover is stopped or something it needs is gone. **3–255 reject the frame.** |
| 1 | `flags` | uint8 | bits 0–3 | bit 0 `STOP`: the STOP latch is set (§5.8), also before the first command. It stays set until the operator releases it. bit 1 `ESTOP_ACTIVE`: the E-stop sense line reads pressed. bit 2 `ESTOP_LATCHED`: an E-stop was seen and not yet cleared by `SAFE`. bit 3 `FAULT_HELD`: the status is `FAULT` only because of a problem that has since cleared; send `SAFE`. Bits 4–7 are reserved and must be 0. |
| 2–3 | `jetson_age_ms` | uint16 | 0…65534, `0xFFFF` = never | ms since the last readable frame from the Jetson, with the same reserved values as `cmd_age_ms`. Since v0.11 a rejected command resets this but not `cmd_age_ms` (§5.8), so the two differ when the Jetson is talking but its commands are refused. |
| 4–5 | reserved | — | 0 | Must be 0. Anything else rejects the frame. |

**How the status is decided.** One function, `RoverController::safetyStatus()`,
checks from worst to mildest, so the worst condition wins:

| Condition | Status |
|---|---|
| Active mode `FAULT` or `ESTOP`: stopped by a fault, or by the E-stop | FAULT |
| No Jetson connection (`jetson_link` = `LOST`), in any mode, including just after power-on | FAULT |
| Over-current, or the drive stage reports `FAULT`, in any mode | FAULT |
| Base-station link lost, in any mode, or a C2 loss held from `AUTONOMOUS` (below) | FAULT |
| Any other fault bit: stale or impossible feedback, low battery, damaged or malformed frames, lost frames, a wrong-source or refused command, a watchdog restart | DEGRADED |
| *(Task 7 part 5)* A device's health state calls for it (§5.6): the Jetson's USB port closed, or a fitted power monitor missing or broken, is FAULT; GNSS, Arm or Science missing or broken is DEGRADED. GNSS, power, Arm and Science are not fitted yet | FAULT or DEGRADED |
| `jetson_link` = `DEGRADED`, or the drive stage reports `DEGRADED` | DEGRADED |
| None of the above | SAFE |

The fault bits are sorted by `FAULT_LEVEL_BITS` and `DEGRADED_LEVEL_BITS` in
`rover_protocol.h`. A bit in neither list counts as `FAULT`, so a new bit is
never under-reported, and the test `every_named_fault_bit_has_a_level` fails
until someone gives it a level. Each row above is also a row of the
`STATUS_RULES` table in `tests/cpp/test_controller.cpp` (the `status:` lines in
`make test-cpp`).

**Clearing (Systems).** `DEGRADED` clears by itself when the problem goes away.
`FAULT` stays until the operator commands `SAFE`; if the rover is already in
`SAFE`, it clears when the problem does. Most `FAULT` causes already latch the
`FAULT` or `ESTOP` mode, so they stay without anything new. The one that does
not is a base-station link lost while `AUTONOMOUS`, where the rover is built to
keep driving.

**Base-station link lost while `AUTONOMOUS` — pending Systems.**
`C2_AUTONOMY_FAULT_POLICY` in `rover_config.h`:

| Policy | Status after the link comes back |
|---|---|
| `C2_FAULT_HOLD_UNTIL_SAFE` *(current: Systems' answer as given)* | stays `FAULT`, with `FAULT_HELD` set, until the operator commands `SAFE` |
| `C2_FAULT_CLEAR_WITH_LINK` | back to `SAFE` (or whatever else applies) |

Either way the rover keeps driving: the status reports, it never stops the
rover (`the_status_does_not_change_what_the_rover_does`). Under the current
policy, one radio dropout leaves the status at `FAULT` for the rest of an
autonomous run, because the only way to clear it, `SAFE`, also ends the run.
That trade-off is the open question for Systems.

**The E-stop.** Systems: pressing the E-stop cuts all power, the Teensy
included, so in practice the base station sees every frame stop. The
`ESTOP_ACTIVE` and `ESTOP_LATCHED` flags can only show while the Teensy still
has power, which is the case Group C's sense line covers (§5.5).

**Task 6 E2 checklist.** Where each item E2 asks for is reported (new in bold):

| Task 6 E2 item | Where |
|---|---|
| current operating mode | `TELEM_STATE.mode` |
| active command source | `TELEM_FEEDBACK.cmd_source` |
| commanded drive / rotation | `TELEM_CMD_ECHO.drive_applied` / `rotate_applied` |
| measured drive / encoder feedback | `TELEM_DRIVE_L.enc_left`, `TELEM_DRIVE_R.enc_right` |
| measured rotation | `TELEM_DRIVE_L.rotation_fb` |
| command age | `TELEM_DRIVE_R.cmd_age_ms` |
| Jetson heartbeat age / status | **`TELEM_SAFETY.jetson_age_ms`** / `TELEM_STATE.jetson_link` |
| encoder age / rotation age | `TELEM_FEEDBACK.encoder_age_ms` / `rotation_age_ms` |
| STOP state | **`TELEM_SAFETY.flags` bit 0** |
| E-stop state | `TELEM_STATE.mode` = `ESTOP` and **`TELEM_SAFETY.flags` bits 1–2**; every frame stops when power is cut |
| warning / fault flags | `TELEM_POWER.fault_status` |
| current safe / degraded / fault status | **`TELEM_SAFETY.status`** |

## 4. Integrity

| Concern | Provided by |
|---|---|
| Message boundaries | SLIP framing (§2.3) |
| Wire corruption | USB's own CRC on native USB; nothing on a bare UART |
| **Corruption anywhere end to end** | **our CRC-8** |
| **Loss, duplication, reordering** | **our sequence number** |
| **Wrong-message-on-wrong-id** | **our CRC-8, via id seeding** |
| **Protocol version mismatch** | **our length, mode, flag and indicator validation** |

**Why an application-layer CRC.** It is computed by our code over our struct
and checked by our code on the far side, so it covers the whole path, including
a bug assembling the frame or a driver copying into the wrong buffer. On a bare
UART it is also the only corruption check there is. **Do not remove it.**

### 4.1 The algorithm

**CRC-8 / SAE-J1850** — what AUTOSAR E2E profiles 1 and 2 use.

| Parameter | Value |
|---|---|
| Polynomial | `0x1D` |
| Init | `0xFF` |
| Reflect in / out | No / No |
| Final XOR | `0xFF` |
| **Check value** (`"123456789"`) | **`0x4B`** |

Computed over **the message identifier (4 bytes, low byte first) followed by frame
bytes 0–6**, excluding the CRC byte itself.

**The id is in the seed on purpose** — AUTOSAR calls this a Data ID. Without
it, a correctly-CRC'd payload delivered on the wrong id would validate: a
telemetry frame mistakenly transmitted with `CONTROL`'s id would be accepted as
a command. With it, that fails.

**Porting note:** for a CRC-**8** the data byte is XORed into the whole
register (`crc ^= byte`); for a CRC-16 it goes into the high byte
(`crc ^= byte << 8`). Copying a CRC-16 loop and changing the width is the
classic way to produce a plausible-looking wrong answer. The check value is
pinned in `tests/cpp/test_protocol.cpp` and cross-checked against Python,
because this repo has already shipped a CRC documented as one variant and
implemented as another.

### 4.2 What a rejected frame does

A frame failing **any** validation — DLC, CRC, undefined `mode`, the reserved
flag bit set, an out-of-range `indicator_request`, or a `drive_cmd` or
`rotate_cmd` outside ±1000 — is discarded and **does
not refresh the command watchdog**. Otherwise a node
on a mismatched protocol version could keep the rover alive while sending
commands it never understood. The matching fault bit is raised so the
resulting stop is diagnosable rather than silent.

## 5. Safety

### 5.1 The fail-safe rule

Five triggers — **comm timeout**, **the STOP latch** (set by `stop`, or by
`autonomy_abort` while `AUTONOMOUS`; §5.8), **any mode that does not
positively permit motion**, **`c2_lost` while `TELEOP`**, and since v0.11
**an asserted or latched E-stop** (§5.5) — all force a stop through a single
function,
`RoverController::effectiveStop()`. (Since v0.7 a critical hardware fault reaches
it through the same "mode does not permit motion" trigger, by way of `FAULT`;
see below.) There is exactly one place in the codebase
where "should this rover be moving?" is answered. `commandedOutputs()` then
zeroes drive and rotation *before* they reach the motor layer, so a future edit to
`setMotorOutputs()` cannot accidentally act on a stale command.

The first and fourth are deliberately different. A silent Jetson stops the rover
in **every** mode, because nothing is driving it. C2 loss stops it only in
`TELEOP`, because an autonomous Jetson drives perfectly well without the base
station — and the autonomy course is laid out so that it has to (§3.1.3).

**v0.7 makes the mode test stronger without adding a trigger.** "A mode that
does not positively permit motion" is now the controller's own `activeMode()`,
not the mode a frame asked for (§3.1.7). So a refused request cannot move the
rover, and `FAULT` covers three causes: a comm timeout or C2 loss in a motion
mode, and a critical hardware fault (§3.4). `FAULT` also **latches**, so once one
of those causes has stopped the rover it stays stopped until the operator
commands `SAFE`, even if the cause has gone. The latch adds no second stop
path. It only keeps the active mode at `FAULT`, and `effectiveStop()` is still
the one place the stop decision is made.

The mode test is a **whitelist**. An earlier version asked `mode ==
MODE_SAFE` and stopped only then, so every undefined mode value read as
"not disabled" and permitted full throttle — a safety predicate that failed
*open*.

The Jetson separately considers the *link* down after 500 ms with no telemetry.
That is informational only; the rover's safety never depends on the Jetson
noticing anything.

**v0.6 added a second, independent reason for the outputs to be zero**, and it
is deliberately *not* folded into `effectiveStop()`: a command whose producer
does not own the current mode is refused by `commandAuthorized()` (§3.1.5).
The two are different facts and are reported differently — a stop means the
rover must not move, a refusal means *this command* is not the rover's to obey
— but both end in `commandedOutputs()`, so there is still exactly one place
where a command becomes an output.

**v0.11 moved that check from the output to the input.** The arbiter (§5.8)
rejects the frame, so a command whose producer does not own the mode never
becomes the command the drive stage is handed. `commandedOutputs()` still
re-checks that the active command's producer owns the active mode, as a second
line rather than the first.

One consequence is worth stating rather than discovering. Since v0.11 a rover
receiving only unauthorised commands **is** stopped once the command watchdog
expires, because those frames are not a heartbeat (Task 6 A3). Until then it
keeps acting on the last accepted command, exactly as it would through a gap
in the link. `FAULT_CMD_SOURCE` stays raised beside `COMM_TIMEOUT` and
`jetson_link` stays `OK`, so the timeout still names its real cause.

### 5.5 E-stop, safe startup and safe reset (v0.9)

Task 6 Group C asks for four things that are easy to conflate, so this section
separates them.

**Software safe stop is not the E-stop.** A safe stop is the firmware
deliberately commanding zero: `effectiveStop()` is true, `commandedOutputs()`
hands the drive stage zeros, and `DriveModule` refuses to energize, putting all
three channels at `PWM_NEUTRAL_US` (§5.4). The rules-mandated E-stop (2.a.v) is
a red button that opens the battery path. It stops the rover whether or not any
code runs, and nothing here may be relied on in its place.

**What the firmware can know.** If — and only if — the power architecture runs
a sense signal to an MCU pin, `firmware/src/rover_estop.*` reads it.
`PIN_ESTOP` and `ESTOP_ACTIVE_LOW` in `rover_firmware.cpp` are placeholders in
the same sense as `PIN_DRIVE_L`: the pin number comes from Systems. Active-low
with `INPUT_PULLUP` is the intended polarity, so a cut or unconnected sense
wire reads as *asserted* — the fail-safe direction. Note the consequence on a
bench rover with nothing wired to that pin: it will sit in `ESTOP` until the
pin is grounded or the polarity flag is flipped.

`EstopInput` debounces over `ESTOP_DEBOUNCE_MS` (15 ms): a change is believed
only after the signal has held it continuously, and any flicker restarts the
window, so contact bounce cannot manufacture a press *or* a release. The first
reading after boot is taken as truth with no debounce, which is what lets a
rover powered up with the button already down come out of `setup()` already in
`ESTOP`. The debounce is affordable here precisely because the firmware is
reporting rather than stopping; were it ever in the stopping path, the right
shape would be to assert instantly and debounce only the release.

The module takes a bool and a timestamp and touches no Arduino API, so
`tests/cpp/test_estop.cpp` exercises it natively, rollover included.

**Recovery is deliberate, never automatic.** The required sequence, and what
the code does:

| Stage | Active mode | Outputs |
|---|---|---|
| Sense line asserted | `ESTOP` | zero, drive stage de-energized |
| Button physically released | `ESTOP` — still, because the assertion latched | zero |
| Operator-sourced `SAFE` command accepted | `SAFE` | zero, latch cleared |
| Operator grants a motion mode, then commands motion | `TELEOP` / `AUTONOMOUS` | commanded |

Three refusals are worth stating, each with a test behind it. A `SAFE` command
**while the button is still down** does not clear the latch, so a reset cannot
be pre-armed to spring free on release. An **autonomy-sourced** `SAFE` does not
clear it either: a robot may not un-E-stop itself. And while latched, any motion
command is held at zero and reported as `STOPPED`, and the command from before
the E-stop never comes back. A `SAFE` frame that also asks for motion is
rejected (§5.8), so it does not clear the latch.

The clearing rule deliberately reuses the `FAULT` recovery shape (§3.1.7) —
an operator asking for `SAFE` is the one gesture that means "I have looked at
this". **The final procedure should match the Systems team's outline**; if they
want a dedicated reset command or a physical key instead, the change is the
E-stop check at the end of `ingestFrame()`.

**Safe startup.** `RoverController`'s constructor, not a later assignment, sets
`mode_ = SAFE`, `stop = true`, `c2_lost = true`, the indicator `OFF`, the fault
word empty and `have_control_ = false` — so the command watchdog reads as
tripped from the first loop and no command is honoured until a real frame
arrives. `setup()` writes `PWM_NEUTRAL_US` to all three channels before
anything else, reads the E-stop pin before arming the watchdog, and
`detectBootFault()` raises `FIRMWARE_FAULT` if the last reset was the watchdog
(§5.2). **Nothing in this firmware writes to EEPROM or flash**, so "no previous
command is retained across a boot" is structural rather than merely intended.
The controller cannot boot into motion.

**Safe reset.** Pressing the Teensy's reset button mid-motion is the startup
case plus the link: `setup()` runs again, the SLIP reader resynchronises on the
next frame boundary (§2.3), the watchdog is tripped until a valid frame
arrives, and the first frame must be both valid and authorised before
`commandedOutputs()` returns anything but zero. Group C asks for this to be
verified on hardware, which no host test can do. The bench procedure:

1. Drive pins disconnected from the drive stage, a scope or logic analyser on
   `PIN_DRIVE_L`/`R`. Confirm 1500 µs neutral on both.
2. Grant `TELEOP` and command motion; confirm the pulse widths move off
   neutral and telemetry reports `TELEOP`.
3. Press reset while motion is commanded. Confirm the pulses return to 1500 µs
   and **stay** there, that telemetry restarts reporting `SAFE`, and that the
   pre-reset command does not take effect when the host reconnects.
4. Confirm motion resumes only after a fresh grant and a fresh command.

Until that run happens this is reasoned from the source, not measured. Note
also that no CI job compiles `firmware/rover_firmware.cpp` (§7), so the entry
point's own wiring is covered by the host stub build and the bench, nothing
else.

### 5.2 Surviving a firmware fault

1. **Hardware watchdog** (`WDT_T4`, 1 s), fed once per loop. A hang resets the
   Teensy, driving outputs to a safe state.
2. **Boot-fault reporting.** The reset is otherwise invisible to the Jetson
   except as a telemetry gap — indistinguishable from a flaky bus. The next
   boot reads `SRC_SRSR` and, if the last reset was the watchdog, raises
   `FIRMWARE_FAULT` for that whole session.
3. **Bounded counters.** Encoder accumulators pass through `wrapI32()`. In
   Python an unwrapped counter raised inside `struct.pack`; in C++ signed
   overflow is **undefined behaviour**, which is worse. CI runs the suite under
   UBSan to prove it.

> **Honest difference from the CircuitPython original:** there is no try/except
> guard, because Arduino builds run without exceptions. The hardware watchdog
> is the entire story for an unexpected fault, which is why arming it is not
> optional.

### 5.3 `millis()` wraps

Arduino's `millis()` is `uint32_t` and wraps every ~49.7 days. Unsigned
subtraction handles that correctly: `(now - then)` is computed modulo 2³².
Comparing timestamps directly (`now >= then + timeout`) does **not** — it
breaks the moment the counter wraps past the deadline. **Every time comparison
in `rover_controller.cpp` is written as an elapsed-time subtraction.** Sequence
numbers follow the same rule: `seqDelta()` subtracts, so `255 → 0` is a delta
of 1 rather than a 255-frame loss.

`test_controller.cpp` crosses both wrap boundaries explicitly, and the
`millis()` test was verified to *fail* against a naive timestamp-comparison
implementation. It is a real regression test, not decoration.

### 5.4 The drive stage

`firmware/src/rover_drive.*` is the last layer before a pin, and it is
deliberately **dumb about policy**. It knows nothing about modes, watchdogs,
faults, stop flags or who sent a command: every one of those decisions has
already been made by `RoverController`, which hands it a drive, a rotation, and
one boolean saying whether the drives may be energized at all. Two layers
deciding when to stop is how a rover ends up with two answers.

What it does do:

1. **Refuses to energize.** `energized == false` puts every channel at neutral
   before anything else is considered, so no ordering mistake and no later edit
   can let a stale command through a stop. The caller has already zeroed the
   commands; this is the second, independent reason.
2. **Mixes.** `left = drive + rotate`, `right = drive - rotate`, scaled down
   **proportionally** if that saturates. Clamping each channel instead would
   change the *ratio* between them, which is the turn: a rover asked for a hard
   turn at full throttle would straighten out exactly when it was working
   hardest. Scaling gives up speed and keeps the turn, which is the right thing
   to lose. This mix is the whole of the rover's steering. `drive = 0` with a
   non-zero `rotate` runs the sides opposite and turns the rover in place, and
   `rotate = ±1000` is that spin at full scale.
3. **Converts to servo/ESC pulse widths** — 1500 µs neutral, ±500 µs full
   scale — which is the one output language nearly all small-rover drive
   hardware understands. **Two** channels are emitted, `left` and `right`, one
   per side of the drivetrain. Up to v0.11 there was a third for a steering
   actuator, and a warning not to wire it alongside the differential mix; a
   rover that turns by rotation has no second way to steer, so the channel and
   the hazard are both gone.
4. **Reports its own health**, which is what finally gives
   `TELEM_STATE.controller_health` a real value (§3.5).
5. **Reports the rotation it actually mixed.** `rotate_effort` is
   `(left - right) / 2` taken *after* any scaling, so under saturation it is
   the turn the wheels were asked for rather than the one the Jetson requested.
   That is the value `rover_rotation.*` measures against (§3.2), which keeps a
   saturated mix from reading as a lagging drivetrain.

Like `rover_protocol.*` and `rover_controller.*` it is pure C++ with no
Arduino dependency, so `tests/cpp/test_drive.cpp` exercises it natively and
`tools/rover_sim` links the same source the Teensy compiles.

### 5.6 The rover health snapshot (Task 7 part 5)

**Nothing on the wire changes here, and `PROTOCOL_VERSION` stays 10.** This
section describes a structure inside the firmware. The Jetson keeps receiving
exactly the bytes it received before.

`firmware/src/rover_health.h` defines one picture of how healthy the rover is,
and `RoverController::health()` fills it in. Safety, telemetry and diagnostics
read the same picture, so they cannot disagree. It has three parts.

**1. One health state per device**, from the same list for all of them. The
devices are the Jetson, the base-station link (C2), the drive stage, rotation,
encoders, GNSS, power, Arm and Science.

| State | Meaning |
|---|---|
| `NOT_INITIALIZED` | No good data from it yet since power-on |
| `HEALTHY` | New data is arriving, and it makes sense |
| `STALE` | Data is still being sent and read, but it is old or repeated: the Teensy reads it faster than the device updates it |
| `DISCONNECTED` | A physical block: nothing is being read or sent at all |
| `DEGRADED` | Still working, but not fully (for example, some Jetson messages lost) |
| `FAULT` | It sends data that makes no sense, or says it is broken |

`STALE` and `DISCONNECTED` are Systems' definitions (confirmed). They differ in
*what* stopped, not in how long it has been, so each device has **one** time
limit (`*_STALE_MS`). Each device driver reports two times: when new data last
arrived, and when anything at all last came through (even old or repeated
data), plus whether the hardware can see the link is broken. The rule, checked
top to bottom:

| What happened | State |
|---|---|
| Nothing good from it yet since power-on | `NOT_INITIALIZED` |
| The hardware says the link is broken (cable out, USB port closed) | `DISCONNECTED`, straight away |
| Nothing at all heard for the time limit | `DISCONNECTED` |
| Still heard from, but no new data for the time limit | `STALE` |
| New data, but it makes no sense, or the device says it is broken | `FAULT` |
| Otherwise | `HEALTHY` |

How each device fits the rule:

| Device | Time limit | Notes |
|---|---|---|
| Jetson | `WATCHDOG_TIMEOUT_MS` | Frames still arriving but none usable (all damaged, say): `STALE`. No frames at all, or its USB port closed: `DISCONNECTED`. Recently lost or damaged frames: `DEGRADED`. The USB port closing is kept apart from `COMM_TIMEOUT` (Task 7 part 4) |
| Base station (C2) | — | We only hear about it through the Jetson. The Jetson says it is lost: `DISCONNECTED`. The Jetson itself went quiet, so our news is old: `STALE` |
| Drive stage | — | Reports its own `OK` / `DEGRADED` / `FAULT` every loop |
| Encoders, rotation | `FEEDBACK_STALE_MS` | Read every loop today, so a value that stops changing shows `STALE`. A real driver can also report a broken link |
| GNSS, power, Arm, Science | `*_STALE_MS` (provisional) | Not on the rover yet. They show `NOT_INITIALIZED` and change nothing until a driver reports for them (`*_FITTED` in `rover_config.h`) |

**2. How serious each device's problem is.** When a device is `STALE`,
`DISCONNECTED` or `FAULT` (or is fitted but has never reported), the rover's
status is at least:

| Device | Level |
|---|---|
| Jetson, base station, drive stage | `FAULT` (as Task 6 E already did) |
| Rotation, encoders | `DEGRADED` (as Task 6 E already did) |
| GNSS, Arm, Science | `DEGRADED` (provisional) |
| Power | `FAULT` (provisional) |

A device in `DEGRADED` makes the rover `DEGRADED`. Losing the Arm or Science
module is only `DEGRADED`, so the rover keeps driving ("do not stop the rover
for every minor issue"). The status only *describes* the rover: this part does
not change modes or stop anything.

**3. Rover-wide problems stay in the 16-bit fault word.** Systems' answer
(confirmed): per-device detail lives in each device's health state, which is
the industry-standard place for it. So the `fault_status` word of
`TELEM_POWER` (§3.4) is unchanged and no flags are added. The snapshot splits
it into `warnings` (DEGRADED level, §3.8) and `faults` (FAULT level). The
snapshot also holds the mode, active command source, command age, E-stop
(`CLEAR`, `PRESSED`, or `LATCHED` until the operator sends `SAFE`), the
SAFE/DEGRADED/FAULT status (the same value as `TELEM_SAFETY`), and the age of
each device's newest good data.

`safetyStatus()` now takes the worse of the fault word's level and the worst
level any device's state calls for. For the devices the rover has today, that
gives exactly the same answer as before: every `test_controller` test is
unchanged. Device states can only change the status once a GNSS, power, Arm or
Science driver starts reporting, or the Jetson's USB port closes. Tests:
`tests/cpp/test_health.cpp`.

### 5.7 Command timeout and Jetson loss

Two timers. The command timeout runs from the last **accepted** `CONTROL`
frame, the Jetson timer from the last **readable** one, accepted or not (§5.8).
A frame with a bad CRC, bad framing or an invalid field does not reset either.
A Jetson sending only rejected commands therefore trips the first and not the
second.

| Stage | After | Firmware does |
|---|---|---|
| Command timeout | `COMMAND_TIMEOUT_MS` (300 ms) | Drive and rotation forced to 0, `COMM_TIMEOUT` raised, a moving rover latches `FAULT`. `jetson_link` = `DEGRADED` if no readable frame arrived either |
| Jetson loss | `JETSON_LINK_TIMEOUT_MS` (500 ms) | `JETSON_LINK_LOST` raised, `jetson_link` = `LOST`, `c2_link` = `NOT_REPORTED` |

When frames return, the old command is not reused: a latched `FAULT` refuses
motion until the Jetson sends `SAFE` and then requests a motion mode again.

**Why these values.** 300 ms is six 50 ms control periods, so a few late or
dropped frames do not stop the rover, but a dead Jetson stops it within about
a third of a second. 500 ms is ten periods, long enough that a short stall
reads as a stale command rather than a lost Jetson, and matches the Jetson's
own `LINK_TIMEOUT_S`.

**Measured response (simulator, 10 runs).** Drive output reported 0 a median
of 307 ms after the last frame (range 305–312 ms). `JETSON_LINK_LOST` reported
a median of 507 ms after it (range 506–512 ms). Both are within one telemetry
period of their timeouts. Still to be measured on the real Teensy (Group F).

**C2 loss is separate.** `C2_LINK_LOST` means the base station → Jetson radio
link is down while the Jetson and Teensy still talk. It stops `TELEOP` but not
`AUTONOMOUS`. `JETSON_LINK_LOST` means the Teensy's command source is gone, and
stops every mode. The two are separate bits and are never combined.

**To confirm with Systems (Lance Finke / Hector):** whether Jetson loss should
go to `FAULT` (current behaviour for a moving rover) or `SAFE`, and whether
returning from it should need anything beyond the `SAFE` → mode request above.

### 5.8 Command arbitration (Task 6 Group A)

Both producers — the operator's teleop path and the autonomy stack — reach the
controller as `CONTROL` frames, and **neither writes the motors**. Every frame
goes through one arbiter (`RoverController::ingestFrame()` → `arbitrate()`),
which is the only code allowed to replace the **active command**. The drive
stage only ever sees the active command, after the safety gate:

```
teleop frame ---\
                 >-- gate 1 -- gate 2 -- gate 3 (arbiter) --> active command -- gate 4 --> drive stage
autonomy frame -/
```

**The gates.** A frame stops at the first gate it fails, and that gives it its
verdict (`VERDICT_*` in `rover_protocol.h`, `RoverController::lastVerdict()`):

| Gate | Question | Checks | Fails as |
|---|---|---|---|
| 1 Integrity | Is it the frame that was sent? | length, CRC-8 (after SLIP framing) | `REJECT_CORRUPT` |
| 2 Well formed | Is it a command this protocol can mean? | mode 0–2, indicator 0–4, drive/rotate within ±1000 | `REJECT_MALFORMED` |
| 3 Authority | Is this producer allowed to ask for it? | mode transition (§3.1.7), producer owns the mode (§3.1.5), motion permitted in the mode | `REJECT_MODE_REFUSED`, `REJECT_WRONG_SOURCE`, `REJECT_MODE_CONFLICT` |
| 4 Safety | Should the rover move at all right now? | STOP latch, E-stop, command watchdog, `FAULT`, mode | applied every loop by `effectiveStop()`, not per frame |

A frame that passes gates 1–3 is `ACCEPTED`. **STOP needs gates 1 and 2
only.** A frame with `stop = 1`, or `autonomy_abort = 1` while `AUTONOMOUS`, is
`VERDICT_STOP` from either producer, in any mode. It still has to be intact and
well formed: a corrupt or out-of-range frame is not a STOP, whatever its stop
bit says, because nothing else in it can be trusted either.

**What each verdict does.**

| Verdict | Refreshes the command watchdog | Replaces the active command | Also |
|---|---|---|---|
| `ACCEPTED` | yes | yes | a neutral one releases the STOP latch |
| `STOP` | yes | cleared | latches STOP; the frame's mode request is still judged on its own, because STOP is not a mode change (A5) |
| any `REJECT_*` | **no** | **no** | raises a fault bit; under `INVALID_CMD_STOP`, gates 2–3 also latch STOP |

Only an honoured frame refreshes the watchdog (A3), so a corrupt, malformed or
unauthorised stream cannot keep a rover moving on a command nobody is
renewing. And because a rejected frame does not replace the active command, a
second producer cannot make the outputs flap between two values
(`the_arbiter_does_not_flap_between_two_producers`).

**Reporting (A2).** `REJECT_CORRUPT` raises `CRC_ERROR`, `REJECT_MALFORMED`
raises `PROTOCOL_ERROR`, `REJECT_WRONG_SOURCE` raises `CMD_SOURCE`, and
`REJECT_MODE_REFUSED` / `REJECT_MODE_CONFLICT` raise `MODE_CONFLICT`. The last
two are held for `REJECT_REPORT_HOLD_MS`. `TELEM_CMD_ECHO.cmd_status` carries
the gate-3 verdict on the last readable frame (§3.6) and `last_decode` the
gate-1/2 reason.

**The STOP latch (A4, A5).**

- Set by `VERDICT_STOP`, and at boot.
- Released only by an `ACCEPTED` neutral frame (`drive_cmd = rotate_cmd = 0`,
  `stop = 0`) **from the operator** (`from_autonomy = 0`, Systems decision). A
  motion command never releases it, so neither the next autonomy frame nor an
  operator letting go of STOP with the stick still pushed can restart the
  rover. That is the usual machine-stop rule: resetting a stop must not by
  itself start motion. The autonomy stack cannot release it at all, even a
  STOP it sent itself; in `AUTONOMOUS` the operator releases it by taking
  `TELEOP` or `SAFE` at neutral (`only_the_operator_can_release_stop`).
- Does not change the mode. A rover stopped in `AUTONOMOUS` is still in
  `AUTONOMOUS`, and mode changes still follow §3.1.7.

**A6 — an invalid command while moving. Decided by Systems: ride out.**
`INVALID_COMMAND_POLICY` in `rover_config.h`; both settings are tested
(`an_invalid_command_while_moving_*`):

| Policy | A frame rejected at gate 2 or 3 while the rover is moving |
|---|---|
| `INVALID_CMD_RIDE_OUT` *(Systems' choice)* | is dropped; the rover keeps the last accepted command until it is replaced or the watchdog expires (≤ 300 ms) |
| `INVALID_CMD_STOP` | latches STOP immediately; re-armed like any STOP |

Corrupt frames (gate 1) ride out under either policy: they are line noise, not
a decision by the sender.

**The rule table (A7).** Each row is one entry of `RULES[]` in
`tests/cpp/test_controller.cpp` and runs as its own test (`make test-cpp`, the
lines starting `rule:`). A "moving" state starts with the owner already driving
at 500; *drive after* is what reaches the drive stage.

| State | Frame | Verdict | Drive after |
|---|---|---|---|
| `SAFE` | drive, either producer | `REJECT_MODE_CONFLICT` | 0 |
| `SAFE` | autonomy asks for `AUTONOMOUS` | `REJECT_MODE_REFUSED` | 0 |
| `SAFE` | operator hands `AUTONOMOUS` over, neutral | `ACCEPTED` | 0 |
| `SAFE` | operator asks for `AUTONOMOUS` with motion | `REJECT_WRONG_SOURCE` | 0 |
| `TELEOP`, moving | teleop drive | `ACCEPTED` | 600 |
| `TELEOP`, moving | autonomy drive | `REJECT_WRONG_SOURCE` | 500 (operator's) |
| `TELEOP`, moving | autonomy asks for `AUTONOMOUS` | `REJECT_MODE_REFUSED` | 500 |
| `AUTONOMOUS`, moving | autonomy drive | `ACCEPTED` | 600 |
| `AUTONOMOUS`, moving | teleop drive | `REJECT_WRONG_SOURCE` | 500 (autonomy's) |
| `AUTONOMOUS`, moving | operator takes `TELEOP`, neutral | `ACCEPTED` | 0 |
| any motion state | STOP, either producer | `STOP` | 0 |
| `AUTONOMOUS`, moving | abort from the operator | `STOP` | 0 |
| `TELEOP`, moving | STOP, corrupt | `REJECT_CORRUPT` | 500 |
| `TELEOP`, moving | STOP with drive out of range | `REJECT_MALFORMED` | 500 |
| `TELEOP`, moving | drive out of range | `REJECT_MALFORMED` | 500 |
| `FAULT` | drive | `REJECT_MODE_REFUSED` | 0 |
| E-stop while driving | drive | `ACCEPTED`, stopped by gate 4 | 0 |
| E-stop in `SAFE` | drive | `REJECT_MODE_CONFLICT` | 0 |
| E-stop in `SAFE` | operator enters `TELEOP` and drives | `ACCEPTED`, stopped by gate 4 | 0 |

The E-stop rows are why gate 4 is separate from gate 3: gate 3 judges the
*request*, and the E-stop is not part of the request.

**Systems decisions** (Lance Finke / Hector, November 2026):

| # | Question | Decision | In the code |
|---|---|---|---|
| 1 | A6: stop on one invalid frame, or ride out to the timeout? | Ride out | `INVALID_COMMAND_POLICY = INVALID_CMD_RIDE_OUT` |
| 2 | STOP vs E-stop? | STOP is software, E-stop is hardware | STOP latch here; E-stop is Group C |
| 3 | Does STOP latch? | Yes | `stop_latched_` |
| 4 | Who may release a STOP? | Only the operator | operator neutral frame only |
| 5 | Must STOP pass gates 1 and 2? | Yes | `a_stop_must_pass_gates_one_and_two` |
| 6 | May teleop drive in `AUTONOMOUS`? | No: teleop commands execute only in `TELEOP` | `REJECT_WRONG_SOURCE` |
| 7 | Is an autonomy abort a latched STOP? | Yes | `an_abort_latches_like_a_stop_while_autonomous` |
| 8 | Refused frames time out to `FAULT`, recovered through `SAFE`? | Accurate | §3.1.7, §5.1 |

On #4, "operator" is read as the human operator (`from_autonomy = 0`), who may
be a different person from mission to mission. If Systems meant "whoever is in
control of the current mode", the change is one condition in
`RoverController::ingestFrame()`.

## 6. Configuration constants

Every value in this section lives in **`firmware/src/rover_config.h`**,
mirrored by **`host/rover_config.py`** for the ones the Jetson needs.
`tests/host/test_config_sync.py` fails CI if the two ever disagree, so there is
one place to change a timeout rather than five.

What belongs there: values someone might tune, or that both ends must agree on.
What does not: values that describe a message's *contents* — fault bits, flag
masks, indicator and link codes, the command-age sentinels, the CRC polynomial.
Changing one of those changes the protocol rather than tuning it, so they stay
in `rover_protocol.h` beside the structs they describe.

### 6.1 Timing

| Constant | Value | Notes |
|---|---|---|
| `CONTROL` rate | 20 Hz | 1 frame per cycle (`CONTROL_RATE_HZ`, Jetson side) |
| `TELEMETRY` rate | 20 Hz | 7 frames per cycle |
| `COMMAND_TIMEOUT_MS` | 300 | Motion command goes stale (§5.7). `WATCHDOG_TIMEOUT_MS` / `DEFAULT_WATCHDOG_TIMEOUT_MS` are aliases |
| `JETSON_LINK_TIMEOUT_MS` | 500 | Jetson declared lost (§5.7) |
| `TELEMETRY_PERIOD_MS` | 50 | `DEFAULT_TELEMETRY_PERIOD_MS` in C++ |
| `LINK_DEGRADED_HOLD_MS` | 1000 | How long a gap or CRC error keeps the link `DEGRADED` |
| `REJECT_REPORT_HOLD_MS` | 1000 | **v0.11.** How long `FAULT_CMD_SOURCE` / `FAULT_MODE_CONFLICT` stay raised after the last rejected frame (C++ only) |
| `HW_WATCHDOG_MS` | 1000 | Teensy reset if the loop stalls (C++ only) |
| `LINK_TIMEOUT_S` (Jetson) | 0.5 | Informational only (Python only) |
| `C2_TIMEOUT_S` (Jetson, `C2Monitor`) | 1.0 | No base-station heartbeat for this long sets `c2_lost`. Longer than the 300 ms command watchdog because a radio drops packets far more often than a cable. Tunable, and the base-station heartbeat rate is not yet defined (Python only) |

All placeholders, chosen to sit comfortably above one period plus margin. None
are derived from measured actuator response yet. Two of the relationships
between them are load-bearing rather than incidental, and are therefore
asserted in `test_config_sync.py`: the watchdog must tolerate a missed frame,
and `C2_TIMEOUT_S` must stay longer than the command watchdog — if those two
converged, a single radio hiccup would start stopping the rover in `TELEOP`.

### 6.2 Everything else

| Constant | Value | Notes |
|---|---|---|
| `PROTOCOL_VERSION` | 12 | Bump when a message's layout or meaning changes. Not sent on the wire; DLC and the CRC are the runtime mismatch signals, plus *which ids arrive* (§2.2) |
| `SERIAL_BAUD_HZ` | 115200 | Host and firmware must match; ignored by native USB |
| `CAN_ID_*` | `0x100`, `0x200`–`0x204` | §2.1 |
| `FRAME_DLC`, `FRAME_PAYLOAD` | 8, 6 | Plus `FRAME_SEQ_OFFSET` 6 and `FRAME_CRC_OFFSET` 7 |
| `MODE_*`, `MODE_MAX` | 0, 1, 2, 3, 4 | `MODE_MAX` is 2, the highest commandable mode. `MODE_FAULT` (3) and `MODE_ESTOP` (4) are reported but never commanded (§3.1.1) |
| `ESTOP_DEBOUNCE_MS` | 15 | How long the E-stop sense line must hold a value before it is believed (§5.5) |
| `CMD_MIN`, `CMD_MAX` | −1000, 1000 | Valid `drive_cmd`/`rotate_cmd` range (§3.1.4) |
| `OVER_CURRENT_CA` | 4000 | 40.00 A, placeholder (C++ only) |
| `UNDERVOLTAGE_CV` | 2000 | 20.00 V, placeholder (C++ only) |
| `PWM_NEUTRAL_US` | 1500 | Servo/ESC neutral pulse width (§5.4) |
| `PWM_SPAN_US` | 500 | Full scale either side of neutral, so `CMD_MIN..CMD_MAX` maps onto 1000–2000 µs |
| `INVALID_COMMAND_POLICY` | `INVALID_CMD_RIDE_OUT` | **Decided by Systems** (Task 6 A6): what an intact-but-invalid frame does to a moving rover. §5.8 (C++ only) |
| `C2_AUTONOMY_FAULT_POLICY` | `C2_FAULT_HOLD_UNTIL_SAFE` | **v0.10, pending Systems.** Whether the safety status stays `FAULT` after a base-station link lost in `AUTONOMOUS` comes back (§3.8). Reporting only (C++ only) |
| `GNSS_STALE_MS`, `POWER_STALE_MS`, `ARM_STALE_MS`, `SCIENCE_STALE_MS` | 2000, 500, 500, 500 | **Provisional.** How long the device may go without new data. After that it is `STALE` if it still answers, or `DISCONNECTED` if nothing is heard (§5.6). The Jetson uses `WATCHDOG_TIMEOUT_MS`, and encoders and rotation use `FEEDBACK_STALE_MS`. Reporting only (C++ only) |
| `GNSS_FITTED`, `POWER_FITTED`, `ARM_FITTED`, `SCIENCE_FITTED` | `false` | Whether the rover has that device yet. If it does and the device never reports, that counts as a problem (§5.6, C++ only) |

## 7. Demonstration and tests — no hardware required

```
make test      # 379 C++ tests + 150 host tests
make demo      # the Task 3 message-exchange demonstration
make autonomy  # the Task 4 mock-autonomy mission
```

`make autonomy` runs `host/autonomy_sim.py`: a fake autonomy stack driving the
real compiled controller through the real protocol — the same codec, the same
CAN ids, the same frames as `jetson_test.py`, with no side channel and no
shortcut. It runs the Task 4 command sequence and then the mode-separation
demonstration, verifying each step against telemetry before moving on:

```
PASS 1. start in SAFE                         PASS 10. operator takes back TELEOP
PASS 2. autonomy cannot put itself in charge  PASS 11. TELEOP refuses an autonomy command
PASS 3. operator grants AUTONOMOUS            PASS 12. operator grants AUTONOMOUS again
PASS 4. autonomy takes over                   PASS 13. AUTONOMOUS accepts the same command
PASS 5. command forward movement              PASS 14. AUTONOMOUS refuses a teleop command
PASS 6. turn while driving                    PASS 15. an arrival claim needs authority too
PASS 7. stop                                  PASS 16. stop overrides an authorised command
PASS 8. report TARGET_REACHED                 PASS 17. abort overrides an authorised command
PASS 9. request autonomous return             PASS 18. teleop drives again afterwards

feedback loop: every required field reached the Jetson
  mode=TELEOP  applied=(+400,+0)  health=OK  age=43ms  faults=none
```

Steps 2–4 are the v0.7 hand-over (§3.1.7). The autonomy stack asks for
`AUTONOMOUS` and is refused (`MODE_REFUSED`), then the operator grants it with
a stop-flagged frame, then the autonomy stack drives. Steps 10 and 12 are the
same grant in the other direction and back. Steps 11 and 13 send an
**identical** drive command and differ only in the mode. Step 18 is there
because a safety gate that cannot be left is a rover that has to be
power-cycled at a competition. The operator goes straight from `AUTONOMOUS` to
`TELEOP` there, which is the direct switch §9 still lists as open.

A passing harness that cannot fail is not evidence, so
`tests/host/test_autonomy_mission.py` runs the **negative controls** too: a
step with an impossible expectation must fail and stop the run, a dead
controller must fail rather than hang, and no two steps may pass on the same
acknowledged frame — which is the check that a step is reading telemetry it
caused rather than the previous step's.

`make demo` runs a live exchange against `tools/rover_sim`, then exercises a
link cut and the **v0.7 recovery from it**, the stop flag, an operator grant of
`AUTONOMOUS`, an autonomy abort, **C2 loss in each of the two modes that
differ**, a corrupted frame and a sequence gap. Captured output, trimmed to one
line per phase:

```
-- B: link cut -- Jetson stops sending (800ms > 300ms watchdog) --
  t= 1.50s  seq= 30  enc=  +31600    +0.00A  24.00V  mode=FAULT      jet=LOST     c2=NOT_REPORTED ind=FAULT      age=457ms   faults=COMM_TIMEOUT
-- B: link restored -- FAULT is latched, nothing moves --
  t= 2.15s  seq= 43  enc=  +31600    +0.00A  24.00V  mode=FAULT      jet=OK       c2=OK           ind=FAULT      age=14ms    faults=COMM_TIMEOUT
-- B: operator commands SAFE -- the only way out of FAULT --
  t= 2.49s  seq= 50  enc=  +31600    +0.00A  24.00V  mode=SAFE       jet=OK       c2=OK           ind=OFF        age=19ms    faults=none
-- B: operator grants TELEOP again --
  t= 2.80s  seq= 56  enc=  +33920    +4.50A  23.93V  mode=TELEOP     jet=OK       c2=OK           ind=TELEOP     age=15ms    faults=none
-- D: operator grants AUTONOMOUS --
  t= 3.81s  seq= 77  enc=  +41600    +0.00A  24.00V  mode=AUTONOMOUS jet=OK       c2=OK           ind=AUTONOMOUS age=9ms     faults=none
-- D2: C2 lost while AUTONOMOUS -- keeps driving, fault raised --
  t= 4.52s  seq= 91  enc=  +47200   +12.00A  23.80V  mode=AUTONOMOUS jet=OK       c2=LOST         ind=AUTONOMOUS age=18ms    faults=C2_LINK_LOST
-- D3: C2 lost while TELEOP -- latches FAULT, nobody can reach it --
  t= 5.34s  seq=107  enc=  +73600    +0.00A  24.00V  mode=FAULT      jet=OK       c2=LOST         ind=FAULT      age=7ms     faults=C2_LINK_LOST
-- E: corrupted payload (app-layer CRC must reject it) --
  t= 6.19s  seq=124  enc=  +73600    +0.00A  24.00V  mode=FAULT      jet=LOST     c2=NOT_REPORTED ind=FAULT      age=493ms   faults=COMM_TIMEOUT,C2_LINK_LOST,CRC_ERROR
-- F: sequence gap (frames 100 -> 140) --
  t= 6.37s  seq=128  enc=  +73600    +0.00A  24.00V  mode=FAULT      jet=DEGRADED c2=OK           ind=FAULT      age=105ms   faults=C2_LINK_LOST,SEQ_GAP
```

What to read in that capture:

- **B** is the v0.7 latch (§3.1.7). The link comes back (`jet=OK`) and the rover
  still does not move, still shows `FAULT`, and still reports the cause. Only
  `SAFE` clears it, and only then does the operator's `TELEOP` drive.
- **D2** is §3.1.3: an autonomous rover keeps drawing current with C2 lost, and
  the fault is reported anyway.
- **D3** is the same loss in `TELEOP`. It zeroes the current and latches
  `FAULT`, and now `TELEM_STATE` reports `mode=FAULT` (the actual mode).
  Before v0.7 it echoed `TELEOP`.
- **E** and **F** run with the rover still latched from D3, so both stay in
  `FAULT`. In E the Jetson has gone silent, so `c2=NOT_REPORTED`: the
  controller stops asserting a live C2 verdict it can no longer vouch for.
  `C2_LINK_LOST` stays in `fault_status` anyway, because it is the latched
  cause of the D3 fault (§3.4), not a claim about the link now. Before v0.7 it
  dropped out here.

Against real hardware the same host script runs unchanged:

```
python3 host/jetson_test.py --port /dev/ttyACM0
```

## 8. One implementation, pinned across two languages

The safety logic exists **once**, in `firmware/src/rover_controller.cpp`. The
simulator the host tests run against is *that same source compiled natively* —
not a Python mock. A hand-written mock would recreate the exact failure this
project already had: two copies of a safety rule, where the simulator passes
while the firmware misbehaves and the tests check the wrong copy.

The **codec** genuinely must exist twice, since the Teensy runs C++ and the
Jetson runs Python and neither can import the other. So it is pinned rather
than trusted. `tests/host/test_golden_vectors.py` compiles the C++ encoder,
runs it, and asserts Python produces identical output for:

- every encoded frame, byte for byte
- the CRC check value and the id-seeded frame CRC
- `seqDelta` across the wrap
- `isCommandableMode` and `modePermitsMotion` for **all 256** values
- `isKnownIndicator` for **all 256** values
- `c2_lost` and `from_autonomy` round-tripping in every mode, and bits 6 and 7
  decoding as fields rather than as reserved bits — the guard against a typo'd
  reserved mask quietly swallowing a live flag
- `sourceOwnsMode` for **both sources × all 256** mode values, so the command
  mux cannot mean one thing on the Jetson and another on the Teensy
- `transitionAllowed` (v0.7) for every controller state × every requested mode
  × both sources, plus one undefined value on each side, so the Jetson can
  predict a refusal before it reads one. `test_protocol.cpp` separately checks
  that all 256 × 256 values off the table are refusals
- `packCmdStatus` for every verdict × decode result × return flag: two 3-bit
  fields and a flag sharing one byte is exactly the packing that goes wrong on
  one side only

Verified to fail on an injected endianness change.

## 9. Known placeholders

- **Device health states are not sent to the Jetson yet** (§5.6). That is
  Task 7 part 6: nine 4-bit states fit in one frame's 6 data bytes. The time
  limits and levels for GNSS, power, Arm and Science are provisional.
- **`drive_cmd`/`rotate_cmd` scaling** is unitless ±1000; expect real units
  once the motors are chosen — m/s for drive, and deg/s for rotation, which
  also needs the drivetrain's track width.
- **Two encoders and one aggregate current reading.** A 6-wheel rover needs
  six, and one current figure cannot identify *which* wheel is stalling. Both
  change the payload when they grow — likely into per-corner frames, which CAN
  makes cheap.
- **`controller_health` now reports the drive stage, not the motor drivers.**
  v0.6 gave it `DriveModule::health()` (§3.5, §5.4), which is a real value from
  a real layer — but it is the health of a software output stage, not of an
  ESC. Real motor-driver telemetry arrives on a CAN bus as the drivers' own
  messages and supersedes it without changing the field.
- **The drive stage applies no rate limiting, deliberately.** A slew limiter
  would make the drive *applied* differ from the drive *accepted*, and
  `TELEM_CMD_ECHO` exists to report the latter (§3.6). Ramping belongs in the
  ESC or in a motor controller that knows the drivetrain's inertia; inventing a
  rate here would mean inventing a tuning constant with nothing behind it. If
  one is ever added, it goes below the echo, not above it.
- **The drive pins are placeholders and the PWM mode is unverified.**
  `PIN_DRIVE_L/R` in `rover_firmware.cpp` are not wired to anything and need
  checking against the Teensy 4.1 PWM-capable pin list.
  `analogWrite()` produces a continuous PWM waveform, which suits a brushed
  H-bridge or a PWM-input ESC; a hobby servo or a PPM-input ESC wants a 1–2 ms
  pulse in a 20 ms frame instead. **Establish which the drive hardware expects
  before connecting anything that moves.**
- **`INDICATOR_FAULT` is yellow** (§3.5.1). Checked against the 2027 rules:
  1.e.ii is a minimum signalling requirement with no exclusivity clause, so a
  fourth indication is permitted. This one is settled, not open.
- **Nothing drives the status light yet, and this is a scoring risk rather
  than a TODO.** The chain stops at telemetry: the protocol defines the
  states, `indicatorState()` decides which applies, `TELEM_STATE` reports it,
  and there is no pin assignment and no driver. The only LED in
  `rover_firmware.cpp` is `LED_PIN = 13`, the Teensy's onboard one, used as a
  telemetry heartbeat blink and unrelated to the indicator. So
  `indicator_state` is a value the Jetson can read and nobody can see.
  Rule 1.e.xvii scores a target as reached only on *"autonomously stopping
  within 1m of the target location **and indicating its arrival**"* — 25
  points per target — so the missing output costs points directly, not just
  compliance. It also has two constraints that are easy to miss because
  neither is about colour: the indicator must be **on the back of the rover**
  and **visible in bright daylight** (1.e.ii suggests an LED array or
  high-power LED; every event runs in full daylight). Its own hardware item,
  not part of the `setMotorOutputs()` stub.
- **`autonomy_abort` and `return_request` need a decision against the scoring
  rules, and the current behaviour is probably not it.** v0.4 flagged
  `autonomy_abort` forcing a stop as a judgement call the brief did not spell
  out. The 2027 rules do spell out the surrounding scoring, and reading 1.e.xi
  and 1.e.xviii together they define **three** operator actions, not two:

  | Operator action | Penalty | Who drives |
  |---|---|---|
  | Signal the rover to **stop** | 20% of that task | nobody |
  | Signal it to **autonomously return** (to the astronaut, or back the way it came) | 20% of that task | the rover, still autonomous |
  | **Teleoperate** back to a previously visited location | 50% of that task | the operator |

  Penalties for leaving autonomous mode cap at 50%, so once a team has taken
  the teleoperation hit on a task, further aborts are free.

  Two consequences worth a decision:

  1. **`return_request` doing nothing is the real gap.** The autonomous return
     is a 20% option; teleoperating back is 50%. A rover that cannot return
     under its own control leaves only the 50% route, so the field that
     currently has no behaviour is the one guarding 30 percentage points per
     task. **v0.6 narrowed this but did not close it** (§3.1.6): the request is
     now acknowledged in `TELEM_CMD_ECHO`, so the Jetson can prove it arrived,
     and the autonomy stack can execute the return with ordinary drive and
     rotation commands. What is still undecided is whether the *controller* should
     do anything with it, and that remains this open question rather than a
     firmware decision.
  2. **`autonomy_abort` forcing a stop makes it close to a duplicate of
     `stop`**, differing only in being ignored outside `AUTONOMOUS`. If abort
     is meant to be the "stop autonomy but stay able to return" signal, then
     stopping the wheels is the wrong action and `return_request` should be
     what moves.

  Both are above the protocol: the fields, their bits and their meanings are
  fixed either way, and this is about what the controller and the autonomy
  stack *do* with them. Left as-is pending that call, because changing
  `effectiveStop()` changes safety behaviour.
- **Motor and sensor I/O is stubbed** behind `readSensors()` and
  `setMotorOutputs()` in `rover_firmware.cpp`.
- **`SRC_SRSR` watchdog bit mask is unverified on hardware.** It fails safe,
  but confirm it by deliberately hanging the loop once on the bench.
- **A controller-side radio is planned, and the packets are ready for it.**
  `c2_link` is a locally-measurable enum in its own byte, so the swap is
  `c2LinkState()` and nothing else — no wire change (§3.5.2). Three open
  policy questions go with it: which observer decides the stop, what a
  disagreement between the two observers means (and which reserved fault bit
  it gets, once someone is actually building it), and what the debounce is,
  since a raw local reading has none of the smoothing `C2Monitor` applies
  today. Settle first whether this radio is a second path to the base station
  or a dedicated e-stop receiver — the latter is a third link, not this field.
  **Note the reserved fault range has moved**: v0.6 took `0x0400` for
  `FAULT_CMD_SOURCE` under the same rule — someone was actually building the
  thing that needed it — so the free bits are now `0x0800`–`0x8000` and a
  C2-observer disagreement takes `0x0800`.
- **Not yet used:** a dedicated
  e-stop frame in the reserved `0x000`–`0x0FF` block.
- **The authority gate still trusts a stale operator frame.** v0.7 made the
  mode the controller's, so a stale *autonomy* frame can no longer carry the
  rover into or keep it in `AUTONOMOUS` (§3.1.5). A stale *operator* frame
  still can, because the operator is allowed to change the mode.
  `TELEM_STATE.mode` disagreeing with what the operator set is what catches
  that, one layer up. Nothing inside a single trusted sender can close the
  window entirely; this narrows it.
- **Settled in v0.7: `TELEM_STATE.mode` reports `activeMode()`**, `FAULT`
  included (§3.5). This was a v0.6 open item. Echoing the commanded mode
  stopped making sense once the controller can refuse it. `MODE_FAULT` still
  has no owner under §3.1.5: `sourceOwnsMode()` falls through
  `modePermitsMotion()` to "no mismatch possible", which is pinned by
  `fault_has_no_owner`.
- **`TELEOP` ↔ `AUTONOMOUS` directly is a Systems decision.** The Systems spec
  does not say whether switching between the two motion modes must pass
  through `SAFE`. v0.7 allows the direct switch, operator only (§3.1.7). If
  Systems says otherwise, it is two cells of `TRANSITIONS` in
  `rover_protocol.cpp` plus `_TRANSITIONS` in `host/rover_protocol.py`, and
  `the_transition_table_matches_the_spec` and the golden vectors will point at
  both.
- **The Systems spec's newer mode states are not implemented.** v0.7 brought
  `SAFE`, `TELEOP`, `AUTONOMOUS` and `FAULT` in line with the spec, and v0.9
  adds `ESTOP` (§5.5); any others in the spec are still missing. Adding one is a wire change, since `isCommandableMode()` rejects
  any mode a controller does not implement (§3.1.1). Every controller must
  learn a new state before any host sends it.
- **`PIN_ESTOP` is a placeholder, and the sense line may not exist.** v0.9
  produces `ESTOP_ACTIVE` from a debounced input (§5.5), but the pin number is
  a guess and the polarity an assumption until Systems confirms both. The
  prior question is whether the power design offers the signal at all: if the
  E-stop kills logic power along with actuator power, the controller simply
  dies and reboots `SAFE`, and §5.5's latch never runs. It earns its keep only
  where logic power outlives actuator power.
- **`ESTOP_ACTIVE` remains in `FAULT_CRITICAL_MASK` but no longer reaches it.**
  The bit is now raised in `faultWord()` for telemetry, while `MODE_ESTOP`
  handles the behaviour, so the critical-mask path is not how an E-stop stops
  the rover. The mask entry is harmless and would matter again only if some
  future input fed `ESTOP_ACTIVE` in as a hardware fault.
- **A drive-stage `FAULT` needs a reboot to clear.** `DriveModule` latches its
  range fault for the whole session, and v0.7 refuses `FAULT` → `SAFE` while
  any critical fault is present, so the rover cannot leave `FAULT` again (§3.5).
  That is defensible, since the condition means something above the drive
  stage is broken. It should be a decision rather than a side effect, though,
  and the alternative is a deliberate reset path for the drive stage.

## 10. Repository layout and build

| Path | Runs on | Purpose |
|---|---|---|
| `firmware/rover_firmware.cpp` | Teensy 4.1 | Hardware wiring only |
| `firmware/src/rover_protocol.*` | **Both** | Message definitions, CRC, codec |
| `firmware/src/rover_controller.*` | **Both** | Command/safety state machine |
| `firmware/src/rover_drive.*` | **Both** | Drive mix and pulse-width output stage (§5.4) |
| `firmware/src/rover_rotation.*` | **Both** | Measured rotation, from the wheel pair (§3.2) |
| `host/rover_protocol.py` | Jetson | Python codec (pinned to the C++ one) |
| `host/protocol_root.py` | Jetson | Resolves which checkout `firmware/src` and `tools/` come from — the one place that decides |
| `firmware/src/rover_serial.*` | **Both** | SLIP framing for the serial link (§2.3) |
| `host/sim_link.py` | Jetson | Simulator backend |
| `host/serial_link.py` | Jetson | Serial backend (pyserial) |
| `host/c2_link.py` | Jetson | C2 (base-station) link-loss detection, and a fake link for testing |
| `host/jetson_test.py` | Jetson | Live harness, snapshot reassembly |
| `host/demo.py` | Jetson | The Task 3 demonstration in section 7 |
| `host/autonomy_sim.py` | Jetson | Mock autonomy stack: the Task 4 mission (§7) |
| `tools/rover_sim.cpp` | dev machine | Simulator: real controller, fake plant |
| `tools/golden_vectors.cpp` | dev machine | Emits vectors for cross-language pinning |
| `tests/cpp/`, `tests/host/` | dev machine | 529 tests total |

### 10.1 Flashing the Teensy 4.1

1. PlatformIO, with `platformio.ini` from the repo root. It names the board
   (`teensy41`) and the one library, **WDT_T4** (`tonton81/WDT_T4`), so there is
   nothing to install by hand.
2. `pio run -t upload`. Sources under `src/` are compiled automatically.
3. The USB port carries binary frames only, so there is no boot banner. The
   onboard LED toggles once per telemetry period as proof of life.
4. `python3 host/jetson_test.py --port /dev/ttyACM0` from the Jetson.

**Before powering anything:**

- Teensy 4.1 is **3.3 V and NOT 5 V tolerant.** A 5 V sensor wired straight to
  a pin destroys the board. Level-shift everything.
### 10.2 Running the autonomy program from a separate repository

The autonomy program is a *consumer* of this protocol, not part of it, so it
**can** live in a repository of its own. It currently does not, and this section
describes an option rather than a plan: two files move and nothing else.

| Moves to the autonomy repository | Stays here |
|---|---|
| `host/autonomy_sim.py` | `host/rover_protocol.py`, `host/rover_config.py` |
| `tests/host/test_autonomy_mission.py` | `host/protocol_root.py`, `host/can_link.py`, `host/jetson_test.py` |
| | everything under `firmware/` and `tools/` |

Worth saying plainly before the mechanics: the ratio argues against doing this
yet. Task 4 added 5 files and modified 23 existing ones, because it was a wire
change (v0.5 → v0.6) as much as a new program. 23 of those 28 files are on the
protocol side of this seam, the two that move import four modules that stay, and
`ci.yml`'s autonomy step is the only place a real consumer exercises the
protocol end to end. The seam below is built and tested so that the move is
cheap *later* — when the autonomy stack is real perception code in its own
toolchain, or someone outside the team needs the protocol without it.

What must **not** move, and must not be copied either, is the Python codec. It
is a hand-written mirror of the C++ headers, and §8 keeps the two honest with
golden vectors emitted by the C++ and asserted by the Python **in one CI run**.
Split them across repositories and that check still passes on both sides while
the two drift apart — the single failure this whole design is built to prevent.

So the autonomy repository takes a checkout of *this* repository (a submodule,
or a CI checkout step) and points `ROVER_PROTOCOL_ROOT` at it:

```sh
ROVER_PROTOCOL_ROOT=../protocol python3 autonomy/autonomy_sim.py --mock
```

Everything that reads `firmware/src/` or `tools/` resolves the root through
`host/protocol_root.py`, which falls back to the enclosing repository when the
variable is unset, so a shared checkout needs nothing. The two files that have
to locate `host/` before they can import anything from it — `autonomy_sim.py`
and `test_autonomy_mission.py` — read the variable by name instead, and are the
only places that do. A root that does not contain `firmware/src` and
`tools/rover_sim.cpp` fails by name at `build_sim()`, before the staleness
check, so a binary left over from an earlier run cannot quietly stand in for
sources that are not there.

Two consequences worth knowing before relying on it:

- The simulator is compiled **into** the protocol checkout
  (`tests/cpp/build/`), so that checkout has to be writable. A read-only
  submodule cache is the one layout this does not serve.
- The autonomy repository pins a **commit** of this one, and moving that pin is
  how an autonomy change opts in to a new protocol version. Nothing on the wire
  reports the version (§6), so a pin nobody moves is caught the same way any
  other revision mismatch is: by *which ids arrive*. A v0.5 controller sends
  four telemetry frames, the Jetson's snapshot never completes, and
  `TelemetryAssembler.missing_ids()` names `0x204` (§2.2). The skew table in
  §3.1.2 covers the other direction. `PROTOCOL_VERSION` itself is compile-time
  only, pinned across the two languages by `test_config_sync.py`.
- That pinning is **only** honest if it reads the checkout being compiled.
  Every path into `firmware/src/` and `tools/` resolves through
  `host/protocol_root.py` for that reason: when only `can_link.py` honoured the
  variable, the integration suite drove the overridden firmware while the
  pinning suite checked the local pair, and the host suite passed over a
  `PROTOCOL_VERSION` mismatch.
  `test_the_pinning_follows_the_firmware_that_is_actually_compiled` pins it.
