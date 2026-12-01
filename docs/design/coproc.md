# The co-processor backend — a microcontroller owns the bus

Status: draft · Date: 2026-11-29

A fourth implementation of `duck_control::io::RobotIo`, beside `DynamixelIo` (the bus on the
board's own UART), `RemoteIo` (a body in MuJoCo, [`simulation.md`](simulation.md)) and `FakeIo`.
Here a **microcontroller owns the servo bus and the body IMU**, fuses orientation itself, and talks
to `robotd` over one serial link. `duck-control/src/coproc.rs` is the host half;
[`coproc-firmware/`](../../coproc-firmware/README.md) is the co-processor half — a portable C++ core,
its host tests, an Arduino sketch, and a fake co-processor and conformance checker. This page is
what the co-processor owes; the firmware implements it.

Selected with `robotd --coproc <port> [--coproc-baud <baud>]`, wired the way `--sim` is.

## 1. Why

The board's UART is the weak point of every non-Zero-3W port so far:
[`porting.md`](../ideas/porting.md) §6.5 records a Cubie A7Z dropping reads at 1 Mbps with no root
cause. A microcontroller keeps bus timing to the microsecond whatever the Linux side is doing, so the
board only needs a USB port or a 3.3 V UART, and changing boards stops meaning re-qualifying a
serial driver. It also lets the bus be something other than Dynamixel — the first co-processor
drives Feetech HD-1910 servos — without `robotd` learning a second servo protocol.

The cost is that safety no longer lives only in `robotd` (§5), and that a sample's age is no longer
fixed by construction (§4).

## 2. Asynchronous: nothing waits

`DynamixelIo` and `RemoteIo` are request and answer: `read` asks and waits. Here:

- The co-processor **streams** `state` at its own cadence. A reader thread keeps the newest;
  `read` returns it at once — except the first read of a new link, which may wait up to 50 ms
  for the stream to start (§5).
- `write` **sends** a `cmd` and returns. So do `set_gain`, `set_torque`, `set_goal_pwm` and
  `reboot`.

What makes that safe is that a `cmd` is **the whole desired state** — targets, gain, torque and
PWM cap, on every tick — not a change. A lost line is corrected twenty milliseconds later by the
next; nothing is retransmitted and nothing needs an acknowledgement. A change of gain or torque is
sent at once rather than waiting for the next tick.

## 3. The wire

Newline-delimited JSON shaped like a pared-down JSON-RPC 2.0: no `"jsonrpc"` member, no batches,
one peer. A line that will not parse is counted and skipped; the newline is the resynchronisation
point. The host flushes the port's input when it opens it, so frames buffered before it started
are never read. Units are the robot's own — radians, rad/s, mA, volts, °C — and the IMU is already in the
trunk frame, the same shapes the simulator sends, so nothing on the host converts. Joints are in
`duck_ipc_proto::JOINT_NAMES` order. About 1 KB a tick, 50 KB/s at 50 Hz.

Three kinds of message, told apart by their members:

| kind | members | direction | the host waits for it? |
|---|---|---|---|
| **request** | `id`, `method`, `params` | host → co-processor | — |
| **answer** | `id`, and `result` or `error` | co-processor → host | **never** — optional, may be late |
| **notification** | `method`, `params`, no `id` | co-processor → host | — |

Every message the link carries, in one table:

| message | kind | when | what the host does with it |
|---|---|---|---|
| [`hello`](#311-hello) | request | once per link, on open | — |
| [`cmd`](#312-cmd) | request | every tick (`write`), and at once on a gain, torque or PWM change | — |
| [`reboot`](#313-reboot) | request | when `robotd` reboots a servo to clear a latched error | — |
| [`hello` result](#321-hello-result) | answer | to `hello` | records the protocol; logs a mismatch |
| [error](#322-error) | answer | to any request it cannot honour | logs it with a running count |
| [`state`](#331-state) | notification | ≥ 50 Hz, continuously | keeps the newest; `read` returns it |
| [`hello`](#332-hello-notification) | notification | when the co-processor starts | logs a restart; records the protocol |

A co-processor that receives a method it does not know answers `-32601` (§3.4). A host that
receives a notification it does not know ignores it, as an older robot ignores a newer field.

### 3.1 Requests (host → co-processor)

`id` is a positive integer that only grows within a run, reconnects included. The co-processor
echoes it in an answer and reports the last `cmd` one as `applied` (§3.3.1). It must not assume ids
are contiguous: a write that failed still used one.

#### 3.1.1 `hello`

Sent once on every new link, before anything else.

```json
{"id":1,"method":"hello","params":{"protocol":2,"joints":15,"watchdog_hold_ms":100,"watchdog_limp_ms":2000}}
```

| param | type | meaning |
|---|---|---|
| `protocol` | integer | the host's wire version (`coproc::PROTOCOL`, currently 2) |
| `joints` | integer | how many joints every array carries (15) |
| `watchdog_hold_ms` | integer | §5: hold after this long without a `cmd` |
| `watchdog_limp_ms` | integer | §5: torque off after this long without a `cmd` |

The co-processor should adopt the watchdog durations it is given rather than its own, so the numbers
live in one place. Answer: [§3.2.1](#321-hello-result).

#### 3.1.2 `cmd`

The whole desired state. Sent by every `write` — once a tick — and immediately by `set_gain`,
`set_torque` and `set_goal_pwm`, so a change does not wait for the next tick.

```json
{"id":42,"method":"cmd","params":{"targets":[0.0, …15],"kp":120,"torque":true,"pwm":null}}
```

| param | type | meaning |
|---|---|---|
| `targets` | 15 × number, rad, **optional** | goal positions in `JOINT_NAMES` order. **Absent until the loop has written once**: the co-processor holds where it is until then |
| `kp` | integer or `null` | position P gain, in the units `robotd` uses for the XL330's Position P Gain. The co-processor maps it to its own servos' gain |
| `torque` | bool or `null` | torque on or off on every joint |
| `pwm` | integer or `null` | duty-cycle cap out of `model::GOAL_PWM_MAX` (885), the motors' ~6 V limit on a 2S pack |

`null` means **not set yet: leave it as it is**. Nothing is a delta: applying the same `cmd` twice
is the same as applying it once, which is why a lost one needs no retransmission. No answer is
expected; the next `state`'s `applied` says it landed. Answer only with an error (§3.2.2) — for
example a target outside a joint's limits, which the co-processor should clamp *and* report.

#### 3.1.3 `reboot`

Reboot one servo, to clear a latched hardware error.

```json
{"id":57,"method":"reboot","params":{"servo":23}}
```

| param | type | meaning |
|---|---|---|
| `servo` | integer | the servo's bus ID (`duck_ipc_proto::JOINT_IDS`) — **not** the request `id` |

The one event rather than state: sent once, never repeated. The servo comes back with its RAM
settings at their defaults; the next `cmd` carries the gain and torque it should have, so nothing
more is needed. Answer: optional `result` `{}`, or an error such as `-32602` for an unknown servo.

### 3.2 Answers (co-processor → host)

Optional, and as late as the co-processor likes. The host never waits for one and acts on none of
them except to log.

#### 3.2.1 `hello` result

```json
{"id":1,"result":{"protocol":2}}
```

| member | type | meaning |
|---|---|---|
| `protocol` | integer | the co-processor's wire version |

Other members — a firmware version, a board name — may be added and are ignored. The firmware in
`coproc-firmware/` adds `firmware` (a string) and `link`, an object of counters for a person
reading what the link has been through, since the board's only port is this one: `rx_bytes`,
`lines`, `garbled`, `overlong`, `partial` (half lines dropped when a new host opened the port),
`errors`, `frames`, `out_overflow`, `rx_peak` (most bytes ever waiting in the USB driver's
receive buffer), `rx_ring_peak` and `rx_ring_full` (the firmware's own receive ring, 8 KB since
firmware 0.5 and 4 KB before: most bytes waiting, times it was full), `tx_dropped` (lines dropped
because the host was not draining), `loop_max_us` with its parts `drain_max_us`, `tick_max_us`,
`pump_max_us`, plus `gap_max_us` (between loop passes) and `rx_isr_max_us` (the receive
interrupt), `rx_size_fixed` (packets whose length the USB driver misreported and the firmware
corrected, §6.2), `connects`, and `fast_cmds`
(`cmd`s read by the firmware's in-place scanner rather than its general JSON parser — every
`cmd` the host sends should be one; the scanner hands any other line to the parser, so a line's
answer does not depend on which read it). The host ignores both; `coproc_tool.py stats` prints `link`. Protocol 2 added
`torque` to `state`; a co-processor on 1 omits it, which the host reads as unknown. A protocol that
differs is **logged and served**, not refused: the frames are named JSON, so a field that really
changed fails to parse on its own and says which.

#### 3.2.2 error

```json
{"id":57,"error":{"code":-32602,"message":"no servo 23"}}
```

| member | type | meaning |
|---|---|---|
| `code` | integer | §3.4 |
| `message` | string | for a person reading the log |

Logged with the request `id` and a running count (the first, then each power of two, so a
co-processor refusing every tick does not flood the journal). An error answer is an answer whatever
its `id`: one with `"id":null` (a parse error, or a request with no usable id, §3.4) or with no `id`
at all is logged and counted the same, without an id.

### 3.3 Notifications (co-processor → host)

#### 3.3.1 `state`

Streamed continuously, at least at the loop's 50 Hz, each one sampled at **one instant** — servos
and IMU together — so positions and orientation describe the same moment.

```json
{"method":"state","params":{"seq":812,"positions":[…15],"velocities":[…15],"currents_ma":[…15],
 "imu":{"gyro":[x,y,z],"gravity":[x,y,z],"quat":[w,x,y,z]},"imu_ready":true,
 "applied":42,"watchdog":"ok","torque":true,"slow":{"volts":7.6,"temps_c":[…15]},"hw":[…15]}}
```

| param | type | required | meaning |
|---|---|---|---|
| `seq` | integer | yes | the co-processor's frame counter, +1 per frame. A repeat is counted as a stale read |
| `positions` | 15 × number, rad | yes | measured joint angles |
| `velocities` | 15 × number, rad/s | yes | measured joint velocities |
| `currents_ma` | 15 × number, mA | no | load magnitude. **Absent is not zero load**: the host reports no load measurement |
| `imu.gyro` | 3 × number, rad/s | yes | angular velocity in the **trunk** frame |
| `imu.gravity` | 3 × number, unit vector | yes | projected gravity in the trunk frame; upright is `[0,0,-1]` |
| `imu.quat` | 4 × number | yes | orientation trunk → world, scalar first `[w,x,y,z]` |
| `imu_ready` | bool | no | the filter has converged. Absent reads as **not yet** |
| `applied` | integer | no | `id` of the last `cmd` applied. More than ten behind the last sent is logged |
| `watchdog` | `"ok"`, `"hold"`, `"limp"` | no | §5's step; the host logs each change |
| `torque` | bool or `null` | no | whether torque is on, as the co-processor last got it onto the bus. `null` is unknown — its boot state (§6.1) and after a servo `reboot`; absent (a protocol 1 co-processor) reads as unknown. Once `applied` reaches the `cmd` that set a torque, a reported torque that disagrees is logged once, and again when they agree |
| `slow.volts` | number, V | no | supply voltage — the robot's only battery measurement |
| `slow.temps_c` | 15 × number, °C | with `slow` | per-joint case temperature |
| `hw` | 15 × integer | no | latched hardware error bits per joint, in the XL330's `Hardware Error Status` layout where a bit has a meaning there |

`slow` about once a second is plenty; the host keeps the last `slow` and the last `hw` until
replaced. The gyro must not be smoothed into a constant: a block that repeats is how a stopped
sampler is noticed.

#### 3.3.2 `hello` notification

```json
{"method":"hello","params":{"protocol":2}}
```

Sent unprompted when the co-processor starts — reset, brown-out, plugged in. It has lost the
desired state; the next `cmd` carries all of it, so the host only logs the restart.

### 3.4 Error codes

| code | meaning | typical cause |
|---|---|---|
| `-32700` | parse error | a line that is not JSON |
| `-32600` | invalid request | JSON, but not a request (no `method`) |
| `-32601` | method not found | a host newer than the firmware |
| `-32602` | invalid params | wrong array length, unknown servo, value out of range |
| `1` | bus error | a servo did not answer the request's transaction |
| `2` | busy | a `reboot` while another is in progress |

`-32700`, and `-32600` for a request without a usable id, are answered with `"id":null`.

The standard codes are JSON-RPC's; positive ones are this link's. The host treats every code the
same — it logs — so a firmware may add its own without a host change.

### 3.5 A session

```text
host → {"id":1,"method":"hello","params":{"protocol":2,"joints":15,"watchdog_hold_ms":100,"watchdog_limp_ms":2000}}
mcu  ← {"id":1,"result":{"protocol":2}}
mcu  ← {"method":"state","params":{"seq":1, …,"imu_ready":false,"watchdog":"ok"}}
host → {"id":2,"method":"cmd","params":{"kp":120,"torque":null,"pwm":null}}          set_gain
host → {"id":3,"method":"cmd","params":{"kp":120,"torque":true,"pwm":null}}          set_torque
host → {"id":4,"method":"cmd","params":{"targets":[…],"kp":120,"torque":true,"pwm":null}}   write, every tick
mcu  ← {"method":"state","params":{"seq":2, …,"imu_ready":true,"applied":4,"watchdog":"ok"}}
   …   host stops — robotd restarting
mcu  ← {"method":"state","params":{"seq":9, …,"applied":4,"watchdog":"hold"}}        after 100 ms
mcu  ← {"method":"state","params":{"seq":98, …,"applied":4,"watchdog":"limp"}}       after 2 s
host → {"id":1,"method":"hello", …}                                                  a new robotd
host → {"id":2,"method":"cmd","params":{"kp":120, …}}                                watchdog → ok
```

The host's `id` starts again at 1 with a new `robotd` process; a co-processor must not take a
smaller `id` as stale, only as a newer host.

## 4. Age instead of lockstep

Because `read` does not wait, the host measures each state's age from when it was received —
not the co-processor's clock — and refuses one older than **60 ms** (three ticks) as a failed read.
The loop already treats a failed read as a tick to skip and a health signal, so a co-processor that
stops streaming is a stale robot, never a robot fed its last pose.

The policy is trained on data of a particular age (`robotd`'s loop says so where it reads). Streamed
state is up to one co-processor period older than a lockstep read, and less regular. **That has to
be measured on the robot before trusting a gait**; if it differs enough from training, the delay
randomisation in `microduck_rl` is where it is absorbed.

The co-processor should stream at least at the loop rate (50 Hz) and stamp `state` from one
sampling instant — servos and IMU together — so positions and orientation describe the same moment.

## 5. The watchdog is the co-processor's

With no acknowledgement on the critical path, only the co-processor can tell that commands have
stopped: a host that crashed, `robotd` restarting, a cable pulled. It owes two steps, with the
durations the host sends in `hello` (defaults in `coproc.rs`):

| without a `cmd` for | the co-processor | reports |
|---|---|---|
| 100 ms (`watchdog_hold_ms`) | stops following targets and **holds where it is** | `"watchdog":"hold"` |
| 2 s (`watchdog_limp_ms`) | **turns torque off** | `"watchdog":"limp"` |

A `cmd` returns it to `ok` — but **torque stays off after `limp`** until a `cmd` carries
`"torque":true`. A new `robotd` sends `torque: null` until someone enables the robot, so a host
that restarts never re-stiffens a robot that went limp, which is the rule `robotd` already keeps.

The host sends a `cmd` on every control tick (50 Hz), including the tick that turns torque on; no
host code path pauses commands once the loop runs. A `hold` while the loop is running therefore
means the host really did stop — a stalled process, a lost link — which is what the watchdog is for,
and not something to mask with a keepalive. (At startup there is no `hold`: the host's first read of
a new link waits up to 50 ms (`FIRST_STATE_WAIT`, half of `watchdog_hold_ms`) for the first `state`,
so its first `cmd` follows `hello` within a few ticks. That wait happens once per link; every later
read returns at once.)

Holding first rides out a lost line or a slow tick without dropping the robot; going limp second
keeps a robot whose host has died from staying stiff and hot. The deadman in `robotd` (intents stop
→ the robot stops) is unchanged and still applies above this.

## 6. What the co-processor owes, in one list

1. Answer the bus: read every servo and the IMU, apply the desired state from each `cmd`.
2. Stream `state` at ≥ 50 Hz with an increasing `seq`, in the units and frames of §3.
3. Fuse orientation and report `imu_ready` honestly; never smooth the gyro into a constant — a
   frozen-looking IMU is how a stopped sampler is detected.
4. Report `applied`, `watchdog`, `torque`, and `slow` about once a second.
5. Implement §5's two steps with the durations from `hello`.
6. Send an unprompted `hello` when it starts.
7. Answer requests it cannot honour with `error`, never with silence that looks like success.

### 6.1 Where this page was silent, and what the firmware decided

The first firmware had to choose in places the list above leaves open. These are now the rules:

- **At boot, torque is unknown and the servos are left alone.** A co-processor that resets mid-walk
  must not drop the robot by switching torque off, nor jerk it by sending goals. The watchdog runs
  from power-on, so with no host the robot still goes limp at `watchdog_limp_ms`. `state` reports
  `torque: null` until a `cmd` sets it.
- **No goal is written while torque is off or unknown**, except immediately before turning it on:
  Feetech servos switch torque on when they receive a goal, so a goal is a torque command.
- **Hold uses a freshly measured pose**, re-measured whenever torque comes back without targets, so
  a robot recovering from `limp` does not snap back to where it was before.
- **A rejected `cmd` changes nothing** — it neither feeds the watchdog nor moves `applied`.
- **A clamped `cmd` is applied and reported:** a target outside a joint's limits, or a `pwm` above
  885, is clamped, applied, and answered with `-32602`.
- **A bad `hello` is all or nothing:** it changes no setting, so the watchdog never runs on one
  duration from the host and one default.
- **Unknown members are ignored, and `targets: null` is treated as absent.**
- **After a servo `reboot`, cached settings are forgotten**, so the next `cmd` writes gain and torque
  again.
- **A parse error is answered with `"id":null`**, the JSON-RPC convention, since there is no `id` to
  echo; the host logs and counts it like any error.
- The firmware streams `state` at **100 Hz**: at exactly 50 Hz the stream beats against the loop's
  own 50 Hz and shows up as repeated `seq`.

### 6.2 The Nano 33 BLE's USB driver misreports received lengths

**The defect.** On the first board (Arduino Nano 33 BLE Sense Rev2, core `arduino:mbed_nano`
4.6.0), mbed's precompiled nRF52840 USB driver takes the length of each packet received from the
host from the USBD's SIZE.EPOUT register when software completes the transfer
(`USBPhyHw::endpoint_read_result` → `nrf_drv_usbd_epout_size_get`). The hardware may have accepted
the next OUT packet by then, and the register describes that one, so a packet is cut short or a
whole one goes missing: a `cmd` arrives 64 bytes short and is refused. The longer the receive
interrupt is delayed, the more often. The driver itself recorded the count its DMA moved, which
`nrf_drv_usbd_ep_status_get` returns. The same race is ArduinoCore-mbed issue #129.

**The evidence** (PR #9, round 3; `coproc-firmware/README.md` has the history). Four ways of reading
USB, each built with and without a correction, on one bare board, 1616 `cmd`s in 30 s each: every
build without it lost 80–99 lines, every build with it lost 0 and corrected 76–94 packets. `robotd`
on the corrected build: 0 refusals over 30 s and three restarts, and `garbled`, `errors` and
`tx_dropped` all 0 while `rx_size_fixed` reached 934.

**The fix.** The sketch's receive callback runs first in the USB receive interrupt, before anything
reads the packet or re-arms the endpoint, and replaces the length USBCDC recorded with the
driver's count. It reaches USBCDC's members by explicit instantiation (no core edit) and needs no
build flag, so every way of building the sketch has it; a core whose members are renamed fails to
compile rather than building without it. `link.rx_size_fixed` (§3.2.1) counts the packets it
corrected: the live evidence that the defect is there and the fix is working. (Round 3 applied the
same correction one call earlier, by wrapping `nrf_drv_usbd_epout_size_get` with a linker flag that
a plain compile and the IDE leave out; the callback reads the same count before the same consumer,
and is what ships. It was benched on the board on 2026-12-01: `bench` for 30 s sent 1616 `cmd`s,
refused 0, `rx_size_fixed` 82; `robotd` for 30 s and three restarts, 0 refused.)

**The rule.** The fix is tied to that driver binary. After any change of the board core — the
version `coproc-firmware/tools/cross_compile.sh` pins as `CORE_VERSION` — re-check on a board:
`coproc_tool.py bench --seconds 30` must show `refused 0`, and `rx_size_fixed` above 0 under that
stress (0 means the driver changed and the fix is idle, which is fine only with `refused 0`; a
refusal means the fix no longer covers the loss). Then `robotd` for 30 s and a restart, with no
`refused a request`.

### 6.3 Status LEDs

The first board shows the link on its LEDs, for a person at the bench; nothing on the wire changes.
The **RGB LED** answers first whether the servos may be stiff, and only then whether a host is
there, so a colour that reads as safe to handle never shows while torque is on or unknown:

| colour | when | means |
|---|---|---|
| green | torque on, watchdog `ok` | following a host's `cmd`s |
| yellow (red and green together) | torque on, watchdog `hold` (or `limp` the bus has not accepted yet); or torque unknown since start | may be stiff, not following |
| red | torque off, a host holds the port open | limp — including after §5's latch while `cmd`s with `torque` null flow |
| blue | torque off, no host holds the port open (DTR low) | limp and alone: a bare board at rest |

`torque` is the firmware's record (`state`'s `torque`). So a board powered up without a host shows
yellow (torque unknown, §6.1) until the watchdog goes limp at `watchdog_limp_ms`, then blue; a host
that stops with torque on shows yellow at `watchdog_hold_ms`, then blue (port closed) or red (port
still held) at `watchdog_limp_ms`.

The **orange LED** shows `cmd`s being applied: a 30 ms flash, at most one every 200 ms, so a
50 Hz stream blinks at 5 Hz rather than looking steadily lit, a single `cmd` flashes once, and a
refused `cmd` does not flash. Together: red with the orange LED blinking is a host commanding with
torque off (`robotd` before `robot init`).

The decision is `coproc-firmware/core/status_led.h`, tested on the host; the sketch maps it to pins
and writes a pin only when it changes. The orange LED is D13, also SPI's SCK: an SPI device on the
board would take it over.

### 6.4 Reading `cmd` lines: the scanner, and what was measured against it

A `cmd` is the line the firmware reads 50 times a second, so its cost decides how much input the
loop can absorb in a burst. The firmware reads the host's `cmd` shape in place
(`coproc-firmware/core/cmd_scan.h`), with ArduinoJson's own number parser, and hands any other line
— or any `cmd` it does not recognise or that is damaged — to ArduinoJson. So a line's answer does
not depend on which path read it; the host tests feed the same normal, odd and damaged lines to
both and require identical answers, `applied`, watchdog and bus traffic. `link.fast_cmds`
(§3.2.1) counts the lines the scanner took.

Instructions per line on a Cortex-M4F (qemu, the board's flags, 2026-12-01), the decode step only:

| parser | 383-byte `cmd` | 195-byte `cmd` |
|---|---|---|
| the scanner (firmware 0.4) | 15.9k | 10.3k |
| ArduinoJson 7.4.2, as 0.3 used it | 30.1k | 22.5k |
| mjson (cesanta, `696969c`), `mjson_find` + `mjson_next` | 2,370k | 641k |
| mjson, one `mjson()` pass with a callback, its fastest use | 547k | 141k |
| the same, with mjson's `double` changed to `float` | 23k | 18k |

**mjson is not used**, for three reasons:

- **Speed.** It parses every number in `double`, which is software on the M4F (about 12k
  instructions for one 19-digit target), re-reads the line for each lookup, and `mjson_next`
  re-tokenises an array from its start on every call. Even a `float` build in its fastest use
  loses to the scanner.
- **Damaged lines.** `mjson_find` returns the same result for "member absent" and "line does not
  parse", and it stops at the member it finds. A `cmd` cut after `targets` would be applied, and
  one cut inside `targets` would be taken as having none and would still feed the watchdog. Today
  both are refused with -32700, which is what §6.2's check counts on. Closing that gap needs a full
  validation pass, which alone costs 3–11 times the scanner's whole decode.
- **No saving.** ArduinoJson still writes `state` and reads `hello` and `reboot`, so mjson would be
  added code, not a replacement. Its `double` `id` also cannot carry a u64 exactly.

On the board, 0.4 against 0.3 under `coproc_tool.py bench` (30 s, 1616 `cmd`s, PR #11): 0 refused,
`fast_cmds` 1616, the longest drain pass 10.9 → 7.3 ms, the receive ring's peak 3899 → 3264 bytes
(of the 4 KB ring both had; both runs followed `check` without a reboot, and `link`'s peaks count
from boot, so they include the checker's traffic — on a fresh boot, 0.5's peak is one burst,
~1900 bytes). Not the full 2.4 times the instruction counts promise, because a drain
pass also pays for the USB interrupts that land during it. That time, not parsing, is what fills
the ring now, so firmware 0.5 doubles the ring to 8 KB as margin; the drain's per-pass budget stays
2 KB, since it bounds how long a pass delays the watchdog's tick (`coproc-firmware/README.md`,
"Receive headroom").

## 7. Not covered yet

- `servo_identity` and the impact guard are `None` from this backend; neither is needed to walk.
- `robotd` has no `[bus]` key for this; `--coproc` on the command line (a systemd drop-in on a
  robot) is the switch until it earns one.
- The firmware's hardware drivers: the Feetech HD-1910 bus and BMI270 fusion are stubs; the
  sketch runs on a bare board with fakes for both. `coproc-firmware/README.md` tracks them.
- The measurement §4 asks for.
- The firmware's `torque` is its record of what the bus last accepted, not a value read back from
  the servos; the HD-1910 driver can read it back.
