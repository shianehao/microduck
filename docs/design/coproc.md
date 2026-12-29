# The co-processor backend — a microcontroller owns the bus

Status: draft · Date: 2026-11-29 · Updated: 2026-12-02 (firmware 0.8: the BMI270 by default;
`bus.coproc`; the co-processor in `robot.health`; firmware 0.9: the fakes name themselves, §3.2.1;
firmware 0.10: a hello answer that does not fit degrades, §6.1; firmware 0.11: the bus driver's
diagnosis of lost answers, §6.5; firmware 0.12: the board's own receive path for the bus, §6.5;
firmware 0.13: the CPU meter, §6.7; Updated: 2026-12-03, protocol 3 and firmware 0.14: `state`'s
`age_us` and the age measurement, §3.3.1 and §4; firmware 0.15: frames paced by the BMI270's
data-ready, servos and IMU at one instant, §4 and §6.6; Updated: 2026-12-03, protocol 4 and firmware
0.16: the `stats` request and `bus.present`, §3.1.4 and §3.2.1; firmware 0.17: a long answer
costs no frame and no IMU sample, §6.1; Updated: 2026-12-04, protocol 6 and firmware 0.22: a
`hello` opens a session, `present` and `write`, §3.1.1)

A fourth implementation of `duck_control::io::RobotIo`, beside `DynamixelIo` (the bus on the
board's own UART), `RemoteIo` (a body in MuJoCo, [`simulation.md`](simulation.md)) and `FakeIo`.
Here a **microcontroller owns the servo bus and the body IMU**, fuses orientation itself, and talks
to `robotd` over one serial link. `duck-control/src/coproc.rs` is the host half;
[`coproc-firmware/`](../../coproc-firmware/README.md) is the co-processor half — a portable C++ core,
its host tests, an Arduino sketch, and a fake co-processor and conformance checker. This page is
what the co-processor owes; the firmware implements it.

Selected by `bus.coproc = "<port>"` in `robotd.toml` (and `bus.coproc_baud`), or for one run by
`robotd --coproc <port> [--coproc-baud <baud>]`, which overrides it; wired the way `--sim` is, and
`--fake` or `--sim` still win over both. Empty, the default, is no co-processor. `robotd init`
drives the Dynamixel bus itself, so on a co-processor robot it refuses and names
`robotctl robot init` instead.

The `hello`'s `bus.driver` also tells `robotd` the **servo family** (a Feetech driver is the
HD-1910, `fake` is unknown), which gates a policy's `robot.servos` and picks the HD-1910 `gain` and
`action_scale` presets; `[bus] servos` overrides it. [`policy-manifest.md`](../policy-manifest.md)
owns the rule.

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
point. The host's reader keeps a partial line across its port's 5 ms read timeouts, since the
firmware can take several loop passes to get one line out; only a line past 8 KB without its
newline is dropped, up to the next newline, and counted once. `robotd` warns about unreadable lines
at the 1st, 2nd, 4th, 8th… and logs every one at `debug` (`RUST_LOG=duck_control::coproc=debug`):
its length and its first and last 48 bytes, escaped, so a line missing its start or its middle
shows as such; an overlong line is logged with its full length when its newline comes. The host flushes the port's input when it opens it, so frames buffered before it started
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
| [`stats`](#314-stats) | request | every 5 s, from the first second of a link | — |
| [`hello` result](#321-hello-result) | answer | to `hello` | records the protocol; logs a mismatch; keeps the rest for `robot.health` |
| [`stats` result](#323-stats-result) | answer | to `stats` | keeps the newest, with when it arrived, for `robot.health` |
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

Sent once on every new link, before anything else — and only then: the host never sends one to
refresh what the answer reports (§3.2.1).

```json
{"id":1,"method":"hello","params":{"protocol":6,"joints":15,"watchdog_hold_ms":100,"watchdog_limp_ms":2000,"write":true}}
```

| param | type | meaning |
|---|---|---|
| `protocol` | integer | the host's wire version (`coproc::PROTOCOL`, currently 6) |
| `joints` | integer | how many joints every array carries (15) |
| `watchdog_hold_ms` | integer | §5: hold after this long without a `cmd` |
| `watchdog_limp_ms` | integer | §5: torque off after this long without a `cmd` |
| `present` | integer, a bit per joint, **optional** | protocol 6: the joints this session reads and writes, in `JOINT_IDS` order. Only narrows the build's (`COPROC_FEETECH_PRESENT`): a bit outside it is `-32602`. Absent: the build's |
| `write` | bool, **optional** | protocol 6: this session may write. Absent or `false`: read-only. `true` on a build compiled read-only (`COPROC_FEETECH_READ_ONLY=1`) is `-32602`, naming why |

The co-processor should adopt the watchdog durations it is given rather than its own, so the numbers
live in one place. A `hello` is all or nothing (§6.1): one refused for any param changes no setting,
the session included. Answer: [§3.2.1](#321-hello-result).

**The session** (protocol 6, firmware 0.22). Each `hello` opens one, and a new `hello` replaces it
whole: the joints it drives (`present`) and whether it writes (`write`). The build's switches are
its bounds, never widened by a host. What the session does not drive is neither read nor written —
reads, the control read-back (`ctl_known`, `torque_read`), torque, goals, gain and torque limit — and
reads 0 in `state`, as a joint the build does not drive always has. A read-only session gets exactly
a read-only build's refusals: goals, torque on, gain and torque limit are refused without a byte
sent (counted in `bus.refused`, the `cmd` answered code 1 with a message naming the session), while
torque off and `reboot` still go out and the `cmd` is still applied — it feeds the watchdog and
moves `applied`. The `hello` result and `stats` report the session in `bus.present` and
`bus.writable` (§3.2.1); `bus.driver` stays the build's name (`feetech read-only` for a build that
can never write), so a tool reads the mode from `writable` without parsing names.

- **A `hello` that changes the session turns torque off first** on every joint the session before
  it drove, then adopts the new one; the core's torque is then off, as after `"torque":false`, and
  the next `cmd` re-sends gain and limit to the new session's joints. Otherwise a joint dropped from
  `present` would keep its torque out of every later write's reach, the watchdog's limp included,
  and a session that dropped `write` could not command a joint left stiff. If the torque off cannot
  be queued, the `hello` is answered code 1 and nothing changes. A `hello` that repeats the session —
  a `robotd` restarting — leaves torque as it is, as every `hello` before 0.22 did, so a standing
  robot is not dropped by its host's restart (§5).
- **Before any `hello`, the session is the build's own**: every joint it drives, writable as built —
  what every firmware before 0.22 drove. A board that restarts under a host that kept the port
  (§3.3.2: the host sends no new `hello`) is driven as before.
- **`robotd` sends `"write":true` and no `present`**: it drives the robot, every joint the build has.
  Its first `hello` after a boot therefore repeats the build's session and touches no torque.
- **A host that sends neither field is served read-only**, whatever protocol it declares — an old
  (protocol 5) `robotd` included: it is answered, streamed to and its `cmd`s applied, and every
  write is refused with that reason; it logs the protocol mismatch from the answer (§3.2.1). The
  firmware does not branch on the host's `protocol`: one user and one robot, so a version
  difference is not designed around but named — **firmware 0.22 needs a `robotd` on protocol 6 to
  walk: update `robotd` (a release carrying protocol 6, [`updater-design.md`](updater-design.md)) before flashing 0.22**. Honouring
  `protocol` ≤ 5 as writable would have been the smaller surprise for an old `robotd`, but it would
  make every hello that forgets `write` writable again whenever it also says an old number, which is
  the guard this exists for; read-only fails safe and says why.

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

#### 3.1.4 `stats`

The board's counters, now: the same `link`, `bus`, `imu` and `cpu` objects as `hello`'s result
(§3.2.1), and nothing else. Since protocol 4, firmware 0.16.

```json
{"id":91,"method":"stats"}
```

`params` is not read: absent, `{}` or anything an object. **It changes nothing.** Unlike `hello` it
adopts no watchdog duration, records no host protocol and does not touch the input; the watchdog,
`applied`, the desired state and the torque latch are what they were. It is also a reading that
costs the loop: the answer is the longest line the firmware writes (1.5–2.5 KB), so a host sends it
rarely. **Since firmware 0.17 the answer comes right after the board's next `state` frame**, not as
the request is read — at most a frame period late, one answer a frame — so that it costs no frame
and no IMU sample (§6.1); up to four requests may wait, and a fifth is answered at once with error
`2` (busy). A request whose answer has not gone when a new host opens the port is forgotten. `robotd` sends it every **5 s** (first one a second
after the link opens): a counter a few seconds behind is as useful to a person as a live one, and
one answer in 5 s is some 0.5 KB/s of a link that carries ~70 KB/s of `state` already. It is a
request with an `id` like any other, so the answer is optional and late (§3), the host never waits
for it, and a lost one is made up by the next. Answer: [§3.2.3](#323-stats-result). A firmware
before 0.16 answers `-32601` (§3.4), which the host reads as "this board has no `stats`": it says so
once at `info`, asks no more on that link (an unprompted `hello` — a restart, maybe new firmware —
makes it ask again), keeps showing the `hello` snapshot, and counts that answer as no refusal.

### 3.2 Answers (co-processor → host)

Optional, and as late as the co-processor likes. The host never waits for one and acts on none of
them except to log.

#### 3.2.1 `hello` result

```json
{"id":1,"result":{"protocol":5}}
```

| member | type | meaning |
|---|---|---|
| `protocol` | integer | the co-processor's wire version |

Other members — a firmware version, a board name — may be added and are ignored. The firmware in
`coproc-firmware/` adds `firmware` (a string) and `link`, an object of counters for a person
reading what the link has been through, since the board's only port is this one: `rx_bytes`,
`lines`, `garbled`, `overlong`, `partial` (half lines dropped when a new host opened the port),
`errors`, `frames`, `out_overflow` (lines dropped whole because they did not fit `MAX_OUT_LINE`
or the arena), `rx_peak` (most bytes ever waiting in the USB driver's
receive buffer), `rx_ring_peak` and `rx_ring_full` (the firmware's own receive ring, 8 KB since
firmware 0.5 and 4 KB before: most bytes waiting, times it was full), `tx_dropped` (lines dropped
because the host was not draining), `loop_max_us` with its parts `drain_max_us`, `tick_max_us`,
`pump_max_us`, plus `gap_max_us` (between loop passes) and `rx_isr_max_us` (the receive
interrupt), `rx_size_fixed` (packets whose length the USB driver misreported and the firmware
corrected, §6.2), `connects`, `fast_cmds`
(`cmd`s read by the firmware's in-place scanner rather than its general JSON parser — every
`cmd` the host sends should be one; the scanner hands any other line to the parser, so a line's
answer does not depend on which read it), and since firmware 0.15 `frames_paced` (of `frames`,
those the IMU's data-ready started, §4), and since firmware 0.17 what the long answers cost (§6.1):
`answer_us` (the time the previous `hello` or `stats` answer took the loop, formatting through
queueing, µs — an answer cannot carry its own), `answer_max_us` (the longest since boot) and
`tx_frame_max_us` (the longest a `state` line waited in the board's USB queue, queued to its last
byte handed to USB; 0 on a link that does not measure it, the pty). Since firmware 0.6 a build with a real servo bus
driver adds `bus`, that driver's counters (§6.5): `driver`, `cycles`, `replies`, `timeouts`,
`bad_checksum`, `bad_frames`, `echo_seen`, `queue_full`, `refused`, `reboots`, `cycle_max_us`,
`poll_max_us`, and `stale` (a bit per joint with no fresh reading); since firmware 0.16 also
`present`, the joints the driver reads, a bit per joint in `JOINT_IDS` order (the fake servos have
all fifteen, `0x7FFF`; the Feetech driver has `COPROC_FEETECH_PRESENT`, which is `0x1000` on the
one-servo bench). A host that wants a per-joint figure — a temperature mean, a hottest joint —
counts only these, and a joint that is not present reports 0.0 in `state`, which is not a reading.
Since firmware 0.22 (protocol 6) `present` is the session's, which a `hello` may have narrowed from
the build's (§3.1.1), and `bus` adds `writable` (bool): whether the session may write — the hello's
`write`, and `false` on a read-only build whatever was asked. `robotd` logs a `writable` of `false`
once, so the refusals that follow have a reason, and keeps nothing else of it.
A firmware that sends no `present` leaves the host guessing from a reading of exactly 0.0, which
it keeps as the fallback. Since firmware 0.11 the Feetech
driver adds its diagnosis of lost answers, whose meaning §6.5 owns: `bad_echo`, `bad_short`,
`bad_long`, `bad_id`, `bad_len`, `bad_dup` (`bad_frames` by reason; they add up to it),
`junk_bytes`, `cut`, `late_bytes`, `late_packets`, `late_us_max`, `deadline_us`, `first_us_min`,
`first_us_max`, `first_us_hist` (six counts), `done_us_min`, `done_us_max`; and from the board's
port `rx_bytes` and `rx_overflow`, then, when the port counts in hardware, `uart_rx_bytes`,
`uart_overrun`, `uart_framing` and `uart_break` (a port that cannot count sends none of its members
rather than zeros). Since firmware 0.18 the Feetech driver adds what it reads back of the servos'
control registers (§6.5): `ctl_reads` and `ctl_replies` (the read-back transactions and their
answers), `ctl_known` and `torque_read` (a bit per joint: read back since the last control write,
and holding torque on), `ctl_mismatch` (a bit per joint whose Kp, Kd, Ki, torque limit or torque
differs from what the driver last sent), and, once one joint is known, `kp_read`, `kd_read` and
`limit_read` — that first known joint's register 50, 51 and 48 as it holds them. Since firmware 0.7 a build
with the BMI270 driver adds `imu` (§6.6): `driver`, `state` (`running`, `failed`, or the start-up
step it is on), `last_error` (why the last start-up failed or running stopped), `ready`,
`ready_ms` (from the driver's first step to the first `ready`), `init_ms` (the last start-up that
succeeded), `init_attempts`, `init_failures`, `restarts`, `reads`, `samples`, `duplicates`,
`missed`, `i2c_errors`, `saturated`, `still_windows`, `read_max_us`, `step_max_us`, `chip_id`,
`internal_status`, `cross_sense` and `bias` (rad/s, trunk frame); since firmware 0.15 also the
pacing by its data-ready pin, whose meaning §6.6 owns: `drdy` (`"paced"`, `"waiting"`,
`"free (no edge)"`, `"off"` in a build without pacing, `"no capture"`), `drdy_edges`,
`drdy_mismatch` and `drdy_skew_us_max`; since firmware 0.19 the port the BMI270 is read through,
whose meaning §6.6 owns: `i2c` (`"twim"`, `"twim unavailable"`, or `"wire"` for mbed's Wire1),
`xfer_max_us`, and with the TWIM `twim_errors`, `twim_timeouts` and `twim_recoveries` — and
`read_max_us` there means the loop's share of a read, not the read. Since firmware 0.9 the fakes
report themselves too, with `driver` `"fake"`: the fake servo bus sends `bus` (`cycles` its joint
reads, every other counter 0), the fake IMU sends `imu` (`state` `running`, `ready`, and `reads`
and `samples` its reads). **`driver` is how a host tells a fake from hardware** — the firmware
string's markers are for a person, and a plain build names none — so it is the one field that is
more than a counter: a `bus.driver` of `"fake"` says the voltage, temperatures and joint readings
in `state` are made up (7.6 V and 30 °C), an `imu.driver` of `"fake"` that the trunk is. A
firmware before 0.9 sends neither member from its fakes, and the host then reads the driver as
unknown, not as fake. Since firmware 0.13 a build that runs the CPU meter adds `cpu`, where the
loop's time goes, whose meaning §6.7 owns: `clock`, `passes`, `us` and `min_ns` (an array each,
one entry per loop stage), and where the platform has them `rx_isr_us`, `rx_isrs`, `os_uptime_us`
and `os_idle_us`; a build that does not measure sends no `cpu`. `coproc_tool.py stats` prints
`link`, `bus`, `imu` and, over a run, `cpu` as percentages. The host neither keeps nor shows `cpu`,
and `PROTOCOL` did not move for it: an added member of this result is ignored by every host
(above).

**What the host does with them: shows them, nothing else.** It acts on none of the four. It keeps
`firmware` and a subset of the counters — `link`'s `garbled`, `errors`, `overlong`,
`rx_size_fixed`, `tx_dropped`, `out_overflow`, `rx_ring_peak`, `rx_ring_full`, `loop_max_us`,
`connects`; `bus`'s `driver`, `cycles`, `timeouts`, `bad_checksum`, `bad_frames`, `queue_full`,
`refused`, `stale`, `present`, and the read-back members above (`ctl_reads`, `ctl_replies`,
`ctl_known`, `torque_read`, `ctl_mismatch`, `kp_read`, `kd_read`, `limit_read`); `imu`'s `driver`,
`state`, `last_error`, `ready`, `samples`, `missed`, `i2c_errors`, `init_failures`, `restarts`, `saturated` — with when they arrived, and `robot.health`
carries them as `coproc` (`duck_ipc_proto::CoprocHealth`, API 73; API 74 added §4's `ages`; API 76
the live counters and `present`; API 77 the read-back, below) beside what the host counts on
the link itself: lines it could not read, refusals, unprompted `hello`s, links opened. Each member
is read on its own and every field is optional: a firmware without them, or with a member whose
shape changed, costs that member and nothing else. `robotctl health` prints them and says, in a
`check:` line, what is worth a look (`CoprocHealth::concerns`; never `healthy`). A fake named in
`driver` (`CoprocHealth::bus_is_fake`, `imu_is_fake`) is marked where its numbers are shown — `bus`,
`battery` and `motors` read `(fake bus)`, `imu` reads `(fake IMU)` — and is not a concern: a bench
is not a fault, and the verdict does not change. `slow.torque_read` (§3.3.1) is not a counter and is
not part of the snapshot: `coproc.torque_read` is the newest `slow`'s mask, `torque_read_age_ms` how
long ago it arrived, and `torque_read_agrees` whether it agrees with the torque the board's latch
reports (a mask with any joint on reads as on). All three are absent while the firmware sends none —
unknown, not off. They are not in `concerns` and do not reach `healthy`, but `robot.enable` judges
them at the one moment that matters (§7): a fresh mask that says a present joint holds no torque
while the latch says the robot is torqued refuses the start of walking, and the same condition on
two fresh `slow`s in a row stops a walk in progress. `robotctl health` prints `torque read back: on 0x1000 (agrees, 0.3 s ago)`, says
`DISAGREES` when it does not, and a `ctl` line with the bus' read-back members. The snapshot's age
is told to the second under a minute (`just now` only for the first two).

**The `hello` answer is a snapshot, and is never refreshed by another `hello`.** Counted from the
co-processor's boot, read once when the link opened. Re-sending `hello` would change nothing on
today's firmware — the same durations, all or nothing (§6.1) — but §3.1.1 says once per link, a
co-processor may take a `hello` as a new host, its result is the longest line the firmware writes,
formatted inside the loop that runs the watchdog, and `robot.health` is polled by whoever likes, as
often as they like. The live counters are the `stats` request's (§3.1.4, §3.2.3); this snapshot is
what health shows only on a firmware before 0.16, or before the first answer. Protocol 2 added
`torque` to `state`; a co-processor on 1 omits it, which the host reads as unknown. Protocol 3
(firmware 0.14) added `age_us` to `state` (§3.3.1); a co-processor on 2 omits it, and the host
then measures only its own part of §4's ages. A host on 2 ignores `age_us`. A protocol that
differs is **logged and served**, not refused: the frames are named JSON, so a field that really
changed fails to parse on its own and says which. Protocol 4 (firmware 0.16) added the `stats`
request and `bus.present`; a co-processor on 3 answers `stats` with `-32601` and sends no `present`,
and a host on 3 never sends `stats` and ignores `present`. Protocol 5 (firmware 0.18) added
`slow.torque_read` (§3.3.1) and the `bus` read-back members above; a co-processor on 4 sends
neither, which the host reads as unknown, and a host on 4 ignores both. Protocol 6 (firmware 0.22)
added the session (§3.1.1): `hello`'s `present` and `write`, and `bus.writable`; a co-processor on 5
ignores both params and drives as built, and a host on 5 sends neither and is served read-only — the
one skew that costs more than a field, named in §3.1.1 with its install consequence.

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

#### 3.2.3 `stats` result

```json
{"id":91,"result":{"link":{…},"bus":{…,"present":4096},"imu":{…},"cpu":{…}}}
```

The members §3.2.1 describes — `link`, `bus`, `imu`, `cpu`, each present as in a `hello` result
from the same build at the same moment — and no `protocol` or `firmware`: the host has those from
`hello`, and every byte saved is a byte the loop does not format. It degrades as `hello`'s answer
does (§6.1) — without `bus`, `imu` and `cpu` if the line would not fit, then without anything,
`{}` — and is never written cut; the smaller answer's `link.out_overflow` counts what did not fit.

**What the host does with it: shows it.** It keeps the newest `stats` result's `link`, `bus` and
`imu` (the same subset §3.2.1 lists) with the time it arrived, and `robot.health` carries them
instead of the `hello` snapshot: `coproc.counters_live` is `true` and `counters_age_ms` is the
newest answer's age (at most a few seconds, one `stats` period plus the link and the 1 s health
sample). The three sections come from one source, never a mixture whose age would be neither's;
only `bus.present`, which does not change within a run, may fall back to `hello`'s when a cut-down
answer omits it. `robotctl health` says `live from the board (as of 3 s ago)` where it said `as it
reported when the link opened (N minutes ago)`, which it still says for the snapshot. An unprompted
`hello` (a restart) resets the board's counters: the next answer shows them counting from the new
boot, and health says the board restarted.

### 3.3 Notifications (co-processor → host)

#### 3.3.1 `state`

Streamed continuously, at least at the loop's 50 Hz, each one sampled at **one instant** — servos
and IMU together — so positions and orientation describe the same moment.

```json
{"method":"state","params":{"seq":812,"positions":[…15],"velocities":[…15],"currents_ma":[…15],
 "imu":{"gyro":[x,y,z],"gravity":[x,y,z],"quat":[w,x,y,z]},"imu_ready":true,
 "applied":42,"watchdog":"ok","torque":true,"slow":{"volts":7.6,"temps_c":[…15]},"hw":[…15],
 "age_us":{"servo":7215,"imu":2390,"cmd":3104}}}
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
| `slow.torque_read` | integer, a bit per joint | no | torque enable (register 40) **as the servos hold it**, read back (§6.5; protocol 5, firmware 0.18): bit *j* set is joint *j* holding torque. Sent only when every present joint has been read back since the last control write — absent is unknown, not off. The host keeps it (`CoprocIo::read_back_torque`) and logs once when two `slow`s running disagree with `torque` for the present joints, and again when they agree; `robot.health` carries it (§3.2.1, API 77) |
| `hw` | 15 × integer | no | latched hardware error bits per joint, in the XL330's `Hardware Error Status` layout where a bit has a meaning there |
| `age_us.servo` | integer, µs | no | how old the **oldest** present servo reading in this frame is as the line goes to the link: from its sampling instant (§4) to emission, on the board's clock |
| `age_us.imu` | integer, µs | no | the same for the IMU sample the orientation was last updated with. Absent while the IMU has no sample (starting, restarting, failed: `imu_ready` false) |
| `age_us.cmd` | integer, µs | with `applied` | time from applying the `cmd` named in `applied` to emitting this frame, so the host can take the board's own time out of a round trip (§4) |

`slow` about once a second is plenty; the host keeps the last `slow` and the last `hw` until
replaced. The gyro must not be smoothed into a constant: a block that repeats is how a stopped
sampler is noticed.

`age_us` (protocol 3, firmware 0.14) is **relative to emission**, so no clock is shared: every
number is a difference on one clock, and the host never compares the board's time with its own.
It is the last member, added after the rest of the frame is formatted — the costliest part of a
frame on the board (~1.4 ms through firmware 0.19, ~0.15 ms since 0.20, §6.6) — just before the
line is queued for USB; what still lies ahead (the queue, USB,
the host's reader) is the link's transit, which §4 bounds. Each part is a sum of two differences: the
driver's account of its reading's age when the core took it, on the driver's own clock (the bus's
TIMER3; the I2C port's `micros()`, which is that same TIMER3 since firmware 0.15 when the
data-ready paces, §6.6), and the core's time from taking it to emitting, on its own.
Always sent, not behind an option: three integers, 30–45 bytes on a 300–750-byte line (the worst
case grew 692 → 750 bytes, `test_state_json`), about 4 KB/s at 100 Hz on a USB link that carries
~70 KB/s of `state` already; a hello option would have been one more thing a bench forgets to set
before the measurement it was for. The fakes report their synthesis: a reading made as it is read
is 0 µs old when taken, so their ages are the core's time to emission.

#### 3.3.2 `hello` notification

```json
{"method":"hello","params":{"protocol":6}}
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
| `2` | busy | a `reboot` while another is in progress; a fifth `stats` while four wait (0.17) |

`-32700`, and `-32600` for a request without a usable id, are answered with `"id":null`.

The standard codes are JSON-RPC's; positive ones are this link's. The host treats every code the
same — it logs — so a firmware may add its own without a host change.

### 3.5 A session

```text
host → {"id":1,"method":"hello","params":{"protocol":6,"joints":15,"watchdog_hold_ms":100,"watchdog_limp_ms":2000,"write":true}}
mcu  ← {"id":1,"result":{"protocol":6,"bus":{…,"present":32767,"writable":true}}}
mcu  ← {"method":"state","params":{"seq":1, …,"imu_ready":false,"watchdog":"ok"}}
host → {"id":2,"method":"cmd","params":{"kp":120,"torque":null,"pwm":null}}          set_gain
host → {"id":3,"method":"cmd","params":{"kp":120,"torque":true,"pwm":null}}          set_torque
host → {"id":4,"method":"cmd","params":{"targets":[…],"kp":120,"torque":true,"pwm":null}}   write, every tick
mcu  ← {"method":"state","params":{"seq":2, …,"imu_ready":true,"applied":4,"watchdog":"ok"}}
host → {"id":5,"method":"stats"}                                                     every 5 s
mcu  ← {"id":5,"result":{"link":{…},"bus":{…,"present":4096},"imu":{…},"cpu":{…}}}   late is fine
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

The policy is trained on data of a particular age (`robotd`'s loop says so where it reads; the
training randomises 15–30 ms of delay, [`hd1910-policy.md`](../ideas/hd1910-policy.md) §1). Streamed
state is up to one co-processor period older than a lockstep read, and less regular. **That has to
be measured on the robot before trusting a gait**; if it differs enough from training, the delay
randomisation in `microduck_rl` is where it is absorbed.

The co-processor should stream at least at the loop rate (50 Hz) and stamp `state` from one
sampling instant — servos and IMU together — so positions and orientation describe the same moment.
Through firmware 0.14 it could not quite: the servos were read every 10 ms and the IMU every 4 ms on
their own schedules, and a frame carried the newest of each, 0–8 ms apart and drifting (§4.3
measured 2.3 ms typically, 7.8 at most). `age_us` says how far apart they are.

**Since firmware 0.15 the BMI270's data-ready paces the frame** (`COPROC_IMU_DRDY_PACING`, on by
default; §6.6 owns the pin, its capture and the fallback). The chip makes a sample every 5 ms on its
own clock and raises INT1; the board stamps the edge in hardware. On every second edge
(`IMU_SAMPLES_PER_STATE` = 2: 200 Hz over a 100 Hz stream) the loop, seeing it, first starts the
servo sync read — before the IMU's own ~0.6 ms I2C read, while the servos answer into the
receive ring by themselves — then starts the IMU's read (since 0.19 on the bus by itself while the
loop runs; Wire1 blocked for ~1.3 ms), and the frame for that instant is emitted once the servo
answers are in or the read's deadline has passed and the IMU's sample is in. So:

- **The IMU's instant is the edge's captured time** (the data-ready marks the sample; nothing is
  subtracted), in place of 0.14's account from the sensor time's phase — which the firmware still
  computes and reports the edge against (`imu.drdy_skew_us_max`).
- **The servos' instant is unchanged — the end of the sync read's request — and is now the edge
  plus the loop's notice plus the request**: 90 µs of transmit for one servo, 230 µs for fifteen.
  `|servo − imu|` is that, ~0.1–0.25 ms, where 0.14 had 0–8 ms (host-tested on simulated chip and
  servos: 90–138 µs for one, 230–278 µs for fifteen, with a 50 µs loop).
- **The stream stays 100 Hz**, now on the BMI270's oscillator rather than the board's crystal; the
  frames are every 10 ms give or take the loop's notice.
- **Nothing waits.** A frame waiting for its servo read is a flag the loop checks each pass: the
  watchdog runs, a `cmd` is applied as it arrives, writes queue as before (§6.5). A read whose
  answers do not all come ends at its deadline as before; a period is the most a frame waits.
- **The 10 ms schedules become backstops.** The core's frame timer fires only if no paced frame came
  for a period plus 5 ms (`pacedBackstopMs`), and the bus driver's own read schedule (§6.5) steps
  back the same way after a requested read. While the IMU is starting, absent, failed, built without
  pacing, or its pin gives no edge, no edge comes and both run as in 0.14 — frames still flow, with
  `imu_ready` false where the IMU is not running (§6.6). The handover either way is a frame at most
  15 ms after the last.

`link.frames_paced` counts the frames an edge started; `imu.drdy` says whether the pacing is on.

### 4.1 What is measured

A reading's age when a tick uses it, from its **sampling instant**, is three parts:

| part | where | measured by |
|---|---|---|
| **board** | sampling instant → the frame's line queued for the link | the co-processor: `state`'s `age_us.servo`, `age_us.imu` (§3.3.1) |
| **link** | queued → parsed by `robotd`'s reader: the board's USB queue, USB, the kernel, the reader thread | bounded by the round trip, below |
| **wait** | parsed → read by the tick | `robotd`: the age `read` already checks against 60 ms |

The **sampling instant** is, for the servos, the end of the sync read's request — the moment every
servo on the line had been asked; a servo answers from 17–66 µs later (§6.5), and the k-th of fifteen
about k answers later, so the age errs old by at most that. For several joints the oldest is
reported. For the IMU it is when the BMI270 made the sample: paced (firmware 0.15, above), the
data-ready edge's time as the board captured it; otherwise the end of the data read less the
sensor time's phase within the 5 ms sample period (`time mod 128` counts of 39.0625 µs — the data
registers update as bit 7 of the 25.6 kHz count toggles, §6.6), never earlier than the previous
data read began (that read took the sample before). The chip's filter delay (performance mode,
`normal` bandwidth) is not in it; neither is the servo's own position filter.

**The link's transit has no shared clock to be measured by, so it is bounded.** Every `cmd`'s send
time is kept (taken before the write: the board may apply it before the write returns), and the
first frame reporting it in `applied` gives `round trip = received − sent − age_us.cmd`: the link in
both directions, with the board's time between applying and emitting taken out. Host → board
includes the time the line waits in the board's receive ring for the loop; board → host the time
the frame waits in the board's USB queue. One direction is at most the round trip; half of it is
the estimate, exact when the two directions are alike.

`robotd` (`duck_control::coproc::CoprocIo`) keeps, since the link opened, per read that returned a
state: the board's `servo` and `imu` ages of the frame used, `|servo − imu|`, the `wait`, and
`servo_used` / `imu_used` (board + wait); per frame: the link's `round_trip` (once per `cmd`) and the
frames' `arrival` spacing. Each is a fixed histogram — 0.1 ms buckets to 10 ms, 1 ms to 100 ms —
with exact min, mean and max, a few additions a read. A frame read by two ticks counts twice (it is
what both used) and as a repeat. `robot.health` carries them as `coproc.ages`
(`duck_ipc_proto::CoprocAges`, API 74), live, refreshed once a second with the slow sensors; they
are reported and never judged.

### 4.2 How to read it

`robotctl health` prints, below the co-processor's snapshot:

```text
ages, ms p50 / p95 / p99 / max, of what robotd's ticks used over this link's 5 min (15000 reads, 3 repeated):
servo  at use 12.4 / 18.5 / 19.5 / 21.5 = board 7.8 / 9.9 / 10.0 / 10.2 + wait 4.1 / 9.0 / 9.8 / 12.0 + link ~0.5 (≤ 1.0)
imu    at use 6.9 / 12.5 / 13.5 / 15.5 = board 2.3 / 4.1 / 4.5 / 5.0 + wait 4.1 / 9.0 / 9.8 / 12.0 + link ~0.5 (≤ 1.0)
       |servo − imu| 5.5 / 7.0 / 8.0 / 9.0 (0: one sampling instant)
link   round trip 1.0 / 2.1 / 3.0 / 4.2 (one way is at most this)
frames every 10.0 / 11.2 / 12.0 / 21.0 (mean 10.0)
```

(an illustration of the layout, not a measurement). **at use** is `servo_used` with the link's
estimate — half the median round trip — added to each percentile; the bound adds the whole median
instead. Compare **at use** with the delay the policy was trained on (15–30 ms): its p50 is the
delay the policy mostly sees, p95–max how far it strays; the spread between p50 and p99 is the
regularity a fixed training delay does not model. `|servo − imu|` says how far §3.3.1's "one
instant" is from true. `frames` should read 10 ms at the firmware's 100 Hz; a long tail there is
the stream, not the loop. A bus or IMU marked fake has its synthesis as its board age, so only the
wait and the link are real. A firmware before 0.14 sends no `age_us`: the board's parts read as
not reported, and the wait and the link (the round trip needs `age_us.cmd`, so not that either)
are all there is. `coproc_tool.py ages` prints the board's half without `robotd`
(`coproc-firmware/README.md` has the bench recipe).

By design, before any measurement: the servo reading is up to one read period (10 ms) plus a read
old when a frame leaves, ~5 ms on average; the IMU up to ~4 ms plus the 4 ms read period; the
100 Hz stream against the 50 Hz loop adds a wait of 0–10 ms, ~5 ms on average. Paced (0.15), a
frame leaves once the servos have answered — ~0.4 ms after the edge for one servo, ~4–5 ms for
fifteen, or after the IMU's I2C read if that is longer — so both board ages are about that, and
`|servo − imu|` is the request's ~0.1–0.25 ms.

### 4.3 Bench result

2026-12-03, one HD-1910 (ID 12) at 5 V, `microduck-coproc/0.14 usbfix feetech-ro` built
`COPROC_FEETECH_PRESENT=0x1000`, `robotd --no-policy` with `[bus] coproc`, idle for 5 minutes
(15401 ticks: 1 repeated read, 1 stale IMU read, 0 unreadable). The bus answered every read.

| at use, ms | p50 | p95 | p99 | max | board part (p50 / max) | wait (p50 / max) |
|---|---|---|---|---|---|---|
| servo | 16.1 | 17.1 | 18.1 | 25.2 | 7.8 / 12.3 | 5.6 / 14.9 |
| IMU | 13.1 | 17.1 | 18.1 | 22.3 | 5.3 / 9.7 | 5.6 / 14.9 |
| \|servo − IMU\| | 2.3 | 5.6 | 6.9 | 7.8 | | |

The link is ~2.1 ms one way (half the round trip: 4.2 / 5.9 / 6.1 / 13.9 ms under `robotd`, 2.8 ms
p50 from `coproc_tool.py ages --stream` alone); frames came every 10.0 ms (p95 13.0, max 18.8). With
`robotd` stopped the board alone sent 3001 frames in 30 s with no `seq` gap, servo age at emission
6.3–8.1 ms (p50 7.1), IMU 1.4–8.7 ms (p50 4.7).

**Verdict.** Everything the tick used was younger than 30 ms, p99 18 ms: inside the training's
15–30 ms, at its bottom (the servo's p50 at the lower edge, the IMU's a little under it). The servo
and the IMU are not one sampling instant: they differ by 2.3 ms typically and up to 7.8 ms.

**How to read it.**
- *The wait drifts with phase.* The same link read servo p50 13.4 ms after 10 s, 14.9 after
  2.5 minutes and 16.1 after 5 (wait p50 2.4 → 4.8 → 5.6): the 50 Hz tick slides against the
  100 Hz stream, so one run's p50 is a phase, not a constant. Quote the p95/p99, or a long run.
- *The board's servo age is narrower than designed* (6.3–8.1 ms against the 0.3–11 ms §4.2
  expects): the read period and the frame period are locked together on this board.
- *Not yet the robot's number.* One servo, no policy, no load: fifteen servos add up to ~4 ms of
  read, the servo's own filtering and the BMI270's filter delay are not in it, and a walking loop
  is busier. To be taken again on the robot, walking (§7).

This table is firmware 0.14's record and stays so. **Firmware 0.15, paced by the data-ready**
(2026-12-03, the same one-servo bench, read-only, the board alone): P0.11 is the data-ready —
`imu.drdy` `paced`, 5911 edges against 5911 samples the chip made in 30 s, `drdy_mismatch` 0, every
frame paced, every servo read answered, no `seq` gap.

| \|servo − IMU\|, ms | p50 | p95 | p99 | max |
|---|---|---|---|---|
| 0.15, idle | 0.18 | 0.23 | 0.25 | 1.52 |
| 0.15, `--stream` | 0.17 | 0.23 | 0.43 | 2.02 |
| A/B, `COPROC_IMU_DRDY_PACING=0` | 1.30 | 3.35 | 3.71 | 3.87 |

So servo and IMU are now one sampling instant to within the request's time (one servo). Notes:
- *Frames follow the chip's clock*: every 10.15 ms on average (98.5 a second; with pacing off
  9.99 ms), because this BMI270 samples at ~197 Hz, 1.5 % under its nominal 200. Still twice the
  50 Hz loop.
- *`drdy_skew_us_max` grows with uptime* (927 → 1141 µs over minutes, `drdy_mismatch` 0 throughout):
  the sensor-time estimate it is compared against uses the nominal tick, which this chip's slow
  clock outruns between re-anchors. The age itself comes from the captured edge, so the skew does
  not reach `age_us`.
- One outlier of 1.5–2 ms per 30 s run (14 of 2955 frames between 0.5 and 1 ms while streaming).
- The A/B's 0–3.9 ms (not 0.14's 0–7.8) is a phase: the two free schedules' offset at boot.

**Age at use under 0.15** (2026-12-03, `robotd --no-policy` idle on the same bench, after PR #23):
servo p50 8.7 ms, p95 13.3 ms; IMU p50 8.9 ms — about half 0.14's 16.1 ms, because a frame now
leaves as soon as its read is in rather than up to a period later. That is **below the training's
15–30 ms**: the policy has not seen observations this fresh. A retrain should widen the delay
randomisation down to ~5 ms (`docs/ideas/hd1910-policy.md` §4); until then `robotd` could hold an
observation back to land in the trained range, which is a choice for when a policy runs on these
servos, not now.

**0.16 against 0.15: the `stats` answer cost frames** (2026-12-03, the same bench, `robotd
--no-policy` idle about 2 minutes; 0.16 adds `robotd`'s `stats` every 5 s, some 24 in the run):

| | 0.15 | 0.16 | 0.17 |
|---|---|---|---|
| repeated reads (a frame used by two ticks) | 1 of 7232 | 14 of 5108 | 1 of 6119 |
| IMU stale reads | 1 | 14 | 1 |
| `imu.missed` since boot | 1 | 31 | 2 |
| frame inter-arrival max | 19.4 ms | 31.1 ms | 19.3 ms |
| servo age at use, max | 22.2 ms | 29.3 ms | 21.5 ms |

p50 and p99 did not move; only the tail did, about one frame and one sample per two answers. The
cause and the fix are §6.1's (a long answer must not cost a frame): 0.16 formatted the answer as
the request was read, 5–10 ms of loop wherever it landed; 0.17 formats it at about a seventh of the
cost, right after a frame. Measured on the bench (2026-12-03, the same 2-minute run): back to
0.15's tail; servo age at use p50 / p99 8.8 / 14.3 ms as before; `link.answer_max_us` 1727 µs and
`tx_frame_max_us` 5703 µs since boot (with `check`'s traffic in it), well inside the 10 ms frame
period.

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
  duration from the host and one default — and since 0.22 neither the session (§3.1.1): a refused
  `present` or `write` leaves the session, and torque, as they were.
- **Unknown members are ignored, and `targets: null` is treated as absent.**
- **After a servo `reboot`, cached settings are forgotten**, so the next `cmd` writes gain and torque
  again.
- **The hello answer degrades rather than going unanswered.** It is the longest line the firmware
  writes, and a line that does not fit `MAX_OUT_LINE` is never written cut — it is dropped and
  counted in `out_overflow`. For hello the firmware then tries again smaller: without `bus` and
  `imu`, then `protocol` and `firmware` alone; the answer that fits carries the `out_overflow`
  that the larger ones cost. The `stats` answer (§3.2.3) is the same without `protocol` and
  `firmware`, and degrades the same way, to `{}` at the last. `MAX_OUT_LINE` is 3072 since 0.11
  (2048 before): the bus diagnosis (§6.5) takes the full answer to about 2.05 KB with every counter
  at its widest, about 1.5 KB on a bench; the CPU meter's `cpu` (0.13, §6.7) to about 2.4 KB at its
  widest, and 0.17's three `link` members to about 2.6 KB; 0.18's control read-back (§6.5) to
about 2.8 KB, so `MAX_OUT_LINE` is 3584 since 0.18 (the sketch's USB queue is 4 KB). `cpu` goes with `bus` and `imu` when the
  answer degrades. robotd reads lines up to 8 KB. Through 0.16 these answers were built as a JSON
  document in the arena (3.7 KB of the host's 64-bit build at their widest); since 0.17 they are
  written straight into the line (below) and take no arena.
- **A long answer must not cost a frame or an IMU sample** (0.17). The `hello` and `stats` answers
  are the firmware's longest lines, and formatting one is the loop's single longest piece of work.
  0.16 formatted the `stats` answer as the request was read, wherever in the frame cycle that fell;
  on the one-servo bench (§4.3), with `robotd` asking every 5 s, about every other answer landed
  just before a data-ready edge and held its IMU read past the next sample and its frame back:
  14 repeated reads and 14 stale IMU reads in 2 minutes where 0.15 had 1 and 1, 31 samples missed
  since boot against 1, frames up to 31.1 ms apart against 19.4 ms. Measured under qemu
  (Cortex-M4F, the board's flags, instructions, not cycles) on a bench-sized answer of 1.6 KB:
  **316 k instructions** — 200 k to build the document (each member is looked up among its object's
  members before it is added, ~n²/2 key comparisons, and `bus` has over forty) and 110 k to
  serialize it — where a `state` frame was 43 k (about 1.4 ms on the board; ~5 k since 0.20,
  §6.6); so 5–10 ms of loop in one pass, longer than the BMI270's 5 ms sample period. Two changes, each sufficient on that
  measurement and together with margin:
  - **Where: `stats` is answered in the pass that has just emitted a frame**, not as it is read
    (§3.1.4). The frame is then ahead of the answer in the USB queue, the next paced read (the odd
    edge's IMU sample) is about a sample period away and the next frame a frame period, and the
    answer's bytes have that frame period to leave before the next frame is queued behind them.
    One answer a frame; four may wait; a frame that could not be read (`framesSkipped`) still
    ends the wait, and with no frame at all for `statsWaitMaxMs` (50 ms) it is answered anyway.
    `hello` is still answered as it is read: once per link, as the link opens.
  - **How: both answers are written straight into the line** (`core/json_text.h`), member by
    member with ArduinoJson's own number and string formatting, instead of being built as a
    document: **51 k instructions** for the same 1.6 KB answer (keys copied, not escaped character
    by character), about one 0.19 `state` frame, and no arena. Since 0.20 the writer formats the
    numbers itself (§6.6, "The frame written straight into the line"): **27 k** for the same
    answer, about five of 0.20's frames.
  The cost is reported: `link.answer_us` / `answer_max_us` (µs of loop per answer) and the sketch's
  `tx_frame_max_us` (the longest a frame waited in the USB queue), §3.2.1. Host-tested on the
  simulated BMI270 and servo with a cost model that charges 4 µs of loop a byte written — the
  document-built answer's price, so a ~1 KB answer is ~4 ms: with `stats` asked every 37 ms across
  every phase of the frame cycle, every answer whole and right behind a frame, no sample missed,
  every frame 10 ms ± 50 µs after the last; the same flood of `hello`s, answered where they are
  read, misses 23 samples and spaces frames up to 16 ms (`test_drdy_pacing`). Not done, and why:
  frames jumping ahead of an answer in the USB queue (they are already ahead of it, and once an
  answer's first byte is sent the rest must follow before any other line); splitting the answer
  into parts (it is now about a frame's cost, and the host's rule that its sections come from one
  answer would go); asking less often (the cost per answer was the problem, not the rate).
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

### 6.5 The Feetech HD-1910 bus

The driver is `coproc-firmware/core/feetech_bus.h` (a `coproc::Bus`), over
`feetech_protocol.h` (packets) and `feetech_regs.h` (every register, with its source); the
per-robot table is `feetech_config.h`. It is host-tested on fifteen simulated servos under the real
core (`test/test_feetech_bus.cpp`); **all fifteen have been read on one bus and each driven in step runs, loose on the bench** (step 5,
2026-12-04 to 12-07, on a 2S battery with no current limit). The sketch selects it with
`COPROC_BUS_FEETECH=1`, off by default.

**Sources.** The register map was checked against the replica repository
(`shianehao/microduck-replica`), whose tools ran on real HD-1910s: the Rust tester
`tools/FeeTech_HD1910M_Servo` (`registers.rs`, `protocol.rs`, `servo.rs`), the robot's bench tool
`tools/servo-web/feetech.py`, the adaptation study `software/飞特适配架构.md` (which quotes Feetech's
2026 protocol and STS memory-table manuals) and the field notes `踩坑记录.md`. `feetech_regs.h`
cites file and line for each number. Where they correct the usual STS folklore:

| claim | what the replica shows |
|---|---|
| register 40 = 128 sets the current position as 2048 | not on the HD-1910 (firmware 3.46): acknowledged and ignored; zeroing is instruction 0x0B, at commissioning only. 40 takes 0 off, 1 on, 2 damped |
| writing Kp (21) with the lock (55) at 1 changes the live gain | 21–23 are EPROM, copied to the running gains **50–52** at power-up and on REBOOT; the robot's runtimes write 50–52 and never 21. Whether 21 under the lock is live was never shown, so it is not relied on |
| register 7 is Return Delay Time; set it to 0 | on the HD-1910's table 7 is the secondary ID (`registers.rs`), on the STS manual a reserved address "not functional on STS" with a default of 0. **Never write it**: there is no return delay to remove |
| register 44 limits PWM | 44 is goal current (6.5 mA) in the tester, an open-loop PWM speed in servo-web. Not used |
| status bits: 0 voltage, 2 overheat, 5 overload | also bit 1 magnetic encoder and bit 3 overcurrent |
| present speed 58 in steps/s | 1 or 50 steps/s depending on phase (18) bit 2; the tester labels it 0.732 RPM (= 50 steps/s). **Measured** on one HD-1910 (2026-12-02, hand-turned horn, ratio 50.3 against the reported position's rate): 50 steps/s, which the driver uses (`SPEED_STEPS_PER_LSB`). Register 18 of that servo, read on 2026-12-03, is 52: bit 2 set |
| present current 69 | 6.5 mA a count, sign in bit 15, from the STS manual. **Unverified** on an HD-1910 |
| SYNC READ 0x82 | supported: the robot's runtimes and servo-web use it; fifteen servos answered one in 4.8 ms through the URT-2 (`调试记录.md`), each with its own status packet |

**Only SRAM is written, ever.** Goals 42, torque 40, the running gains 50–52, the torque limit 48.
No EPROM register (5–39) and never the lock (55): EPROM wears, and a robot whose settings live in
RAM goes back to its factory values at every power cycle, which is how the replica's runtimes work
too. Commissioning (IDs, baud, 0x0B zeroing) is a separate tool's job, never this firmware's. The
simulated bus counts any write below 40 or to 55, and the tests require none.

**Gain.** `kp` arrives in XL330 Position P Gain units. The mapping keeps the motor duty for a given
angle error the same: the XL330 drives `(kp/128)·error/885` of full duty, the HD-1910 `P·error/4000`
(Feetech: P = 1 is full duty at 4000 steps of error), so **P = kp · 4000/(128·885) ≈ kp · 0.0353**,
rounded and clamped to 1..254, in `feetech::kpFromXl330`. `robotd`'s 200 is 7, its 160 is 6, its
limp 50 is 2 — next to the P 5–6 the replica's robot walks at (its policy was trained at
`kp_fw = 5`). The derivation, not a tuning, sets it; a bench step response checks it. With every
Kp the driver writes Kd and Ki 0, as the XL330 backend pins them: the policy's actuator model has no
D, and D 0 is what stopped the replica's shaking (`踩坑记录.md`, 2026-10-13/14). The replica's
training BAM script models the XL330 at `kp/256` rather than the e-manual's `kp/128`; on that
reading the scale would halve (200 → 4). The bench's step response (2026-12-04, below) found that the
P written gives the HD-1910 0.90 of the duty per radian the derivation intends, not half of it;
which reading of the XL330 a policy was trained on is a fact about its training, not measurable on
an HD-1910.

**Duty cap.** `pwm` (out of 885) becomes the torque limit 48 (out of 1000): `round(pwm·1000/885)`.
The EPROM's max torque (16) is only 48's power-up value.

**Joints.** Each joint's bus ID is `JOINT_IDS` (the replica's servos carry them). A joint angle is
`dir · (steps − 2048 − zero) · 2π/4096`; a goal is the inverse, rounded and clamped to 0..4095 so
the sign bit is never set; the core has already clamped it to the joint's limits. `dir` and `zero`
are `feetech_config.h`'s table, +1 and 0 until calibration fills it — the replica measured −1 on
all fifteen joints of its build (an HD-1910 counts the other way from an XL330).

**Hardware errors** go to the XL330 layout the host counts (`duck-ipc-proto` vetbook `Trips`: bit 2
overheating, 3 motor encoder, 4 electrical shock, 5 overload; bit 0 input voltage is reported and
not counted): HD-1910 bit 0 → 0, bit 1 (encoder) → 3, bit 2 → 2, bit 3 (overcurrent: current over
its protection limit for its protection time, a sustained overload) → 5, bit 5 (load) → 5. XL330
bit 4 has no counterpart. Register 65 and each answer's ERR byte are OR-ed.

**Timing, and why nothing waits.** At 1 Mbps a byte is 10 µs. One sync read of 56..70 from fifteen
servos is a 23-byte request (0.23 ms) and fifteen 21-byte answers (0.21 ms each) with a turnaround
of 20–50 µs per servo: **3.7–4.1 ms** by count, 4.8 ms as the replica measured it through the URT-2
from a PC. The writes a `cmd` can cause are sync writes no servo answers: goals 53 bytes
(0.53 ms), torque 38, gains 68, torque limit 53. Reading only 56..61 would save 1.35 ms a read but
lose current, voltage, temperature and status to a slow round-robin; the full block costs the loop
nothing, so it is read every time and `slow` comes from it with no transaction of its own.

Four milliseconds is too long to block the loop for each `state` frame, so the driver is a state
machine stepped by `poll()` every loop pass (the core's reads call it too): send the request, take
answers as their bytes arrive, finish when every answer is in or the deadline (request + 0.31 ms an
answer + 1 ms) passes. A read starts at most every 10 ms (half the line's time; the rest is for
writes). The `Bus` reads return the newest complete readings at once and fail (code 1 where the core
answers) when a joint's newest reading is older than 30 ms — three missed reads; a frame is then
skipped, never sent with an old angle. Writes are queued and sent whole between two reads, never
while servos answer, in the core's order ("goals, then torque on" stays in that order); goals
superseded before they were sent are replaced. What still blocks is handing a packet to the UART:
0.53 ms for a tick's goals, about 2 ms for the `cmd` that turns torque on with a new gain and cap,
5 ms at most (the 512-byte queue full). `bus.poll_max_us` reports it.

**Paced reads** (firmware 0.15, §4). The core asks for a read on every second data-ready edge of the
IMU (`Bus::requestRead`): it starts at once if the line is free — else after the read in progress,
the queued writes and the quiet time, in that order — and the core's frame waits, without waiting,
until `Bus::readDone` says that read has finished. After a requested read the driver's own 10 ms
schedule steps back by `pacedSlackUs` (5 ms), so it starts reads only when the requests stop; then
it is the schedule above again. A cmd's writes still go between two reads.

The sample a frame carries is up to one read period plus one read old (≤ ~15 ms, ~7 ms on
average) — paced, one read old (the frame waits for it) — and its fifteen positions span the ~4 ms
of the read — the same order as `DynamixelIo`'s single sync read. §4's measurement covers it:
`age_us.servo` runs from the end of the sync read's request, and the span of the read is not in
it.

**Half-duplex.** The board's `HalfDuplexPort` writes, reads without waiting, flushes and tells the
time; the direction switching is the adapter's. Whether the line hands back what was sent is the
driver's `echo` option: with it the driver checks and skips its own request; without it an echo is
read as a packet from 0xFE, counted as `echo_seen` (the bench's sign to set it), and the answers
behind it are still read. A missing answer is a `timeout`, a corrupted one `bad_checksum`; neither
reading is used.

**Diagnosing lost answers** (firmware 0.11). The first bench — one HD-1910 on the URT-2, read-only —
got an answer to 43 % of reads, with `bad_frames` at 28 % of them and no bad checksum, while a PC
on the same servo, adapter and wiring lost nothing: bytes lost on the board's side, or answers
arriving after the read's deadline. The driver and the board's port count what tells the two apart;
the README's bench step 3 has the recipe.

- *What arrived wrong.* `bad_frames` by reason: `bad_echo` (a byte where the echo of our request
  should have been, with `echo` on), `bad_short` and `bad_long` (a status packet whose LEN is below
  2, or longer than any answer), `bad_id` (a whole packet from a servo this read did not ask),
  `bad_len` (from a servo asked, with the wrong parameter count), `bad_dup` (a second answer from
  one servo in one read). `junk_bytes` are bytes outside any packet, thrown away looking for FF FF.
  With one servo a dropped byte shifts the packet: a lost ID or LEN byte reads as a short or long
  LEN, a lost byte further in leaves the packet waiting for a byte that never comes.
- *What ended early.* `cut`: reads that ended at their deadline in the middle of an answer — its
  bytes were lost, or the rest was still coming.
- *What came late.* When the next read starts, whatever is still in the input is counted as
  `late_bytes` before it is thrown away, and fed on to the parser first, so an answer the deadline
  cut is finished if all of it came: `late_packets`. `late_us_max` is how long after its read's
  request the latest late byte arrived. A servo's answer to REBOOT also lands here.
- *When answers arrive*, after the end of the request's transmission: `first_us_min`/`_max` and the
  six-bucket `first_us_hist` (below 100, 200, 500, 1000, 2000 µs, and the rest) for the first answer
  byte of a read, `done_us_min`/`_max` for the last answer complete, in reads that got every
  answer; `deadline_us` is what the read allowed. The board stamps received bytes in hardware (next
  item), so these are the servo's times whatever the loop was doing; without stamps (the host's
  simulator can do either) they are the poll's.
- *What the board's receive path dropped.* `rx_bytes` is what the port took from the UART and
  `rx_overflow` what its ring could not hold. When the port counts in hardware, `uart_rx_bytes` is
  every byte the UART received — PPI routes each RXDRDY to TIMER4 counting and to a capture of
  TIMER3, a free-running 1 MHz clock that is also the port's `micros()`; a one-shot PPI channel
  stamps the first byte after each flush — and `uart_overrun`, `uart_framing`, `uart_break` are the
  UART's own error flags (ERRORSRC, read and cleared by the sketch, each counted once per look that
  finds it). `uart_rx_bytes − rx_bytes` is loss on the board: 0 on 0.12's receive path (below);
  through mbed's driver (a `mbedrx` build), beyond the 32 bytes its FIFO can hold.
  `COPROC_FEETECH_UART_PROBE=0` drops the stamps and the `uart_*` members.
- *Knobs* for the experiment, defaults unchanged: `COPROC_FEETECH_DEADLINE_MARGIN_US` (1000),
  `COPROC_FEETECH_REPLY_SLACK_US` (100), `COPROC_FEETECH_CYCLE_US` (10000).

**What the bench found** (firmware 0.11, one HD-1910, ID 12, 2022 reads in 20 s, PR #17): (a), loss
on the board. The UART received every byte — `uart_rx_bytes` exactly 21 a read, no error flag —
and 1.7–2.4 % of them never reached the port (`uart_rx_bytes − rx_bytes` 714–999 a run, the ring
never full), so about half the reads lost a byte: `replies` 43–51 %, `bad_short` the bulk of
`bad_frames`, about 10k `junk_bytes` a run as the parser hunted for the next header. Not late:
`late_bytes` 0, the first answer byte 17–66 µs after the request and the last in by 220–268 µs,
against a deadline of 1.25 ms; a 5 ms margin changed nothing. Idle and `--stream` lost alike.

**The board's receive path: mbed's serial driver drops bytes at 1 Mbps.** In core 4.6.0's
precompiled `serial_api.o` (libmbed.a, disassembled; offsets are within each function's section):

- `nordic_nrf5_uart_configure_rx` sets the ENDRX→STARTRX short (+0x3e, SHORTS |= 0x20), RXD.PTR to
  the first of two one-byte buffers (+0x4e) and RXD.MAXCNT to 1 (+0x54): one EasyDMA transfer per
  byte, restarted by the hardware at once, on whatever RXD.PTR then holds.
- `nordic_nrf5_uart_event_handler`, the UARTE interrupt at priority 0, on ENDRX copies the one byte
  from the buffer it expects into a 32-byte FIFO and pends SWI0 (+0xae..+0x116); on RXSTARTED it
  points RXD.PTR at the other buffer (+0x78) — but only when ENDRX is not set again (+0x52: `ldr
  r3, [r5, #0x110]; cbnz`).
- So the handler must run within one byte of every byte: 10 µs at 1 Mbps. When it is later, the
  transfer after the next starts on the buffer the next byte is in; each byte is written over the
  last, and the handler reads one per ENDRX it finds, however many there were. A byte lost per
  byte of delay, and no flag: the DMA always had a buffer, so the UART saw no overrun.
- Priority 0 does not help against a critical section, and mbed takes them freely:
  `USBDevice::lock` is `core_util_critical_section_enter` → `sd_nvic_critical_region_enter`,
  `cpsid i`, held across every USB callback (the sketch's receive callback alone measured 68–77 µs,
  `rx_isr_max_us`). USB is busy whether a host sends or not — the board streams `state` at 100 Hz —
  which is why idle lost as much as `--stream`. (The SWI0 FIFO, the other place a byte could go,
  never filled: the ring and the callback kept up.)

**The fix** (firmware 0.12, `COPROC_FEETECH_RX_DMA`, on by default; the sketch's `Serial1Port`).
The sketch drives the UARTE (UARTE1, Serial1's pins) itself and mbed's serial driver is never
constructed, so its interrupt is never installed or enabled. Reception is EasyDMA into a 1 KB ring
that needs no software in time: RXD.PTR is the ring's start and RXD.MAXCNT its size, with the
ENDRX→STARTRX short, and RXD.PTR is never changed — a full ring starts over at its start by itself,
the bytes that arrive in that moment waiting in the UART's FIFO. No interrupt at all. The write
position is the hardware count above (TIMER4, from RXDRDY by PPI; necessary now, not only a
probe): `read()` copies from where it last read up to the count, holding back the newest byte for
2 µs because RXDRDY may come before the byte's write to RAM. A lag past 1024 bytes is skipped and
counted as `rx_overflow` (the line carries at most 315 bytes of answers a read and the loop reads
every pass, so it is not expected); an error flag makes the next flush — the start of a read, the
line quiet — restart reception and the count together. Transmit is EasyDMA from a RAM copy, one
STARTTX a packet, blocking until ENDTX: the same 10 µs a byte the driver already budgets, without
mbed's two interrupts per byte. Resources: UARTE1, TIMER3, TIMER4, one PPI channel, and a second
channel and a group for the first-byte stamp with `COPROC_FEETECH_UART_PROBE` (the default).
`COPROC_FEETECH_RX_DMA=0` builds mbed's path back, marked ` mbedrx` in hello's `firmware`, for an
A/B on the bench only. **Confirmed on the bench** (2026-12-03, one HD-1910, ID 12, 5 V, read-only):
on 0.12, 2021 of 2021 reads answered idle and 2022 of 2022 streaming, `uart_rx_bytes` = `rx_bytes`
= 21 × `cycles`, and `bad_frames`, `junk_bytes`, `cut`, `rx_overflow` and the UART errors 0; 16742
of 16742 over the whole session, `check` and a hand-turned horn included (4030 `state` frames with
no `seq` gap). The A/B build (`mbedrx`) on the same board and wires lost 790 bytes and answered
929 of 2022 — the 0.11 numbers — so the cause was mbed's receive path, and the ring fixes it.

**The rule.** A receive path for the bus must not depend on interrupt latency: on this board a
critical section of tens of microseconds is normal, and at 1 Mbps a byte is 10 µs. `uart_rx_bytes −
rx_bytes` is the check, and it must stay 0.

**Reboot.** `reboot` queues a torque-off for that servo then REBOOT 0x08 (no answer; ~800 ms; the
manual asks for torque off first) and returns `Ok`; another reboot is `Busy` (code 2) until the
servo answers a read again (or 2 s pass). While it restarts its last reading stands in for it and
its silence is not a timeout. REBOOT reloads its RAM from EPROM — P 32, D 40, torque limit 1000 —
and anything the core re-sent meanwhile was lost on it, so when it answers again the driver
re-applies, to that servo, the gain and torque limit last set, and torque (a goal first) only if
the core asked for torque since the reboot: the core's latch decides torque, not the driver.

**Reading the control registers back** (firmware 0.18, protocol 5). `state.torque` is the core's
record of what it sent, and a servo that missed a write (a broadcast sync write has no answer), was
rebooted or browned out holds something else. So the driver also reads registers 40..52 (torque
enable 40, goal 42, torque limit 48, P/D/I 50..52, 13 bytes) back, **one servo per transaction,
round-robin, one every 100 ms** (`controlPeriodUs`): fifteen servos in 1.5 s, one servo in 0.1 s.
It is a sync read of its own because 40..52 is not contiguous with 56..70; widening the feedback
read to 40..70 would add 16 bytes to every answer, about +2.4 ms a read on fifteen servos. A
read-back starts only when the line is idle, nothing is queued and the next feedback read is at
least 2 ms away (`controlGuardUs`), and its answer (about 0.4 ms with the request) does not count
in `cycles`, `replies`, `timeouts` or the answer timing, nor take a paced read's token; a servo
that does not answer is simply not read back. A control write — torque, gains, torque limit, not
goals — sent on the wire forgets every joint's read-back, and a reboot that joint's, so what is
reported is never older than the last change. `slow.torque_read` (§3.3.1) is sent only when every
present joint is known again; `bus` carries the counts, the mismatch mask and the first known
joint's Kp, Kd and limit (§3.2.1). Nothing in the firmware acts on a mismatch: it is reported, and
the next `cmd` that changes a setting writes it again. The bench's step-response tool
(`coproc_tool.py step`, `coproc-firmware/README.md` step 5) refuses to start until the gain and
limit read back as sent and the servo reads torque off, and confirms torque off at the end from
`torque_read`. Host-tested on `sim_feetech` (whose register 40 reads 1 while torque is on), and
**seen on the bench, 2026-12-04, 8.3 V battery, no current limit**: the HD-1910's register 40 read 1
under torque and 0 after torque off.

**The step run, seen on the bench, 2026-12-04, 8.3 V battery, no current limit** — one servo, one
run, a free horn (the README's step 5 has the table, the files and the reasoning): kp 50 / 100 / 200
(P 2 / 4 / 7) moved 94–97 % of ±0.05 rad, stopping 2 / 1 / 1 encoder steps short of the goal as
sent, rise 0.37 / 0.2 / 0.12 s, overshoot ≤ 3 %, nowhere near the duty cap. **The gain mapping is
kp/128 as derived** (the HD-1910's side of it): with BAM M6's friction fitted, Feetech's parameters
at kp/128 reproduce it to 1.5 mrad RMSE (the reading's resolution is 1.5 mrad), kp/256 misses under
either set even with no friction and no delay, and the free gain scale is 0.90 on Feetech's set
(0.71 on LuwuDynamics', the same g/kt), linear in P within 8 %. What the published sets get wrong on
this horn is the **friction**: the servo shows 2–7 % of it, and with all of it the first analysis
(25.4 mrad, scale pushed to its bound) measured the friction rather than the gain. Delay from the
board applying a `cmd` to the servo moving: 6–11 ms. Not settled by it: whether the gain follows the
supply and friction under load.
A second run the same day at kp 142 / 170 (P 5 / 6, the README's step 5) kept the kp/128 verdict
but gave a free scale of 0.79 (0.62), about 12 % under the first and not a trend in P: between
two runs on one servo, the scale was not pinned closer than that. Three more recordings that
afternoon, in one sitting at two start angles (−0.57 / −0.12 rad, all five kp each), gave
0.89–0.92 (0.71–0.73) with no angle or time effect above about 0.03: the 0.79 run is the odd one,
cause unknown, and all five kept recordings pooled give 0.90 (0.71). `s` falls slightly with P
(0.93 at P 2, 0.85–0.86 at P 5 / 6, pooled).
Three more servos (IDs 11, 13, 14, the README's step 5) give the same kp/128 verdict with free
scales of 0.92 / 0.82 / 0.79 (0.72 / 0.66 / 0.65) against this one's 0.90 (0.71), and one of them,
13, shows 4–8 times the others' friction on the free horn (2.4–4.4 times when re-tested the same
day). Fifteen servos ranked on 2026-12-05 keep that verdict, with free scales of 0.75–0.99
(0.62–0.78) and static friction of 0.62–5.7 mN·m, one at 11 (the README's step 5).

**Read-only builds and partial buses**, for the bench: `COPROC_FEETECH_READ_ONLY` (default 1 when the
driver is built) refuses goals, torque on, gain and torque limit with a bus error and sends nothing
but reads and torque off; `COPROC_FEETECH_PRESENT` names the joints on the bus, the others reading
0 — never for a robot. Since 0.22 both are the bounds of a session that each `hello` opens
(§3.1.1): a host narrows the joints and asks to write, so one writable build, flashed once, serves
each joint's bench step in turn, and the read-only build stays the hard guard for a first contact
with a new servo.

**Answered on the bench:** the URT-2 does sit between the board's UART and the bus, and does not echo
(`echo_seen` 0); the speed unit is 50 steps/s; the board's own receive path (0.12, above) reads every
answer, one servo or fifteen.

**Not yet known** (the README's bench plan walks them): the current unit; the direction table;
whether a missing servo in a sync read delays the ones after it; whether mode 4 honours the torque
limit (step 5 stayed far below it); whether the gain follows the supply, and the servo's friction under
load, which a free horn's small steps cannot show (above: the gain scale itself is answered, kp/128,
on fifteen servos).

### 6.6 The BMI270 and the fusion

The driver is `coproc-firmware/core/bmi270.h` (`Bmi270`, the chip; `Bmi270Imu`, a `coproc::Imu`),
over an `I2cPort`, with every register and value in `bmi270_regs.h` and its source; the fusion is
`imu_fusion.h`; where the board sits is `imu_config.h`. Host-tested on a register-level simulated
chip (`test/sim_bmi270.h`) alone and under the real core, and on synthetic motion
(`test/test_imu_fusion.cpp`); `coproc_pty --bmi270` runs it for `coproc_tool.py check`. It has run
on a bare board (below), and since firmware 0.8 it is **the default** (`COPROC_IMU_BMI270`, 1);
`COPROC_IMU_BMI270=0` builds the fake IMU instead, and the firmware string then ends in `fakeimu`.

**The chip.** The Nano 33 BLE Sense Rev2's BMI270 is on the board's internal I2C (P0.14 SDA and
P0.15 SCL: the core's `Wire1`, which since firmware 0.19 the sketch drives on its own, below) at
0x68, behind a switched supply and switched pull-ups that the board core turns on before the sketch
starts (the sketch's comment cites the variant). Its start-up is Bosch's Sensor
API's (`bmi2.c` v2.71.8, cited per step in `bmi270_regs.h`): CHIP_ID 0x24, a soft reset, advanced
power save off, Bosch's 8 KB configuration file uploaded in 64-byte chunks with INIT_CTRL 0 then
1, INTERNAL_STATUS read until init_ok (first at 140 ms, as Bosch waits), the gyro's cross-axis
factor from feature page 0, the settings written and read back, then 50 ms for the gyro to start.
The configuration file is vendored unchanged with its BSD-3-Clause licence in
`coproc-firmware/third_party/bosch_bmi270/` — not the Arduino library, so the driver stays
portable and host-testable; Bosch's 328-byte "maximum FIFO" variant was not chosen, because the
8 KB file is the one proven on this board (Arduino's library loads it).

**The data-ready pin** (firmware 0.15, `COPROC_IMU_DRDY_PACING`, 1 by default; §4 says what it paces).
The BMI270's INT1 is wired to the nRF52840's **P0.11** (`COPROC_IMU_DRDY_PIN`, 11) — as Arduino's
`Arduino_BMI270_BMM150` 1.2.4 has it on this board (`src/BMI270.cpp:25`, `BMI270_INT1 = p11`, an
`InterruptIn` pulled down, on the rising edge). The schematic is not the source; the run is: a pin
that is not INT1 gives no edge or edges that do not match the samples, and both are reported
(below). With the pin built in, the start-up writes, before PWR_CONF, what Bosch's
`bmi2_set_int_pin_config` and `bmi2_map_data_int` write for Arduino's settings, and reads them back
with the rest (`test/test_drdy_pacing.cpp` checks each write):

| register | value | meaning |
|---|---|---|
| INT1_IO_CTRL 0x53 | 0x0A | output enabled, push-pull, active high, input off |
| INT2_IO_CTRL 0x54 | 0x00 | its reset value |
| INT_LATCH 0x55 | 0x00 | non-latched: a pulse per sample |
| INT_MAP_DATA 0x58 | 0x04 | data-ready on INT1 |

**Capturing the edge, in hardware.** The sketch (`DrdyCapture`) uses no interrupt: GPIOTE watches
P0.11 for a rising edge (one IN channel, high accuracy, pull-down), and one PPI channel routes that
event to **TIMER3's CAPTURE[3]** — TIMER3 being the sketch's free-running 1 MHz clock, the same the
UART capture and, with the pin built in, the I2C port's `micros()` read (§3.3.1) — and, by PPI's fork,
to **TIMER2's COUNT**, TIMER2 a 32-bit counter of edges. The GPIOTE and PPI channels come from nrfx's
allocators, so they cannot collide with mbed's own; TIMER2 is used in mbed only by the BLE stack
(Cordio's `pal_timer`, not started by this firmware), and the capture refuses it if its interrupts
are set. Reading is the count, the stamp, the count again, until the two counts agree. The driver
sees it as a `DrdyPin` (`core/bmi270.h`): edges so far, and the time of the last; the host's
simulated chip has the same pin, pulsed or level, unwired, uncaptured or glitched.

**How the driver uses it.** Running, it waits up to 50 ms for a first edge. With edges (`paced`)
it reads once per edge, right after it — telling the core first, which starts the servo read on
every second (§4) — and stamps the sample with the edge's time when no further edge came during the
read; a sample whose edge it missed is read 7.5 ms after the last edge, as a backstop. No edge in
50 ms — at start (`free (no edge)`) or after edges stop — and it falls back to the 4 ms schedule
below with the sensor-time stamp, as 0.14; the next start of the chip tries the pin again. The
counters: `drdy_edges`; `drdy_mismatch`, reads whose edges since the last did not equal the sample
periods the sensor time says passed (a glitch, or a pin that is not the data-ready); and
`drdy_skew_us_max`, the largest gap between the edge and the sensor-time estimate of the same
instant. A build without the pin reports `off`, one whose capture could not be set up `no capture`.

**Settings, and why.**

| setting | value | why |
|---|---|---|
| accelerometer range | ±8 g | a footfall or a fall exceeds ±4 g; a clipped accelerometer only loses the correction, which the gate below drops anyway, but ±8 g keeps impacts measurable for the stats |
| gyro range | ±2000 °/s | a saturated gyro corrupts the integrated attitude, and a fall reaches several hundred °/s; at 0.061 °/s a count the resolution is still finer than the noise (~0.07 °/s rms) |
| output rate | 200 Hz, both | four samples per 50 Hz control tick and two per 100 Hz `state` frame; the integration error at the rates a fall reaches is small at 5 ms |
| filters | performance mode, `normal` bandwidth (−3 dB about 80 Hz accelerometer, 75 Hz gyro) | the datasheet's performance-mode recipe; no extra lag on the gyro the policy reads |
| reads | one 24-byte burst (status, data, sensor time) per data-ready edge; without edges, every 4 ms | paced, each sample read once, right after it is made; free, faster than the 5 ms sample period, so none is missed while the loop keeps up; the drdy bit says whether a read found a new sample (about one in five does not) |

**Time.** A sample's interval is the chip's, not the loop's. The Bosch IMUs update their data
registers on the sensor time's tick — at 200 Hz, as bit 7 of the 25.6 kHz count toggles — so
`time >> 7` numbers the samples and the difference since the last says how many 5 ms periods a
sample stands for — paced or not. A loop that stalls loses samples (`missed`) but not time. Should the BMI270's
updates not line up with bit 7, an edge read counts a period too few or too many and the next
corrects it, so the total stays right (on the bare board, 3 missed in a minute at rest). A read
is ~0.6 ms of I2C at 400 kHz by count; through Wire1 it blocked the loop for up to ~1.3 ms on the
real bus (`read_max_us`), every 4 ms (paced, every 5 ms) — since firmware 0.19 it is on the bus
while the loop runs (below). A start-up step is ~2 ms at most (`step_max_us`; its transactions still
block), so even a restart mid-walk never holds the loop for longer, and a start-up takes about 0.5 s.

**The bus, without blocking the loop** (firmware 0.19, `COPROC_IMU_TWIM_DMA`, 1 by default). The
data read is split: one loop pass starts it, a later one takes the sample once the bus is done, and
the time between is the loop's. The driver asks its `I2cPort` for `startRead` and then `pollRead`
until it is no longer pending; a port that can only block (Wire1, the tests' simulated chip) runs the
read inside `startRead` and hands it over at once, so the driver has one path and the sample is the
same either way — its data, its periods, its instant. The times the sample is reckoned from are the
read's own (its start, the bus's end, the pass that started it), never the pass that took it: paced,
the sample's instant stays the edge's captured time; unpaced, the sensor time's phase is counted
back from the bus's end, which the board stamps in hardware. An edge that comes after the bus's end
but before the pass that takes the sample is not the read's (it is the next sample's), so it does
not unstamp it. The core waits for it: a paced frame leaves once the servo read is done **and** the
IMU's read is in (`Imu::reading`), so it carries its own edge's sample, not the one 5 ms before, and
`age_us.imu` was expected to be the bus time and a pass, ~0.6 ms where Wire1's blocking read made it
~1.3 ms; on the board it read 2.2 ms p50 with the TWIM and 2.3 ms with Wire1 (below) — the
expectation left out the frame's formatting, which `age_us` includes by definition ("Where a frame's
age goes", below), ~1.4 ms of it until firmware 0.20 cut it to ~0.15 ms: 0.97 ms p50 on the board
since. A read that fails ends at once and the frame leaves with the sample before, as a
blocking failure did.

The board's port is the nRF52840's **TWIM1, by EasyDMA, with no interrupt**, as the servo bus's
UARTE (0.12): the register address out, a repeated start, the 24 bytes in (the LASTTX_STARTRX and
LASTRX_STOP shorts) into the port's own RAM buffer; the loop polls STOPPED, and a PPI channel stamps
it into TIMER3 (CC[4], the driver's clock). Wire1 is mbed's legacy TWI driver, which has no EasyDMA,
on instance 0; mbed hands TWI/SPI instances out first free first and the sketch builds no mbed I2C
or SPI, so instance 1 is the one nothing else would take, and the port refuses it (`i2c` `"twim
unavailable"`) if anything has enabled it. The sketch's comment has the disassembly and the rest.
Two errata apply: **219** (the 400 kHz setting's SCL low period, ~1.25 µs, is under fast mode's
1.3 µs), so 400 kHz is written as Nordic's 390 kHz value, 0x06200000 — a read is 27 bytes, ~623 µs;
and **89** (a disabled TWIM can draw ~400 µA while GPIOTE is in use, as the data-ready's channel
is), so the one place the port disables it power-cycles it too. The logic is portable and
host-tested (`core/twim_port.h`, `test/test_twim.cpp`, on a simulated TWIM, `test/sim_twim.h`):

- **ERROR** (ERRORSRC: a NACK of the address or of a byte, an overrun) does not end a transfer; the
  port sends RESUME and STOP, as nrfx does, and the read fails when STOPPED comes (`twim_errors`;
  STOPPED with fewer bytes moved than asked counts there too).
- **A transfer not stopped by its deadline** — its bytes' time twice over and 0.3 ms, ~1.5 ms for
  the data read; a slave stretching SCL, or holding SDA — is sent STOP and fails (`twim_timeouts`).
  The deadline is noticed by a later pass, not waited out.
  The deadline counts from the transfer's start, stamped after the start task (0.21): an interrupt
  between the stamp and the task would otherwise be spent from a healthy transfer's deadline.
  `xfer_max_us` keeps its own stamp, taken before the driver starts the read, so it still includes
  such an interrupt.
- **A STOP that does not end it within 0.1 ms** means the bus is held: the peripheral is disabled,
  power-cycled, the bus cleared — SCL clocked up to nine times until SDA is released, then a stop
  condition — and enabled again (`twim_recoveries`). That ~0.1 ms is the only time a data read holds
  the loop on this port.
- The driver sees each as a failed read (`i2c_errors`): ten in a row restart the chip, as before. A
  bus that no clear frees fails every start-up, and the driver ends `failed`; no pass is held longer
  than a blocking transaction's deadline and a recovery (~2 ms, the start-up's own cost).

`read_max_us` is, since 0.19, **the loop's share of a data read** — the longest single half of it
(starting the transfer, or taking its result) with the TWIM, 35–52 µs on the board; the whole read
with Wire1, as before. `xfer_max_us` is the longest read on the bus, from its start to the bus's end
(~623 µs with the TWIM by count; 680–696 on the board). `COPROC_IMU_TWIM_DMA=0` builds Wire1 back, marked `wire1`, for the bench's A/B. The
start-up (the 8 KB configuration, the settings) still blocks on either port: each transaction is
started and polled to its end.

**What `read_max_us` counts.** Wall time, on the driver's clock, from before a half begins to
after it ends — so an interrupt that lands inside a half is charged to it like the half's own work.
Nothing else is: a start-up's transactions, a restart's included, are `step_max_us`, and a TWIM
recovery is inside `pollRead`, so counted here but also in `twim_recoveries`. On the board the
interrupt that matters is USB's receive callback (~70 µs a packet, under `USBDevice`'s lock, §6.5),
and it is back to back only while the host writes faster than the loop drains: `coproc_tool.py
check`'s over-long line, 4 KB in one write (~65 packets), and `stress`'s bursts. Firmware 0.20 on a
bare board showed it (2026-12-04): `read_max_us` ~52 from boot, **1691** after one `check`, with
`missed` 1 and `drdy_mismatch` 2; rebooting without `check` kept them normal. Read on the host
(`test_twim.cpp`, `twim_interrupt_inside_a_read_is_charged_to_it_…`), the three are one event:
the receive interrupts hold the loop ~3 ms past an edge, then ~1.7 ms more inside the next read's
start, so that read reaches the bus after the following edge and takes the newer sample — one sample
missed, and two mismatches (that read had one edge for two periods, the next sample two edges for
one). The interrupt alone moves only `read_max_us`; the held loop alone, nothing. None of it is the
IMU's or the port's: no restart, no `i2c_errors`, no `twim_*`. It is not accounted away either —
the driver cannot tell an interrupt's time from its own, and a loop that USB holds for milliseconds
is worth seeing — so **read the IMU's maxima and its `missed` / `drdy_mismatch` on a board that has
not run `check` since boot** (or run it with `--skip-overlong`), as `link`'s maxima already are
(the README's bench recipe). `robotd` never writes such a burst: one `hello`, then a `cmd` of ~0.4
KB (~6 packets, ~0.4 ms of interrupts) every 20 ms and a `stats` request every 5 s, so under it
`read_max_us` can read a few hundred µs, but the loop is not held long enough to straddle an edge.

**The TWIM on the board** (2026-12-03, `f0725784`, 60 s of `stats` and 30 s of `ages` each; the
README has the table). The chip takes the repeated start, which the board had not sent it before
(Wire1 sent a stop between the register and the read, as Arduino's library does): start-up and reads
with `i2c_errors` and the three `twim_*` 0 and `missed` 0. `read_max_us` 35–52 against Wire1's 1193,
`xfer_max_us` 680–696. CPU busy 29.9 % against the `wire1` build's 43.0 % (the `imu` stage's work
4.4 % against 18.5 %); with the one-servo bench read-only, 32.6 %, every servo read answered, and
`|servo − IMU|` p50 0.18, p99 0.24 ms, as 0.15's pacing had it. `age_us.imu` p50 barely moved
(2.31 → 2.21 ms), against the ~1.3 → ~0.6 ms expected: the next paragraph says why.

**Where a frame's age goes.** A paced frame, as the code has it: the data-ready edge is stamped by
TIMER3 (the sample's instant); the next loop pass sees it in the IMU's poll, which tells the core
(the servo read is requested, the frame marked pending) and starts the TWIM read; the read is on the
bus ~623 µs by count (`xfer_max_us` 696 on the board); a later pass finds it stopped, takes the
sample and fuses it, and the same pass's `tick` releases the frame (servo read done and the IMU's in)
and runs `streamState`: the servos and the IMU are read from their drivers, the JSON document is
built and serialized, and only then is `age_us` stamped (§3.3.1: as of emission) and the line queued.
The queue's drain to USB comes after the stamp and is the link's, not the board's. So `age_us.imu` =
(edge → release) + (release → stamp), and with the fake servos, whose age is the core's time from
reading them to the stamp, `|servo − imu|` is the first term. The bench's own numbers split it:
edge → release ≈ 0.81 ms (TWIM) and 0.90 ms (Wire1) — the bus time plus a pass or two; release →
stamp ≈ 2.21 − 0.81 ≈ 2.31 − 0.90 ≈ **1.40 ms in both builds**, the frame's formatting. On a
Cortex-M4F at `-Os` (qemu, instruction counts) `streamState` is ~44–46 k instructions, ~17 k building
the document and ~28–30 k serializing it (some 55 numbers at ~500 each), so 1.4 ms is about two
cycles an instruction at 64 MHz (flash wait states past the cache, interrupts). The TWIM took the
read's blocking off the CPU but not its bus time off the frame, which must wait for it to carry its
own edge's sample: what Wire1 added beyond the bus was ~0.1 ms typically (its 1193 µs is a maximum),
and that is what the age lost. Ruled out by the code: the USB queue and drain (after the stamp), a
sleep or the RTOS tick (the loop never sleeps), waiting on the fake servos (their read is done at
once), the period backstop (a frame released by it would be ~10 ms old). Not in `age_us` by
definition, and unchanged: the BMI270's filter delay. What would cut the 1.4 ms is a cheaper
formatter — a change to the frame's cost, not to what `age_us` means: firmware 0.20, next.

**The frame written straight into the line** (firmware 0.20, `core/state_text.h`). The frame is no
longer an ArduinoJson document: its members are written in order into the output line by the
writer the long answers use since 0.17 (`core/json_text.h`, §6.1), `age_us` stamped after the rest
and written last, as §3.3.1 has it. The writer no longer goes through ArduinoJson's
`TextFormatter`, whose output path checks for room and counts every byte through a call or two
(~115 instructions for a four-digit integer, ~280 for a float, with the document gone still ~19 k
of a bare board's frame): room is checked once per value or array, digits go two at a time from a
table, and a float between the exponent thresholds (1e-5 < |x| < 1e7, every number a frame
normally carries) is split by `decomposeFloat`'s own arithmetic, the same float operations in the
same order; outside them `decomposeFloat` itself does it. **The wire is unchanged, byte for byte**
(`test_state_text.cpp`: the 0.19 document path kept in the test as the reference, against a million
generated floats of every class and a sweep of every 4093rd bit pattern, 200 k integers of every
width, every string byte, 20 000 random frames with every combination of optional members, and the
core's own frames on random fakes; the floats read back with a correctly rounding parser, as serde
and Python do, are within half a unit of the last place written). Instruction counts (qemu,
Cortex-M4F, `-Os`, `streamState` with the fakes' reads, ~0.3 k of it), 0.19 → 0.20:

| frame | bytes | 0.19 | 0.20 |
|---|---|---|---|
| bare board: fake servos at 0, the IMU's numbers set | 374 | 44.7 k | 5.0 k |
| the same with `slow` (once a second) | 505 | 64.3 k | 7.9 k |
| positions and currents set, `applied` | 471 | 50.4 k | 7.2 k |
| every number set (a walking robot's) | 652 | 53.7 k | 10.3 k |

At the bench's ~2 cycles an instruction (45 k ≈ 1.40 ms), a bare board's frame is ~0.16 ms from the
readings taken to the stamp, so `age_us.imu` p50 was expected to fall by ~1.25 ms, 2.2 → ~1.0 ms,
and the diagnostic build's `taken` → `stamped` from ~1.4 ms to ~0.15 ms, nearly all of it `taken` →
`built` (`built` is now every member but `age_us` written; `stamped` follows at once). A robot's
frame, every number set, ~0.3 ms. Flash +576 bytes (default build: 132608, RAM 71664 unchanged;
diagnostic 133984 / 76928; Feetech read-only 138808 / 74512). ArduinoJson stays: it parses every
request the scanner does not take (§6.4) and writes the short lines (the unprompted hello, errors,
the empty result); the arena is the requests'.

The **diagnostic build** checks this on the board stage by stage: `COPROC_DIAG_FRAME_STAGES=1`
(`core/coproc_config.h`, default 0; `cross_compile.sh --define COPROC_DIAG_FRAME_STAGES=1`; hello's
`firmware` ends in " diag"; host: `coproc_tests_diag`, `coproc_pty_diag`). Per paced frame it stamps,
in µs after the frame's edge: `notice` (the loop saw the edge), `imu_bus` (the read's bus end, the
driver's clock), `imu_in` (the sample taken and fused), `servo_in` (the servo read seen done),
`release`, `taken` (readings taken: formatting starts), `built` (the document built), `stamped`
(serialized, `age_us` stamped: exactly `age_us.imu`) and `queued`; and, from the sketch's USB queue,
`usb_wait` (queued → last byte handed to USB, outside `age_us`). The `stats` answer's (and hello's)
`diag` carries `frames` and each stage's `[min, p50, p95, max]` (20 µs buckets, exact min and max)
since the last report, which starts a new window (`core/frame_stages.h`); `coproc_tool.py stats`
prints them. The default build's code, wire and size are unchanged (132032 bytes flash, 71664 RAM,
as 0.19); the diagnostic build is 133344 / 76928 (0.20: 132608 / 71664 and 133984 / 76928). The
bench recipe is the README's.

**0.20 on the board** (2026-12-04, `3e95e80`; the README has the table and stages). `age_us.imu` p50
0.97 ms on the plain build (0.19: 2.21) and 1.10 ms on the one-servo bench read-only (2.34); the
diagnostic build's `taken` → `stamped` 140 µs, and its `stamped` p50 (990 µs) is `ages`' p50, which
confirms that the formatting was the age. CPU busy 18.2 % (29.9 %), 21.2 % with the servo (32.6 %).
No `seq` gaps; `|servo − IMU|` p50 0.17 ms, p99 0.24; every servo read answered. The read-back of
the HD-1910: `ctl_known` 0x1000, `torque_read` 0, `ctl_mismatch` 0, gains 32 / 40, limit 1000.
Noted: `check`'s traffic cost the IMU a sample and raised `read_max_us` to 1691 (52 without it), and
`coproc_tool.py stats --seconds` shows the read-back members as run differences (0).

**Failures.** A start-up that fails (no answer, a wrong CHIP_ID, a configuration that does not
load, settings that do not read back) is retried every 0.5 s, five times, then the driver stays
`failed` with the reason in `last_error`. Running, a failed read is no sample; ten in a row
(40 ms), or no new sample for 50 ms, start the chip again from its reset (`restarts`).

**What `read` reports.** Running with a sample at most 20 ms old: the fusion's estimate. Running
with an older one (reads failing): `false`, and the frame is skipped, never sent with an old
reading. **Not running at all** — starting, restarting, or failed: `true`, with `imu_ready` false
and a gyro of zeros, so the servos' readings still reach the host. A host gates the policy, the
fall detector and odometry on `imu_ready`, so those values are never used; and a board whose IMU
never starts fails the checker's frozen-gyro rule (§3.3.1), as it should.

**The fusion.** Mahony's complementary filter, proportional only, in float:

- The gyro (less its bias) is integrated as an exact rotation per sample. The accelerometer pulls
  the estimated up toward the measured one at **kp = 0.5 /s** (a 2 s time constant; walking's
  accelerations, at a few Hz, are left to the gyro), weighted down to nothing as |a| moves from
  10 % to 20 % away from 1 g, so an impact does not tilt the horizon. Mahony over Madgwick: the
  same cost, and its correction is a rate whose gain is a time constant, so the gate and the gain
  have a meaning one can check (`fusion_accelerometer_corrects_a_tilt_error`: 10° closes to 3.7°
  in 2 s, e⁻¹).
- **No integral term.** The gyro bias comes from **rest**: one second in which every gyro axis
  stays within 0.05 rad/s (max − min), every accelerometer axis within 0.5 m/s², the mean rate
  under 0.05 rad/s on every axis and the mean |a| within 10 % of 1 g. Its mean gyro is the bias,
  yaw included, which an integral on the accelerometer's error cannot see; every later rest
  measures it again (`still_windows`), so a bias that drifts with temperature is followed while
  the robot stands.
- **No magnetometer.** Yaw starts at 0 at the first rest and drifts only with what is left of the
  bias — the game rotation vector the XL330 robots' LSM6DSV16X gave (`duck-control/src/imu.rs`).

**`ready`, honestly.** False from start (and from any restart of the chip) until the first rest
has been measured: the bias is known and the tilt is the rest's mean accelerometer. So a board
lying still is ready about 1.5 s after power-on (0.5 s of start-up, 1 s of rest), and one that is
moving is not ready until it has been still for a second — what `robotd` already tells the person
("IMU converging (keep the robot still)"). Once ready it stays ready through impacts, saturation
and walking; only a gap of more than 100 ms between samples (the attitude across it is unknown)
or a restart of the chip clears it. Before ready the estimate follows the accelerometer quickly
(kp 5 /s) so a view of it is not stale, but it is flagged.

**Frames**, as the host's (`duck-control/src/imu.rs` `ImuData`; the simulator sends the same):
trunk x forward, y left, z up; `gyro` in the trunk frame; `gravity` world down seen from the trunk,
`q⁻¹·[0,0,−1]·q`, upright `[0,0,−1]` and pitched forward `+x` (`fall.rs`); `quat` trunk → world,
scalar first, with w ≥ 0 as the LSM6DSV16X's was. `coproc_tool.py check` checks that a ready
frame's gravity and quat are unit and agree.

**Mounting.** `IMU_BOARD_TO_TRUNK` (`imu_config.h`) rotates each sample from the board's frame —
the BMI270's own axes — into the trunk's, accelerometer and gyro alike, before the fusion: the
role `SflpDecoder::DEFAULT_MOUNT` played on the host. It is **identity until the board is
mounted** (lying flat, components up, reads upright): neither `porting.md` nor the replica (whose
body IMU was a separate board) says where it goes. The board's axes, read on the bench: +x towards
the D2–D12 side, +y towards the USB end, +z out of the component side. The robot standing upright
sets the rotation.

**Checked on a bare board** (2026-12-01, PR #13; the README has the table): it starts at 400 kHz
with no I2C error, the axes and gyro signs are as above, a read costs ~1.3 ms on the real bus,
yaw drifts ~0.01° a minute at rest, and heavy USB traffic costs it 0.3 % of samples. **Still
open**: the rest thresholds against a robot whose servos hold (one that buzzes may never look
still), and `missed` while the loop also carries the servo bus. The `imu` counters reach
`robotctl health` (§3.2.1), so a board on the robot can be checked there without the checker.

### 6.7 How busy the CPU is: the loop's stages

Firmware 0.13. The question it answers: how much of the board's CPU the loop uses, and so how much
is left for fifteen servos. The loop never sleeps or yields — it spins — so "time inside the loop"
is always 100 % and says nothing; and mbed's own CPU statistics (`mbed_stats_cpu_get`, built into
core 4.6.0's `libmbed.a`) count only the RTOS idle thread, which a spinning loop never lets run.

**What is measured.** Each loop pass is cut into stages that tile it with no hole, each mark
closing the stage that ran since the last: `other` (the host-connected check, the status LEDs),
`drain` (requests read and answered), `bus` (the servo bus driver's poll), `imu` (the IMU driver's
poll: a BMI270 read and the fusion; paced, since 0.15, also the servo read the core requests at the
edge, whose request is transmitted from inside it), `tick` (the watchdog and a `state` frame, and
since 0.17 a waiting `stats` answer, §6.1), `pump` (output
handed to USB), `gap` (from the last mark to the next pass: the sketch's bookkeeping and anything
between passes), and `wait` (the loop blocked waiting for input on purpose: only the pty simulator
has it). For each stage the meter keeps its total time and its **cheapest single pass** since boot
(`core/cpu_meter.h`). The board's clock is the Cortex-M4's DWT cycle counter (64 MHz; `cpu.clock`
`"dwt"`, or `"micros"` if the counter would not start); the pty's is the monotonic clock in ns
(`"monotonic"`). The hello answer's `cpu` (§3.2.1) carries `passes`, `us` (each stage's total in
µs) and `min_ns` (each stage's cheapest pass in ns), the arrays in the order above, plus on the
board `rx_isr_us` / `rx_isrs` (the sketch's USB receive callback, time and count) and
`os_uptime_us` / `os_idle_us` (mbed's uptime and its idle thread's time). Counts and totals are
32 bits and wrap (a stage's µs after 71 minutes of it); a reader takes differences modulo 2^32
between two answers, over runs shorter than that.

**What a reader computes** (`coproc_tool.py stats --seconds N`, between the counters read before the
run and those after — the `stats` answer's since 0.16, the hello's before):

- *wall* = the sum of every stage's difference. Measured; the stages leave no hole.
- a stage's *share* = its difference / wall. Measured.
- a stage's *work* = its difference − passes × its cheapest pass. An **estimate**: a stage's
  cheapest pass is what it costs with nothing to do (an empty ring, no read due), so what is above
  it is time spent doing something.
- **busy** = the sum of the stages' work, `wait` excluded, / wall; *spinning* = wall − busy −
  `wait`: the loop going round with nothing to do, which more work would replace. Headroom is
  roughly 100 % − busy.

**Its limits.** Busy counts all the CPU did while it was awake, not only the loop's own code: an
interrupt (USB, the I2C and UART drivers) or another mbed thread that runs during a stage is that
stage's time — `rx_isr_us` says how much of it was the USB receive callback, and the USB driver's
own interrupt work around that callback is not counted anywhere separately. A wait that spins
counts as busy, which is right for headroom (the CPU can do nothing else then): the Feetech
driver's transmit blocks 10 µs a byte inside `bus`, and Wire1's BMI270 read (~1.3 ms every 4 ms,
§6.6) blocked inside `imu` until firmware 0.19 put it on the TWIM (still so in a `wire1` build). Time the CPU slept is not in wall at all — the cycle counter stops in
WFI — and only the loop blocking in an RTOS wait (a Wire transfer that waits on a semaphore rather
than spinning, say) would let mbed's idle thread run; `os_idle_us` over the run says whether that
happened and how much, and the tool sets the meter's wall beside mbed's uptime. The cheapest
pass is since boot, so a stage whose idle cost has risen since is credited with a little work it
did not do; it also counts the meter's own marks (about 100 cycles a pass, ~1.5 µs, on the board)
as spinning, not work. The answer read before the run is inside the run (a hello's in its
`drain` pass; since 0.17 a `stats` answer's in the `tick` pass after a frame); the one after is not.

## 7. Not covered yet

- `servo_identity` and the impact guard are `None` from this backend; neither is needed to walk.
- The hardware drivers **on a robot**. The HD-1910 driver (§6.5) has read all fifteen servos on one
  bus at 100 Hz and driven each of them, loose on the bench with free horns (2026-12-05 to 12-07);
  the BMI270 driver and fusion (§6.6) have run on the board, alone and with those servos on the bus.
  Neither has seen an assembled robot: joints under load, the walking loop, the supply sagging.
  The default build is still for a bare board: fake servos and the board's own BMI270.
  `coproc-firmware/README.md` tracks them.
- The per-robot tables: `JOINT_DIRECTION` is all +1 until this body's joints are checked one by one,
  and the core clamps targets at ±π, not at the joints' real limits
  (`docs/ideas/hd1910-commissioning.md` §8 is the checklist).
- Where the board sits in the trunk: `IMU_BOARD_TO_TRUNK` is identity until it is mounted (§6.6).
- The BMI270's read on the TWIM (firmware 0.19, §6.6) is checked on the board (2026-12-03). Not yet:
  under a robot's load. Why `age_us.imu` did not fall by the ~0.7 ms the shorter read suggested is
  accounted for from the bench's own numbers (§6.6, "Where a frame's age goes": ~1.4 ms of it was
  the frame's formatting). Firmware 0.20 writes the frame straight into the line (§6.6: ~5 k
  instructions for a bare board's frame against ~45 k) and is checked on the board (2026-12-04:
  `age_us.imu` p50 0.97 ms against 2.2, the diagnostic build's stages agreeing). Not yet: under a
  robot's load.
- The measurement §4 asks for: built (protocol 3, firmware 0.14; `robotctl health`'s `ages`) and
  taken on the one-servo bench (§4.3: p99 18 ms at use, inside the training's 15–30 ms). Firmware
  0.15's pacing by the data-ready (§4) is benched too (§4.3: P0.11 is the data-ready, `|servo −
  IMU|` p99 0.25–0.43 ms). On a robot it is also to be
  taken walking, with fifteen servos and the loop's real load.
- The firmware's `torque` is its record of what the bus last accepted; since firmware 0.18 the
  HD-1910 driver reads torque enable (40), the torque limit and the running gains back as well,
  round-robin, and reports them as `slow.torque_read` and `bus`' read-back members (§6.5). The
  host logs a disagreement and `robot.health` carries the read-back (`coproc.torque_read`,
  `torque_read_agrees` and the bus' `ctl_*` members, §3.2.1; API 77, `robotctl health`'s `torque read
  back` line). One thing acts on it: `robot.enable` turning the policy on is refused, as an ordinary
  `IntentResult` refusal (no API change), when the read-back is present, no older than 3 s
  (`TORQUE_READ_MAX_AGE_MS`; older is unknown) and says a present joint holds no torque while the
  latch says the robot is torqued; the reason names the joints and says to run `robotctl health`,
  check the servo supply and `robot.init` again. Absent, stale or latch-unknown read-backs never
  refuse. **A disagreement that starts mid-walk stops the walk.** While the policy drives the legs,
  the control loop judges the same condition on every new `slow` read-back (`torque_read_seq`, one
  per frame), and two fresh frames in a row that disagree clear `enabled` as `robot.enable off`
  does: the gait stops and the robot holds or stands as on any disable. Torque is left on (a robot
  with one servo out falls harder limp), and an ERROR names the joints and the mask. There is no
  new field: `robot.health` shows `torque_read_agrees: false`, and nothing resumes by itself, so
  walking restarts only on a new `robot.enable`, which the refusal above keeps refused until the
  read-back agrees. A frame without a read-back, an agreeing one, a stale one, a limp latch and a
  Dynamixel bus never count; and nothing counts while a sit, rest or power-off is under way, whose
  control writes (torque, gain) also forget every read-back until each joint is read again (§6.5).
  The read-back itself has run on all fifteen servos (`coproc_tool.py step` waits on it before and
  after torque); `robotd`'s refusal and its mid-walk stop have not yet run against a real servo.
