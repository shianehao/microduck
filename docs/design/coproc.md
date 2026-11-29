# The co-processor backend — a microcontroller owns the bus

Status: draft · Date: 2026-11-29

A fourth implementation of `duck_control::io::RobotIo`, beside `DynamixelIo` (the bus on the
board's own UART), `RemoteIo` (a body in MuJoCo, [`simulation.md`](simulation.md)) and `FakeIo`.
Here a **microcontroller owns the servo bus and the body IMU**, fuses orientation itself, and talks
to `robotd` over one serial link. `duck-control/src/coproc.rs` is the host half; the co-processor's
firmware is not in this repository, and this page is what it owes.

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
  `read` returns it at once.
- `write` **sends** a `cmd` and returns. So do `set_gain`, `set_torque`, `set_goal_pwm` and
  `reboot`.

What makes that safe is that a `cmd` is **the whole desired state** — targets, gain, torque and
PWM cap, on every tick — not a change. A lost line is corrected twenty milliseconds later by the
next; nothing is retransmitted and nothing needs an acknowledgement. A change of gain or torque is
sent at once rather than waiting for the next tick.

## 3. The wire

Newline-delimited JSON shaped like a pared-down JSON-RPC 2.0: no `"jsonrpc"` member, no batches,
one peer. A line that will not parse is counted and skipped; the newline is the resynchronisation
point. Units are the robot's own — radians, rad/s, mA, volts, °C — and the IMU is already in the
trunk frame, the same shapes the simulator sends, so nothing on the host converts. Joints are in
`duck_ipc_proto::JOINT_NAMES` order. About 1 KB a tick, 50 KB/s at 50 Hz.

**Requests** (host → co-processor) carry an `id` that only grows within a run:

```json
{"id":1,"method":"hello","params":{"protocol":1,"joints":15,"watchdog_hold_ms":100,"watchdog_limp_ms":2000}}
{"id":2,"method":"cmd","params":{"targets":[0.0, …15],"kp":120,"torque":true,"pwm":null}}
{"id":3,"method":"reboot","params":{"servo":23}}
```

- `cmd.targets` is absent until the loop has written once; until then the co-processor holds
  where it is. `null` for `kp`, `torque` or `pwm` means "not set yet": leave it as it is.
- `reboot` is the one event rather than state; it is sent once, and the next `cmd` carries the
  gains the reboot reset.

**Answers** (co-processor → host) are **optional and may be late**. The host never waits for one:

```json
{"id":1,"result":{"protocol":1}}
{"id":3,"error":{"code":-32602,"message":"no servo 23"}}
```

An `error` is logged with a running count. The only `result` the host keeps is `hello`'s.

**Notifications** (co-processor → host) have no `id`:

```json
{"method":"state","params":{"seq":812,"positions":[…15],"velocities":[…15],"currents_ma":[…15],
 "imu":{"gyro":[x,y,z],"gravity":[x,y,z],"quat":[w,x,y,z]},"imu_ready":true,
 "applied":2,"watchdog":"ok","slow":{"volts":7.6,"temps_c":[…15]},"hw":[…15]}}
{"method":"hello","params":{"protocol":1}}
```

- `seq` is the co-processor's frame counter. A repeat is counted as a stale read, as a repeated IMU
  block on the bus is.
- `currents_ma` is optional: absent is not zero load. `imu_ready` absent reads as not converged.
- **`applied`** is the `id` of the last `cmd` applied. It is how the host knows a command landed
  without waiting for it: a gap of more than ten between the last `id` sent and `applied` is
  logged as the co-processor not keeping up, once, and again when it catches up.
- `watchdog` is `ok`, `hold` or `limp` (§5); the host logs transitions.
- `slow` (about once a second) and `hw` (latched error bits) are kept until replaced.
- An **unprompted `hello`** means the co-processor has just started — reset or plugged in. It has
  lost the desired state, which the next `cmd` carries whole.

A protocol mismatch is **logged and served**, not refused: the frames are named JSON, so a field
that really changed fails to parse on its own and says which.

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

A `cmd` returns it to `ok`. Holding first rides out a lost line or a slow tick without dropping the
robot; going limp second keeps a robot whose host has died from staying stiff and hot. The deadman
in `robotd` (intents stop → the robot stops) is unchanged and still applies above this.

## 6. What the co-processor owes, in one list

1. Answer the bus: read every servo and the IMU, apply the desired state from each `cmd`.
2. Stream `state` at ≥ 50 Hz with an increasing `seq`, in the units and frames of §3.
3. Fuse orientation and report `imu_ready` honestly; never smooth the gyro into a constant — a
   frozen-looking IMU is how a stopped sampler is detected.
4. Report `applied`, `watchdog`, and `slow` about once a second.
5. Implement §5's two steps with the durations from `hello`.
6. Send an unprompted `hello` when it starts.
7. Answer requests it cannot honour with `error`, never with silence that looks like success.

## 7. Not covered yet

- `servo_identity` and the impact guard are `None` from this backend; neither is needed to walk.
- `robotd` has no `[bus]` key for this; `--coproc` on the command line (a systemd drop-in on a
  robot) is the switch until it earns one.
- The co-processor firmware, and the measurement §4 asks for.
