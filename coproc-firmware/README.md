# Co-processor firmware

The firmware for the microcontroller that owns Microduck's servo bus and body IMU, and talks to
`robotd --coproc` over one serial link. [`docs/design/coproc.md`](../docs/design/coproc.md) owns
the protocol, the watchdog and what the co-processor owes; this directory implements it and does
not restate it. `duck-control/src/coproc.rs` is the host half.

First target: Arduino Nano 33 BLE Sense Rev2 → URT-2 → Feetech HD-1910, with the onboard BMI270.

**Status: step 1.** The protocol core is complete and tested on the host, and runs against the real
`robotd`. The servo and IMU drivers do not exist yet: the sketch runs the core on fakes.

## Layout

```text
core/                 the portable core: C++17, no Arduino headers, no heap per line
  coproc.h/.cpp         requests, answers, desired state, the watchdog, the `state` stream
  coproc_hal.h          what the core needs from the board: Bus, Imu, Clock, Link
  coproc_config.h       the numbers shared with the host, and how ArduinoJson is built
  coproc_json.h         the fixed arena ArduinoJson allocates from
  line_framer.h         bytes to bounded lines
  fake_hal.h            a body made of nothing: for tests, the pty simulator and the sketch
  library.properties    so the board build can take core/ as an Arduino library
test/                 host unit tests (a small self-written harness; no framework is needed)
host/coproc_pty.cpp   the core on a fake body, speaking on a pseudo-terminal
arduino/coproc/       the sketch: the core wired to USB CDC, millis() and (for now) fakes
tools/coproc_tool.py  a Python fake co-processor, and a conformance checker for any co-processor
third_party/ArduinoJson/  ArduinoJson 7.4.2, MIT
```

ArduinoJson is the single header built from tag `v7.4.2` (commit `733bc4ee`) with the library's
own `extras/scripts/build-single-header.sh`; its licence is beside it. It is configured once, in
`coproc_config.h`, so the host tests run the number handling the board runs (floats, 64-bit ids,
NaN written as `null`). It allocates only from an 8 KB arena inside `Coproc`, reset after every
line; the tests print the high-water mark of the worst traffic.

## Host tests

```sh
cmake -S coproc-firmware -B /tmp/coproc-build
cmake --build /tmp/coproc-build -j
ctest --test-dir /tmp/coproc-build --output-on-failure
```

`coproc_tests` is the suite; `coproc_tests [substring]` runs the cases whose name contains it.
`coproc_tests_small` is the same suite on a 4 KB arena, which ctest uses to exhaust it on purpose.
Each test's comment says which failure it prevents.

## Without the board: a fake co-processor, and the checker

Two fakes speak the protocol on a pty. `coproc_pty` (built above) is the firmware's own core on a
fake body; `coproc_tool.py fake` is a Python one, standard library only, streaming at 50 Hz:

```sh
/tmp/coproc-build/coproc_pty --link /tmp/coproc-pty          # prints the pty's path
python3 coproc-firmware/tools/coproc_tool.py fake --link /tmp/coproc-pty
```

The checker plays the host against any co-processor — either fake now, the board later — and
prints PASS or FAIL per check, exiting non-zero on any FAIL:

```sh
python3 coproc-firmware/tools/coproc_tool.py check                       # starts the Python fake
python3 coproc-firmware/tools/coproc_tool.py check --port /tmp/coproc-pty
python3 coproc-firmware/tools/coproc_tool.py check --port /dev/ttyACM0   # the board
```

It checks the hello answer, the stream (rate, shape, `seq`, a gyro that is not frozen, `slow`),
`applied` against the ids sent, the error answers, and the watchdog's timings with the default and
with `hello`'s durations. The latch is checked from `state`'s `torque`: false after limp, still
false on a `cmd` with `torque` null or false, true after `"torque":true` — with targets at the pose
the robot is in, so it enables torque without moving a joint. `--move` adds a second witness: it
aims joint 0 0.05 rad away and expects it to stay put until torque comes back. **On a real robot,
`--move` moves a joint: put it on a stand.** `--skip-watchdog` skips everything that enables
torque. It cannot provoke the unprompted `hello`; it notes one if it hears it.
pyserial is optional: termios opens the port, and pyserial is used only for a speed termios lacks.

## `robotd` against the C++ core, on a development machine

The end-to-end check before there is a board: the real `robotd` on one side of a pty, the
firmware's own core (`coproc_pty`) on the other. Linux or macOS; on Linux `robotd` needs the C
libraries `CONTRIBUTING.md` lists. Nothing here needs root, and nothing is written under `/run`,
`/var/lib` or `/etc`.

**Build** both halves once:

```sh
cmake -S coproc-firmware -B /tmp/coproc-build && cmake --build /tmp/coproc-build -j
cargo build -p robotd -p robotctl
```

**Terminal 1 — the co-processor.** It prints the pty's real path and creates `/tmp/coproc-pty`
pointing at it, then logs every watchdog change and a running count:

```sh
/tmp/coproc-build/coproc_pty --link /tmp/coproc-pty
```

**Terminal 2 — `robotd`.** `--no-policy` so no ONNX runtime is needed; `--socket` and `--vetbook` so
it writes only under `/tmp`:

```sh
RUST_LOG=info target/debug/robotd --coproc /tmp/coproc-pty --no-policy \
  --socket /tmp/robotd.sock --vetbook /tmp/vetbook.json
```

**Terminal 3 — drive it:**

```sh
target/debug/robotctl --robot-socket /tmp/robotd.sock health
target/debug/robotctl --robot-socket /tmp/robotd.sock robot init
target/debug/robotctl --robot-socket /tmp/robotd.sock robot relax --yes
```

### What a pass looks like

| step | `robotd` (terminal 2) | `coproc_pty` (terminal 1) |
|---|---|---|
| start | `co-processor link open … protocol=2`, then `co-processor answered hello protocol=2`, then `control loop running joints=15 hz=50.0`, all within about 10 ms. No `no state from the co-processor yet` | `hello from a host`, then `watchdog ok` within about 10 ms; no `hold` |
| a fresh co-processor | `watchdog tripped step="limp"` then `watchdog: following commands` — it had been alone for more than 2 s before `robotd` came | `watchdog limp (torque off)` → `watchdog ok (torque off)`: torque stays off |
| `health` | — | — ; `robotctl` prints `robot healthy`, `loop ~50 of 50.0 Hz · 0 missed`, `bus ok`, `imu ready`, `battery 7.60 V`. `updaterd` and `configd` read *unavailable*: they are not running, which is expected |
| `robot init` | `torque on=true`, `robot.init: torque on, ramping to the home pose`, then `at the home pose` | `watchdog ok (torque on)`; the running count shows `applied` equal to the last `cmd` and `torque on` |
| stop `robotd` (Ctrl-C) | `control loop stopped` | `watchdog hold (torque on)` at 100 ms, then `watchdog limp (torque off)` at 2 s |
| start `robotd` again | `answered hello`, `watchdog: following commands` | `hello from a host`, `watchdog ok (torque off)` — **torque stays off until something enables it**; `robot init` again turns it on. Restarted within 2 s of a stop with torque on: `hold (torque on)` → `hello from a host` → `watchdog ok (torque on)` about 10 ms later |

And, throughout, **no `the co-processor's newest state is … ms old`** (stale reads) and no
`not keeping up with commands` once the loop runs. `coproc_pty`'s running line
(`N lines in (… cmd, 1 hello), applied N, … frames out, … dropped, torque …, kp …`) should show
`applied` equal to the commands received; a few `dropped` frames are the pty filling before
`robotd` drains it and are harmless.

### Seen on the first run (2026-11-29), and since

During `robot init`, right after `torque on=true`, the watchdog went to `hold` once and back to
`ok`. It did not happen again in 18 further runs — including under CPU load and with a cold page
cache: once the loop is running the longest gap between `cmd`s is under 30 ms, and the torque-on
tick sends two. `robotd`'s init path has no pause in it; every tick writes. The most likely cause
was a one-off stall of the host process of more than 100 ms. The watchdog did its job: it held,
and the next `cmd` took the robot back. If it is seen again, timestamps on the `cmd` lines (for
example `coproc_pty` logging the gaps between them) will settle it.

Startup, measured after the first-read wait was added: `hello from a host` is followed by
`watchdog ok` within about 10 ms, with no `hold` in between. The first read of a link waits up to
50 ms (`FIRST_STATE_WAIT`) for the stream to start, so `robotd` adopts the pose and sends its first
`cmd` straight away. Before that change, the first read always found no state yet, `robotd` waited
its one-second startup retry, and the co-processor held for that second on every start. A
co-processor that opens but never streams still gets the ordinary retry: one attempt a second and
one warning.

### The conformance checker against the same core

`robotd` is one host; the checker is a stricter one. With terminal 1 still running and `robotd`
stopped:

```sh
python3 coproc-firmware/tools/coproc_tool.py check --port /tmp/coproc-pty
```

It ends `PASSED: 0 check(s) failed`.

### When it does not work

- **`no state from the co-processor yet` on every tick:** `coproc_pty` is not running, or
  `robotd` was given a different path than `--link`.
- **`co-processor at …: No such file or directory`:** the link is created by `coproc_pty`; start it
  first. `robotd` retries every tick, so starting it afterwards also works.
- **Repeated `seq` / stale counts with the Python fake:** it streams at exactly 50 Hz, which beats
  against `robotd`'s 50 Hz loop. `coproc_pty` streams at 100 Hz for that reason.
- **`robot relax` refuses:** it asks for `--yes`, because on a robot it drops it.

## On the board

Not built in this repository's CI, and not yet compiled for the board. With arduino-cli and the
`arduino:mbed_nano` core installed:

```sh
arduino-cli compile --fqbn arduino:mbed_nano:nano33ble \
  --library coproc-firmware/core --library coproc-firmware/third_party/ArduinoJson \
  coproc-firmware/arduino/coproc
arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p /dev/ttyACM0 coproc-firmware/arduino/coproc
```

## Still to do

- **The Feetech HD-1910 driver**, a `coproc::Bus` on `Serial1` through the URT-2: sync read of all
  fifteen joints, the mapping from `JOINT_IDS` and from the XL330 gain units `kp` arrives in, the
  real joint limits (the core clamps to ±π until then), currents, voltage, temperatures and error
  bits.
- **The BMI270 and the fusion**, a `coproc::Imu` in the trunk frame, with an honest `ready`.
- **Flashing and bring-up**: compile and upload the sketch, then run the checker against the
  board. Confirm on the board that a host which holds the port open but stops reading cannot block
  the loop (and with it the watchdog); see the TODO in the sketch.
- The age measurement `coproc.md` §4 asks for, once a real body streams.
