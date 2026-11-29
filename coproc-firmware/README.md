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

## `robotd` against a fake

```sh
cargo build -p robotd
RUST_LOG=info target/debug/robotd --coproc /tmp/coproc-pty --no-policy \
  --socket /tmp/robotd.sock --vetbook /tmp/vetbook.json
```

`--no-policy` so no ONNX runtime is needed; `--socket` and `--vetbook` so nothing is written under
`/run` or `/var/lib`. `robotctl --robot-socket /tmp/robotd.sock robot init` enables torque and
ramps to the home pose through the fake. `robotd` logs the link opening, `co-processor answered
hello`, and each watchdog change; the fake logs the `hello`, the first `cmd` and a running count.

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
