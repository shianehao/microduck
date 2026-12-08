# Co-processor firmware

The firmware for the microcontroller that owns Microduck's servo bus and body IMU, and talks to
`robotd --coproc` over one serial link. [`docs/design/coproc.md`](../docs/design/coproc.md) owns
the protocol, the watchdog and what the co-processor owes; this directory implements it and does
not restate it. `duck-control/src/coproc.rs` is the host half.

First target: Arduino Nano 33 BLE Sense Rev2 → URT-2 → Feetech HD-1910, with the onboard BMI270.

**Status: step 1, and both drivers written.** The protocol core is complete and tested on the
host, and runs against the real `robotd`. The Feetech HD-1910 driver (0.6) is written and
host-tested on simulated servos, has **read one servo** (2026-12-02, read-only), **driven
four, one at a time, through the step run of step 5** (2026-12-04, [what it showed](#step-5-seen-on-the-bench-2026-12-04-83-v-battery-no-current-limit)
and [between servos](#step-5-on-servos-11-13-and-14-the-spread-between-servos-2026-12-04-83-v-battery-no-current-limit),
and [one of them again on 0.22](#step-5-on-servo-13-again-on-firmware-022-2026-12-04-83-v-battery-no-current-limit)),
then **fifteen on one bus** ([2026-12-05](#step-5-on-fifteen-servos-the-ranking-2026-12-05-8-v-battery-no-current-limit)); the BMI270 driver and fusion
(0.7) have **run on a bare board** (2026-12-01): it starts, its axes are as below, and the gyro
agrees with the accelerometer on every axis. Since 0.8 the default build runs **fake servos and
the board's own BMI270**; `--define COPROC_IMU_BMI270=0` puts the fake IMU back. See [The Feetech
HD-1910 bus](#the-feetech-hd-1910-bus-06-read-only-on-one-servo) and [The BMI270 and the
fusion](#the-bmi270-and-the-fusion-on-by-default-since-08).

## Layout

```text
core/                 the portable core: C++14 (the board's gnu++14), no Arduino headers, no heap per line
  coproc.h/.cpp         requests (`cmd`, `hello`, `stats`, `reboot`), answers, desired state, the watchdog, the `state` stream
  coproc_hal.h          what the core needs from the board: Bus, Imu, Clock, Link
  coproc_config.h       the numbers shared with the host, and how ArduinoJson is built
  coproc_json.h         the fixed arena ArduinoJson allocates from
  json_text.h           a line written member by member, numbers as ArduinoJson writes them: hello, `stats`, `state`
  state_text.h          the `state` frame through json_text.h, `age_us` stamped last (0.20, coproc.md §6.6)
  line_framer.h         bytes to bounded lines
  cmd_scan.h            the host's every-tick `cmd`, read in place; any other line goes to ArduinoJson
  status_led.h          what the board's status LEDs show, decided where the tests can see it
  cpu_meter.h           where the loop's time goes, stage by stage: hello's and `stats`'s `cpu` (coproc.md §6.7)
  frame_stages.h        the diagnostic build's (COPROC_DIAG_FRAME_STAGES): a paced frame's stages from its edge (§6.6)
  fake_hal.h            a body made of nothing: for tests, the pty simulator and the sketch
  feetech_regs.h        the HD-1910's instructions and registers, each with its source
  feetech_protocol.h/.cpp  Feetech packets: build, checksum, sign-magnitude, a status parser
  feetech_bus.h/.cpp    FeetechBus, the HD-1910 bus as a coproc::Bus over a HalfDuplexPort
  feetech_config.h      the per-robot table: each joint's direction and zero (calibration fills it)
  bmi270_regs.h         the BMI270's registers and values, each with its source
  bmi270.h/.cpp         Bmi270 (the chip's start-up and reads over an I2cPort) and Bmi270Imu, a coproc::Imu
  twim_port.h/.cpp      TwimPort: the I2cPort on the nRF52840's TWIM by EasyDMA, the read off the loop (0.19)
  bmi270_config.cpp     Bosch's 8 KB configuration file as one array (from third_party/bosch_bmi270)
  imu_fusion.h/.cpp     ImuFusion: Mahony, the gyro bias from rest, an honest `ready`
  imu_config.h          the per-robot table: the board's rotation into the trunk
  library.properties    so the board build can take core/ as an Arduino library
test/                 host unit tests (a small self-written harness; no framework is needed)
  sim_feetech.h         fifteen simulated HD-1910s on one half-duplex line, for the driver's tests
  sim_bmi270.h          a BMI270 simulated register by register on an I2C bus, for the IMU's tests
  sim_twim.h            the nRF52840's TWIM simulated in front of it: bus time, NACK, a held bus
host/coproc_pty.cpp   the core on a fake body, speaking on a pseudo-terminal (`--bmi270`: the IMU driver on
                        sim_bmi270.h; `--twim`: through the TWIM port on sim_twim.h)
arduino/coproc/       the sketch: the core wired to USB CDC, millis(), fakes, the Feetech bus, the BMI270
tools/coproc_tool.py  a Python fake co-processor, a conformance checker, and bench helpers
                        (`step`: bring-up step 5's torque-on step response; `sweep`: breaking in
                        loose servos on the same guards)
tools/step_analysis.py  `step`'s analysis: metrics, a simple model, BAM M6 hypotheses (numpy)
tools/test_step.py    unittest for both, on synthetic runs and the fake (`python3 -m unittest`)
tools/test_rank.py    unittest for `step_analysis.py --rank` (stubbed analyses, one short real one)
tools/test_sweep.py   unittest for `sweep`: its planning, and whole runs against the fake with faults
tools/cross_compile.sh  the board build (step 4 below) as one check, with flash/RAM limits and
                        --define for the sketch's build switches
third_party/ArduinoJson/  ArduinoJson 7.4.2, MIT
third_party/bosch_bmi270/ the BMI270's configuration file from Bosch's BMI270_SensorAPI v2.71.8, BSD-3-Clause
```

ArduinoJson is the single header built from tag `v7.4.2` (commit `733bc4ee`) with the library's
own `extras/scripts/build-single-header.sh`; its licence is beside it. It is configured once, in
`coproc_config.h`, so the host tests run the number handling the board runs (floats, 64-bit ids,
NaN written as `null`). It allocates only from an 8 KB arena inside `Coproc`, reset after every
line; the tests print the high-water mark of the worst traffic.

The BMI270's configuration file is the bytes of `bmi270_config_file[]` from Bosch Sensortec's
BMI270_SensorAPI v2.71.8 (`bmi270.c`), as Arduino ships it inside `Arduino_BMI270_BMM150` 1.2.4,
unchanged; the file's header records its CRC-32 and SHA-256, `test_bmi270` checks the CRC, and
Bosch's licence is beside it. Only that array is vendored: the driver is this repository's own,
over an `I2cPort`, so it builds and runs in the host tests.

## Host tests

```sh
cmake -S coproc-firmware -B /tmp/coproc-build
cmake --build /tmp/coproc-build -j
ctest --test-dir /tmp/coproc-build --output-on-failure
```

`coproc_tests` is the suite; `coproc_tests [substring]` runs the cases whose name contains it.
`coproc_tests_small` is the same suite on a 4 KB arena, half the board's, and ctest runs all of
it: the arena runs out on purpose in some cases, and nothing may crash or write a cut line when it
does (since 0.10 the hello answer degrades instead, `docs/design/coproc.md` §6.1).
`coproc_tests_diag` is the suite again on the diagnostic build (`COPROC_DIAG_FRAME_STAGES=1`, coproc.md
§6.6), with `coproc_pty_diag` beside it: the stamps must change nothing else.
Each test's comment says which failure it prevents.

## Without the board: a fake co-processor, and the checker

Two fakes speak the protocol on a pty. `coproc_pty` (built above) is the firmware's own core on a
fake body; `coproc_tool.py fake` is a Python one, standard library only, streaming at 50 Hz:

```sh
/tmp/coproc-build/coproc_pty --link /tmp/coproc-pty          # prints the pty's path
python3 coproc-firmware/tools/coproc_tool.py fake --link /tmp/coproc-pty
```

`coproc_pty --bmi270` puts the real BMI270 driver and fusion under the core instead of the fake
IMU, on the tests' simulated chip lying flat and still with the chip's noise: its start-up runs,
`imu_ready` goes true about 1.4 s after start, and `coproc_tool.py stats` prints its `imu` counters.
The pty keeps the fake IMU by default although the board's build no longer does: what runs against
the pty is the host, and an IMU that is ready at once keeps that check about the link. Its
`firmware` says which (`microduck-coproc/0.19 pty fakeimu` or `… pty bmi270-sim`), and so does
hello's `imu.driver` (`fake` or `bmi270`); its servos are always the fake, `bus.driver` `fake`.
`--bmi270 --twim` reads the simulated chip through the board's TWIM port (0.19) on a simulated
TWIM, each data read on the bus for its 623 µs while the loop runs on (`… pty bmi270-sim twim`;
hello's `imu.i2c` `twim`). The pty's fake servos are sampled as the frame is written, so its
`ages` there show `|servo - imu|` as the IMU's whole age — a pty artefact, not the board's.
Under `--bmi270` the frames are paced by the simulated chip's data-ready pin, as the board's are
since 0.15 ([below](#pacing-by-the-imus-data-ready-015)); `--drdy-unwired` gives a pin that never
moves (the fallback, `imu.drdy` `free (no edge)`), `--no-drdy` the build without pacing (`… nodrdy`),
and `--paced` paces the fake IMU's 5 ms samples instead (`… pty fakeimu paced`). On the pty the
fake servos report when they were synthesised, so `|servo − imu|` there is the edge-to-frame time
(~0.1 ms with the pty's 100 µs poll), not the board's.

The checker plays the host against any co-processor — either fake now, the board later — and
prints PASS or FAIL per check, exiting non-zero on any FAIL:

```sh
python3 coproc-firmware/tools/coproc_tool.py check                       # starts the Python fake
python3 coproc-firmware/tools/coproc_tool.py check --port /tmp/coproc-pty
python3 coproc-firmware/tools/coproc_tool.py check --port /dev/ttyACM0   # the board
```

It checks the hello answer, the stream (rate, shape, `seq`, a gyro that is not frozen, `slow`, and
on frames with `imu_ready` true that gravity and quat are unit and agree),
`applied` against the ids sent, the error answers, and the watchdog's timings with the default and
with `hello`'s durations. The latch is checked from `state`'s `torque`: false after limp, still
false on a `cmd` with `torque` null or false, true after `"torque":true` — with targets at the pose
the robot is in, so it enables torque without moving a joint. `--move` adds a second witness: it
aims joint 0 0.05 rad away and expects it to stay put until torque comes back. **On a real robot,
`--move` moves a joint: put it on a stand.** `--skip-watchdog` skips everything that enables
torque. It cannot provoke the unprompted `hello`; it notes one if it hears it. Its session
(coproc.md §3.1.1) is read-only unless `--write`: then `"torque":true` must be refused (code 1,
torque stays false) rather than bring torque back; `--write` checks the writable side, and
`--present MASK` narrows the joints. CI runs both against the pty (`tools/ci_check_pty.sh`).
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

`--coproc` is the one-run override; a robot built this way names the port in its params file
instead, `[bus] coproc = "/dev/ttyACM0"` (`docs/design/coproc.md` says how the two combine). The
same run from a file: `printf '[bus]\ncoproc = "/tmp/coproc-pty"\n' > /tmp/robotd.toml` and
`--params /tmp/robotd.toml` in place of `--coproc …`.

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
| `health` | — | — ; `robotctl` prints `robot healthy`, `loop ~50 of 50.0 Hz · 0 missed`, `bus ok`, `imu ready (fake IMU)`, the `coproc` block below, `battery 7.60 V (63%) (fake bus)`. `updaterd` and `configd` read *unavailable*: they are not running, which is expected |
| `robot init` | `torque on=true`, `robot.init: torque on, ramping to the home pose`, then `at the home pose` | `watchdog ok (torque on)`; the running count shows `applied` equal to the last `cmd` and `torque on` |
| stop `robotd` (Ctrl-C) | `control loop stopped` | `watchdog hold (torque on)` at 100 ms, then `watchdog limp (torque off)` at 2 s |
| start `robotd` again | `answered hello`, `watchdog: following commands` | `hello from a host`, `watchdog ok (torque off)` — **torque stays off until something enables it**; `robot init` again turns it on. Restarted within 2 s of a stop with torque on: `hold (torque on)` → `hello from a host` → `watchdog ok (torque on)` about 10 ms later |

`health`, against `coproc_pty` 0.9, 12 s after `robotd` started (2026-12-02; the pty measures no
loop or ring, so those read 0):

```text
robot     healthy
  loop      50.0 of 50.0 Hz · 645 ticks · 0 missed · last 14 ms ago
  bus       ok (fake bus)
  imu       ready (fake IMU), 1 stale reads — 1 in 645
  coproc    microduck-coproc/0.9 pty fakeimu · protocol 2 · /tmp/coproc-pty
            as it reported when the link opened (12 s ago), counted from its boot:
            link  0 garbled · 0 errors · 0 dropped · 0 size-fixed · ring peak 0 B · loop max 0.0 ms
            imu   fake — an upright, still trunk, made up by the firmware
            bus   fake — no servos: battery, motor temperatures and joints are made up by the firmware
            robotd, on this link: 0 unreadable, 0 refused, 1 link
  battery   7.60 V (63%) (fake bus)
  motors    30 °C max (left_hip_yaw) · 30 °C mean (fake bus)
```

`(fake bus)` and `(fake IMU)` come from hello's `bus.driver` and `imu.driver` (`"fake"` since 0.9,
coproc.md §3.2.1), not from the firmware string; a firmware before 0.9 marks nothing. The age is
told to the second under a minute.

Since 0.16 the counters are live: `robotd` asks the board for them with `stats` every 5 s (coproc.md
§3.1.4), and the line above them says `live from the board (as of 3 s ago)`. **A bench check:** run
`robotctl health` twice a few seconds apart, and the board's counts (`link … errors`, `bus … cycles`)
move and the age stays under about 6 s; on the Feetech one-servo build the `bus` line ends `present
0x1000`. A board before 0.16 answers `stats` with method-not-found, `robotd` says so once at `info`,
and the line reads `as it reported when the link opened (N minutes ago)` — the `hello` snapshot
(coproc.md §3.2.1) — where a board's `imu` line read at connect can say `settle, not ready` under a
live `imu ready` above it. A `check:`
line appears only when something is worth a look — a link that is down, garbage or refusals, a
failed IMU, servo timeouts.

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

## On the board: building and flashing (flashed and checked)

> **Flashed and checked** on a bare board (USB only), 2026-12-01: Ubuntu 26.04.1 LTS (Linux
> 7.0), `arduino-cli` 1.6.0, core `arduino:mbed_nano` 4.6.0 (its `arm-none-eabi-gcc` 7-2017q4,
> i.e. 7.2.1), Python 3.14, Rust 1.98. Steps 2–6 ran as written; the checker passed. The first
> flash lost USB packets from the host; a build with the fix lost none (see [Finding the lost
> bytes](#finding-the-lost-bytes-pr-9)). The sketch as it is now — the same fix, applied without
> a linker flag (`microduck-coproc/0.2 usbfix`) — was flashed and confirmed the same day: no lost
> `cmd` under `bench` or `robotd`. (Steps 2 and 4 were first run in a Linux
> container with `arduino-cli` 1.3.1; the results matched.)

The sketch, as built by default, runs the core on **fake** servos and the board's own **BMI270**
(on by default since 0.8; the Feetech driver is behind a build switch that is off), so the board
needs **nothing connected but USB**, and every step below is safe on a bare board. Firmware before
0.8 ran a fake IMU by default; `--define COPROC_IMU_BMI270=0` still builds that.

### 1. What you need

- An Arduino Nano 33 BLE Sense Rev2 and a micro-USB cable that carries data, not only power.
- A Linux or macOS machine with this repository checked out. (Windows should work with
  `arduino-cli`, but `coproc_tool.py` opens ports with `termios`, so on Windows it needs pyserial.)
- Python 3 for the checker. pyserial is optional.

### 2. Install the toolchain

Install `arduino-cli` (see arduino.github.io/arduino-cli for the installer or a package), then the
board's core — "Arduino Mbed OS Nano Boards":

```sh
arduino-cli core update-index
```

```sh
arduino-cli core install arduino:mbed_nano
```

```sh
arduino-cli core list
```

The last should list `arduino:mbed_nano` (4.6.0 when this was checked). Expect about 120 MB of
downloads and about 590 MB in `~/.arduino15`. The Nano 33 BLE Sense Rev2 uses the same board as the
Nano 33 BLE: FQBN `arduino:mbed_nano:nano33ble`.

**Linux only — the port's permissions.** Either add yourself to the group that owns the port and
log in again:

```sh
sudo usermod -aG dialout "$USER"
```

or install the udev rules the core ships with: its `post_install.sh`, under
`~/.arduino15/packages/arduino/hardware/mbed_nano/<version>/` (for example `.../4.6.0/`), run
with `sudo`.

**Behind an HTTPS proxy.** `arduino-cli` does not read `HTTPS_PROXY`. Give it the proxy itself,
and, if the proxy re-signs TLS, the CA bundle:

```sh
export ARDUINO_NETWORK_PROXY="$HTTPS_PROXY"
export SSL_CERT_FILE=/path/to/proxy-ca-bundle.crt
```

(`arduino-cli config set network.proxy …` does the same persistently.) The package index lists
the core's archive at an `http://` URL; a proxy that only tunnels HTTPS refuses it. If `core
install` fails that way, fetch the same file over `https://` from `downloads.arduino.cc` into
`~/.arduino15/staging/packages/` and run `core install` again — it checks the archive's checksum
and uses it.

### 3. Find the board

Plug it in, then:

```sh
arduino-cli board list
```

It should show a port — `/dev/ttyACM0` on Linux, `/dev/cu.usbmodem…` on macOS — with
`arduino:mbed_nano:nano33ble`. Use that port in every command below. Other USB serial devices
show up as `Unknown`; pick the line that names the board — on the first flash it was
`/dev/ttyACM1` (USB ID `2341:805a`), next to an unrelated `/dev/ttyACM0`. The Rev2 is reported as
"Arduino Nano 33 BLE".

### 4. Compile

From the repository root. `--library` hands the compiler the core (an Arduino library, by its
`library.properties`) and the vendored ArduinoJson:

```sh
arduino-cli compile --fqbn arduino:mbed_nano:nano33ble \
  --library coproc-firmware/core --library coproc-firmware/third_party/ArduinoJson \
  coproc-firmware/arduino/coproc
```

It needs no extra flags: the board's core compiles with `-std=gnu++14`, and the firmware is
written to that. The fix for the board's USB driver (`docs/design/coproc.md` §6.2) is in the
sketch's source, so this command, `cross_compile.sh` and the IDE all build the same firmware. A cold build takes a few seconds (about 7 s in the container), a rebuild about
1.5 s; add `--build-path <dir>` to keep the build between runs. The result when this was checked:

```text
Sketch uses 134152 bytes (13%) of program storage space. Maximum is 983040 bytes.
Global variables use 71896 bytes (27%) of dynamic memory, leaving 190248 bytes for local variables. Maximum is 262144 bytes.
```

(0.17, the `stats` answer written straight into the line right after a frame (coproc.md §6.1),
built against 0.16 on the same toolchain: plain 136928 flash and 72176 RAM (−40 flash, +144 RAM over
0.16's 136968 and 72032: the waiting requests and the sketch's frame marks), Feetech 0x1000 142360
and 74736 (−40, +144 over 142400 and 74592).)

(0.16, the `stats` request and `bus.present` (coproc.md §3.1.4, §3.2.1), built against 0.15 on the same
toolchain: plain 136968 flash and 72032 RAM (+136 flash, +0 RAM over 0.15's 136832 and 72032), Feetech
0x1000 142400 and 74592 (+144, +0 over 142256 and 74592).)

(0.15, pacing by the data-ready (coproc.md §4, §6.6), built against 0.14 on the same toolchain:
136832 and 72032 (+1728 flash, +120 RAM over 0.14's 135104 and 71912), Feetech 0x1000 142256 and
74592 (+1784, +136 over 140472 and 74456), and with `--define COPROC_IMU_DRDY_PACING=0` 136360 and
72024.)

(That is `microduck-coproc/0.13 usbfix`, fake servos and the BMI270, on 2026-12-03; with
`--define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x1000` 139456 and 74384. 0.14's
`age_us` (coproc.md §4), built against 0.13 on the same toolchain (which measured 0.13 at 134368 and
71896, Feetech 139672 and 74384): 135104 and 71912 (+736 bytes flash, +16 RAM), Feetech 140472 and
74456 (+800, +72). 0.13's CPU
meter (§6.7 of coproc.md) cost 1312 bytes of flash and 152–160 of RAM in both. 0.12, on
2026-12-02, was 132840 and 71744. With `--define COPROC_IMU_BMI270=0` it is 107640 and 69944; with
`--define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x1000` 138144 and 74224, and with
`--define COPROC_FEETECH_RX_DMA=0` added, mbed's receive path as in 0.11, 137944 and 74248. 0.12's
own receive path changed only the Feetech build: 208 bytes more flash than 0.11's 137936, 24 bytes
less RAM. 0.11's
bus diagnosis (coproc.md §6.5) cost 872 bytes of flash in the plain build and 2448 in the Feetech
one; RAM grew by 1 KB in every build for the longer output line (`MAX_OUT_LINE` 3072), by 1.2 KB in
all in the Feetech one. 0.10 was 131968 and 70720; with `--define COPROC_IMU_BMI270=0` (`… usbfix fakeimu`) 106832 and 68920; with
`--define COPROC_BUS_FEETECH=1` (`… usbfix feetech-ro`, and the BMI270) 135488 and 73048. 0.10's
hello answer that degrades rather than going unanswered (coproc.md §6.1) cost 144–200 bytes of
flash and no RAM; 0.9 was 131824, 106632 and 135344. 0.9's
fakes naming themselves in hello cost 64 bytes of flash (144 with both fakes). 0.8 was 131760,
106488 and 135344 with the same RAM. The
BMI270's 25 KB is 8 KB of Bosch's configuration file, the rest the driver, the fusion, the board
core's Wire library and the float sine and cosine. 0.7 was the same sizes with the switch the other
way round: 106488 and 68920 by default, 131760 and 70720 with the BMI270. 0.6, fake servos, was
105656 and 68920, and 109240 and 71248 with the Feetech driver. 0.5, with the 8 KB receive ring, was 105088 and 68920; 0.4, with the in-place
`cmd` reader and a 4 KB ring, was 105088 and 64824; 0.3, with the status LEDs, was 103408 and
64816; 0.2 was 103080 and 64792.)

One `#warning` from the core about the low-frequency clock source is expected and harmless. The flash
figure moves by some tens of bytes with where the core is installed (it embeds source paths): on
the first-flash machine it was 101560 bytes, RAM 56488 (the sketch as first flashed; the USB link
since added about 1.5 KB of flash, its 4 KB output queue and its receive ring, 4 KB until 0.4
and 8 KB since 0.5).

`coproc-firmware/tools/cross_compile.sh` runs this command from any directory, with a kept
`--build-path` (default `${TMPDIR:-/tmp}/coproc-firmware-build`) so a rebuild is incremental, and
prints the two lines above. It fails on a compile error, or when flash or RAM use is over
`--max-flash-pct` / `--max-ram-pct` (80 each by default). It needs `arduino-cli` on `PATH` (or
`ARDUINO_CLI`); `--install` first installs the core at the version above, and it passes
`HTTPS_PROXY` on as `ARDUINO_NETWORK_PROXY`. Run it after every firmware change.

### 5. Upload

```sh
arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p /dev/ttyACM0 coproc-firmware/arduino/coproc
```

To upload what `cross_compile.sh` built without compiling again, add
`--input-dir <its build path>`. The upload resets the board into its bootloader by itself (no
button needed) and ends like this; the port came back under the same name:

```text
Device       : nRF52840-QIAA
Version      : Arduino Bootloader (SAM-BA extended) 2.0 [Arduino:IKXYZ]
...
Write 101568 bytes to flash (25 pages)
[==============================] 100% (25/25 pages)
Done in 3.895 seconds
New upload port: /dev/ttyACM1 (serial)
```

If the upload cannot find or open the board, **double-tap the reset button**: the orange LED
pulses and the board is in its bootloader. Run `arduino-cli board list` again — the port can change
— and upload to the port it shows now.

### 6. Check it

The board now speaks the protocol on USB. Close anything else holding the port (an Arduino IDE
serial monitor), then run the conformance checker against it:

```sh
python3 coproc-firmware/tools/coproc_tool.py check --port /dev/ttyACM0
```

It should end `PASSED: 0 check(s) failed`, as it does against `coproc_pty`. The watchdog checks
enable torque on the fake servos only, so they are safe now. **Once real servos are on the bus,
add `--skip-watchdog`, or put the robot on a stand** — and never use `--move` off a stand.

Then `robotd` against the board is the development-machine procedure above with the board's port
in place of the pty:

```sh
RUST_LOG=info target/debug/robotd --coproc /dev/ttyACM0 --no-policy \
  --socket /tmp/robotd.sock --vetbook /tmp/vetbook.json
```

On a robot, `[bus] coproc = "/dev/ttyACM0"` in `robotd.toml` selects it without the flag.
`robotctl health` then shows the board's `firmware` and its `link` and `imu` counters as they were
when `robotd` opened the port.

Keep `--socket` short: a Unix socket path over about 100 characters fails with `path must be
shorter than SUN_LEN`.

### The status LEDs

From `microduck-coproc/0.3`. [`docs/design/coproc.md`](../docs/design/coproc.md) §6.3 owns what
they mean and why; in short, the RGB LED says first whether the servos may be stiff, and only then
whether a host is there:

| LED | shows | when |
|---|---|---|
| RGB | green | torque on and `cmd`s arriving (watchdog `ok`) |
| RGB | yellow (red and green lit together; on this board they read as two dots, not as yellow) | the servos may be stiff but are not following: watchdog `hold` with torque on, or torque unknown since power-up |
| RGB | red | torque off, and a host holds the port open — including after `limp` while `cmd`s with `torque` null flow |
| RGB | blue | torque off, and no host has the port open |
| orange | a 30 ms flash, at most every 200 ms | a `cmd` was applied: 5 blinks a second while a host streams, dark when none arrive |

The green power LED is the board's own. What to expect on a bare board:

| situation | RGB | orange |
|---|---|---|
| power-up, no host | yellow for 2 s (torque unknown), then blue | dark |
| `coproc_tool.py check` running | changes with its checks: green while it streams `cmd`s, yellow then red during its watchdog checks, green again after `"torque":true` | blinking while it sends `cmd`s |
| the checker ends (port closed, torque left on) | yellow at 100 ms, blue at 2 s | dark |
| `robotd` started on a board alone for more than 2 s | red: torque off until `robot init` | blinking |
| after `robot init` | green | blinking |
| `robotd` stopped with torque on | yellow at 100 ms, blue at 2 s | dark |
| a host that holds the port but stops sending (Ctrl-Z) | yellow at 100 ms, red at 2 s | dark |

Checked by eye on the bare board, 2026-12-01 (PR #10), every row. The checker's watchdog phases
pass too quickly to watch; a host that sends `hello` with a long `watchdog_limp_ms` (10 s) holds
`hold` long enough to see. Unplugging the board's own USB is the power cycle: the reset button and
replugging a hub did not reboot it.

### First flash (2026-12-01)

On a bare board (USB only), the checker against `/dev/ttyACM1` ended `PASSED: 0 check(s) failed`:
state at 100.0 Hz, `applied` at most 5 `cmd`s behind, hold at 110 ms and limp at 2009 ms for the
default 100 ms / 2 s, and 145 ms / 795 ms for `hello`'s 150 ms / 800 ms. (The checker accepts 5 ms
early; its message then printed the range from the nominal value, and now prints the range it
accepts.)

`robotd` against the board, compared with [What a pass looks like](#what-a-pass-looks-like):

| step | as the table says | differs |
|---|---|---|
| start | `link open … protocol=2`, `answered hello protocol=2`, `control loop running joints=15 hz=50.0` within about 10 ms; no `no state … yet` | — |
| a fresh co-processor | `watchdog tripped step="limp"` → `following commands` 20 ms later | — |
| `health` | `robot healthy`, `loop 50.0 of 50.0 Hz · 0 missed`, `bus ok`, `battery 7.60 V` | `imu ready, 1 stale reads — 1 in 150` |
| `robot init` / `robot relax --yes` | `torque on=true`, `ramping to the home pose`, `at the home pose`; `torque on=false` | — |
| restart about 1 s after a stop | `watchdog tripped step="hold"` → `answered hello` → `following commands` 20 ms later | — |
| throughout | no `newest state is … ms old`, no `not keeping up with commands` | **the co-processor refuses some `cmd` lines** |

The refusals are `code=-32700 parse error` and `code=-32602 targets has 11 entries, not 15` —
what a `cmd` line looks like with bytes missing from its middle. They come in bursts in the first
seconds after `robotd` starts (the 16th in the first 2.5 s of one run) and then rarely (4 to 7
in a 30 s run of about 1500 `cmd`s; `robotd` logs the 1st, 2nd, 4th, 8th… refusal). Every `cmd` is the whole desired state, so the next tick heals it and
the watchdog never left `ok`. Against `coproc_pty` there are none, so the board loses host bytes
on the USB receive side — found and fixed in [Finding the lost bytes](#finding-the-lost-bytes-pr-9).

The refusals as `robotd` logged them (`RUST_LOG=info`). First run, from a fresh board; the
`hello` answer and `following commands` are kept for timing:

```text
2026-12-01T03:59:57.329745Z  INFO duck_control::coproc: co-processor answered hello protocol=2
2026-12-01T03:59:57.337641Z  WARN duck_control::coproc: the co-processor refused a request code=-32700 parse error refused=1
2026-12-01T03:59:57.352272Z  INFO duck_control::coproc: co-processor watchdog: following commands
2026-12-01T03:59:57.378849Z  WARN duck_control::coproc: the co-processor refused a request code=-32700 parse error refused=2
2026-12-01T03:59:57.558678Z  WARN duck_control::coproc: the co-processor refused a request code=-32700 parse error refused=4
2026-12-01T03:59:58.518636Z  WARN duck_control::coproc: the co-processor refused a request code=-32700 parse error refused=8
2026-12-01T03:59:59.718597Z  WARN duck_control::coproc: the co-processor refused a request code=-32700 parse error refused=16
```

The 30 s run, started about 3 s after a previous `robotd` stopped:

```text
2026-12-01T04:00:22.978217Z  INFO duck_control::coproc: co-processor answered hello protocol=2
2026-12-01T04:00:23.001849Z  INFO duck_control::coproc: co-processor watchdog: following commands
2026-12-01T04:00:23.829978Z  WARN duck_control::coproc: the co-processor refused a request id=45 code=-32602 targets has 11 entries, not 15 refused=1
2026-12-01T04:00:24.527992Z  WARN duck_control::coproc: the co-processor refused a request code=-32700 parse error refused=2
2026-12-01T04:00:52.129170Z  WARN duck_control::coproc: the co-processor refused a request id=1461 code=-32602 targets has 11 entries, not 15 refused=4
```

The checker's full output, from a second run on the same board after the `robotd` runs (the
watchdog timings differ from the first run's 145 ms / 795 ms):

```text
PASS hello is answered with a result carrying protocol: {"id": 1, "result": {"protocol": 2, "firmware": "microduck-coproc/0.1"}}
PASS state streams at >= 50 Hz: 100.0 Hz over 200 frames
PASS every state has the shape the host parses: 200 frames
PASS seq counts up by one per frame: 96511..96710
PASS the gyro is not a frozen block (§3.3.1): 8 distinct readings
PASS slow arrives about once a second: 2 in 2 s
PASS imu_ready is reported: True
PASS every state reports torque (protocol 2): False
PASS applied reaches the last cmd id sent, ids with gaps: last id 63, worst lag 2 cmds
PASS applied never trails the host by more than ten cmds: worst 2
PASS watchdog is ok while cmds flow: ['ok']
PASS a smaller id (a new host) is applied, not ignored
PASS an unknown method is answered -32601 with its id: {"id": 64, "error": {"code": -32601, "message": "method not found"}}
PASS a cmd with 14 targets is answered -32602: {"id": 65, "error": {"code": -32602, "message": "targets has 14 entries, not 15"}}
PASS a refused cmd is not applied: applied 3, before 3
PASS a cmd with a non-integer kp is answered -32602
PASS a reboot of an unknown servo is answered -32602: {"id": 67, "error": {"code": -32602, "message": "no servo 99"}}
PASS a request without a method is answered -32600: {"id": 68, "error": {"code": -32600, "message": "no method"}}
PASS a line that is not JSON is answered -32700: {"id": null, "error": {"code": -32700, "message": "parse error"}}
PASS an over-long line costs one line: the next is served
PASS the stream carries on after bad lines
PASS hold at the default 100 ms / 2 s after the last cmd: 110 ms (want 100..150)
PASS limp at the default 100 ms / 2 s after the last cmd: 2009 ms (want 2000..2050)
PASS a hello with other durations is accepted
PASS hold at hello's 150 ms / 800 ms after the last cmd: 165 ms (want 150..200)
PASS limp at hello's 150 ms / 800 ms after the last cmd: 815 ms (want 800..850)
PASS after limp, state reports torque false: torque False
PASS a cmd after limp returns the watchdog to ok: ok
PASS after limp, a cmd with torque null leaves torque off: torque False
PASS torque false keeps it off: torque False
PASS torque true brings it back: torque True
PASSED: 0 check(s) failed
```

### Finding the lost bytes (PR #9)

Three rounds on the bench, each flashed and measured on the same bare board; `docs/design/coproc.md`
§6.2 owns the cause and the fix, and this is the record of how they were found. The `stress`
column is `coproc_tool.py stress` (or `bench`) for 30 s, 1616 `cmd`s:

| round | the sketch | `stress` refused | `robotd` refused |
|---|---|---|---|
| first flash | byte reads in the loop, blocking writes | — (not yet written) | 4–7 in 30 s, after a burst at start (16 in the first 2.5 s) |
| 1 | output queued and sent with `send_nb`, input drained every pass | 94 | 128+ in 30 s |
| 2 | the receive interrupt empties the core's 256-byte ring into a 4 KB ring | 77 | 16–32 a run |
| 3, without the fix | four ways of reading USB (`rx0`–`rx3`) | 80–99 in every one | — |
| 3, with the fix | the same four, with the received length corrected | **0 in every one** | **0**, over 30 s and three restarts |

`stress` sends `robotd`'s traffic (a full-precision `cmd` every 20 ms) plus a burst of 5 back to
back each second, and prints each refusal with the damaged line's length (`parse error (316-byte
line)`): about 64 short of its neighbours is a lost USB packet. `bench` runs `stats`, `stress`,
`stats` and prints one row; `stats` prints the counters the board reports — the `stats` request's
answer since 0.16, the hello result's before (`coproc.md` §3.1.4, §3.2.1).

What each round taught. Round 1: output that never waits did not help; the refused lines were one
64-byte packet short. Round 2: with `rx_peak` 64 and `rx_ring_full` 0 the packets were lost
*below* the firmware's rings, in mbed's driver. Round 3: reading the core's source and disassembling its
precompiled USB driver found the packet length taken from a register that may already describe the
next packet (ArduinoCore-mbed issue #129); every build that corrected it lost nothing (`rx_size_fixed`
76–94 a run: that many packets were mis-sized and saved), every build that did not lost 80–99.
Along the way the `state` frame got cheaper (serialized once, not measured first; float thresholds
for ArduinoJson): ~45 k instructions instead of ~71 k on a Cortex-M4F (qemu, `-Os`), about 1 ms at
64 MHz.

`robotd` on the fixed build (round 3's `rx3 txq szfix`), `--no-policy`, 30 s then three 10 s
restarts: no `refused a request` line, one `answered hello` and `control loop running` each run,
no stale-state warning. `stats` afterwards:

```json
{"rx_bytes": 1044035, "lines": 4636, "garbled": 0, "overlong": 0, "partial": 0, "errors": 0, "frames": 11144, "out_overflow": 0, "rx_peak": 64, "rx_ring_peak": 1940, "rx_ring_full": 0, "tx_dropped": 0, "loop_max_us": 12707, "drain_max_us": 10634, "tick_max_us": 3831, "pump_max_us": 2082, "gap_max_us": 3820, "rx_isr_max_us": 39, "rx_size_fixed": 934, "connects": 6}
```

**The final state (flashed and confirmed, 2026-12-01).** One configuration, no build switches: round 3's
`rx3` (the core's callback, then a `memcpy` into a 4 KB ring, in the receive interrupt), output
queued and sent with `send_nb`, and the length fix. Round 3 applied the fix with a linker flag
(`-Wl,--wrap=nrf_drv_usbd_epout_size_get`), which a plain compile or the IDE leaves out; the
sketch now applies it in its own receive callback, from the same driver count at the same moment,
so every way of building it has the fix. hello's `firmware` reads `microduck-coproc/0.2 usbfix`.
To confirm on the board, from the repository root (port as `arduino-cli board list` shows it):

```sh
P=/dev/ttyACM1
coproc-firmware/tools/cross_compile.sh
arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir "${TMPDIR:-/tmp}/coproc-firmware-build"
python3 coproc-firmware/tools/coproc_tool.py check --port $P
python3 coproc-firmware/tools/coproc_tool.py bench --port $P --seconds 30   # want refused 0, rx_size_fixed > 0
```

then `robotd` (step 6) for 30 s and a few restarts — want no `refused a request` — and
`coproc_tool.py stats`: `garbled` 0, `errors` 0, `tx_dropped` 0, `rx_size_fixed` > 0. Any refusal
is a loss the fix does not cover — report the `bench` row and `stats`; `rx_size_fixed` 0 under
`bench` means the fix never ran (or the driver no longer misreports).

On the board (bare, USB only), built with plain `cross_compile.sh`: 102864 bytes flash (10%),
64792 bytes RAM (24%). `check` passed with `firmware` `microduck-coproc/0.2 usbfix`, state at
100.0 Hz, watchdog 110 / 2010 ms and 155 / 805 ms. `bench --seconds 30`:

```text
firmware microduck-coproc/0.2 usbfix | seconds 30.0 | sent 1616 | refused 0 | garbled 0 | rx_size_fixed 82 | rx_peak 64 | rx_ring_peak 3835 | rx_ring_full 0 | loop_max_us 14025 | drain_max_us 12386 | tick_max_us 7178 | pump_max_us 6002 | gap_max_us 1181 | rx_isr_max_us 84 | short_by []
```

`robotd` 30 s then three 10 s restarts: no `refused a request`. `stats` afterwards: `garbled` 1,
`overlong` 1 and `errors` 8 — all the checker's own deliberate probes — `tx_dropped` 0,
`rx_size_fixed` 724. Under `bench` (heavier than `robotd`: ~380-byte `cmd`s at 50 Hz plus bursts)
the 4 KB ring peaked at 3835 bytes, with `drain_max_us` 12386: no loss, but little headroom left —
see [Receive headroom](#receive-headroom-04-and-05).

### Receive headroom (0.4 and 0.5)

On the board, `bench` showed no loss but little room: the 4 KB receive ring peaked at 3835 bytes
(0.2) and 3899 (0.3), and one drain pass took up to 12386 µs (0.2) and 10915 µs (0.3) — three to
four times what the instruction counts predicted. Counted again under qemu (Cortex-M4F, `-Os`, the
board's flags; instructions, not cycles), a drain pass as the sketch runs it — the 4 KB ring read
in 256-byte pieces into `Coproc::receive`:

| | 0.3 | 0.4 |
|---|---|---|
| `stress`'s 383-byte `cmd` (15 targets of 17–19 digits) | 41.6 k | 17.4 k |
| a 192-byte `cmd` with 4-digit targets, in `robotd`'s member order | 28.8 k | 11.4 k |
| a burst of five `stress` `cmd`s (1900 bytes) | 208 k | 87 k |
| a `state` frame (unchanged) | 44.7 k | 44.7 k |

Where 0.3's 41.6 k went: ArduinoJson building a document from the line, 26.4 k (half of it the
line's skeleton — every key and value copied into the document — and 0.4 k for each long number);
framing a byte at a time, 8.4 k (22 instructions a byte); the receive ring's byte loop, about 2 k;
validating and applying, about 4 k. Nothing used software `double`: `ARDUINOJSON_USE_DOUBLE` is 0,
and numbers are parsed into 64-bit integers and floats.

So the drain was slow because reading a `cmd` was expensive, not because of one defect, and 0.4
makes the reading cheaper without changing what any line does:

- **`cmd_scan.h` reads the host's `cmd` in place.** It recognises one shape — `id`, `method`
  `"cmd"`, and `params` with `targets`, `kp`, `torque`, `pwm` of the types `coproc.md` §3.1.2
  allows, in any order and spacing — and hands every other line, and anything wrong with one, to
  ArduinoJson exactly as before, so every answer is the full parser's. Its numbers come from
  ArduinoJson's own `parseNumber`, so targets are bit for bit the same. A host test sends a corpus
  of good, odd and damaged lines (among them a `cmd` with 64 bytes cut out at many offsets) to two cores, one with
  the scanner and one without, and requires the same output, `applied`, watchdog and bus traffic.
  `link.fast_cmds` counts the `cmd`s it read: `bench` prints it, and it should equal `sent`.
- **The framer finds the newline with `memchr` and copies with `memcpy`**, and the receive ring
  copies with `memcpy` (0.8 k instructions for a 383-byte line instead of 8.4 k).
- **The sketch turns the flash's instruction cache on** in `setup()`. mbed's start-up never does;
  the board's bootloader does before it starts the sketch (its disassembly writes `ICACHECNF`), so
  this likely changes nothing on a board started normally — it stops the speed depending on that.

Why the board was three to four times slower than the counts: an instruction is not a cycle (the
M4's loads and taken branches cost two to four, more on a flash cache miss), and each phase's
maximum includes whatever interrupted it. `pump_max_us` is the evidence — one `send_nb` call, a few
hundred instructions, reached 1903–6002 µs — and a burst's thirty-odd USB packets arrive while the
loop drains, each a receive interrupt of up to 84 µs. That part is not the drain's own work and
0.4 does not change it.

Not changed in 0.4, deliberately: the drain budget (2 KB a pass, then a `state` frame), the 4 KB
ring (growing it is margin, not a fix — 0.5 below), and every `cmd` in a burst is
still applied — skipping a superseded one would be allowed (a lost `cmd` needs no retransmission)
but would also skip its error answer, and a damaged line in a burst would no longer show as a
refusal, which is the evidence `coproc.md` §6.2's rule relies on.

**On the board (0.4, 4 KB ring)**, `bench --seconds 30` (1616 `cmd`s, PR #11): `refused` 0,
`fast_cmds` 1616, `drain_max_us` 10915 → about 7300, `rx_ring_peak` 3899 → 3264 — no loss, and the
drain pass shorter, but not by the 2.4 times the instruction counts promise: a pass also pays for
the USB receive interrupts that land during it (`coproc.md` §6.4). That time is what fills the
ring now, and parsing no longer is.

**0.5: the receive ring is 8 KB** (`coproc::RX_RING_BYTES` in `core/coproc_config.h`; RAM 64824 →
68920 bytes, 26%). This is margin, not a fix: the peak should stay near 0.4's 3264 bytes, and
what changed is how far a stall or a burst can go before `rx_ring_full` counts. The drain budget
stays 2 KB a pass: it bounds how long one pass delays the next `state` frame and the watchdog's
tick, which does not depend on the ring's size, and a backlog the ring holds is read over the
following passes anyway. 0.5 is cross-compiled and host-tested (`test_byte_ring` runs a ring of
the sketch's size: across its wrap, full, and one writer against one reader).

**0.5 on the board** (2026-12-01, PR #11): `check` passed; `robotd` for 30 s and three restarts,
no refusal. `bench --seconds 30`, three runs, each on a freshly booted board:

| run | `rx_ring_peak` | `drain_max_us` | `tick_max_us` | `pump_max_us` | `gap_max_us` | `loop_max_us` | refused |
|---|---|---|---|---|---|---|---|
| 1 | 1920 | 7802 | 3034 | 1138 | 1515 | 9262 | 0 |
| 2 | 1940 | 3219 | 6993 | 4368 | 84 | 7099 | 0 |
| 3 | 1848 | 7235 | 2918 | 1144 | 1145 | 9272 | 0 |

The ring's peak is one `stress` burst (~1900 bytes), about a quarter of 8 KB. **The peaks and
maxima in `link` count from boot** (as do `imu`'s: [after `check`](#reading-the-imus-counters-after-check)),
so a `bench` run right after `check` includes the checker's traffic: that is where 0.5's single-run 2107, and probably 0.4's 3264 and 0.3's 3899, came from.
To compare builds, reboot (re-upload, or unplug the board's own USB) before each `bench`. The
per-phase maxima vary two- to three-fold between runs, so one run says little about them.

**To check a later build**, as in the final state above: `check` (hello's `firmware` reads
`microduck-coproc/0.6 usbfix` on the default build), then `bench --seconds 30` — want `refused 0`, `rx_ring_full` 0,
`fast_cmds` equal to `sent`, `rx_size_fixed` above 0, and `rx_ring_peak` near one burst, ~1900 bytes, on a fresh boot (a larger
peak is not a regression unless it comes with `rx_ring_full`) — then `robotd` for 30 s and three
restarts: no `refused a request`, and `stats` with `garbled` 0, `errors` 0 and `fast_cmds` equal
to `lines` less the `hello`s (one per connection, `stats`'s own included). If the ring fills
further, what fills it is time outside the drain (`pump_max_us`, `gap_max_us`, the receive
interrupts during a pass), and that is the next thing to find.

### How busy the CPU is (0.13)

`stats` over a run prints where the loop's time went, from the CPU meter in hello's `cpu`
(`docs/design/coproc.md` §6.7 owns the definitions and their limits):

```sh
python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 20            # idle host
python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 20 --stream   # robotd's cmd traffic
```

Over a run the `bus` line shows its counters (`cycles`, `timeouts`, `ctl_reads`, …) as differences and everything else as it stands at the end: masks (`present`, `stale`, `ctl_known`, `torque_read`, `ctl_mismatch`), read-backs (`kp_read`, `kd_read`, `limit_read`) and maxima, which are since boot.

Three `cpu` lines follow the other counters. Against the pty (`coproc_pty`, 5 s, streaming):

```text
cpu over the run (clock monotonic): busy 1.4 % (estimate: work above each stage's cheapest pass), spinning 0.0 %, waiting 98.5 %; 4934 passes, 949 a second, mean 1054.1 us
cpu by stage, share of wall time: drain 0.4 % (work 0.4 %, cheapest 0.28 us); imu 0.0 % (work 0.0 %, cheapest 0.02 us); tick 1.0 % (work 1.0 %, cheapest 0.05 us); gap 0.0 % (work 0.0 %, cheapest 0.04 us); wait 98.5 % (idle by definition)
cpu the meter saw 5.201 s of 5.200 s on the host's clock
```

How to read them. **busy** is the headroom figure: the CPU's time doing something — the loop's
work, and any interrupt or blocking transfer inside it — as a share of wall time; 100 % − busy is
roughly what is left. It is an estimate: each stage's time less passes × its cheapest pass since
boot. **spinning** is the loop going round with nothing to do (a board never waits, so on the
board spinning + busy = 100 %). Each stage's **share** is measured, its **work** estimated the
same way; `bus` and `imu` are the two drivers' polls, so with the Feetech driver the `bus` work is
what one servo costs today and roughly scales with the servos on the line. On the board the third
line sets the meter's wall time beside mbed's uptime and gives mbed's idle-thread time (want ~0: a
loop that blocked in an RTOS wait is time the cycle counter did not see), and a fourth gives the
USB receive callback's share, which is already inside the stages. Without `--seconds`, `stats`
prints the raw `cpu` object: its totals are since boot and wrap, so they need a run to mean
anything. A firmware before 0.13 prints `cpu: not measured`.

### The Arduino IDE instead

1. **Boards Manager:** install "Arduino Mbed OS Nano Boards"; select *Arduino Nano 33 BLE* and the
   port.
2. **Libraries:** copy `coproc-firmware/core` to `~/Arduino/libraries/MicroduckCoproc`, and
   `coproc-firmware/third_party/ArduinoJson` to `~/Arduino/libraries/ArduinoJson` (or zip each and
   use *Sketch → Include Library → Add .ZIP Library*). These are copies: re-copy after pulling.
3. Open `coproc-firmware/arduino/coproc/coproc.ino` and **Upload**. Nothing needs adding: the IDE
   builds the same firmware as step 4, USB fix included (hello's `firmware` ends in `usbfix`).
   Close the IDE's serial monitor before running the checker — two programs cannot share the port.

### Claude Code and the board (Remote Control)

A Claude Code session that runs in the cloud cannot reach a USB port. Whatever touches the board
runs on the machine it is plugged into. First, on that machine, once:

- Clone this repository into a folder that is not your home folder itself and not under a hidden
  folder (`~/.something`) or `~/Library`, e.g. `~/work/microduck`.
- Install the toolchain from step 2 above (and, on Linux, the port permissions). For the host tests
  and `coproc_pty`: `python3`, `cmake`, `g++`; to run `robotd` too, Rust 1.89+ and the C libraries
  `CONTRIBUTING.md` lists.
- Plug in the board — **nothing else on it yet**.

Then pick one of two ways.

**A local session (recommended).** Start Claude Code on that machine, in the repository folder:
the Claude desktop app, or `claude remote-control` in a terminal there. It compiles, flashes and
runs the checker itself. Turn on Remote Control for it (the switch in the session's environment
panel, or *Settings → Code → Remote Control → Connect new sessions to Remote Control* for every new
session), and you can follow it from your phone or claude.ai — and a cloud session on the same
account can see it and send it tasks. Work moves between them through branches and pull requests.

**A cloud session running commands on the machine.** In the desktop app, signed in to the same
account: *Settings → Code → Remote Control*:

1. Turn on **Let your phone and claude.ai start sessions here**. The machine's name and each listed
   folder's name, path, Git branch and repository URL are then sent to Anthropic.
2. Turn on **Let cloud sessions run commands here in auto mode**. Without it, cloud sessions are not
   shown the folders.
3. Under **Folders**, *Add folder* the repository folder. Keep the app running and the machine awake.
4. Tell the cloud session the folder is shared. It asks to use it; the machine shows a prompt, and
   nothing is attached until you approve it.

These are settings for the whole machine, not for one session. **Step 2 is a wide grant:** a cloud
session can then read and edit files and run commands anywhere on the machine, not only in the
listed folders, and in auto mode it does not ask each time. With servos on the bus, prefer the local
session.

Things to know:

- A cloud session attaches to one folder at a time, and stays tied to the first machine it attached
  to; another machine means a new session. Only you can disconnect it — from the conversation's
  menu, or in the desktop app's Remote Control settings.
- Using a folder from a cloud session is not available to every account yet. If the settings above
  are not there, use the local session.
- Safety is yours on the bench, either way. Before servos are on the bus, a session should stop and
  ask; a command that can move a servo should be explained and approved first. The checker's
  `--skip-watchdog` and a stand apply as above.

### When it does not work

| symptom | likely cause |
|---|---|
| `Platform 'arduino:mbed_nano' not found` | step 2's `core install` was not run, or `update-index` first |
| `coproc.h: No such file or directory` | the `--library` paths are not relative to where you ran the command; run from the repo root |
| errors about C++ features (`if constexpr`, structured bindings, …) | code that needs more than the board's gnu++14 (step 4); `tools/cross_compile.sh` catches it before the board does |
| `permission denied` on `/dev/ttyACM0` | Linux permissions, step 2; log in again after `usermod` |
| `No device found` / upload times out | double-tap reset (step 5) and use the port it shows then |
| the checker sees no `state` | another program has the port open, or the wrong port |
| the checker's rate check fails | report it, with `coproc_tool.py stats` (`loop_max_us`, `tx_dropped`) |
| `robotd` logs `unreadable line from the co-processor` | run it with `RUST_LOG=info,duck_control::coproc=debug` to see every such line's length and ends (`docs/design/coproc.md` §3), and report them with `coproc_tool.py stats` |
| `robotd` logs `the co-processor refused a request` | run `coproc_tool.py bench` and `stats` and report both; see [Finding the lost bytes](#finding-the-lost-bytes-pr-9) and `docs/design/coproc.md` §6.2 |

### What to report back

The `arduino-cli` and core versions (`arduino-cli version`, `arduino-cli core list`), the
compile's last lines (flash and RAM use), any step that needed changing, and the checker's output.
That is what turns steps 3, 5 and 6 into checked instructions.

## The Feetech HD-1910 bus (0.6, read-only on one servo)

[`docs/design/coproc.md`](../docs/design/coproc.md) §6.5 owns the driver's decisions — where each
register comes from, the gain mapping, the rule that only SRAM is written, the timing budget, the
error-bit mapping, reboot. This is how to build it and how to bring up the first servo.

**What is done.** `core/feetech_*` is the driver: one sync read of registers 56..70 of every joint,
run as a state machine the loop steps (`FeetechBus::poll`), so no call waits for a servo; writes
queued and sent between reads as broadcast sync writes. `test/test_feetech_protocol.cpp` checks the
packets byte for byte against the replica's vectors; `test/test_feetech_bus.cpp` runs the driver on
fifteen simulated HD-1910s (`test/sim_feetech.h`), alone and under the real core: reads within
budget, a silent servo (code 1), bad checksums, an echoing line, error bits, writes that never
collide with answers and keep their order, read-only, a partial bus, reboot (Busy, then the gain and
torque limit re-applied), and not one EPROM write. Since 0.11 also the diagnosis of lost answers
(coproc.md §6.5): each bad-frame reason, answer timing from hardware stamps, late answers finished
and counted, a byte lost mid-answer, and the timing knobs. Since 0.18 (protocol 5) the board also
reads registers 40..52 back from one servo every 100 ms, between feedback reads: torque enable,
torque limit and P/D/I, reported as `slow.torque_read` and `bus`' `kp_read`, `kd_read`,
`limit_read`, `ctl_mismatch` (coproc.md §6.5); `coproc_tool.py step` is step 5's tool and
`tools/step_analysis.py` its analysis, both tested against a simulated servo
(`tools/test_step.py`). **One servo was first read on the bench**
(read-only, 2026-12-02, [below](#bringing-up-one-servo-steps-14-done-on-the-bench)), and **four have
had torque, one at a time, in runs of step 5**, all on 2026-12-04.

**The build switch.** Off by default. In the sketch, or without editing it:

```sh
coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-feetech \
  --define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x0008
```

| switch | default | meaning |
|---|---|---|
| `COPROC_BUS_FEETECH` | 0 | 1: the HD-1910 driver on Serial1; 0: fake servos |
| `COPROC_FEETECH_READ_ONLY` | 1 | reads only — goals, torque on, gain and torque limit are refused and never sent, whatever a `hello` asks |
| `COPROC_FEETECH_PRESENT` | `0x7FFF` | a bit per joint (`JOINT_IDS` order) on the bus; `0x0008` is joint 3, ID 23, alone. A `hello`'s `present` may narrow it |
| `COPROC_FEETECH_ECHO` | 0 | 1 when the line hands back what the board sends |
| `COPROC_FEETECH_DEADLINE_MARGIN_US` | 1000 | added once to a read's deadline (bench experiment, below) |
| `COPROC_FEETECH_REPLY_SLACK_US` | 100 | per answer, beyond its 21 bytes, in a read's deadline |
| `COPROC_FEETECH_CYCLE_US` | 10000 | a read starts at most this often |
| `COPROC_FEETECH_UART_PROBE` | 1 | report what the UART received (`uart_*`) and stamp answers in hardware (coproc.md §6.5) |
| `COPROC_FEETECH_RX_DMA` | 1 | the board's own receive path, EasyDMA into a ring (0.12, coproc.md §6.5); 0: mbed's serial driver, which loses bytes — for an A/B only, marked `mbedrx` |

hello's `firmware` ends in ` feetech-ro` (read-only) or ` feetech`; `coproc_tool.py stats` prints
the driver's counters as `bus` (coproc.md §3.2.1). Since 0.22 the two switches above are bounds:
each host's `hello` opens a session within them, read-only unless it asks to write, and `bus.present`
and `bus.writable` report the session (coproc.md §3.1.1); the tools print it on their first line. In the IDE, edit the `#define`s at the top of
`coproc.ino`.

**Wiring — check before powering anything.** Serial1 is nRF52840 P1.03 (TX) and P1.10 (RX), the
board's TX and RX pads, 3.3 V and **not 5 V tolerant**. The servo has one signal wire, so a stage
that switches direction by itself sits between: the URT-2 if it offers its UART side to a
microcontroller, or a tri-state buffer as the official HAT has. Its logic side at 3.3 V (the
URT-2's level switch). Grounds common. Servo power from a supply, not from the board.

**The URT-2 does work that way (2026-12-02).** The replica only ever used the URT-2 as a USB
adapter, CH343 → its `TTL-Bus` port; on the bench its UART header reaches the servo bus too, and a
servo answered through it. The wiring as built is in [the bench record](#what-happened-on-the-bench-2026-12-02).

### Bringing up one servo (steps 1–4 done on the bench)

Each step says what it can move. **Steps 1–4 cannot move anything**: the build is read-only, so
goals, torque on and gains never leave the board; at most torque *off* is sent. **Steps 1–4 were
done on 2026-12-02, on ID 12 and at 5 V; what was seen, and where it differs from what the steps
expected, is in [the bench record](#what-happened-on-the-bench-2026-12-02) below. Step 5 enables
torque and needs the owner's go-ahead**, given at the bench for that step; it was run on
2026-12-04, on a battery instead of the current-limited supply ([what it
showed](#step-5-seen-on-the-bench-2026-12-04-83-v-battery-no-current-limit), [and at P 5 and
6](#step-5-at-p-5-and-6-2026-12-04-83-v-battery-no-current-limit), [and three times at two
angles](#step-5-three-times-in-one-sitting-two-start-angles-2026-12-04-83-v-battery-no-current-limit),
[and on three more servos](#step-5-on-servos-11-13-and-14-the-spread-between-servos-2026-12-04-83-v-battery-no-current-limit),
[and on servo 13 again](#step-5-on-servo-13-again-on-firmware-022-2026-12-04-83-v-battery-no-current-limit),
[and once more after rewiring](#step-5-on-servo-13-after-rewiring-2026-12-04-83-v-battery-no-current-limit),
[and as ID 34](#step-5-on-the-same-servo-as-id-34-mouth-2026-12-04-83-v-battery-no-current-limit),
[and on all fifteen](#step-5-on-fifteen-servos-the-ranking-2026-12-05-8-v-battery-no-current-limit)).

1. **The servo, before the board** (done; tested on servo-debug at 5 V). One HD-1910 already commissioned (its ID set, zeroed with
   0x0B, as the replica does with FD or `servo-web`): note its ID and which joint that is in
   `JOINT_IDS` (`coproc_config.h`; e.g. ID 23 is joint 3). With FD, read and note registers 33
   (mode, expect 4), 18 (phase), 21/22 (P/D, factory 32/40) and 0/1 (firmware). Bench supply at
   7.4 V, current limit 1 A. Horn free, nothing attached.
2. **Wire, power off** (done). As above. Plug the board's USB first, then servo power (the replica
   found the URT-2 holds the bus low if powered the other way, `调试记录.md`). On the bench the
   URT-2 is powered from the Nano's VIN, so it comes up with the USB, and the servo has its own
   5 V supply on the URT-2's `TTL` terminal block: see the wiring in the bench record.
3. **Build read-only for that one joint, upload, and look** (done).
   ```sh
   P=/dev/ttyACM0   # as `arduino-cli board list` shows it
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-feetech \
     --define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x0008
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build-feetech
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P
   ```
   Want `firmware` `… feetech-ro`, and in `bus`: `cycles` growing, `replies` equal to `cycles`,
   `timeouts`, `bad_checksum`, `bad_frames` 0, `stale` 0. What else means:
   - `echo_seen` equal to `cycles`: the line echoes — rebuild with `--define COPROC_FEETECH_ECHO=1`.
   - `replies` 0 and `timeouts` equal to `cycles`: no answer — wiring, levels, the adapter's
     direction, the ID, or the baud (register 6 must be 0).
   - `bad_checksum` or `bad_frames` rising: signal quality or level — a scope on the line.
   - `poll_max_us` and `link`'s `tick_max_us`: what the bus costs the loop (coproc.md §6.5).

   **Diagnosing `replies` below `cycles`, or `bad_frames`** (firmware 0.11; coproc.md §6.5 owns what
   each counter means). Two causes look alike from the counts above: bytes lost on the board's
   receive path (a), or answers arriving after the read's deadline (b). Run each for 20 s, once
   with the host only listening and once streaming robotd's traffic, and keep all four outputs:
   ```sh
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 20
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 20 --stream
   ```
   (`--stream` sends a full-precision `cmd` every 20 ms with torque, gain and cap untouched: nothing
   moves, and the USB receive work robotd causes is there.) Besides the `bus` object, `stats` prints
   the run's counts in words and a `points to:` line. What tells the causes apart:

   | | (a) lost on the board | (b) late answers |
   |---|---|---|
   | `uart_rx_bytes − rx_bytes` over the run | grows (well past 32) | ≤ 32 |
   | `rx_overflow` | may grow | 0 |
   | `cut` | grows: answers left a byte short | grows only if the deadline falls mid-answer |
   | `late_bytes`, `late_packets` | 0 | grow; `late_packets` near the timeouts |
   | `late_us_max`, `first_us_max` | as on a good line | beyond `deadline_us` (about 1310 for one servo) |
   | `bad_short`/`bad_long` | the bulk of `bad_frames` (a lost ID or LEN byte) | 0 |
   | idle vs `--stream` | about the same (USB is busy either way: the board streams `state`) | the same |

   `first_us_min..max` and `done_us_*` are the servo's return delay as the UART saw it, stamped in
   hardware — the PC's tools never showed it. If it points to (b), confirm by rebuilding with room
   and expecting `replies` = `cycles` and `late_bytes` 0:
   ```sh
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-feetech \
     --define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x1000 \
     --define COPROC_FEETECH_DEADLINE_MARGIN_US=5000
   ```
   (`0x1000` is joint 12, ID 12, the first bench's servo.) If it points to (a), the same rebuild
   changes nothing.

   **What 0.11 found, and 0.12's fix** (coproc.md §6.5 owns both). It was (a): the UART received
   every byte (`uart_rx_bytes` = 21 × `cycles`, no error flag) and 1.7–2.4 % of them were lost
   inside mbed's serial driver, idle and streaming alike, so about half the reads lost a byte;
   `late_bytes` 0, every answer in by 268 µs, and the 5 ms margin changed nothing. mbed's driver
   needs its interrupt within 10 µs of every byte and the board's critical sections are longer.
   Firmware 0.12 receives by EasyDMA into a ring the hardware refills by itself
   (`COPROC_FEETECH_RX_DMA`, on by default). **Confirmed on the bench** (2026-12-03): 2021/2021 idle,
   2022/2022 streaming, 0 bytes lost, every error counter 0; the `mbedrx` A/B lost 790 bytes and
   answered 929/2022. To repeat it, build and upload 0.12, then the same two runs:
   ```sh
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-feetech \
     --define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x1000
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build-feetech
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 20
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 20 --stream
   ```
   Want `firmware` `microduck-coproc/0.12 usbfix feetech-ro`, and over each run: `replies` =
   `cycles` (about 2020), `timeouts`, `cut`, `bad_frames`, `junk_bytes`, `bad_checksum` 0,
   `uart_rx_bytes` = `rx_bytes` = 21 × `cycles` (± the one read in flight), `rx_overflow` 0, the
   `uart_*` errors 0, `stale` 0, and `points to: every read answered`. `first_us_*` and `done_us_*`
   as before (about 17–66 and 220–268). For the A/B, the old path in the same session:
   ```sh
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-mbedrx \
     --define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x1000 \
     --define COPROC_FEETECH_RX_DMA=0
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build-mbedrx
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 20
   ```
   Want `firmware` `… feetech-ro mbedrx` and 0.11's numbers back (`replies` about half of `cycles`,
   `uart_rx_bytes − rx_bytes` in the hundreds); then upload the 0.12 build again. If 0.12 still
   loses answers with `uart_rx_bytes` = `rx_bytes`, the bytes are lost before the UART (the line,
   the adapter): a scope.
   `uart_framing` or `uart_break` above 0 point at the signal instead (levels, the adapter's
   direction switching): a scope. With `--define COPROC_FEETECH_UART_PROBE=0` the `uart_*` members
   are absent and timing falls back to the loop's (0.12's receive path still counts in hardware: it
   needs the count to know where the DMA has written).
4. **Read it by hand, still read-only** (done). `python3 coproc-firmware/tools/coproc_tool.py watch
   --port $P --joint 3` listens: its one request is `stats`, which changes nothing (coproc.md
   §3.1.4), to learn whether the board's session reads that joint. A session lasts until the next
   `hello` (§3.1.1), so after a `step` it holds that step's joint alone; `watch` on another joint
   then refuses rather than print the 0 the board reports for it. `--open-session` makes it send a
   read-only `hello` for its own joint alone — only when the joint is outside the session, and not
   while the board reports torque on, since a changed session turns torque off. `watch --imu` sends
   nothing. Turn the horn by hand:
   - the angle should change smoothly, 0 at the commissioned zero, about ±1.57 at a quarter turn —
     **its sign is the direction to record** in `feetech_config.h` (the replica found −1 for every
     joint of its build). Seen: a turn clockwise, seen from the output-shaft end, makes the angle
     smaller;
   - turn a quarter turn in about a second: the speed should read about 1.5 rad/s. If it reads
     about 0.03 — fifty times too small — the speed unit is 50 steps/s, not 1
     (`SPEED_STEPS_PER_LSB`, `feetech_regs.h`). **That is what an HD-1910 did**, and the constant
     has been 50 since this bring-up;
   - volts, temperature and `hw` ride the `state` stream about once a second (`slow.volts`,
     `slow.temps_c`, `hw`; coproc.md §3.3.1), so `watch` shows them only after a few seconds.
     The current is unverified; at rest it read 0 to 32 mA, in steps of 6.5.
   Report `stats`, a few `watch` lines, and the sign and speed observations.
5. **Torque — only with the owner's approval at the bench: `coproc_tool.py step`.** One scripted
   run enables torque on one joint, steps it, records every frame, turns torque off and analyses
   what it recorded. Besides it, only `coproc_tool.py sweep` ([breaking in a
   servo](#breaking-in-a-servo), below), built on the same guards, enables torque on the bench.

   **Setup.** Bench supply at **7.4 V, current limit 1 A**, on the URT-2's `TTL` block. **Horn free,
   nothing attached**, nothing within reach of it. Board USB first, then servo power (step 2).
   **Flash one writable build once**, naming every servo on the bus, and step each joint without
   re-flashing: firmware 0.22 or later (protocol 6, `step` refuses anything older), where each
   host's `hello` opens a session (coproc.md §3.1.1). `step` narrows the session to its own joint
   and asks to write, so the board turns torque off on the rest and no other servo can get torque
   from the run; every other tool's session is read-only unless it says `--write`.
   ```sh
   P=/dev/ttyACM0
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-rw \
     --define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x7800 \
     --define COPROC_FEETECH_READ_ONLY=0                      # servos 11..14; 0x7FFF for all fifteen
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build-rw
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P   # want `… usbfix feetech`, replies = cycles
   ```
   **A servo the bench has never touched gets the read-only build first** (steps 3–4):
   `COPROC_FEETECH_READ_ONLY=1` is the hard guard, which no `hello` can open for writes.
   **Run** (numpy needed; matplotlib optional, for a plot). Keep a hand on the supply's output switch:
   ```sh
   python3 coproc-firmware/tools/coproc_tool.py step --port $P --joint 12 --i-am-at-the-bench \
     --out step-joint12
   ```
   It prints the plan and waits for you to type `torque on`; anything else and nothing that moves
   is sent. Defaults: kp 50, 100, 200 (robotd's XL330 units: P 2, 4, 7 on the servo, D 0), `pwm`
   300 (torque limit 33.9 %), and at each kp the steps +0.05 rad, back, −0.05 rad, back, 1 s each,
   streaming a `cmd` every 20 ms. In order: it checks the board (protocol ≥ 6, a `feetech` bus
   whose session is writable and is this joint alone — a read-only build refuses `write` and
   `step` says so —, torque off as the servo reads it, supply 6.0–8.6 V, below 60 °C, no `hw`
   bits); it writes the gain and cap with torque still off and waits until the
   servo reads them back (`bus.kp_read`, `kd_read` 0, `limit_read`, `ctl_mismatch` 0); torque on
   holding the pose it is in, and waits until the servo reads torque on (`slow.torque_read`);
   it holds 1 s and aborts if the joint moved more than 0.03 rad; then the steps, re-reading the
   gain back at each new kp. `--large-steps` adds 0.1 and 0.2 rad steps; `--kp`, `--pwm`,
   `--amplitude`, `--hold`, `--window` change the rest within caps no flag lifts: kp ≤ 300, a step
   ≤ 0.3 rad, the window ≤ 0.5 rad around the start; `pwm` above 500 only with
   `--allow-pwm-above-500`.

   **The start angle.** ±π is where the encoder wraps between 0 and 4095 (`radToSteps`, with
   `JOINT_ZERO_STEPS` 0), and the core clamps targets there. `step` therefore refuses, before its
   prompt, a start within `--window` + 0.1 rad of ±π — beyond ±2.69 rad at the default window — so
   that the wrap lies outside every angle the run tolerates (each step's target is inside the
   window; the 0.1 rad is for what the horn travels before an abort lands). It checks again just
   before torque on, in case the horn was turned meanwhile. Turn the horn away, torque off (`watch
   --joint N` shows the angle: the refused run left the session on that joint), and run it again.

   **Abort.** On every frame it checks: the joint within `--window` (0.35 rad) of the start, no
   `hw` bits, below 60 °C, the board's watchdog `ok` (a `limp`, or three `hold`s running), torque
   still on, a frame in the last 0.25 s. Any failure, any exception, Ctrl-C or SIGTERM: it sends
   torque off and waits up to 3 s for the board and the servo to both say off (`torque_read` bit
   clear) — "torque off, read back from the servo". If they do not, it says so and stops sending:
   **the board's watchdog is the last resort** — `step` sets its limp time to 500 ms in `hello`,
   so 500 ms after the last `cmd` (this process killed, USB pulled) the board turns torque off
   itself. If the horn is still stiff after that, cut the servo supply.

   `step` refuses, before it connects, an `--out` that already holds a recording (`run.json`,
   `frames.csv` or `report.txt`), so a re-run needs a new folder.

   **What it writes**, in `--out`: `run.json` (format `microduck-step/1`: the frames — host
   receive time, `seq`, `applied`, `age_us`, position, velocity, current, torque, volts,
   temperature, torque read back — and per step its kp, P, cap, target and the first `cmd`'s id;
   with the firmware, supply, temperature and the read-back gains), `frames.csv` (the same frames),
   and `report.txt` from `tools/step_analysis.py` (`steps.png` too with matplotlib). The report
   gives each step's rise time, overshoot, settling time, steady error and peak velocity; a simple
   model's effective P; and which of four BAM M6 hypotheses — LuwuDynamics' or Feetech's
   parameters, × the gain the firmware's P gives as kp/128 intends or half of it (kp/256) — fits
   best, first with each set's friction as published, then with the friction scaled by a fitted
   factor (the verdict), with the gain scale per kp. `python3
   coproc-firmware/tools/step_analysis.py step-joint12/run.json` re-runs it (about a minute); name several `run.json`s of the same servo
   and it pools their steps into one fit (each step keeps its recording's timeline and supply
   voltage; the report lists the recordings and marks each step's).

   **Ranking a batch of servos** (`--rank`): the bench step test of every servo before assembly,
   one angle each (kp 50 170 100 200 142), into `bench/<date>-classify/<label>/run.json` — the
   **label is the servo's identity, not its ID**, because servos are stepped at temporary IDs and
   renumbered afterwards (and one physical servo has already been recorded as 13 and as 34). Give
   the label as a sticker on the servo and keep every recording of it, retests included, under that
   label's folder. `step_analysis.py --rank-dir bench/<date>-classify` (or `--rank
   LABEL=run.json[,run.json...] LABEL=...`) pools each label's recordings (across IDs: only here
   is that allowed), fits each, and prints one row per label, best first — lowest static friction
   (Feetech set), servos within 10 % of the lowest of a group by higher `s` — with the Luwu figures,
   the P2 (kp 50) median moved and settling time, and the IDs it was recorded under. A friction over
   twice the median is flagged "outlier: head/mouth only" (servo 13's 2.6–3.0 mN·m against 0.7–1.3).
   Then it suggests a joint for each label, hardest load first (`LOAD_ORDER` in the script: knees,
   hip pitch, ankles, hip roll, hip yaw, neck, head, mouth), a left/right pair getting two
   consecutive ranks; the outliers take the head and mouth slots the others leave, heaviest load
   first, so the worst goes to the mouth (an outlier with no head slot left goes on the lightest
   leg joint free, with a note), and it lists the renumbering (label: its last recorded ID → its new one) and any
   unfilled IDs. `--pin LABEL=ID` fixes a label to an ID first; `--json out.json` writes the table
   and the assignment. The ranking is a suggestion from one free-horn test; it does not replace the
   owner's look at a servo that is unlike its neighbours.
   Both parameter sets predicted that the kp 50 steps would barely move (P 2 on 0.05 rad is a duty
   of 1.6 %, under their static friction); on the bench they moved 94 % (below).

   **Send back:** the whole `--out` directory, the terminal output, and `coproc_tool.py stats` after
   (`queue_full`, `refused` 0). A dry run of the same path, against a simulated servo, needs no
   hardware:
   ```sh
   python3 coproc-firmware/tools/coproc_tool.py fake --rate 100 --servo-model feetech --link /tmp/coproc-pty &
   python3 coproc-firmware/tools/coproc_tool.py step --port /tmp/coproc-pty --joint 12 \
     --i-am-at-the-bench --allow-fake
   ```

   **The reboot**, after, with the owner's go-ahead too: with torque on, send
   `{"id":1,"method":"reboot","params":{"servo":12}}` (answer `{}`), a second at once (code 2), and
   after about a second the servo should be back at the P it had and limp until a `cmd` asks for
   torque; `stats`' `kp_read` shows the P once the board has read it again.

### Breaking in a servo

`coproc_tool.py sweep` runs loose servos — **not on the robot, horns free, nothing attached** — back
and forth together for minutes, so that their friction can be stepped again afterwards (step 5,
`--rank`) and compared with the recording from before. It is `step`'s run with a different motion:
the same writable session narrowed to its joints, the same checks before the prompt, the same
`torque on` typed by the owner (no flag skips it), the same gain and cap read back before torque
on, the same torque off confirmed by the servos at the end, on any stop, on Ctrl-C (exit 130) and
on SIGTERM, and the same 500 ms limp time in `hello` should this process die. The setup is step 5's.

The first run, servos 34, 32 and 13 (joints 9, 7, 13), 15 minutes, then a step of each to compare
with [`bench/2026-12-05-classify/`](bench/2026-12-05-classify/):

```sh
python3 coproc-firmware/tools/coproc_tool.py sweep --port $P --joints 9,7,13 --i-am-at-the-bench \
  --out coproc-firmware/bench/<date>-sweep
```

`--joints` are indices in `JOINT_IDS` order, as `step --joint`. Defaults, each a flag: a sinusoid
of ±1.5 rad (`--amplitude`) about 0 (`--centre`) at 0.5 Hz (`--freq`), all joints in phase, for 15
minutes (`--minutes`); kp 200 (P 7, step's highest default: at P 2 the simulated servo lags the
sweep by about 0.9 rad, at P 7 by 0.3) and `pwm` 300 (torque limit 33.9 %), `step`'s caps on both.
In order, after the prompt: gain and cap with torque off, read back; torque on where the horns are;
**to the centre in a straight line, every joint together, at most 0.5 rad/s** (`--ramp-speed`, at
most 1) and over at least 2 s; 0.5 s held there; the amplitude ramped in over 5 s
(`--ramp-seconds`), swept, ramped out over the last 5 s; 0.5 s at the centre; torque off.

**±π.** The encoder wraps there (step 5, "The start angle"). The path is centre ± amplitude, and
the run stops when a joint strays `--window` (0.4 rad) beyond it, plus `step`'s 0.1 rad for what the
horn travels before torque off lands: so `|centre| + amplitude` must be at most π − 0.4 − 0.1 =
**2.64 rad**, refused before connecting otherwise. Each joint's start is refused, before the prompt
and again just before torque on, beyond ±2.64 rad, or when the centre is more than π away from it
(the short way there would cross the wrap; the straight line the tool drives never does, but it
would go the long way round): turn the horn by hand, torque off, and run it again. The peak speed,
amplitude × 2π × freq, is capped at 6 rad/s (4.7 at the defaults).

**It stops**, torque off at once (no ramp-out), exit 1, and says why, on: a joint at or above
`--max-temp` (60 °C, at most 70); the supply below `--min-volts` (6.6 V; refused at the start below
it or above 8.6); any `hw` bit on a swept joint; a joint beyond `--window` of its path; a joint whose
mean tracking error — against the target of the `cmd` its frame says was applied, so the link's lag
is not counted — exceeds `--max-error` (0.5 rad) over `--error-window` (2 s, at least one period): a
jammed servo; the board reporting torque off, or a servo reading torque off (`slow.torque_read`)
after it had read on; the watchdog at `limp` or three `hold`s running; an unprompted `hello` (the
board restarted); no `state` for 0.25 s; no `slow` for 5 s. A stop on the last two cannot be
confirmed by the servos: the tool says so, and the board's 500 ms limp is what is left.

**What it prints and writes.** Every 10 s (`--every`): the time, the amplitude, and per joint its
temperature, mean current and largest tracking error, and the supply. `--out` gets `run.json`
(format `microduck-sweep/1`: the parameters, the board, the start angles and temperatures, start
and end time, `stop` — `completed` or why —, `torque_off_confirmed`, and a sample a second
(`--sample`) with per joint the angle, temperature, mean current, and mean and largest tracking
error); an `--out` that already holds one is refused. **Watch** the temperatures (they should
level off well below 60 °C on a free horn), the tracking error (rising over the run is friction
rising — or a servo going bad: stop it), and listen.

The tracking figures and the 0.5 rad bound come from the simulated servo (`fake --servo-model
feetech`); on a real HD-1910 they were first measured on 2026-12-07 ([below](#breaking-in-three-servos-before-and-after-2026-12-07-8-v-battery-no-current-limit)), and a servo slower than the model may stop
the run as "does not follow" — lower `--freq` or `--amplitude` rather than raise the bound. A dry
run, no hardware:

```sh
python3 coproc-firmware/tools/coproc_tool.py fake --rate 100 --servo-model feetech --link /tmp/coproc-pty &
python3 coproc-firmware/tools/coproc_tool.py sweep --port /tmp/coproc-pty --joints 9,7,13 \
  --i-am-at-the-bench --allow-fake --minutes 0.5
```

### Step 5 seen on the bench, 2026-12-04, 8.3 V battery, no current limit

**Every number here is on a 2S Li battery at 8.3 V with no current limit** — step 5 was written for
7.4 V from a supply limited to 1 A. The owner chose to run it that way, horn free, a hand on the
battery connector, and typed `torque on` themselves. The same HD-1910 (ID 12, zeroed 2026-12-03),
Nano 33 BLE Sense Rev2, URT-2, firmware 0.21 from `main` (`92dd132`). The run's files are in
[`bench/2026-12-04-step-joint12/`](bench/2026-12-04-step-joint12/): `run.json`, `frames.csv`,
`report.txt`, the terminal output, and `stats` afterwards. No plot (no matplotlib there).

**Before, read-only (`0.21 usbfix feetech-ro`, no torque).** 1970 of 1970 reads answered; read-back
`ctl_known` 0x1000, `torque_read` 0, `ctl_mismatch` 0, `kp_read` 32, `kd_read` 40, `limit_read`
1000; 8.3 V, 33 °C, no `hw` bits. `stats --seconds 20`: 1990 of 1990, and `ctl_known` now shows
0x1000. [Reading the IMU's counters after `check`](#reading-the-imus-counters-after-check), here on
the read-only Feetech build rather than a bare board: `restarts`, `i2c_errors` and the `twim_*` 0
throughout; `read_max_us` 144 after boot, 452 after `check --skip-overlong`, 489 after `check`
(tens of µs were expected; 51 after boot on the writable build later; not looked into); `missed`
0, 0, 1; `drdy_mismatch` 0; `loop_max_us` 2260, 2260, 11223. Each `check` failed one item, `torque
true brings it back: torque False`: a read-only build refuses torque.

**Writable (`0.21 usbfix feetech`), before the run:** 1000 of 1000, torque read off, 33 °C. The
first start was answered `torque` rather than `torque on`, and nothing that moves was sent.

**The run** (defaults: kp 50, 100, 200 → P 2, 4, 7, D 0; `pwm` 300 → torque limit 33.9 %; ±0.05
rad from −0.3835 rad): 1671 frames over 17 s, no abort, **"torque off, read back from the servo"**.

The table is the re-analysis ([`report-refit.txt`](bench/2026-12-04-step-joint12/report-refit.txt),
below; the first [`report.txt`](bench/2026-12-04-step-joint12/report.txt) is kept as it came off the
bench): moved and steady error against the goal **as sent**, in whole encoder steps (±0.05 rad from
−0.3835 rad is ±32.6 steps, sent as ±33), and peak speed as a 45 ms slope.

| kp (P) | moved | steady error | dead time, ms | rise, s | settling, s | overshoot | peak, rad/s |
|---|---|---|---|---|---|---|---|
| 50 (2) | 0.94 | 2 steps (3.1 mrad) | 32–58 | 0.37–0.39 | 0.47–0.51 | ≤ 0.03 | 0.15–0.21 |
| 100 (4) | 0.97 | 1 step (1.5 mrad) | 16–25 | 0.19–0.22 | 0.28–0.29 | ≤ 0.03 | 0.27–0.31 |
| 200 (7) | 0.97 | 1 step (1.5 mrad) | 16–26 | 0.11–0.13 | 0.16–0.18 | ≤ 0.03 | 0.41–0.52 |

**What the data shows** (re-analysed 2026-12-04; one servo, one run, 8.3 V, no current limit):

- **Why the first BAM fit was poor: the parameter sets' friction.** Both sets put a static loss of
  16–25 mN·m on the joint (LuwuDynamics' identified on a loaded pendulum; Feetech's `friction_base`
  is borrowed from LuwuDynamics', `step_analysis.py` says so). At P 2 on 0.05 rad that is more than
  the whole drive, so the simulated servo stayed put at kp 50 and stopped 12–33 mrad short at kp
  100–200, while the real one moved 94–98 %. The first report's best of four (Feetech's set at
  kp/128) missed by 25.4 mrad RMSE, half the step; the fit could only answer by raising the gain (s
  ran to the 3.00 bound; 3.0–3.9 with the bound widened) and zeroing the delay (also at its bound). With
  every friction term scaled by a fitted factor, BAM M6 fits to **1.4–1.5 mrad**, the simple
  model's figure and near the reading's own quantisation (~0.9 mrad): the free horn shows **2–7 %**
  of the sets' friction (0.4–1.1 mN·m static). No bug in the simulation itself: units (rad, P as
  read back), the 8.3 V supply, the duty cap, signs, time base and initial state were checked.
- **The gain mapping: kp/128, not kp/256.** With friction fitted, Feetech's parameters at kp/128
  fit to 1.50 mrad; at kp/256 every set misses (3.5–5.6 mrad) even with no friction and no delay
  (both end at their bounds): the response is too fast for half the duty. The free scale is
  **s = 0.90** on Feetech's set and **0.71** on LuwuDynamics' — the same servo on both: the ratio
  g/kt they imply agrees (0.26 and 0.25 duty/(P·rad) per N·m/A). So P does what Feetech's "full
  duty at 4000 steps of error" says, within 10 %, and gives 0.71 of the duty per P that
  LuwuDynamics' model (the replica's training model) assumes.
- **Linear in P.** At the fitted friction and delay the scale per kp is 0.91 / 0.90 / 0.87
  (Feetech) and 0.73 / 0.71 / 0.67 (LuwuDynamics) at P 2 / 4 / 7: within 5–8 %.
- **No saturation.** The model's largest duty is 5 % of full, 15 % of the 33.9 % cap. The first
  report's equal peak speeds at kp 50 and 100 (0.31–0.34 rad/s) were an artefact: the reading moves
  two encoder steps at a time at these speeds (3.07 mrad; one step at rest), so a 0.15 rad/s ramp
  read at 100 Hz differs by 0 or 0.31 rad/s frame to frame. As a slope, peak speed grows with P.
  Whether the HD-1910 caps its speed in proportion to P (its velocity register reads about P × 50
  steps/s at the start of each step) cannot be told from this data: a capped model fits no better
  than an uncapped one (1.28 against 1.29 mrad).
- **Stopping short** by 2 steps at P 2 and 1 at P 4 and 7 — P × error about 4–7 step·P, a duty of
  0.1–0.2 % — is what a small static friction does; a fixed dead band would not depend on P.
- **Delay.** The fitted delay from the board applying the `cmd` to the servo moving is 6–11 ms
  (it trades with friction: 6.8 ms LuwuDynamics, 11.0 ms Feetech, 6–16 ms across the fits) — a
  goal waits up to 10 ms for its slot between two reads. The 16–58 ms dead times include the time
  to cover the first two steps.

What this run cannot settle, and the bench run that would: whether the gain follows the supply as
BAM assumes (the same run current-limited at 7.4 V: rise times should be 8.3/7.4 = 1.12× longer,
the fitted `s` unchanged); friction against delay, and how friction grows with load and speed
(`--large-steps`, and a known mass on an arm, BAM's own pendulum — the only way to separate kt from
the gain); P 5 and 6 themselves (run since, below); and another servo.

- **Read-back under torque**: `slow.torque_read` read 1 for this joint under torque and 0 after —
  the question coproc.md §6.5 had open. The gains read back as sent at each kp (2, 4, 7; D 0;
  limit 339). Largest current reading 552 mA (unit unverified).

**After:** torque read off, 32633 of 32633 reads answered, `ctl_mismatch` 0, `reboots` 0, 33 °C,
`twim_*` 0 (`read_max_us` 491, `xfer_max_us` 1115). The board is back on the read-only build. **The
servo's RAM still held the run's last settings** (`kp_read` 7, `kd_read` 0, `limit_read` 339) after
the board was re-flashed: the read-only build does not restore them; a servo power cycle does.
Not done: the reboot, `--large-steps`, and anything on a current-limited supply.

### Step 5 at P 5 and 6, 2026-12-04, 8.3 V battery, no current limit

**Again on the 2S Li battery at 8.3 V with no current limit.** Same servo, board and firmware
(0.21), 80 minutes after the run above, the owner typing `torque on`: `step --kp 142 170`, defaults
otherwise, from −0.4249 rad. Files in
[`bench/2026-12-04-step-joint12-p56/`](bench/2026-12-04-step-joint12-p56/).

**Around the run.** The servo's power was cycled first; read-only, it then read `kp_read` 32,
`kd_read` 40, `limit_read` 1000, torque off, `ctl_mismatch` 0, no `hw` bits, 8.3 V, 30 °C, 1990 of
1990 answered. One start was refused with `no hello answer`: a second copy of the tool, left waiting
at its prompt, held the port; nothing moved. The run: 1187 frames, no abort, torque off read back,
largest current reading 442 mA (unit unverified), and the owner heard no buzzing or other unusual
noise. After: 19460 of 19460 answered, 34 °C at most, `twim_*` 0 (`read_max_us` 484). Back on the
read-only build the servo's RAM held `kp_read` 6, `kd_read` 0, `limit_read` 339; after a second
power cycle, 32 / 40 / 1000.

| kp (P) | moved | steady error | dead time, ms | rise, s | settling, s | overshoot | peak, rad/s |
|---|---|---|---|---|---|---|---|
| 142 (5) | 0.97–1.03 | 1 step (1.5 mrad) | 16–22 | 0.17–0.28 | 0.26–0.59 | ≤ 0.06 | 0.30–0.40 |
| 170 (6) | 0.97 | 1 step (1.5 mrad) | 20–26 | 0.13–0.15 | 0.20–0.24 | ≤ 0.03 | 0.39–0.50 |

The one outlier is the first −0.05 rad step at P 5 (rise 0.28 s, settling 0.59 s, overshoot 0.06):
near the end it crept back and forth by a few encoder steps once, passing the target by up to 3
steps before resting 1 step past it. It did not repeat; cause unknown.

**Analysis** ([`report.txt`](bench/2026-12-04-step-joint12-p56/report.txt) is this run alone;
[`report-pooled.txt`](bench/2026-12-04-step-joint12-p56/report-pooled.txt) fits both runs' 20 steps
together, made by `python3 tools/step_analysis.py bench/2026-12-04-step-joint12/run.json
bench/2026-12-04-step-joint12-p56/run.json` (the first pooled version was a throwaway wrapper; the
tool now pools natively, each step simulated at its own recording's supply):

| friction-fitted | first run (P 2/4/7) | this run (P 5/6) | pooled |
|---|---|---|---|
| best: Feetech kp/128, RMSE | 1.50 mrad | 1.79 mrad | 1.65 mrad |
| next best, as a multiple | 1.60× | 1.20× | 1.53× |
| free scale `s`, Feetech | 0.90 | 0.79 | 0.87 |
| free scale `s`, LuwuDynamics | 0.71 | 0.62 | 0.68 |
| delay, Feetech / Luwu, ms | 11.0 / 6.8 | 6.5 / 2.0 | 10.5 / 5.3 |

Per kp at the pooled friction and delay, `s` is 0.91 / 0.89 / **0.80 / 0.82** / 0.87 (Feetech) and
0.73 / 0.70 / **0.63 / 0.64** / 0.67 (LuwuDynamics) at P 2 / 4 / **5 / 6** / 7.

- **The verdict is unchanged: kp/128, Feetech's parameters**, friction fitted (as published, still
  the friction: 14.7 mrad alone, 21.8 pooled).
- **`s` did not stay at 0.90 / 0.71.** This run gives about 12 % less. It is not a trend in P (P 7
  of the first run sits above P 5 and 6), so it reads as a difference between the two runs: P 5's
  rise times overlap P 4's. What differs is the start angle (−0.38 against −0.42 rad), a servo
  power cycle and the time; supply (8.3 V both) and temperature (32–34 against 33 °C) read alike.
  The data cannot say which, if any. Interleaving kp in one sitting, at two start angles, would (done the same
  afternoon, below).

### Step 5 three times in one sitting, two start angles, 2026-12-04, 8.3 V battery, no current limit

**On the 2S Li battery at 8.3 V with no current limit again.** Same servo, board and firmware (0.21),
run to find the 12 % between the two runs above. Three recordings within 11 minutes (14:52–15:03),
no servo power cycle between them, the horn turned by hand with torque off (watched with `watch`):
angle A, angle B, angle A again. Each `step --kp 50 170 100 200 142`, defaults otherwise, 20 steps,
the owner typing `torque on`. Files in
[`bench/2026-12-04-step-joint12-angles/`](bench/2026-12-04-step-joint12-angles/).

**A first attempt was thrown away and the whole sequence redone**, at the owner's word: their hand
touched the servo set-up during its first recording. Its files are not kept. For what it is worth,
that disturbed recording gave `s` = 0.84 (Feetech) at −0.57 rad, and its second, at −0.21 rad,
0.92.

**Around the runs.** Before the first attempt, read-only: `ctl_known` 0x1000, `torque_read` 0,
`ctl_mismatch` 0, `kp_read` 32, `kd_read` 40, `limit_read` 1000, 8.3 V, 29 °C, no `hw` bits, 1990 of
1990 answered. No run aborted; each ended with torque off read back; no timeouts, `reboots` 0,
`twim_errors` 0 (`read_max_us` 500 at most); largest current reading 494 mA (unit unverified). The
owner heard only gear noise. Re-flashed read-only afterwards and the servo power cycled: 32 / 40 /
1000, torque off, 35 °C, 1006 of 1006.

| | run 1, angle A | run 2, angle B | run 3, angle A | pooled (3) |
|---|---|---|---|---|
| start, rad | −0.563 | −0.123 | −0.574 | |
| temperature in the run, °C | 37 | 38 | 36 | |
| best: Feetech kp/128, RMSE, mrad | 1.42 | 1.36 | 1.44 | 1.41 |
| next best, as a multiple | 1.59× | 1.61× | 1.60× | 1.60× |
| free scale `s`, Feetech | 0.91 | 0.92 | 0.89 | 0.90 |
| free scale `s`, LuwuDynamics | 0.71 | 0.73 | 0.71 | 0.71 |
| delay, Feetech / Luwu, ms | 11.2 / 6.6 | 9.7 / 5.2 | 10.5 / 6.4 | 10.6 / 5.9 |

Free scale per kp, at each fit's friction and delay, Feetech / LuwuDynamics:

| kp (P) | run 1 | run 2 | run 3 | pooled (3) | pooled (5) |
|---|---|---|---|---|---|
| 50 (2) | 0.93 / 0.75 | 0.96 / 0.77 | 0.92 / 0.74 | 0.94 / 0.75 | 0.93 / 0.75 |
| 100 (4) | 0.91 / 0.71 | 0.91 / 0.72 | 0.89 / 0.70 | 0.90 / 0.71 | 0.90 / 0.71 |
| 142 (5) | 0.88 / 0.69 | 0.88 / 0.70 | 0.86 / 0.68 | 0.87 / 0.68 | 0.85 / 0.67 |
| 170 (6) | 0.88 / 0.69 | 0.88 / 0.69 | 0.87 / 0.68 | 0.88 / 0.68 | 0.86 / 0.68 |
| 200 (7) | 0.89 / 0.68 | 0.90 / 0.69 | 0.87 / 0.68 | 0.89 / 0.68 | 0.88 / 0.68 |

Steps, over the three: kp 50 moved 0.93–0.94, 2 steps short, rise 0.32–0.40 s, settling 0.43–0.52 s;
kp 100–200 moved 0.97, 1 step short, rise 0.17–0.22 / 0.16–0.18 / 0.12–0.14 / 0.11–0.13 s at kp 100 /
142 / 170 / 200; overshoot ≤ 4 %.

- **The 12 % gap did not come back.** All three runs give `s` 0.89–0.92 (0.71–0.73), P 5 and 6
  among them at 0.86–0.88, where the earlier P 5 / 6 run gave 0.78–0.79.
- **Neither angle nor time shows.** Angle B sits 0.02 above the mean of the two A runs; run 3 sits
  0.02 below run 1 at the same angle (and 1–2 °C cooler). The two differences are the same size, so
  neither is resolved above the repeat-to-repeat spread of about 0.02–0.03. Time was only tested
  over these 11 minutes, angle over −0.57 to −0.12 rad.
- **So the earlier 0.79 run (−0.42 rad) is the odd one**, and its cause is still not known. The start
  angle is unlikely to be it (runs on both sides of −0.42 agree at 0.89–0.92). Something touching or
  loading the horn is one candidate — the thrown-away disturbed recording also came out low — but
  nothing recorded shows that it happened.
- **A shallow slope in P remains** in every run of this sitting: P 2 gives `s` about 0.05 above P 5
  and 6. The verdict is unchanged: **kp/128, Feetech's parameters** with friction fitted; pooled over
  all five kept recordings ([`report-pooled5.txt`](bench/2026-12-04-step-joint12-angles/report-pooled5.txt))
  it fits to 1.48 mrad (next 1.57×), `s` 0.90 (0.71).
  [`report-pooled3.txt`](bench/2026-12-04-step-joint12-angles/report-pooled3.txt) is this sitting
  alone; each run's own `report.txt` sits beside its `run.json`.

### Step 5 on servos 11, 13 and 14: the spread between servos, 2026-12-04, 8.3 V battery, no current limit

**On the 2S Li battery with no current limit again** (8.2–8.3 V). Same board and firmware (0.21), to
see how far HD-1910s differ and whether the gain proposed from servo 12 alone holds. IDs 11, 13 and
14, every horn free, each `step --kp 50 170 100 200 142` with defaults otherwise, at two start
angles per servo, the owner typing `torque on` for every recording; one writable build per servo
(one present bit), 16:25–16:49. **Servo 11 was ID 15 until 2026-12-04**: 15 is not a joint in
`JOINT_IDS`, so the owner re-numbered it with FD before the runs. Files in
[`bench/2026-12-04-step-servos11-14/`](bench/2026-12-04-step-servos11-14/), a folder per recording.

**Around the runs.** Before, read-only: all four answered (7960 replies in 1990 cycles, no timeouts
or bad frames), torque off, `ctl_mismatch` 0, no `hw` bits, 33–34 °C, and each servo read `kp_read`
32, `kd_read` 40, `limit_read` 1000 (`kp_read` is the first present joint's, so 12, 13 and 14 were
read with single-present builds). During the writable runs every read was answered, no timeouts,
`reboots` 0. 33–35 °C, largest current reading 520 mA (unit unverified). The owner reported only
gear noise. Every recording ended with torque off read back.

| servo | recording | start, rad | in the pool | `s` Feetech / Luwu | static friction, mN·m (F / L) |
|---|---|---|---|---|---|
| 11 | `servo11-angleA` | −2.800 | yes | 0.92 / 0.73 | 0.78 / 0.57 |
| 11 | `servo11-angleB` | −2.410 | **no** (below) | 0.91 / 0.72 | 1.65 / 1.21 |
| 11 | `servo11-angleB2` | −2.413 | yes | 0.91 / 0.72 | 0.83 / 0.61 |
| 13 | `servo13-angleA` | 1.253 | yes | 0.79 / 0.65 | 4.81 / 3.91 |
| 13 | first at angle B (report only) | 0.865 | no, raw data lost | 0.81 / 0.66 | 4.84 / 3.88 |
| 13 | `servo13-angleB-aborted` | 0.862 | no, no steps | — | — |
| 13 | `servo13-angleB` | 0.862 | yes | 0.85 / 0.68 | 5.51 / 4.33 |
| 14 | `servo14-angleA` | 2.028 | yes | 0.76 / 0.63 | 1.57 / 1.26 |
| 14 | `servo14-angleB` | 1.582 | yes | 0.79 / 0.65 | 1.03 / 0.87 |
| 14 | `servo14-angleB2` | 1.678 | yes | 0.79 / 0.65 | 1.56 / 1.27 |
| 14 | `servo14-angleB3` | 1.677 | yes | 0.82 / 0.67 | 0.97 / 0.79 |

**What did not go to plan.**

- **Servo 11, first recording at angle B**: its first +0.05 rad step at kp 50 fell far short (moved
  0.73, 9 steps), the next at kp 170 less so (0.91), and the recording's fitted friction is twice
  that of the other two. A repeat (`angleB2`) did not do it. Contact with the horn is a guess;
  nothing recorded shows it. `s` is the same either way.
- **Servo 13, angle B**: the same command was run again into the same `--out` and **aborted** with
  `the servo does not read torque on`, before any step, overwriting the first recording's data (its
  report survived, as `servo13-angleB-aborted/first-recording-report.txt`). **The abort is the
  tool's, not the servo's**: the frames show `torque_read` 1 at 1.73 and 2.73 s. `step` waits for a
  `slow` only during a 0.3 s window of each 0.5 s round, sends nothing meanwhile (hence the
  `watchdog hold`s in the frames), and `slow` comes about once a second, so it can land outside the
  window every time. Not fixed here. A third run, started before this was understood (a retry after
  an abort, against the plan), completed and is the one pooled.
- **Servo 14, angle B**: the command was run twice more into the same folder; both completed.
  All three were saved and are in `angleB`, `angleB2`, `angleB3` (`angleB2` has no `after.txt`).
- **Timeouts after re-flashing read-only**: 927 in the first 2100 or so cycles (four servos
  present), then none for over 12000; the owner had been handling the wiring. The servo power cycle
  that followed added 2062 more while the power was off. After it, 0.

**After**, readings in [`read-only-around.txt`](bench/2026-12-04-step-servos11-14/read-only-around.txt):
before the power cycle the first present servo's RAM held `kp_read` 5, `kd_read` 0, `limit_read` 339;
after it all four read 32 / 40 / 1000, torque off.

**Per servo**, each fitted alone over its pooled recordings (never across servos):
[11](bench/2026-12-04-step-servos11-14/report-pooled-servo11.txt) A + B2,
[13](bench/2026-12-04-step-servos11-14/report-pooled-servo13.txt) A + B,
[14](bench/2026-12-04-step-servos11-14/report-pooled-servo14.txt) all four; servo 12's column is its
five earlier recordings ([above](#step-5-three-times-in-one-sitting-two-start-angles-2026-12-04-83-v-battery-no-current-limit)).

| | 11 | 12 | 13 | 14 |
|---|---|---|---|---|
| steps fitted | 40 | 80 | 40 | 80 |
| best: Feetech kp/128, RMSE, mrad | 1.36 | 1.48 | 2.15 | 1.83 |
| next best, as a multiple | 1.61× | 1.57× | 1.23× | 1.35× |
| free scale `s`, Feetech | 0.92 | 0.90 | 0.82 | 0.79 |
| free scale `s`, LuwuDynamics | 0.72 | 0.71 | 0.66 | 0.65 |
| `s` Feetech at P 2 / 4 / 5 / 6 / 7 | .95 .92 .89 .90 .89 | .93 .90 .85 .86 .88 | .78 .87 .81 .85 .84 | .80 .80 .78 .77 .77 |
| `s` Luwu at P 2 / 4 / 5 / 6 / 7 | .76 .72 .69 .70 .68 | .75 .71 .67 .68 .68 | .63 .70 .65 .67 .67 | .66 .65 .64 .64 .64 |
| friction φ, Feetech / Luwu | .052 / .023 | .043 / .020 | .326 / .161 | .081 / .040 |
| static friction, mN·m, F / L | 0.82 / 0.58 | 0.68 / 0.50 | 5.15 / 4.09 | 1.28 / 1.02 |
| delay, Feetech / Luwu fit, ms | 7.5 / 2.6 | 10.9 / 6.2 | 2.3 / 0.9 | 0.8 / 0.0 (bound) |
| dead time, median (range), ms | 21 (15–32) | 21 (15–62) | 23 (15–149) | 21 (15–38) |
| kp 50: moved; steady error, steps | .90–.94; 2–3 | .93–.94; 2 | .53–.75; 8–14 | .77–.94; 2–7 |
| kp 100–200: moved; steady error, steps | .97; 1 | .97–1.03; 1 | .83–.97; 1–6 | .94–.97; 1–2 |
| rise at kp 200, s | .10–.12 | .11–.13 | .10–.16 | .12–.16 |

- **Every servo gives the same verdict: kp/128, Feetech's parameters**, friction fitted (as
  published, 14–22 mrad). Servo 13's margin is the smallest, and `angleA` of servo 14 alone was
  1.14× (the tool's "too close to call").
- **The spread in `s` is about 10 % on LuwuDynamics' set (0.65–0.72) and 15 % on Feetech's
  (0.79–0.92)**, in two pairs: 11 and 12 above, 13 and 14 below. Repeats of one servo mostly agree
  within 0.02–0.04, so the gap is likely the servos'; servo 12's one low run (0.62 Luwu) shows that
  a single sitting can be off by more. 11, 13 and 14 had one sitting each.
- **Servo 13 is the outlier, in friction**: 4–8× the others' static friction at both angles, with
  the short moves and standing error that go with it, though still a third of what the published
  Feetech set carries. None stands out in `s` or dead time. (Less so when
  [re-tested](#step-5-on-servo-13-again-on-firmware-022-2026-12-04-83-v-battery-no-current-limit).)
- **Gain 200 (P 7) against the trained stiffness** (the policy's `kp_fw` 5 on LuwuDynamics' model):

| servo | `s` Luwu at P 7 | P wanted, 5 / `s` | nearest P | at gain 200, of trained |
|---|---|---|---|---|
| 11 | 0.68 | 7.35 | 7 | 0.95 |
| 12 | 0.68 | 7.35 | 7 | 0.95 |
| 13 | 0.67 | 7.46 | 7, barely | 0.94 |
| 14 | 0.64 | 7.81 | 8 | 0.90 |

  So P 7 is within 10 % on all four. With each servo's all-P `s` instead, 11 and 12 want P 7
  (6.9, 7.0) and 13 and 14 want P 8 (7.6, 7.7; gain 213–240). This is the linear gain only: it says
  nothing about friction under load, where servo 13 differs most.

### Step 5 on servo 13 again, on firmware 0.22, 2026-12-04, 8.3 V battery, no current limit

**On the 2S Li battery with no current limit again** (8.2–8.3 V). Two questions: whether ID 13's
high friction repeats, about two and a half hours after the runs above, and the first hardware run
of `step`'s torque-on wait (#42), its refusal to overwrite a recording (#43) and the `hello` session
(firmware 0.22, protocol 6, #44). One writable build, `COPROC_FEETECH_PRESENT=0x7800`
`COPROC_FEETECH_READ_ONLY=0` (139520 bytes of flash, 14 %; 74512 of RAM, 28 %), flashed once for
the whole sitting. `step --joint 13 --kp 50 170 100 200 142`, defaults otherwise, twice, the owner
typing `torque on` each time; the owner turned the horn by hand between the two. The owner reported
only gear noise. Files in
[`bench/2026-12-04-step-servo13-retest/`](bench/2026-12-04-step-servo13-retest/).

**The 0.22 checks.**

| what | result |
|---|---|
| `check` without `--write` ([`check-ro.txt`](bench/2026-12-04-step-servo13-retest/check-ro.txt)) | passed, 39 checks, none failed: `bus.present` 0x7800, `writable` false, torque on refused with code 1 and the reason |
| a read-only `hello` with `present` 0x2000 | answered 0x2000; 11, 12 and 14 read 0 in `state` |
| `step`'s opening line (#44) | `present 0x2000`, `writable`, both recordings |
| torque on (#42) | passed both times; `slow` read torque on 28 and 78 frames after the first `torque` frame; no `watchdog` `hold` in either `frames.csv` (`ok` throughout, but for B's first frame, `limp` before any `cmd`) |
| the angle A line run again, on purpose (#43) | refused before connecting, no prompt, the three files unchanged ([the terminal](bench/2026-12-04-step-servo13-retest/overwrite-refused.txt)) |
| the other three servos' torque | `torque_read` 0 on all four before and after. During a run they are outside the session and not read, so their 0 then says nothing |

Not exercised: a session change while torque is on, a protocol 5 host, a read-only build asked to
write. Two things to know with a writable build left on the board: until some `hello` arrives after
a boot the session is the build's own, writable (`stats` sends none and showed that right after
flashing), and a `step`'s writable one-joint session stays until the next `hello` (coproc.md
§3.1.1). Every tool's own `hello` is read-only unless asked.

**Readings** ([`read-only-around.txt`](bench/2026-12-04-step-servo13-retest/read-only-around.txt)).
No timeouts or bad frames before or through the runs; `ctl_mismatch` 0, no `hw` bits; 30–34 °C.
After the runs the owner cycled the servo power (4426 timeouts counted over the cycle, the count not
growing afterwards) and 11–14, read one per session, each held `kp_read` 32, `kd_read` 40, `limit_read` 1000,
torque off.

**Servo 13, before and now.** "Before" is [A + B above](#step-5-on-servos-11-13-and-14-the-spread-between-servos-2026-12-04-83-v-battery-no-current-limit)
(0.21, 16:33–16:37); "now" is [A + B](bench/2026-12-04-step-servo13-retest/report-pooled-retest.txt)
(0.22, 19:18–19:23); the last column [pools all four](bench/2026-12-04-step-servo13-retest/report-pooled-all4.txt).

| | before | now | all four |
|---|---|---|---|
| start angles, rad | 1.253, 0.862 | 1.230, 0.893 | |
| temperature at the start, °C | 34, 35 | 32, 33 | |
| steps fitted | 40 | 40 | 80 |
| best: Feetech kp/128, RMSE, mrad | 2.15 | 2.10 | 2.67 |
| next best, as a multiple | 1.23× | 1.32× | 1.17× |
| free scale `s`, Feetech / Luwu | 0.82 / 0.66 | 0.86 / 0.68 | 0.86 / 0.67 |
| `s` Feetech at P 2 / 4 / 5 / 6 / 7 | .78 .87 .81 .85 .84 | .88 .87 .84 .85 .85 | .85 .88 .84 .86 .86 |
| `s` Luwu at P 2 / 4 / 5 / 6 / 7 | .63 .70 .65 .67 .67 | .70 .69 .66 .66 .66 | .67 .70 .66 .67 .66 |
| static friction, mN·m, F / L | 5.15 / 4.09 | **3.01 / 2.24** | 4.25 / 3.23 |
| friction φ, Feetech / Luwu | .326 / .161 | .191 / .088 | .269 / .127 |
| delay, Feetech / Luwu fit, ms | 2.3 / 0.9 | 8.5 / 4.4 | 6.6 / 2.6 |
| dead time, median (range), ms | 23 (15–149) | 27 (16–89) | |
| kp 50: moved; steady error, steps | .53–.75; 8–14 | .76–.93; 2.3–8 | |
| kp 100–200: moved; steady error, steps | .83–.97; 1–6 | .84–.97; 1–5 | |

- **The friction eased and did not go.** Static friction is down 36–45 % at the two angles
  (A 3.06 / 2.28, B 3.02 / 2.21, against 4.81 / 3.91 and 5.51 / 4.33), and the kp 50 shortfall with
  it. The start angles are within 0.03 rad of the earlier ones, so position does not explain it.
  It is still 2.4–4.4× the other three servos' (Feetech's set: 0.68–1.28 mN·m, from their earlier
  sittings). Wear-in from being exercised would fit; one re-test cannot tell it from anything else
  that changed in between (a power cycle, handling, temperature, the firmware).
- **`s` moved within the spread of repeats**, and the verdict is the same. The pool of all four fits
  worse (2.67 mrad), as two levels of friction in one fit would.
- **By hand** the owner found 13 the same as 11 with torque off. Both encoders read the same before
  and after the question, so whether the horns were turned for it is not recorded. The numbers still
  put 13 at 3.7× servo 11; that a hand cannot tell a few mN·m through the gear train is a guess.

### Step 5 on servo 13 after rewiring, 2026-12-04, 8.3 V battery, no current limit

**On the 2S Li battery with no current limit again** (8.1–8.2 V). The owner rewired ID 13 and asked
for the [re-test above](#step-5-on-servo-13-again-on-firmware-022-2026-12-04-83-v-battery-no-current-limit)
again. Same board and 0.22 writable build, not re-flashed; `step --joint 13 --kp 50 170 100 200 142`
twice (20:19 and 20:24), the owner typing `torque on` each time at the prompt that asks for a free
horn (the owner's brief: the arm unloaded), and turning it 0.24 rad by hand between the two. Only
gear noise. Files in [`bench/2026-12-04-step-servo13-rewired/`](bench/2026-12-04-step-servo13-rewired/).

**Around the runs** ([`read-only-around.txt`](bench/2026-12-04-step-servo13-rewired/read-only-around.txt)). Before: `check` without
`--write` passed, 39 checks ([`check-ro.txt`](bench/2026-12-04-step-servo13-rewired/check-ro.txt)); over 20 s every read answered, and
each of 11–14, read one per session, held 32 / 40 / 1000, torque off. The board's counters since
boot had gained some 440 000 timeouts since the sitting above, none of them during `check` or
after, presumably from the rewiring; 11, 12 and 14 also sat at other angles. No timeouts or bad
frames through the runs, no `hw` bits, 31–34 °C, no `watchdog` `hold` in either `frames.csv`. After
the runs ID 13's RAM still held the run's `kp_read` 5, `kd_read` 0, `limit_read` 339; after the
owner cycled the servo power (3856 more timeouts over the cycle, none growing afterwards) all four
read 32 / 40 / 1000, torque off.

**Before and after.** Servo 13 [before](bench/2026-12-04-step-servo13-retest/report-pooled-retest.txt)
is the two recordings above; [after](bench/2026-12-04-step-servo13-rewired/report-pooled-rewired.txt) the two new ones;
[both](bench/2026-12-04-step-servo13-rewired/report-pooled-retest-and-rewired.txt) all four. `step_analysis.py` refuses to pool
different servos, so 11, 12 and 14 are [each fitted alone and set
beside](bench/2026-12-04-step-servo13-rewired/report-comparison-11-12-14.txt) (12 from its five earlier recordings).

| | 13 before | 13 after | 13 both | 11 | 12 | 14 |
|---|---|---|---|---|---|---|
| steps fitted | 40 | 40 | 80 | 40 | 80 | 80 |
| free scale `s`, Feetech / Luwu | 0.86 / 0.68 | 0.84 / 0.66 | 0.85 / 0.67 | 0.92 / 0.72 | 0.90 / 0.71 | 0.79 / 0.65 |
| static friction, mN·m, F / L | 3.01 / 2.24 | 2.61 / 1.94 | 2.81 / 2.09 | 0.82 / 0.58 | 0.68 / 0.50 | 1.28 / 1.02 |
| P 2: moved (median) | .76–.93 (.875) | .77–.94 (.87) | | .90–.94 (.94) | .93–.94 (.94) | .77–.94 (.925) |
| P 2: settle, s (median) | .39–.80 (.70) | .41–.82 (.69) | | .45–.56 (.48) | .43–.52 (.48) | .47–.74 (.60) |
| P 2: steady error, steps | 2.3–8 | 2–7 | | 2–3 | 2 | 2–7 |

- **Rewiring changed nothing the step shows.** `s`, the P 2 moves and settle times and the verdict
  (Feetech kp/128, next best 1.34×) are as before. Friction reads some 13 % lower (A 2.69 / 2.07,
  B 2.51 / 1.83), but repeats of one servo have differed by more than that (ID 14: 0.97–1.57), so
  it is not put down to the wiring.
- **ID 13 is still the outlier in friction**, 2–3.8× the other three (Feetech's set).

### Step 5 on the same servo as ID 34 (mouth), 2026-12-04, 8.3 V battery, no current limit

**On the 2S Li battery with no current limit again** (8.1–8.2 V). The owner renumbered the servo
that was ID 13 (`right_knee`) to **ID 34 (`mouth`, joint 9)** with FD, and re-offset ID 11 (it now
reads 0.0000 rad). Same board; one new 0.22 writable build, `COPROC_FEETECH_PRESENT=0x5A00` (joints
9, 11, 12, 14; the same 139520 bytes of flash and 74512 of RAM). `step --joint 9 --kp 50 170 100
200 142` twice (20:55 and 20:59), the arm unloaded, the owner typing `torque on` each time and
turning it 0.43 rad by hand between the two. Only gear noise. Files in
[`bench/2026-12-04-step-servo34-mouth/`](bench/2026-12-04-step-servo34-mouth/).

**Around the runs** ([`read-only-around.txt`](bench/2026-12-04-step-servo34-mouth/read-only-around.txt)). Before re-flashing, on the
0x7800 build, nothing answered as 13 while 11, 12 and 14 did (and the board sent no `state` frame,
one present joint never having answered); that no other servo was already 34 rests on the owner's FD
work. After flashing: every read answered over 20 s, `check` without `--write` passed, 39 checks
([`check-ro.txt`](bench/2026-12-04-step-servo34-mouth/check-ro.txt)), and 9, 11, 12 and 14, read one per session, each held
32 / 40 / 1000, torque off. No timeouts or bad frames through the runs, no `watchdog` `hold`, no
`hw` bits, 33–34 °C. After the runs 34's RAM still held `kp_read` 5, `kd_read` 0, `limit_read` 339;
after the owner cycled the servo power (3589 timeouts over the cycle, none growing afterwards) all
four read 32 / 40 / 1000, torque off.

**One line run twice.** The angle A line was run again after it had finished; `step` refused before
connecting (the folder held a recording), and nothing was overwritten.

**Against its recordings as ID 13.** `step_analysis.py` refuses to pool across the change
(`recordings are of different servos (joint, servo_id): 13 / 13, 9 / 34`), so the fits are
[set side by side](bench/2026-12-04-step-servo34-mouth/report-comparison-with-id13.txt); [ID 34, A + B](bench/2026-12-04-step-servo34-mouth/report-pooled-mouth.txt).

| | ID 13 re-test | ID 13 rewired | **ID 34** |
|---|---|---|---|
| steps fitted | 40 | 40 | 40 |
| best: Feetech kp/128; next best | 1.32× | 1.34× | 1.28× |
| free scale `s`, Feetech / Luwu | 0.86 / 0.68 | 0.84 / 0.66 | 0.90 / 0.71 |
| static friction, mN·m, F / L | 3.01 / 2.24 | 2.61 / 1.94 | **3.58 / 2.70** (A 3.41 / 2.62, B 3.69 / 2.79) |
| P 2: moved (median) | .76–.93 (.875) | .77–.94 (.87) | .61–.90 (.76) |
| P 2: steady error, steps | 2.3–8 | 2–7 | 4–11 |
| P 2: settle, s (median) | .39–.80 (.70) | .41–.82 (.69) | .29–.57 (.42) |

- **Friction is back up**, about 37 % over the rewired runs half an hour
  earlier, and the P 2 moves fall shorter with it (the settle time is shorter beside a larger
  standing error). It is 2.8–5.3× that of 11, 12 and 14. Still under the 5.15 / 4.09 of its first
  sitting.
- **`s` reads 0.03–0.06 higher**; the single recordings (0.89, 0.91 Feetech) sit just above the four
  before (0.82–0.87).
- **Why is not shown.** The ID is a register; between the sittings the servo was also handled, written
  to with FD, and possibly carries its arm differently. Friction of this one servo has now read 5.15,
  3.01, 2.61 and 3.58 over four sittings of one day.

### Step 5 on fifteen servos, the ranking, 2026-12-05, 8 V battery, no current limit

**All fifteen HD-1910 on one bus for the first time**, each ID distinct, register 19 already 13,
through the URT-2's TTL side (its USB not connected), on the 2S Li battery with no current limit
(7.9–8.1 V), every horn free. A 0.22 writable build, `COPROC_FEETECH_PRESENT=0x7FFF` (139520 bytes
of flash, 74512 of RAM). `step --kp 50 170 100 200 142` once per servo, at one start angle, the
owner typing `torque on` each time. Only gear noise. Files in [`bench/2026-12-05-classify/`](bench/2026-12-05-classify/), a folder per servo,
named after the ID it carried.

**Bus timing with fifteen** ([`read-only-around.txt`](bench/2026-12-05-classify/read-only-around.txt)). Over 20 s after
flashing, and again after each full power cycle: 29850 answers to 1990 reads (15 each, 100 Hz), no
timeouts or bad frames, all fifteen answers in by 4026–4088 µs of the request against a deadline of
5627 µs; `cycle_max_us` 5364 in the first window, up to 5811 since boot in the later reads.
`check` without `--write` passed all 39 each time ([after flashing](bench/2026-12-05-classify/check-ro.txt), [after the
first](bench/2026-12-05-classify/check-after-powercycle-1.txt) and [second](bench/2026-12-05-classify/check-after-powercycle-2.txt) power
cycle); every joint read, `hw` 0, torque off, 33–36 °C, 32 / 40 / 1000 on the joint that is read
back. One read after the second power cycle's `check` held `tick_max_us` 9994 and `loop_max_us`
11770 (2672 and 2719 during that `check`; 2671 and 6303 at the same point the time before). When in
between it happened, and why, is not established.

**Start angles near ±π.** Eleven of the fifteen horns started within 0.12 rad of ±π, where the
encoder wraps between 0 and 4095, and `step` does not check for that. No step was run there: a
scratch wrapper looped over the joints and held each run back until its horn had been turned by hand
to under 2.5 rad and left still for 3 s, then ran `step`, whose own prompt the owner answered.
What `step` would have done from such a start was not tried. (Fixed after this sitting: `step` now
refuses such a start itself, [step 5](#bringing-up-one-servo-steps-14-done-on-the-bench).)
[`runs.log`](bench/2026-12-05-classify/runs.log) has the
times; the one exit 1 (ID 11) is a confirmation typed as `torque` alone, which `step` refused with
nothing sent that moves, and the line run again.

**Every recording** (fifteen, and ID 22's repeat): 20 steps, no abort, torque off confirmed, no
timeouts or bad frames. All give the kp/128 verdict with Feetech's set (four of the high-friction
ones, 14, 22, 23 and 32, too close to call against the next, 1.03–1.11× its RMSE). Free scale `s`
0.75–0.99 with Feetech's set, 0.62–0.78 with LuwuDynamics'.

**The ranking** ([`rank.txt`](bench/2026-12-05-classify/rank.txt), [`rank.json`](bench/2026-12-05-classify/rank.json)):

```bash
python3 coproc-firmware/tools/step_analysis.py --rank-dir coproc-firmware/bench/2026-12-05-classify \
    --pin s34=34 --json coproc-firmware/bench/2026-12-05-classify/rank.json
```

The table and the rank files include the recordings taken after the rewiring below: three for
`s22`, two for `s32`, one for each of the others. A label is the ID the servo carried that day. `s13` is **not** the servo that was ID 13 on
2026-12-04; that one is `s34`.

| rank | label | static friction F / L, mN·m | `s` F / L | P 2 moved | suggested joint (new ID) |
|---|---|---|---|---|---|
| 1 | s11 | 0.62 / 0.46 | .92 / .73 | .94 | right_knee (13) |
| 2 | s12 | 0.65 / 0.48 | .87 / .69 | .94 | left_knee (23) |
| 3 | s20 | 0.80 / 0.59 | .87 / .70 | .94 | right_hip_pitch (12) |
| 4 | s31 | 0.82 / 0.61 | .84 / .67 | .94 | left_hip_pitch (22) |
| 5 | s13 | 1.10 / 0.81 | .87 / .69 | .94 | right_ankle (14) |
| 6 | s33 | 1.03 / 0.73 | .86 / .68 | .93 | left_ankle (24) |
| 7 | s21 | 1.23 / 0.88 | .99 / .78 | .93 | right_hip_roll (11) |
| 8 | s10 | 1.70 / 1.28 | .86 / .69 | .88 | left_hip_roll (21) |
| 9 | s14 | 2.68 / 2.15 | .75 / .62 | .79 | right_hip_yaw (10) |
| 10 | s24 | 3.40 / 2.54 | .91 / .71 | .81 | head_yaw (32), outlier |
| 11 | s30 | 3.41 / 2.56 | .88 / .70 | .81 | head_roll (33), outlier |
| 12 | s34 | 3.22 / 2.41 | .88 / .70 | .84 | mouth (34), pinned |
| 13 | s23 | 3.69 / 2.96 | .78 / .64 | .69 | head_pitch (31), outlier |
| 14 | s32 | 5.04 / 4.09 | .76 / .62 | .65 | neck_pitch (30), outlier |
| 15 | s22 | 10.98 / 9.60 | .87 / .69 | .21 | **none**, outlier |

- **`left_hip_yaw` (ID 20) is left unfilled and `s22` has no slot.** An outlier (over twice the
  median friction, here 3.39 mN·m) is offered head or mouth joints only; five servos are outliers
  and, with the mouth pinned to `s34`, four such slots remain. `s24` and `s30` are over that line by
  under 1 %. What to do about it is the owner's choice and is not decided here.
- **`s22` is high, repeatably.** Alone: 10.98 / 9.69 from −2.125 rad at 14:35, 11.36 / 10.05 from
  −2.039 rad at 15:07 ([`s22/retestA/`](bench/2026-12-05-classify/s22/retestA/), after a full power cycle), 10.29 / 8.96
  from +2.031 rad after the rewiring below; the table pools the three. About 6.5 times the median,
  on both sides of zero, and at P 2 it covers about a fifth of a 0.05 rad step.
- **`s34` with its 2026-12-04 recordings** (as ID 13 re-tested and rewired, and as ID 34; 140 steps)
  reads 3.08 / 2.30 and moves up to rank 10; the suggested assignment is the same
  ([`rank-with-s34-history.txt`](bench/2026-12-05-classify/rank-with-s34-history.txt)). Its first sitting as ID 13 (5.15)
  is not in that pool.
- **One recording is one sitting.** Friction of a single servo has read 2.6–5.2 mN·m over earlier
  sittings, and `s14`, 2.68 here, read 1.28 on 2026-12-04: neighbours in this table are not reliably
  ordered.
- The renumbering the assignment implies is listed at the end of `rank.txt`; **nothing was
  renumbered**.

**Power.** After the fifteen runs, and again after the repeat, the owner did the full power cycle of
[the commissioning notes](../docs/ideas/hd1910-commissioning.md) §6 (battery and the board's USB);
the reads after each are the ones above.

**`s22` and `s32` moved to the board end.** They had been at the tail of the bus; the owner rewired
them to be first. The bus leaves the board end in two branches, from there outwards, as reported
after the move: `s22 s32 s31 s11 s14 s12 s34 s30 s13` and `s33 s20 s10 s23 s24 s21`. The battery
was off for the rewiring but the board's USB stayed in, so by
[the commissioning notes](../docs/ideas/hd1910-commissioning.md) §6 the servos may have been fed
through the signal line meanwhile; the board's counters, not restarted, held 144085 timeouts and
one bad frame afterwards, none of them growing over the next 20 s or through the two runs. `check`
passed 39 ([`check-after-rewire.txt`](bench/2026-12-05-classify/check-after-rewire.txt)). One `step` each, the owner
typing `torque on`, only gear noise, no abort, torque off confirmed
([`s22/rewired/`](bench/2026-12-05-classify/s22/rewired/), [`s32/rewired/`](bench/2026-12-05-classify/s32/rewired/)).

| | bus | start, rad | static friction F / L, mN·m | `s` F / L | fit RMSE (Feetech), mrad |
|---|---|---|---|---|---|
| s22 | tail | −2.125, −2.039 | 10.98 / 9.69, 11.36 / 10.05 | .83 / .66, .87 / .69 | 2.85, 3.74 |
| s22 | board end | +2.031 | 10.29 / 8.96 | .87 / .70 | 2.10 |
| s32 | tail | −1.753 | 5.73 / 4.69 | .77 / .63 | 4.10 |
| s32 | board end | −1.775 | 4.28 / 3.43 | .74 / .61 | 1.67 |

- **Being at the tail is not what made them high.** `s22` read 6–10 % lower, from the other side
  of zero; `s32` about 25 % lower from the same angle, and both are still outliers (4.28 is 2.5
  times the median). A fall of that size is within what one servo has read between sittings, so it
  is not shown to be the wiring's.
- **Both fits are tighter after the move** (the other thirteen servos' RMSE are 1.12–2.46 mrad).
  Why is not shown.
- **The suggested assignment did not change.**
- **`watch` after a `step` shows zeros for every other joint.** `watch` sends no `hello`, so the
  board still holds the step's one-joint session: `watch --joint 7` after `step --joint 2` read
  0.0000 rad, 0 mA, 0 °C. A read-only `hello` with all fifteen
  (`all15-after-watch-zeros` in [`read-only-around.txt`](bench/2026-12-05-classify/read-only-around.txt)) brought them
  back; no timeouts were added, and nothing was wrong with the servo. (Fixed after this sitting:
  `watch` now asks `stats` first and refuses a joint the session does not read,
  [step 4](#bringing-up-one-servo-steps-14-done-on-the-bench).)
- **After**, a full power cycle (battery and USB): counters from zero, 29850 answers to 1990 reads
  in 20 s, answers in by 4034–4086 µs, `check` 39 passed
  ([`check-after-rewire-powercycle.txt`](bench/2026-12-05-classify/check-after-rewire-powercycle.txt)), all fifteen `hw`
  0, 33–35 °C, torque off.

### Breaking in three servos: before and after, 2026-12-07, 8 V battery, no current limit

**The first hardware run of `sweep`** ([Breaking in a servo](#breaking-in-a-servo)), then `step` again.
Servos 34, 32 and 13 (joints 9, 7, 13; labels `s22`, `s32`, `s11`, after the IDs they carried on
2026-12-05, [`bench/2026-12-05-classify/`](bench/2026-12-05-classify/)), loose on the 2S Li battery
with no current limit (7.5–7.9 V), horns free, firmware 0.22 writable, no reflash: `main` had no
firmware change since the 2026-12-05 flash, and the sweep narrows the session to its joints.
The folder is named `2026-12-06-sweep` as the task gave it; the runs are on 2026-12-07.

| step | when | result |
|---|---|---|
| read-only, before | 09:2x | all three answered; 29–30 °C, 7.9 V, hw 0, torque off; `check --present 0x2280` passed ([`check-ro-before.txt`](bench/2026-12-06-sweep/check-ro-before.txt)); over 20 s every read answered, none late, all answers in by 811 µs of 1911 µs. (The first read, minutes earlier, had no reply from any of the fifteen: the servos were not yet powered.) |
| `sweep --joints 9,7,13`, defaults | 09:33–09:48 | 15 min of ±1.5 rad at 0.5 Hz, kp 200, pwm 300; `completed`, torque off confirmed, no stop; the owner typed `torque on`; only gear noise ([`run.json`](bench/2026-12-06-sweep/run.json)) |
| cooling | 09:48–09:59 | 10 min, torque off, board and servos powered |
| `step --kp 50 170 100 200 142`, joints 9, 7, 13 | 10:05–10:12 | the same arguments as 2026-12-05, one each, start angles as before to within 0.02 rad (s22 +2.042, s32 −1.767, s11 +0.839), 35–36 °C; no abort, torque off confirmed; gear noise only ([`s22/`](bench/2026-12-06-sweep/s22/), [`s32/`](bench/2026-12-06-sweep/s32/), [`s11/`](bench/2026-12-06-sweep/s11/)) |
| read-only, after | 10:13 | 34–35 °C, hw 0, torque off, no timeouts through the whole sitting; `check` passed ([`check-ro-after.txt`](bench/2026-12-06-sweep/check-ro-after.txt)); [`read-only-around.txt`](bench/2026-12-06-sweep/read-only-around.txt) |

**The sweep.** Temperatures 31–32 → 48–49 °C, levelling off; mean current 255–290 mA (a little lower over
the last five minutes than the first); supply 7.53–7.9 V, lowest under load. Tracking error
against the target of the `cmd` the board had applied: about 0.26 rad averaged over a second, the
largest single sample 0.53–0.56 rad, so the 0.5 rad bound on its 2 s mean (`--max-error`) was
not reached. At the centre afterwards the largest error was 0.03–0.04 rad.

**Friction before and after** (`step_analysis.py --rank`, [`rank.txt`](bench/2026-12-06-sweep/rank.txt),
[`rank.json`](bench/2026-12-06-sweep/rank.json)):

```bash
step_analysis.py --rank s22-before=<classify s22, retestA, rewired> s22-after=<s22> \
    s32-before=<classify s32, rewired> s32-after=<s32> s11-before=<classify s11> s11-after=<s11> \
    --json coproc-firmware/bench/2026-12-06-sweep/rank.json
```

| servo | recordings before | static friction F / L, mN·m, before | after | `s` F / L, before → after | P 2 moved, before → after |
|---|---|---|---|---|---|
| s22 (34) | 3 (60 steps) | 10.98 / 9.60 | **2.44 / 1.80** | .87 / .69 → .86 / .68 | .21 → .80 |
| s32 (32) | 2 (40 steps) | 5.04 / 4.09 | **2.02 / 1.48** | .76 / .62 → .91 / .72 | .65 → .92 |
| s11 (13) | 1 | 0.62 / 0.46 | 0.66 / 0.46 | .92 / .73 → .97 / .76 | .94 → .94 |

- **The two high-friction servos fell to 22 % and 40 % of their old friction; the loose one did not
  move.** Before, `s22` and `s32` were friction outliers; at 2.44 and 2.02 they sit under twice
  the median of the fifteen (3.39) and level with the middle of the 2026-12-05 ranking (`s14` 2.68,
  `s34` 3.22). Their P 2 steps now move 80 % and 92 % of the way (fit RMSE 1.57 and 2.35 mrad,
  against 2.10–3.74 and 1.67–4.10 before).
- **What is shown, and what is not.** `s22`'s fall to 22 % is outside anything seen between
  sittings of one servo: it had read 10.98, 11.36 and 10.29 in three earlier ones, so repeated steps
  alone did not do it. `s32`'s fall to 40 % is weaker evidence: the servo that was ID 13 on
  2026-12-04 read 5.15 and then 2.61 between sittings with no sweep. No servo was left idle as a
  control, so the 15 minutes of sweeping, the torque-on time and a change of supply or wiring are not
  separated, and whether the friction stays down is untested. `s22` is on a different ID and joint than
  in its earlier recordings; its place on the bus was not recorded.
- **The ranking's own outlier flags and assignment are not meaningful here** (six labels, one
  median); the suggested assignment in `rank.txt` is from those six alone.
- **Nothing was power-cycled** after the steps; the servos still held `step`'s P, D and torque
  limit (read back 5 / 0 / 339) until the next power cycle.

### Breaking in twelve more servos and ranking all fifteen again, 2026-12-07, 7.6 V battery, no current limit

**Every servo has now been swept, then stepped.** The twelve not yet broken in ran `sweep`
(joints 0, 1, 2, 3, 4, 5, 6, 8, 10, 11, 12, 14, defaults, one `torque on` typed by the owner per run),
cooled, and all fifteen were stepped with the same arguments as 2026-12-05
(`step --kp 50 170 100 200 142`), each servo started at its 2026-12-05 start angle. The three that
[were broken in earlier today](#breaking-in-three-servos-before-and-after-2026-12-07-8-v-battery-no-current-limit)
(`s22`, `s32`, `s11`) were not swept again; they were stepped again to see whether the effect
held. No ID was changed.

**Labels are now letters.** A servo's name no longer follows its ID: each carries a letter
on its case, and a letter does not change when its ID does. The letters follow the IDs as they stand
today, which are the 2026-12-05 final assignment:

| letter | 2026-12-05 label | ID now | joint (index) |
|---|---|---|---|
| A | `s14` | 10 | right_hip_yaw (10) |
| B | `s21` | 11 | right_hip_roll (11) |
| C | `s20` | 12 | right_hip_pitch (12) |
| D | `s11` | 13 | right_knee (13) |
| E | `s13` | 14 | right_ankle (14) |
| F | `s34` | 20 | left_hip_yaw (0) |
| G | `s10` | 21 | left_hip_roll (1) |
| H | `s31` | 22 | left_hip_pitch (2) |
| I | `s12` | 23 | left_knee (3) |
| J | `s33` | 24 | left_ankle (4) |
| K | `s24` | 30 | neck_pitch (5) |
| L | `s30` | 31 | head_pitch (6) |
| M | `s32` | 32 | head_yaw (7) |
| N | `s23` | 33 | head_roll (8) |
| O | `s22` | 34 | mouth (9) |

The older records ([`2026-12-05-classify/`](bench/2026-12-05-classify/),
[`2026-12-06-sweep/`](bench/2026-12-06-sweep/)) keep their `s…` names; this table is how to read across.

**The sweep took three runs, not one.** Twelve servos on one pack draw about 3 A, and the supply
sagged to the 6.6 V stop (`--min-volts`) every time. The owner measured 7.60 V at the pack and 7.56 V at the
terminal block with the servos idle, and judged the wiring resistance high.

| run | when | swept | stopped by | records |
|---|---|---|---|---|
| 1 | 10:44–10:55 | 595 s | `no frame for 0.25 s` (supply 6.63 V at its lowest) | [`2026-12-07-sweep12-partial/`](bench/2026-12-07-sweep12-partial/) |
| 2 | 11:12–11:17 | 261 s | supply 6.5917 V, below 6.6 V | [`2026-12-07-sweep12-partial2/`](bench/2026-12-07-sweep12-partial2/) |
| 3, `--min-volts 6.4` | 11:17–11:30 | 768 s | supply 6.3917 V, below 6.4 V | [`2026-12-07-sweep12/`](bench/2026-12-07-sweep12/) |

Each ended with torque off confirmed. Between runs 1 and 2 nothing answered for a while (about 830 000
timeouts on the board) until the owner touched the terminal block, which points at a contact, not the
board: nothing restarted (`reboots` 0), and no `hw` bit was ever set. **So each of the twelve was swept for
1 624 s (27 min), against 900 s for the three earlier**, in three pieces: 17 minutes between runs 1 and 2, none
between 2 and 3 (the servos were at 42–45 °C when run 3 started and 49–53 °C when it ended). Mean current stayed at
250–310 mA, the largest tracking error was 0.62–0.80 rad (the 0.5 rad bound is on a 2 s mean, never reached),
and temperatures never passed 53 °C. The stops are the battery and the wiring, not the servos. The servos
then cooled at least 10 minutes (35–40 °C at the read-only check before the first step).

**Friction before and after.** `step_analysis.py --rank-dir bench/2026-12-07-sweep12-steps`, which holds only
after-break-in recordings, one run per letter
([`rank.txt`](bench/2026-12-07-sweep12-steps/rank.txt), [`rank.json`](bench/2026-12-07-sweep12-steps/rank.json));
letters A, B and L were stepped a second time afterwards, and the table and the assignment use both runs of each
([`rank-pooled.txt`](bench/2026-12-07-sweep12-retest/rank-pooled.txt)); see below. "Before" is the 2026-12-05 recording (the first one for each).
Static friction F / L is the Feetech and Luwu set, mN·m, from the fit.

| letter (was) | before F / L | after F / L | change in F | start angle, before → after, rad |
|---|---|---|---|---|
| A (`s14`) | 2.68 / 2.15 | **0.48 / 0.36** (two runs: 0.57, 0.40) | −82 % | +0.968 → −0.422, +0.968 |
| B (`s21`) | 1.23 / 0.88 | 2.58 / 1.90 (two runs: 3.15, 2.06) | **+110 %** | −1.155 → −1.112, −1.164 |
| C (`s20`) | 0.80 / 0.59 | 1.51 / 1.11 | **+89 %** | −1.382 → −1.390 |
| D (`s11`) | 0.62 / 0.46 | 0.60 / 0.45 | −3 % | +0.836 → +0.844 |
| E (`s13`) | 1.10 / 0.81 | 0.99 / 0.68 | −10 % | −1.350 → −1.322 |
| F (`s34`) | 3.22 / 2.41 | 0.78 / 0.55 | −76 % | +2.391 → +2.407 |
| G (`s10`) | 1.70 / 1.28 | 1.40 / 1.02 | −18 % | −1.503 → −1.493 |
| H (`s31`) | 0.82 / 0.61 | 1.19 / 0.88 | **+45 %** | −1.740 → −1.736 |
| I (`s12`) | 0.65 / 0.48 | 0.42 / 0.32 | −35 % | +1.310 → +1.316 |
| J (`s33`) | 1.03 / 0.73 | 0.61 / 0.43 | −41 % | −1.434 → −1.439 |
| K (`s24`) | 3.40 / 2.54 | 2.23 / 1.64 | −34 % | −2.441 → −2.433 |
| L (`s30`) | 3.41 / 2.56 | 1.01 / 0.75 (two runs: 0.86, 1.16) | −70 % | +1.644 → +1.048, +1.642 |
| M (`s32`) | 5.04 / 4.09 | 2.11 / 1.75 | −58 % | −1.753 → −1.769 |
| N (`s23`) | 3.69 / 2.96 | 1.09 / 0.80 | −70 % | −2.473 → −2.468 |
| O (`s22`) | 10.98 / 9.60 | 3.68 / 2.82 | −66 % | +2.03 → +2.040 |

Median of the fifteen 1.70 → 1.09, mean 2.69 → 1.38, heaviest over lightest 17.7× → 8.8×.
The tool's outliers (over twice the median of all labels) are now K, B and O.

- **The servos that were heavy all fell; the light ones went both ways.** Every servo that
  started at 2.68 or more fell, by a third to four fifths (A, F, K, L, M, N, O). Of the eight that started
  under 1.8, five fell (D, E, G, I, J: −3 to −41 %) and three rose by 45–110 % (B, C, H). Part of that may be the
  ordinary spread between sittings of one servo (35 % between the two runs of B, 35 % between those of L, 30 %
  between those of A, 10 % across the three of D) and a low first reading drifting back up. It does not explain B and C by themselves, and it was not tested: no
  servo was left idle as a control.
- **A, B and L were stepped a second time** (13:09 onward, supply 6.9 V,
  [`bench/2026-12-07-sweep12-retest/`](bench/2026-12-07-sweep12-retest/)), B because its first reading was
  the one that went up, A and L because they had started at the wrong angle:

  | letter | first run F / L | second run F / L | second start angle |
  |---|---|---|---|
  | A | 0.57 / 0.42 (−0.422 rad) | 0.40 / 0.28 | +0.968, as on 2026-12-05 |
  | B | 3.15 / 2.35 (−1.112 rad) | 2.06 / 1.51 | −1.164 |
  | L | 0.86 / 0.61 (+1.048 rad) | 1.16 / 0.86 | +1.642, as on 2026-12-05 |

  B is still heavier than before the break-in (1.23), by 1.7× rather than 2.6×. **A fell on both angles, so its
  fall does not come from the start angle.** L rose by a third at the 2026-12-05 angle, in the direction of its old
  3.41 but still at under a third of it; one pair of runs cannot say whether that is the angle or the spread. The
  tables and the assignment use both runs of each (40 steps per letter,
  [`rank-pooled.txt`](bench/2026-12-07-sweep12-retest/rank-pooled.txt), [`rank-pooled.json`](bench/2026-12-07-sweep12-retest/rank-pooled.json)).
- **Start angles.** In the first runs, all but A and L are within 0.05 rad of the 2026-12-05 angle (`step` shows
  no live angle, so each was set with `watch` while torque was off, and the angles above are the ones the `step`
  banner printed).

- **Supply voltage does not explain the changes, as far as these data go.** Each run's `volts` is the supply
  read at its start; the afternoon's steps ran at 7.2 → 7.0 V (6.9 V for the second runs), against 8.0 V
  on 2026-12-05 and 7.8 V that morning. Within the afternoon the voltage barely moved, yet A, F and L fell by three
  quarters or more while B, C and H rose by 45–160 %; the correlation of voltage with after ÷ before over the fifteen is
  0.21. The three second runs were all at 6.9 V, 0.1–0.2 V under their first runs, and went two down (A, B) and one up
  (L). **D is the closest thing to a check:** it did not change between the break-ins (0.62, 0.66, 0.60), and
  those three recordings are at 8.0, 7.8 and 7.1 V, 0.9 V apart. The fit uses the supply read at the start of the
  run, and the current at a step is small, so the sag under load is small; but the fit's handling of voltage was
  not tested on a servo at two supplies in the same sitting, so a common offset between 2026-12-05 and today is
  not excluded, only a difference between servos in the same sitting.

**Whether the first break-in held** (the three from earlier today; F / L, mN·m):

| letter (was) | before | after the first break-in, 2026-12-07 morning | stepped again, this afternoon |
|---|---|---|---|
| O (`s22`) | 10.98 / 9.60 | 2.44 / 1.80 | 3.68 / 2.82 |
| M (`s32`) | 5.04 / 4.09 | 2.02 / 1.48 | 2.11 / 1.75 |
| D (`s11`) | 0.62 / 0.46 | 0.66 / 0.46 | 0.60 / 0.45 |

- **D and M held; O came back up by half.** M moved 4 % and D 9 % between the two post-break-in sittings,
  inside the spread above. O went from 2.44 to 3.68 (+51 %): still a third of its old 10.98, but not as low as the
  first time. It is the mouth servo, and was on a different ID and joint than in its earlier recordings.
  O was not swept again, and one recording of each cannot tell a rise from the spread between sittings.
- These three are not a control for the sweep: they were swept that morning. They show that a break-in was
  not undone within an afternoon, and say nothing about days.

**The new assignment** (hardest joint to the lightest servo, from the pooled ranking
[`rank-pooled.txt`](bench/2026-12-07-sweep12-retest/rank-pooled.txt); the tool's rule is that outliers
take the head slots, the worst to the mouth). No ID was changed. "Now → new":

| joint | letter | ID now → new | F, mN·m |
|---|---|---|---|
| right_knee | I | 23 → 13 | 0.42 |
| left_knee | A | 10 → 23 | 0.48 |
| right_hip_pitch | J | 24 → 12 | 0.61 |
| left_hip_pitch | D | 13 → 22 | 0.60 |
| right_ankle | F | 20 → 14 | 0.78 |
| left_ankle | E | 14 → 24 | 0.99 |
| right_hip_roll | L | 31 → 11 | 1.01 |
| left_hip_roll | N | 33 → 21 | 1.09 |
| right_hip_yaw | H | 22 → 10 | 1.19 |
| left_hip_yaw | G | 21 → 20 | 1.40 |
| neck_pitch | C | 12 → 30 | 1.51 |
| head_pitch | M | 32 → 31 | 2.11 |
| head_roll | K | 30 → 33 | 2.23 |
| head_yaw | B | 11 → 32 | 2.58 |
| mouth | O | 34 → 34 | 3.68 |

(`servo-debug`, one servo on the bus at a time, as on 2026-12-05.) **That is fourteen renumberings.** Two things
before anyone does them:

- **What the data support, and what it does not.** Within the first eleven (0.42 to 1.51), the order is
  not resolved: two runs of one servo differed by 30–35 %, so the gaps between ranks 1–5 (0.42, 0.48, 0.60, 0.61,
  0.78) are inside that, and the second runs of A and L alone moved five servos to other joints (on the first
  runs alone: J, D, A, L, E were on other slots). What does hold is the split: K, B and O are 2.2–3.7, over twice
  the median, and M is at 2.11, a hair under the line.
- **A smaller change (my reading, not the tool's).** Of the heavy servos, K is already on the neck (ID 30),
  M on head_yaw (ID 32) and O on the mouth (ID 34); only B (2.58) sits on a leg joint, right_hip_roll
  (ID 11). Swapping B with N (ID 33, head_roll, 1.09, not an outlier) puts the heavy servo on a head joint and a
  lighter one on the hip: two renumberings instead of fourteen, and nothing else moves.

**Limits, plainly.** No idle control, so the sweep, torque-on time and the afternoon's supply (7.2 → 6.9 V
during the steps, against 7.5–7.9 on 2026-12-05) are not separated. Supply and contacts: the twelve were swept in three
pieces, each stopped by the supply, so the break-in is not the 15 minutes of the earlier run and the three runs
differ in length and in supply. Starting angles: A and L started the first runs at other angles than on
2026-12-05 and were repeated at the right ones (above). Single recordings for all but A, B and L, and the three
stepped again from the morning; the repeat spread is 4–35 %. Nothing was power-cycled after the steps;
the servos hold `step`'s P 5, D 0, torque limit 339 (read back,
[`read-only-after.txt`](bench/2026-12-07-sweep12-steps/read-only-after.txt): 15 answer, 34–35 °C, `hw` 0, torque
off, no new timeouts).

**Adopted and renumbered, 2026-12-08.** The owner chose the full assignment above (fourteen renumberings,
not the two-servo swap) and renumbered with `servo-debug`, one servo at a time; the letters stay on the
cases, the ID stickers changed. It supersedes the assignment in
[`bench/2026-12-05-classify/README.md`](bench/2026-12-05-classify/README.md). microduck-maker's
`audit.py --ids 1-34` on the URT-2, battery at 8.0–8.3 V:

- The first audit, after renumbering without a true power cycle, had status bit 3 (current) set on ID 23
  (A) and ID 30 (C), reading about 10.9 A and 13.2 A at rest with torque off: the back-feed signature of
  [`docs/ideas/hd1910-commissioning.md`](../docs/ideas/hd1910-commissioning.md) §6. A true power cycle
  (pack and the adapter's USB both out, 10 s, pack first) cleared both.
- After it, **all fifteen pass** at their new IDs: model 7946, firmware 3.46, mode 4, unload 13, voltage
  window 100/40, P32 D40 I0, status 0, 31–34 °C, 13–32 mA at rest; the consistency comparison finds all 25
  compared configuration items equal across the fifteen.
- **The renumbering moved the right servos:** the two servos with a recognisable offset turned up where the
  table puts them — 1970 on ID 13 (I, right_knee) and −1 on ID 14 (F, right_ankle). Both offsets are
  rewritten when the assembled robot is zeroed.

### What happened on the bench (2026-12-02)

One HD-1910, ID 12 — joint 12, `right_hip_pitch` in `JOINT_IDS`, so `COPROC_FEETECH_PRESENT=0x1000`
— read through a Nano 33 BLE Sense Rev2 and a URT-2, on `/dev/ttyACM1`, firmware
`microduck-coproc/0.10 usbfix feetech-ro` (135272 B flash, 73048 B RAM). Steps 1–4 only; torque was
never enabled and nothing was written to the servo.

**The wiring as built.**

| from | to | what it is |
|---|---|---|
| Nano `TX1` (D1, Serial1 TX, P1.03) | URT-2 UART header `RX` | board → bus |
| Nano `RX0` (D0, Serial1 RX, P1.10) | URT-2 UART header `TX` | bus → board |
| Nano `GND` | URT-2 UART header `GND` | common ground |
| Nano `VIN` | URT-2 UART header `+5V` | powers the URT-2 itself: without it the URT-2 is dead |
| external 5 V supply | URT-2 `TTL` terminal block | the servo's power |
| URT-2 logic-level switch | 3.3 V | the Nano's side |

The servo hangs on the URT-2's `TTL` side. The first try fed the servo from the Nano's `VIN` too,
through the URT-2's `+5V`: every cycle timed out (60226 of 60226) and nothing moved on the counters
except a few bursts of `bad_checksum`, `bad_frames` and `echo_seen` while it was being plugged in.
With the servo on its own 5 V supply it answered. (The supply and the test on servo-debug were
changed together, so the cause is the owner's reading, not isolated.)

**`stats`, 20 s apart, with the servo answering.** The first snapshot is `cycles` 46744; this is
what changed by the second:

```text
cycles +2021 | replies +868 (43 %) | timeouts +1153 | bad_frames +562 (28 %) | bad_checksum +0 | echo_seen 0
cycle_max_us 2803 | poll_max_us 228 | link: tick_max_us 2846, loop_max_us 8167
```

`stale` read 0 in one snapshot and 4096 (joint 12's bit) in the next, so more than half of the reads
fail and the joint's reading comes and goes. `echo_seen` stays 0: the line does not echo.

**`watch --joint 12`**, the horn untouched:

```text
seq 13005 | joint 12: -2.9974 rad +0.000 rad/s 32 mA | torque False watchdog limp
seq 13102 | joint 12: -2.9974 rad +0.000 rad/s 26 mA | torque False watchdog limp
seq 13199 | joint 12: -2.9974 rad +0.000 rad/s 26 mA | torque False watchdog limp
```

**The horn turned by hand** (30 s and 15 s recordings, 50 Hz, a person turning it):

- **Sign.** A turn clockwise, seen from the output-shaft end, makes the angle **smaller**: −1.40 rad
  (−80°) one way, +1.15 rad (+66°) back. Smooth, no jumps. The turns were not exact quarter turns,
  so the scale (±1.57 for 90°) is not pinned against a protractor.
- **Rest angle.** −2.84 to −3.0 rad over the session: this servo has not been zeroed with 0x0B,
  which is not a fault.
- **Speed unit.** Over 264 smoothed 0.2 s windows with real motion above 0.3 rad/s, the rate from
  the reported positions divided by the reported velocity had a median of **50.3**; the fastest
  turn was 1.44 rad/s and the reported velocity then −0.026. So the unit is 50 steps/s, not 1;
  `SPEED_STEPS_PER_LSB` was 1.0 and is 50.0 in the change that adds this record, pinned by a host
  test. The servo's phase register 18, which selects the unit, was not read that day: only its
  effect was measured (read on 2026-12-03, [below](#zeroed-on-2026-12-03): the bit is set).
- **Current at rest.** 0 to 32.5 mA, in steps of 6.5 (0 to 5 counts). The unit is still unverified.
- **Not printed.** `watch` shows no volts, temperature or `hw`. An earlier version of this record
  said the `state` frame does not carry them; that was wrong, read off a single frame. They are
  `slow` and `hw`, sent about once a second (coproc.md §3.3.1).

**Where it differs from what the steps expected.** `replies` is 43 % of `cycles`, not equal to it,
and `bad_frames` is 28 %, not 0, while `bad_checksum` stays at 0. The step's own reading of that is
signal quality or level, which needs a scope on the line; none was done. What is behind it is
open: the servo ran at 5 V where the plan said 7.4 V, the signal path is the URT-2's UART header at
3.3 V, and the servo's registers (mode 33, phase 18, P/D 21/22, firmware 0/1) were not read here.

**Still to do:** step 5 (torque) needs the owner's go-ahead at the bench (`coproc_tool.py step`
since 0.18); the reply rate wants a
scope on the line and a run at 7.4 V; `feetech_config.h` takes this servo's direction (clockwise,
seen from the output-shaft end, is the negative one) when a joint is fixed for it; `watch` could
print `slow` and `hw`. (The reply rate turned out to be the board's receive path, fixed in 0.12:
coproc.md §6.5.)

### Zeroed on 2026-12-03

The same servo, on a PC through the URT-2's USB, with Feetech FD ("FT SCServo Debug" 1.9.8.5):
the **Offset** button on the Programming tab, torque off, horn left where it sat. FD answered
"Median calibration successfully". Which instruction the button sends was not checked; the
[commissioning notes](../docs/ideas/hd1910-commissioning.md) §3 say writing 128 to register 40
does nothing on firmware 3.46, so check the registers after, whatever the tool says.

| register | before | after, and after a servo power cycle |
|---|---|---|
| 31 position offset | 0 | **1970** (= 4018 − 2048) |
| 56 present position | 4018 | **2048** |
| 55 lock | 1 | 0 right after the button, 1 after the power cycle |

Also read there: firmware 3.46; register 18 = 52 (bit 2 set, the 50 steps/s speed unit measured
above); mode (33) 4; position P/D/I (21/22/23) 32/40/0; input voltage limits (14/15) 10.0 and
4.0 V; torque enable (40) 0.

Back on the Nano (`microduck-coproc/0.16 usbfix feetech-ro`, built from
`claude/zealous-allen-cyefo6`): joint 12 read **0.0000 rad** in all 443 frames of 4 s, 26 mA,
torque off, `slow.volts` 5.1, 29 °C, `hw` 0, and 1006 of 1006 reads answered over 10 s. FD had
shown 4.5 to 4.6 V on the PC setup; neither was checked with a meter.

This is a bench zero, to keep the reading away from the wrap point. An assembled robot is zeroed
again in its zero pose (commissioning notes §3).

### How old the readings are (0.14; taken on the one-servo bench, coproc.md §4.3)

[`coproc.md`](../docs/design/coproc.md) §4 owns what is measured and how to read it. This is the
recipe on the one-servo bench above, **read-only**: the build sends nothing to the servo, nothing
here enables torque, and neither `robot init` nor anything else that does is run.

1. **Build read-only and upload**, as step 3 (`0x1000` is the bench's servo, ID 12, joint 12; a
   build for another joint names its bit):
   ```sh
   P=/dev/ttyACM0   # as `arduino-cli board list` shows it
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-feetech \
     --define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x1000
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build-feetech
   ```
   `coproc_tool.py stats --port $P` should say `microduck-coproc/0.14 … feetech-ro` (0.15 and
   later pace the frames, 0.16 adds `stats` and `present`; the recipe for those is [Pacing by the IMU's
   data-ready](#pacing-by-the-imus-data-ready-015), and this section stays 0.14's record).
2. **The board's half alone**, `robotd` stopped:
   ```sh
   python3 coproc-firmware/tools/coproc_tool.py ages --port $P --seconds 30
   python3 coproc-firmware/tools/coproc_tool.py ages --port $P --seconds 30 --stream
   ```
   Expect the servo's age at emission between ~0.3 and ~11 ms, spread fairly evenly (the read
   period is 10 ms and frames leave at their own 10 ms phase; `test_feetech_bus` on the simulated
   servo sits at one phase, 9.8 ms), the IMU's between 0 and ~9 ms, frames every ~10 ms with no
   `seq` gaps. `--stream` sends `cmd`s with torque null and no targets — nothing moves — and adds
   the link's round trip, expected around a millisecond.
3. **`robotd` on the board**, idle for N minutes (5 is enough for the percentiles).

   > **Note:** the board reports the servo's own supply as the battery, so a 5 V bench supply
   > reads as an empty pack. `robotd` run like this, without `--allow-poweroff`, never powers the
   > machine off: it sits, cuts torque and goes limp, logs an ERROR, and `robotctl health` shows a
   > `power` line saying it would have. (2026-12-03: before that flag, a terminal `robotd` shut the
   > bench computer down at 5.1 V within a second.) The empty check also waits ~10 s for the
   > battery average to settle. Never add `--allow-poweroff` to a bench run; only the robot's unit
   > passes it. No `battery_empty_shutdown = false` is needed.

   ```sh
   printf '[bus]\ncoproc = "/dev/ttyACM0"\n' > /tmp/robotd.toml
   cargo build -p robotd -p robotctl
   RUST_LOG=info target/debug/robotd --params /tmp/robotd.toml --no-policy \
     --socket /tmp/robotd.sock --vetbook /tmp/vetbook.json
   ```
   Idle, `robotd` still sends its every-tick `cmd` with torque null, which is what the round trip
   needs. Its log should say `protocol=3`.
4. **Read it**, from another terminal, then stop `robotd`:
   ```sh
   target/debug/robotctl --robot-socket /tmp/robotd.sock health
   ```
   The `ages` lines under `coproc` (`coproc.md` §4.2): servo and IMU **at use**, p50 / p95 / p99 /
   max, with their board and wait parts; `|servo − imu|`; the link's round trip; the frame spacing;
   and how many reads repeated a frame. Expected by design: the servo at use ~5–25 ms (board 0–11
   plus a wait of 0–10 plus the link), the IMU a few ms younger. **Compare at use with the 15–30 ms
   delay the policy was trained on** ([`hd1910-policy.md`](../docs/ideas/hd1910-policy.md) §1): a p50
   well below 15 ms means training's delay is older than the robot's, a p99 above 30 ms means the
   robot strays outside it. Record the lines, the date and the firmware string in `coproc.md` §4.3.

What this does not include: the servo's own filtering of its position, the BMI270's filter delay,
and the time from a servo's answer within the read (≤ ~1 ms for one servo; for fifteen, the read's
~4 ms span). The link's share is an estimate, half the round trip.

### Pacing by the IMU's data-ready (0.15)

[`coproc.md`](../docs/design/coproc.md) §4 owns what the pacing does and §6.6 the pin, its
registers, the hardware capture and the fallback. In short: the BMI270's INT1 (P0.11) is stamped by
TIMER3 through GPIOTE and PPI and counted by TIMER2; on every second edge the loop starts the servo
read, then reads the IMU, and emits the frame once the read is done — so the servos and the IMU are
sampled at one instant, ~0.1 ms apart for one servo where 0.14 had 0–8 ms. With no edge in 50 ms
it falls back to 0.14's schedules on its own, and says so.

The bench recipe, on the one-servo bench above, **read-only**: the build sends nothing to the servo,
nothing here enables torque, and neither `robot init` nor anything else that does is run.

1. **Build read-only and upload** (`0x1000` is the bench's servo, ID 12):
   ```sh
   P=/dev/ttyACM0   # as `arduino-cli board list` shows it
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-feetech \
     --define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x1000
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build-feetech
   ```
2. **Is the pin the data-ready?**
   ```sh
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 20
   ```
   Expect `microduck-coproc/0.17 usbfix feetech-ro` (0.15's and later's `stats` asks the board with
   the `stats` request, and prints `bus present 0x1000: joints 12`); `imu drdy paced` (after the IMU's ~0.5 s
   start-up; `waiting` before); over the run `drdy_edges` growing by 200 a second and equal to the
   samples plus `missed`, `drdy_mismatch` 0, `drdy_skew_us_max` within a few hundred µs, and
   `frames_paced` equal to the frames (`imu drdy frames paced N of N`). The bus must still answer
   every read: `bus over the run` with `replies` equal to `cycles` and no `timeouts`.
   `free (no edge)` means no edge in 50 ms — the pin is not INT1, or the chip did not take the
   registers (`last_error`) — and `no capture` that the GPIOTE/PPI/TIMER2 setup failed; either way
   the frames still flow, on 0.14's schedule.
3. **How far apart the servo and the IMU are**, `robotd` stopped:
   ```sh
   python3 coproc-firmware/tools/coproc_tool.py ages --port $P --seconds 30
   python3 coproc-firmware/tools/coproc_tool.py ages --port $P --seconds 30 --stream
   ```
   Expect `|servo - imu|` p99 under ~0.5 ms, most of it below 0.25 ms (the loop's notice plus the
   90 µs request for one servo), the drdy report `paced` with no mismatch, frames every ~10 ms with no
   `seq` gaps; the IMU's age at emission about the I2C read's ~1.3 ms plus a little (to be measured).
4. **The A/B**: the same build with the pacing off, then steps 2–3 again:
   ```sh
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-feetech-nodrdy \
     --define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x1000 --define COPROC_IMU_DRDY_PACING=0
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build-feetech-nodrdy
   ```
   Expect `… feetech-ro nodrdy`, `imu drdy off`, and `|servo - imu|` spread over 0–8 ms as 0.14's
   bench (coproc.md §4.3: 2.3 ms typically, 7.8 at most).
5. **Record** the `stats` and `ages` outputs of both, the date and the firmware strings in
   `coproc.md` §4.3 (done 2026-12-03: `paced`, `|servo − imu|` p99 0.25 ms idle, 0.43 streaming); `robotctl health`'s `ages` as in
   the 0.14 recipe above, if `robotd` is run (mind its battery warning there).

### A `stats` answer costs no frame (0.17)

[`coproc.md`](../docs/design/coproc.md) §6.1 owns the rule (a long answer must cost no frame and no
IMU sample) and what was measured; §4.3 has 0.16's regression against 0.15. In short: 0.16
formatted `robotd`'s every-5-s `stats` answer as the request was read — ~316 k instructions, 5–10
ms of loop wherever it landed — and about every other one cost a frame and an IMU sample; 0.17
writes it straight into the line (~51 k, about one frame's) in the pass right after a frame.

The bench check, on the one-servo bench, **read-only** as above: nothing here enables torque, and
neither `robot init` nor anything else that does is run.

1. **Build read-only and upload**, as in [Pacing by the IMU's
   data-ready](#pacing-by-the-imus-data-ready-015) step 1. `coproc_tool.py stats --port $P` says
   `microduck-coproc/0.17 usbfix feetech-ro`, and its `link` has `answer_us`, `answer_max_us` and
   `tx_frame_max_us`.
2. **`robotd --no-policy` idle for about 2 minutes**, as in [How old the readings
   are](#how-old-the-readings-are-014-taken-on-the-one-servo-bench-coprocmd-43) step 3 (mind the
   battery note there), so it asks `stats` some 24 times. Then `robotctl health`, and stop `robotd`.
3. **Then** `python3 coproc-firmware/tools/coproc_tool.py stats --port $P`.

What to see, against 0.15 and 0.16 on the same bench (coproc.md §4.3):

| | 0.15 | 0.16 | 0.17, want |
|---|---|---|---|
| `ages … (N reads, R repeated)` in `robotctl health` | 1 | 14 | ≈ 0.15's, ~1 |
| IMU stale reads (`imu … stale reads`) | 1 | 14 | ~1 |
| `imu.missed` (`coproc_tool.py stats`) | 1 | 31 | ~1 |
| `frames every …` max | 19.4 ms | 31.1 ms | ~19 ms |
| servo at use max | 22.2 ms | 29.3 ms | ~22 ms |

and from `coproc_tool.py stats`: `answers: the longest took … us` (`answer_max_us`) about 1–2 ms —
a hello's or a `stats`'s; 5 ms or more is 0.16's cost back — and `a frame waited in the USB queue up
to … us` (`tx_frame_max_us`) a few ms at most; one near 10 ms says the USB link drains an answer
slower than a frame period, the one case 0.17 does not cover (coproc.md §6.1). Record the row and
the two numbers in coproc.md §4.3.

## The BMI270 and the fusion (on by default since 0.8)

[`docs/design/coproc.md`](../docs/design/coproc.md) §6.6 owns the decisions — the chip's settings
and why, the start-up, the fusion, what `ready` means, the frames, the mounting rotation, the
stats. This is how to build it and how to try it on a bare board.

**What is done.** `core/bmi270*` is the driver: Bosch's start-up sequence (reset, chip id, the
8 KB configuration upload, INTERNAL_STATUS, the gyro's cross-axis factor, ±8 g and ±2000 °/s at
200 Hz, read back) as a state machine of short I2C steps, then a 24-byte read every 4 ms;
`core/imu_fusion*` is the orientation (Mahony, proportional only; the gyro bias from rest; `ready`
after the first rest). `test/test_bmi270.cpp` runs the driver on a BMI270 simulated register by
register (`test/sim_bmi270.h`): the start-up byte for byte (power save off before the upload, no
write inside its 450 µs gap, the whole file loaded), units and the cross-axis correction,
saturation, every sample read and missed ones counted by the chip's clock, both clocks wrapping, an
absent chip, a wrong chip id, a configuration that will not load, a bus error mid-upload, data
that stops, reads failing (frames skipped, then a restart) — and under the real core: `imu_ready`
false then true, a gyro that is never a frozen block, the `imu` counters in hello.
`test/test_imu_fusion.cpp` holds the fusion to synthetic motion: ready after a second of rest and
not before, tilts in every quadrant, the bias measured and removed (yaw included) and measured
again as it drifts, constant rates on each axis, a fall-speed rotation, noise, motion at start-up,
a gap, an impact and a stride's push, and the accelerometer's pull at its stated speed.
It ran on a bare board in 0.7 ([below](#trying-it-on-a-bare-board-a-plan-for-the-bench)), and 0.8
made it the default.

**The build switch.** On by default since 0.8. It needs no wiring — the BMI270 is on the board —
so the plain build has it; the fake IMU is one switch away:

```sh
coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-fakeimu --define COPROC_IMU_BMI270=0
```

| switch | default | meaning |
|---|---|---|
| `COPROC_IMU_BMI270` | 1 | 1: the onboard BMI270 on the internal I2C; 0: the fake IMU (upright, still, always ready) |
| `COPROC_IMU_I2C_HZ` | 400000 | the internal bus's clock (390 kHz on the TWIM, errata 219); 100000 if `imu.i2c_errors` climbs |
| `COPROC_IMU_TWIM_DMA` | 1 | 1 (0.19): the sketch's own TWIM transfers, the data read off the loop (coproc.md §6.6); 0: mbed's `Wire1`, blocking, marked `wire1` |
| `COPROC_IMU_DRDY_PACING` | 1 | 1 (0.15): the BMI270's data-ready paces the reads and frames (coproc.md §4, §6.6); 0: the 0.14 schedules, marked `nodrdy` |
| `COPROC_IMU_DRDY_PIN` | 11 | the nRF52840 P0 pin the BMI270's INT1 is on (P0.11 on the Nano 33 BLE Sense Rev2, as Arduino's BMI270 library has it) |

It combines with the bus's switches (`--define COPROC_BUS_FEETECH=1` builds the Feetech driver with
the BMI270). The markers after hello's `firmware` version name what differs from the default build:
`usbfix` always, `feetech` or `feetech-ro` with the Feetech driver, `mbedrx` with its old receive
path (`COPROC_FEETECH_RX_DMA=0`), `fakeimu` with the fake IMU, `nodrdy` without the pacing, `wire1`
with the BMI270 on mbed's Wire1 (`COPROC_IMU_TWIM_DMA=0`) — so `microduck-coproc/0.19 usbfix` is the
plain build. (0.7, where the BMI270 was the switch, marked it
`bmi270` instead.) The markers are for a person; a program reads hello's `bus.driver` and
`imu.driver`, which name the fakes `fake` since 0.9. `coproc_tool.py stats` prints the driver's counters as `imu` (coproc.md §3.2.1),
and `robotctl health` shows the board's newest `stats` answer (before 0.16, as they were when `robotd`
opened the port). The board's rotation
into the trunk is `core/imu_config.h`, identity until the board is mounted.

### The BMI270 off the loop (0.19)

[`coproc.md`](../docs/design/coproc.md) §6.6 owns the mechanism and what the counters mean. In short:
the data read goes on the nRF52840's TWIM1 by EasyDMA — the register address, a repeated start, the
24 bytes — started by one loop pass and taken by a later one, where mbed's Wire1 held the loop for
~1.3 ms of every 5. A paced frame still leaves with its own edge's sample. Host-tested
(`test/test_twim.cpp`), cross-compiled, run against `coproc_pty --bmi270 --twim`, and **checked on
the board on 2026-12-03** ([what it showed](#seen-on-the-board-2026-12-03)). The bench recipe, on a **bare board at 5 V over USB** — nothing wired, the servo bus the
fake, nothing moves and nothing enables torque (`check`'s watchdog checks touch the fake servos
only):

1. **Build both and upload the new one.**
   ```sh
   P=/dev/ttyACM0   # as `arduino-cli board list` shows it
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-wire1 --define COPROC_IMU_TWIM_DMA=0
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P
   ```
   Want `microduck-coproc/0.19 usbfix`, and in `imu`: `state` `running`, `i2c` `twim`, `i2c_errors`
   0, `twim_errors` / `twim_timeouts` / `twim_recoveries` 0, `drdy` `paced`, `chip_id` 36. What else
   means:
   - `last_error` `no answer from the BMI270` with `twim_errors` counting: the chip NACKs the
     transfers (every start-up probe is one). The repeated start is the new thing on this bus: report
     it, and try the `wire1` build to tell the chip from the port.
   - `i2c` `twim unavailable`: something had enabled TWIM1 before setup() — report it.
   - `twim_timeouts` or `twim_recoveries` counting: a transfer did not end (SCL or SDA held). Note
     how fast, and whether `--define COPROC_IMU_I2C_HZ=100000` stops it.
2. **What a read costs the loop**, the board still, a minute:
   ```sh
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 60
   ```
   `read_max_us` is in the tens of µs, 35–52 on the board (it was ~1200 with Wire1; it is now the
   loop's share of a read: starting it, then taking 24 bytes), `xfer_max_us` 680–696 (the 27 bytes
   are ~623 µs at 390 kHz by count; the maximum is what the board stamps) and well under 1 ms,
   `step_max_us` under 2000 (1870: the start-up still blocks), and over the run `missed` 0,
   `i2c_errors` and the three `twim_*` 0, the drdy report `paced` with no mismatch. The `cpu` lines
   show the time come back: the `imu` stage's work 4.4 % of wall time against the `wire1` build's
   18.5 %, busy 29.9 % against 43.0 %.
3. **The frame's age**, as the 0.15 recipe's step 3:
   ```sh
   python3 coproc-firmware/tools/coproc_tool.py ages --port $P --seconds 30
   ```
   About 98.5 frames a second (paced by the chip's own clock), no `seq` gaps, `imu age at emission`
   p50 2.2 ms on the board — not above the `wire1` build's 2.3 ms, and never ~5 ms more (that would
   be the sample before: the frame not waiting for the read). The 0.6–0.7 ms first expected here was
   not what either build showed. With the fake servos `|servo - imu|` is not the one-servo bench's
   figure.
4. **The A/B.** Upload `/tmp/coproc-build-wire1` and repeat steps 1–3: `… usbfix wire1`, `imu.i2c`
   `wire`, no `twim_*`, `read_max_us` ~1200 and `xfer_max_us` the same (the blocking call is the
   whole read), and the `cpu` busy figure the one to set step 2's against.
5. **Record** both runs' `stats --seconds 60` and `ages` outputs with the date and firmware strings
   in coproc.md §6.6 ("Checked on a bare board"). Then, on the one-servo bench read-only, the 0.15
   recipe's steps 2–3 again: `|servo - imu|` should be unchanged (the servo read still starts first).

#### Seen on the board (2026-12-03)

Nano 33 BLE Sense Rev2 over USB, lying still on an edge, firmware built from `f0725784`. The HD-1910
of the one-servo bench stayed wired during the first two columns, whose builds use the fake servos
and send it nothing; nothing enabled torque anywhere. `stats --seconds 60` and `ages --seconds 30`:

| | `0.19 usbfix` (TWIM) | `0.19 usbfix wire1` | `0.19 usbfix feetech-ro` (TWIM, real servo) |
|---|---|---|---|
| `imu.i2c` | `twim` | `wire` | `twim` |
| `read_max_us` / `xfer_max_us` | 52 / 696 (35 / 680 after boot) | 1193 / 1192 | 52 / 696 |
| `step_max_us` / `ready_ms` | 1870 / 1524 | 2037 / 1535 | 1879 / 1530 |
| `missed`, `i2c_errors`, `twim_errors` / `_timeouts` / `_recoveries` | 0, 0, 0 / 0 / 0 | 0, 0, — | 0, 0, 0 / 0 / 0 |
| drdy | paced, 5928 of 5928 frames, mismatch 0 | the same | the same |
| CPU busy / `imu` stage share (work) | 29.9 % / 8.8 % (4.4 %) | 43.0 % / 21.9 % (18.5 %) | 32.6 % / 9.7 % (5.3 %) |
| frames in 30 s, `seq` gaps, mean spacing | 2954, 0, 10.16 ms | 2956, 0, 10.16 ms | 2954, 0, 10.16 ms |
| `age_us.imu` p50 / p95 / p99 / max, ms | 2.21 / 2.33 / 2.79 / 2.96 | 2.31 / 2.37 / 2.90 / 2.99 | 2.34 / 2.46 / 2.90 / 3.12 |
| \|servo − imu\| p50 / p95 / p99 / max, ms | 0.81 / 0.93 / 0.96 / 0.96 (fake servos) | 0.90 / 0.95 / 0.96 / 0.97 (fake) | 0.18 / 0.23 / 0.24 / 0.30 |

The repeated start works on this chip: it started up and read with no error on the TWIM. The bus
answered 5928 of 5928 reads on the real servo, and `|servo - imu|` is where 0.15 had it (0.18 /
0.23 / 0.25). Two things differ from what was expected: the CPU returned is 13 points of busy, not
about 20; and the IMU's age at emission barely moved (2.31 → 2.21 ms p50), where ~1.3 → ~0.6 ms was
expected. The expectation left out the frame's formatting: from these same numbers, ~0.8 ms is edge
to release (the read's bus time and a pass) and ~1.4 ms release to the stamp, in both builds
(coproc.md §6.6, "Where a frame's age goes", owns the account). The diagnostic build below checks it
on the board.

#### Where a frame's age goes (diagnostic build)

[`coproc.md`](../docs/design/coproc.md) §6.6 owns the stages and the account. The recipe, on a **bare
board at 5 V over USB**, as above — nothing wired, the fake servos, nothing moves and nothing enables
torque:

1. **Build the diagnostic firmware and upload it.**
   ```sh
   P=/dev/ttyACM0   # as `arduino-cli board list` shows it
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-diag --define COPROC_DIAG_FRAME_STAGES=1
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build-diag
   ```
   `coproc_tool.py stats --port $P` should say `microduck-coproc/0.19 usbfix diag` (built from
   `cb0e38f`; the expectations below are 0.19's. Built from 0.20 on it says `0.20 usbfix diag`, and
   the formatting stages are 0.20's: [The frame written directly](#the-frame-written-directly-020)).
2. **The stages**, the board still:
   ```sh
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 30
   ```
   After the usual lines, `diag N paced frames …` (N ≈ 2950: the window is exactly the run) and one
   line a stage, µs after the frame's data-ready edge, min / p50 / p95 / max and the p50 step from the
   stage before. What each means, and what to expect if coproc.md's account holds (the hypotheses it
   ranks, most of the age first):
   - `release` → `taken` → `built` → `stamped`: **the formatting** (H1). `taken` ≈ `release` (+ a few
     µs, the drivers' reads), `built` ≈ +0.5 ms (the document), `stamped` ≈ +0.9 ms (serializing):
     ~1.4 ms together, `stamped` p50 ≈ 2.2 ms. If so, the age is the formatting by definition and the
     fix is a cheaper formatter. If `stamped − taken` is well under 1.4 ms, H1 is wrong and the rest
     sits elsewhere: look for the stage with the big step.
   - `notice` → `imu_bus` → `imu_in` → `release`: **the read** (H2). `notice` tens of µs, `imu_bus`
     ~0.68–0.70 ms (`xfer_max_us`), `imu_in` +≤ 0.1 ms (the pass that sees it, and the fusion: H5),
     `release` = `imu_in`: ~0.8 ms, the `|servo - imu|` the `ages` run shows.
   - `servo_in` ≈ `notice`: the fake servos hold nothing up (H4, a wait besides the reads, is out).
   - `queued` ≈ `stamped` (+ tens of µs, the copy into the queue) and `usb_wait` (queued to the last
     byte handed to USB) are **after** the stamp: not in `age_us` (H3, the USB write, is out by the
     code; these say how much it would have been).
   - Every `stamped` near 10 ms instead would be frames released by the period backstop, not by the
     reads.
3. **The ages**, to set beside it:
   ```sh
   python3 coproc-firmware/tools/coproc_tool.py ages --port $P --seconds 30
   ```
   `imu age at emission` p50 should equal `stamped` p50 within a bucket (20 µs) plus what the
   diagnostic build's three extra clock reads before the stamp add (a few µs), and `|servo - imu|` p50 the `release` p50.
4. **Record** both outputs with the date and the firmware string in coproc.md §6.6, and say which
   hypothesis they confirm. Upload the plain build afterwards (step 1 of the 0.19 recipe): the
   diagnostic build is not a release.

### The frame written directly (0.20)

[`coproc.md`](../docs/design/coproc.md) §6.6 ("The frame written straight into the line") owns the
change and the counts. In short: a `state` frame is no longer an ArduinoJson document built and
serialized before `age_us` is stamped; it is written into the line as it goes, with the same bytes
on the wire, ~5 k instructions for a bare board's frame where 0.19 took ~45 k (~1.4 ms on the
board). Host-tested (`test/test_state_text.cpp`), cross-compiled, run against `coproc_pty`, and
**checked on the board on 2026-12-04** ([what it showed](#seen-on-the-board-020-2026-12-04)). Nothing here enables torque: the bare board has the fake servos, and the Feetech
build is read-only.

1. **Bare board at 5 V over USB**, nothing wired (as the 0.19 recipe above):
   ```sh
   P=/dev/ttyACM0   # as `arduino-cli board list` shows it
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build
   python3 coproc-firmware/tools/coproc_tool.py check --port $P
   python3 coproc-firmware/tools/coproc_tool.py ages --port $P --seconds 30
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 30
   ```
   `microduck-coproc/0.20 usbfix`, `check` passing, and from `ages`: ~2950 frames, no `seq`
   gaps, `imu age at emission` p50 **0.97 ms** (0.19: 2.21 ms; the ~1.25 ms saved is the
   formatting), `|servo - imu|` p50 still 0.8 ms (the fake servos: edge to release, unchanged).
   From `stats`: `out_overflow` 0, `imu.missed` 0 over the run, the drdy report `paced`; the `cpu`
   busy figure is 18.2 % against 0.19's 29.9 % (the `tick` stage's work 3.8 % against 16.4 %).
   Read `imu`'s since-boot maxima after a fresh boot: `check`'s own traffic raises them (up to `missed` 1,
   `drdy_mismatch` 2 and `read_max_us` in the ms: [below](#reading-the-imus-counters-after-check)).
2. **The diagnostic build**, the same board:
   ```sh
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-diag --define COPROC_DIAG_FRAME_STAGES=1
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build-diag
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 30
   python3 coproc-firmware/tools/coproc_tool.py ages --port $P --seconds 30
   ```
   `… 0.20 usbfix diag`. `taken` → `built` 120 µs (the frame's members written), `built` →
   `stamped` 20 µs (one bucket), so `stamped` p50 990 µs ≈ `release` p50 810 + 180, and `ages`' `imu
   age at emission` p50 0.99 ms, the same. (A `taken` → `stamped` near 1.4 ms would say the board
   does not run what qemu counted.)
3. **The read-only Feetech build**, if the HD-1910 (ID 12, joint mask 0x1000) is on the bus as on
   the one-servo bench:
   ```sh
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build-ft --define COPROC_BUS_FEETECH=1 --define COPROC_FEETECH_PRESENT=0x1000
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build-ft
   python3 coproc-firmware/tools/coproc_tool.py ages --port $P --seconds 30
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P --seconds 30
   ```
   `… 0.20 usbfix feetech-ro`: no `seq` gaps, `imu age at emission` p50 1.10 ms (0.19: 2.34 ms),
   `|servo - imu|` p50 0.17 ms as before, every servo read answered (2974 of 2974).
4. **Record** the three runs with the date and firmware strings in coproc.md §6.6, beside 0.19's
   table above, and upload the plain build last (on the 2026-12-04 run the read-only Feetech build
   was left on the one-servo bench instead).

#### Seen on the board, 0.20 (2026-12-04)

Nano 33 BLE Sense Rev2 over USB, lying still on an edge, built from `3e95e80`; the one-servo bench's
HD-1910 stayed wired (the plain and diagnostic builds use the fake servos). Nothing enabled torque
on a servo (`check`'s watchdog steps ran on the plain build's fakes only). `ages --seconds 30`,
`stats --seconds 30`:

| | `0.20 usbfix` | `0.20 usbfix diag` | `0.20 usbfix feetech-ro` |
|---|---|---|---|
| frames, `seq` gaps | 2954, 0 | 2957, 0 | 2954, 0 |
| `age_us.imu` p50 / p95 / p99 / max, ms | 0.97 / 1.09 / 1.12 / 1.19 | 0.99 / 1.04 / 1.05 / 1.17 | 1.10 / 1.20 / 1.25 / 1.34 |
| the same on 0.19 | 2.21 / 2.33 / 2.79 / 2.96 | — | 2.34 / 2.46 / 2.90 / 3.12 |
| `age_us.servo` p50 / max, ms | 0.15 / 0.27 (fake) | 0.15 / 0.28 (fake) | 0.92 / 1.10 (0.19: 2.16 / 2.91) |
| \|servo − imu\| p50 / p99 / max, ms | 0.81 / 0.95 / 0.96 (fake) | 0.83 / 0.88 / 1.01 (fake) | 0.17 / 0.24 / 0.69 |
| CPU busy (0.19) | 18.2 % (29.9 %) | 19.0 % | 21.2 % (32.6 %) |
| `imu.missed` over the run, drdy | 0, paced, no mismatch | 0, paced, no mismatch | 0, paced, no mismatch |

`check` on the plain build: `PASSED: 0 check(s) failed` (36 PASS).

The diagnostic build's stages over 2974 paced frames, µs after the edge (p50 / p95 / max):
`notice` 50 / 90 / 128, `imu_bus` 710 / 770 / 799, `imu_in` 790 / 850 / 1017, `servo_in` 90 / 150 /
181, `release` 810 / 850 / 1033, `taken` 850 / 890 / 1066, `built` 970 / 1030 / 1226, `stamped`
990 / 1030 / 1235, `queued` 1030 / 1090 / 1280, `usb_wait` (not after the edge) 1270 / 1390 / 2901.

The read-only Feetech build's read-back of the HD-1910 (ID 12), absolute counts: `ctl_reads` =
`ctl_replies`, `ctl_known` 0x1000, `torque_read` 0, `ctl_mismatch` 0, `kp_read` 32, `kd_read` 40,
`limit_read` 1000, and `slow.torque_read` 0 — registers 50, 51 and 48 as FD showed them.

Noted, not fixed:
- `stats --seconds` prints the `bus` read-back members as differences over the run, so `ctl_known`,
  `kp_read`, `kd_read` and `limit_read` read 0 there: `coproc_tool.py`'s `BUS_NOT_COUNTS` does not
  list them. A plain `stats` shows the real values.
- On the plain build, after `check`, `imu`'s since-boot figures were `read_max_us` 1691,
  `xfer_max_us` 1342, `missed` 1, `drdy_mismatch` 2 (`loop_max_us` 8071); after a fresh boot with no
  `check`, 30 s of `stats` read 52, 696, 0, 0 (2121), busy 17.8 %. `check`'s traffic costs the IMU a
  sample or two; which of its steps was not looked into.

### The TWIM's deadline counts from its start (0.21)

[`coproc.md`](../docs/design/coproc.md) §6.6 owns the mechanism. Until 0.20 `TwimPort::begin` stamped
the transfer's start *before* the start task, so an interrupt landing between the two (a USB receive
of ~70 µs, or a burst of them) was spent from the deadline of a read that had not begun; a healthy
read could then be judged timed out (`twim_timeouts`, a failed read, the STOP path). From 0.21 the
stamp is taken after the start task, and the STOP's after the STOP task. Host-tested
(`twim_interrupt_before_the_start_task_does_not_time_a_healthy_read_out`). On the board, the check is
that `twim_timeouts` stays 0 through `check`.

### Reading the IMU's counters after `check`

`imu`'s `read_max_us`, `missed` and `drdy_mismatch` count from boot, like `link`'s maxima ([Receive
headroom](#receive-headroom-04-and-05)), and `check` moves them on the board: its over-long line is
4 KB in one write, whose USB receive interrupts hold the loop for milliseconds. On 0.20 that was
`read_max_us` 1691, `missed` 1, `drdy_mismatch` 2 after one `check`, from ~52 / 0 / 0 at boot.
That is the interrupts, not the IMU or the TWIM; [`coproc.md`](../docs/design/coproc.md) §6.6
("What `read_max_us` counts") owns the account. To see it, on a **bare board at 5 V over USB**
(fake servos: `check`'s watchdog steps enable torque on nothing real), after a fresh boot (reset
or replug):

```sh
P=/dev/ttyACM0
python3 coproc-firmware/tools/coproc_tool.py stats --port $P                   # 1. boot
python3 coproc-firmware/tools/coproc_tool.py check --port $P --skip-overlong   # 2.
python3 coproc-firmware/tools/coproc_tool.py stats --port $P                   # 3.
python3 coproc-firmware/tools/coproc_tool.py check --port $P                   # 4. with the 4 KB line
python3 coproc-firmware/tools/coproc_tool.py stats --port $P                   # 5.
```

- **Should not move**, 1 → 3 → 5: `imu.restarts`, `i2c_errors`, `twim_errors` / `twim_timeouts` /
  `twim_recoveries` (all 0), `state` `running`, `drdy` `paced`, `step_max_us` (the start-up's).
- **1 → 3** (`check` without the burst): `read_max_us` still tens of µs, `missed` 0,
  `drdy_mismatch` 0. If they move here, something other than the burst holds the loop: report all
  three `stats`.
- **3 → 5** (the burst): `read_max_us` may jump to ~1–2 ms, with `missed` +0–1 and `drdy_mismatch`
  +0–2 (whether a read lands in the interrupts is luck), and `link.loop_max_us` or `gap_max_us`
  likely in the ms too. Expected.
- For any figure of the IMU's own cost, reboot first and do not run `check` (or run it with
  `--skip-overlong`), as for `bench`.

### Trying it on a bare board (a plan for the bench)

Written for 0.7, where the BMI270 was a switch, and run on a bare board with it (the results are
below); since 0.8 the plain build is the one to try. **Nothing moves in any step**: the servo bus
stays the fake, and nothing is wired but USB. Each step says what to look for; report the outputs.

1. **Build, upload, and look.**
   ```sh
   P=/dev/ttyACM0   # as `arduino-cli board list` shows it
   coproc-firmware/tools/cross_compile.sh --build-path /tmp/coproc-build
   arduino-cli upload --fqbn arduino:mbed_nano:nano33ble -p $P --input-dir /tmp/coproc-build
   python3 coproc-firmware/tools/coproc_tool.py stats --port $P
   ```
   Want `firmware` `microduck-coproc/0.12 usbfix` (0.11: `…/0.11 usbfix`; 0.10: `…/0.10 usbfix`; 0.9: `…/0.9 usbfix`; 0.8: `…/0.8 usbfix`; 0.7: `… usbfix bmi270`), `bus` with `driver` `fake` (0.9 on), and in `imu`: `state` `running`,
   `init_failures` 0, `chip_id` 36 (0x24), `internal_status` 1, `i2c_errors` 0, `init_ms` about
   500, and — if the board lay still since it started — `ready` true with `ready_ms` about 1500.
   What else means:
   - `state` `failed`, `last_error` `no answer from the BMI270`: the chip is not answering at 0x68 on
     `Wire1` — rebuild with `--define COPROC_IMU_I2C_HZ=100000`; report it if that changes nothing.
   - `last_error` `CHIP_ID is not 0x24` with another `chip_id`: not a Rev2 (a Rev1 has an LSM9DS1).
   - `last_error` `config not loaded (INTERNAL_STATUS)`: note `internal_status`; the upload or the
     file is wrong.
   - `i2c_errors` rising while running: try 100 kHz.
2. **The checker, board lying still.** `python3 coproc-firmware/tools/coproc_tool.py check --port $P`
   should end `PASSED: 0 check(s) failed`, with `PASS a ready IMU's gravity and quat are unit and
   agree`. (Its watchdog checks enable torque on the fake servos only.)
3. **Flat, components up.** `python3 coproc-firmware/tools/coproc_tool.py watch --imu --port $P`
   listens and sends nothing. Want `ready True`, gravity about `[+0.000,+0.000,-1.000]` (each within
   0.02), roll and pitch within a degree of 0, the gyro within ±0.005 rad/s with its last digits
   moving.
4. **The board's axes.** Stand the board on each edge in turn, about 3 s each, `watch --imu`
   running. Gravity reads +1 on one axis and about 0 on the others in each pose: the edge pointing
   **down** when gravity reads `[+1,0,0]` is the board's +x end, likewise +y; components facing
   down read `[0,0,+1]`. Note which edges these are against the silkscreen (the USB end, the end
   with the antenna, the side with D2, …). Four edges and two faces should give ±1 on each axis
   once, and the three form a right-handed set. Check that without turning anything: components
   up and the USB connector pointing away from you, the +x side should be on your right when +y
   is the USB end. (Judging "counter-clockwise" while turning the board misled the first bench.) This is what `IMU_BOARD_TO_TRUNK` will
   be set from.
5. **The gyro's signs**, checked against the accelerometer rather than by eye: record `watch
   --imu` through tilts from one resting pose to another, and compare the gyro integrated over each
   with `angle · unit(g_after × g_before)` — sign and size should agree. For z, stand the board on
   an edge and turn it in its own plane from one edge-down pose to the next. (By eye: a turn
   counter-clockwise seen from above reads +z and yaw grows.) Lower the +x end (found in 4) a quarter turn: the gyro's y is positive, pitch grows
   to about +90, gravity goes to `[+1,0,0]`. Lift the +y end: the gyro's x is positive, roll grows
   positive. A sign the other way is a bug to report, not to correct in the mounting.
6. **Time to ready.** Press reset with the board flat and start `watch --imu` at once: the line
   `-- imu_ready True at …` should come about 1.5 s after the reset; `stats` then shows `ready_ms`.
   Press reset again while holding the board in your hand and keep holding it: `ready` should stay
   false until it has been put down still for a second or two (a full 1 s rest window has to
   fit). If it never becomes ready on the bench at
   all, report `still_windows` (0) and a `watch --imu` sample: the rest thresholds are too tight for
   this board.
7. **A minute at rest.** Leave it flat for 60 s with `watch --imu --seconds 60 --every 5`, then
   `stats`. Want yaw drifting less than a degree, `still_windows` growing about one a second,
   `missed` 0 or close, `duplicates` about a quarter of `samples`, `saturated` 0. Report `bias`,
   `read_max_us` (~1300 seen at 400 kHz), `step_max_us` (~2000) and `link`'s `tick_max_us`.
8. **A shake.** Shake it hard for a second and put it down: `ready` stays true, gravity comes back
   to `[0,0,-1]` within a few seconds (the accelerometer's pull is slow on purpose), `saturated`
   may count.

Report the `stats` of steps 1 and 7, a `watch --imu` line per pose of step 4 with the edge names,
the signs of step 5, and the time of step 6.

**On the bare board** (2026-12-01, PR #13; `0.7 usbfix bmi270`, 131544 B flash, 70720 B RAM):

| | seen |
|---|---|
| start | `running`, `chip_id` 36, `internal_status` 1, `i2c_errors` 0 throughout, `init_ms` 495, `ready_ms` 1535 flat (four boots alike); no 100 kHz fallback needed |
| `check` | PASSED, the IMU check over 201 ready frames |
| flat | gravity `[-0.011,+0.013,-1.000]`, roll and pitch within 1°, gyro within ±0.005 rad/s |
| axes | **+x = the D2–D12 side, +y = the USB end, +z = out of the component side**: right-handed (D2–D12 on the right with USB pointing away) |
| gyro signs | x and y over 10 tilts, z over 5 in-plane turns in both directions: the integrated gyro matches `angle · unit(g_after × g_before)` in sign and size |
| rest, 60 s | yaw drift ~0.01°, `missed` 3, `bias` ~[0.003, 0.002, 0.002] rad/s, `read_max_us` ~1270, `step_max_us` ~2000 |
| shake | `saturated` 21, `ready` stayed true, gravity back flat |
| after a hand-held boot | ready ~2 s after being put down |
| `bench` 30 s, fresh boot | refused 0, `rx_ring_peak` 1915: the IMU costs the USB path nothing; the other way, `missed` 22 of 7511 samples (0.3 %) and `read_max_us` 5638 under that load |

## Still to do

- **The HD-1910 driver on a servo**: the bench plan above, then fifteen. Open until then: whether
  the URT-2 can sit between the board's UART and the bus, echo, the speed and current units, the
  direction table, the receive interrupt's cost at 1 Mbps, whether a missing servo in a sync read
  delays the ones after it, whether mode 4 honours the torque limit, the gain scale (coproc.md
  §6.5), and the real joint limits (the core clamps to ±π until then). The gain scale and the
  parameter set are what step 5's `coproc_tool.py step` run answers; whether register 40 reads 1
  while torque is on, and the control read-back, are host-tested on `sim_feetech` only (0.18).
- **The BMI270 under load**: benched on a bare board (see above), and the default since 0.8. Still
  open: whether the rest thresholds suit a board whose servos hold (a buzzing robot may never look
  still — coproc.md §6.6), and `missed` while the loop also carries the servo bus. 0.8 ran on a
  bare board in PR #14 and showed the same `imu` as 0.7's bmi270 build.
- **Live counters in `robotctl health`** (0.16): host-tested and run against `coproc_pty`, not yet
  on the board; the bench check is in "What a pass looks like" above.
- **A `stats` answer that costs no frame** (0.17): host-tested, cross-compiled, run against
  `coproc_pty` and `robotd`; not yet on the board. The bench check is [below](#a-stats-answer-costs-no-frame-017).
- **The BMI270 off the loop** (0.19): checked on the board on 2026-12-03
  ([what it showed](#seen-on-the-board-2026-12-03)). Not yet seen: a robot's load. Why
  `age_us.imu` did not fall as expected is the frame's formatting (coproc.md §6.6).
- **The frame written directly** (0.20): checked on the board on 2026-12-04
  ([what it showed](#seen-on-the-board-020-2026-12-04)). Not yet: under a robot's load.
- **The board's place in the trunk**: `IMU_BOARD_TO_TRUNK` (`core/imu_config.h`) is identity until
  it is mounted; stand the robot upright and set it so gravity reads `[0,0,-1]`.
- **Time outside the drain.** 0.5 is benched: the 8 KB ring peaks at one burst (~1900 bytes),
  no loss (see [Receive headroom](#receive-headroom-04-and-05)). The drain, `tick` and `pump`
  maxima still reach 3–8 ms in a pass and vary run to run, mostly USB interrupt time; look at it
  again once the real drivers add their own time to the loop, with `robotd`'s traffic rather than
  `bench`'s.
- **A host that stops reading**: the sketch never waits on USB output (`send_nb`, a queue that
  drops whole lines), so a host that holds the port open but stops reading should not block the
  loop and the watchdog. Confirm on the board: stop a reader with Ctrl-Z, check limp still lands,
  and `stats` shows `tx_dropped` rising.
- The age measurement `coproc.md` §4 asks for is built (0.14, `robotctl health`'s `ages`); the
  one-servo bench run (above, "How old the readings are") is in `coproc.md` §4.3 (2026-12-03: p99
  18 ms at use); on a robot it is to be taken again walking, with fifteen servos.
- **Pacing by the data-ready (0.15)**: host-tested and built, not yet run on the board. The bench
  recipe is [Pacing by the IMU's data-ready](#pacing-by-the-imus-data-ready-015); its result goes in
  `coproc.md` §4.3.
