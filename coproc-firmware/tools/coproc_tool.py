#!/usr/bin/env python3
"""A fake co-processor, and a conformance checker for real ones.

`docs/design/coproc.md` owns the protocol; this tool plays one side of it.

    coproc_tool.py fake [--link PATH]     a co-processor on a pty, for running the host against
    coproc_tool.py check --port PATH      the host's side, checking a co-processor against §3/§5
    coproc_tool.py check                  starts `fake` itself and checks that
    coproc_tool.py stress --port PATH     robotd's traffic (and bursts of it); counts refusals
    coproc_tool.py stats --port PATH      the link, bus, imu and cpu counters a co-processor reports (the
                                          `stats` request, firmware 0.16; `hello` before that)
                                          (--seconds N [--stream]: over a run, idle or under traffic;
                                          the CPU's busy share and each loop stage's, firmware 0.13;
                                          the IMU's data-ready pacing and edges vs samples, 0.15;
                                          a COPROC_DIAG_FRAME_STAGES build's `diag`: where a paced
                                          frame's time goes, edge to queued)
    coproc_tool.py watch --port PATH      listen only: one joint's readings, for a servo bench; asks
                                          `stats` whether the session reads it (--open-session sends a
                                          read-only hello when it does not)
    coproc_tool.py watch --imu --port PATH   listen only: the IMU's gyro, gravity, angles, ready
    coproc_tool.py step --port PATH --joint N --i-am-at-the-bench
                                          TORQUE ON: a guarded step response of one joint at a few kp,
                                          recorded and analysed by step_analysis.py (firmware 0.18,
                                          a writable Feetech build; README "Bringing up one servo" 5)
    coproc_tool.py sweep --port PATH --joints 9,7,13 --i-am-at-the-bench
                                          TORQUE ON: break in loose servos, a sinusoid on several
                                          joints for minutes, step's guards throughout, a run record
                                          (README "Breaking in a servo")
    coproc_tool.py ages --port PATH       the board's `age_us` over a run: how old servo and IMU readings
                                          are when a frame leaves, and the frames' regularity (firmware
                                          0.14; --stream sends robotd's cmds, torque null, and adds the
                                          link's round trip), |servo - imu| and the pacing (0.15)

Standard library only. A real serial port is opened with termios; pyserial is used instead when it
is installed and termios cannot set the requested speed.

`check` enables torque (holding the pose the robot is in) to check the watchdog's latch, which it
reads from `state`'s `torque`. With `--move` it also moves joint 0 by a few degrees to see torque
come back: on a real robot, put it on a stand first.

The session (protocol 6, firmware 0.22, coproc.md §3.1.1): every `hello` this tool sends opens one.
It is read-only unless the subcommand is given `--write` (`check`), and `--present MASK` narrows the
joints it reads and writes to a subset of the build's. `step` narrows to its own joint (`sweep` to
its joints) and asks to write by itself; `watch` sends a `hello` only with `--open-session`. The
first line names the session the board answered with.
"""

from __future__ import annotations

import argparse
import errno
import json
import math
import os
import re
import select
import subprocess
import sys
import termios
import threading
import time
import tty

# 2 added `torque` to `state`; 3 added `age_us` (coproc.md §3.3.1, §4); 4 added the `stats` request and
# `bus.present` (§3.1, §3.2.1); 5 added `slow.torque_read`, torque read back from the servos (0.18);
# 6 added the session, hello's `present` and `write` and `bus.writable` (§3.1.1, firmware 0.22).
PROTOCOL = 6
ALL_JOINTS = (1 << 15) - 1
NUM_JOINTS = 15
JOINT_IDS = [20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14]
GOAL_PWM_MAX = 885
DEFAULT_HOLD_MS = 100
DEFAULT_LIMP_MS = 2000
MAX_LINE = 1024
# How early a watchdog step may be reported and still pass: the board's clock and this host's tick apart.
EARLY_MS = 5


def log(*args):
    print(*args, file=sys.stderr, flush=True)


def dumps(obj) -> bytes:
    return (json.dumps(obj, separators=(",", ":")) + "\n").encode()


# --------------------------------------------------------------------------------------------
# fake: a co-processor on a pty


class Fake:
    """The same rules as the firmware core (`core/coproc.cpp`), on a body made of nothing: a joint
    is where it was told while torque is on, and stays put while it is off. With `servo_model`
    (`fake --servo-model feetech|luwu`) every joint is instead a simulated HD-1910 on a free horn —
    step_analysis.py's BAM M6 model, at the P and torque limit the firmware would write — so
    `step` can be dry-run end to end; it still names its driver "fake"."""

    def __init__(self, rate_hz: float, servo_model: str | None = None, servo_scale: float = 1.0,
                 present: int = ALL_JOINTS, read_only: bool = False):
        self.period = 1.0 / rate_hz
        # The build's bounds (`fake --present`, `--read-only`), and the session within them: the
        # build's own until a hello opens one (coproc.md §3.1.1).
        self.build_present = present
        self.build_writable = not read_only
        self.session_present = present
        self.session_writable = not read_only
        self.hold_ms = DEFAULT_HOLD_MS
        self.limp_ms = DEFAULT_LIMP_MS
        self.start = time.monotonic()
        self.last_cmd = self.start  # the watchdog runs from start, host or no host
        self.watchdog = "ok"
        self.torque = None  # None: never told; the servos keep whatever they were doing
        self.latched_off = False
        self.mode = "untouched"  # | "following" | "holding"
        self.targets = [0.0] * NUM_JOINTS
        self.positions = [0.0] * NUM_JOINTS
        self.kp = None
        self.pwm = None
        self.applied = None
        self.applied_at = None
        self.seq = 0
        self.next_slow = self.start
        self.out = []
        self.cmds = 0
        self.errors = 0
        self.joints = None
        self.sim_at = time.monotonic()
        if servo_model:
            import step_analysis as sa
            self.sa = sa
            ps = sa.luwu_set() if servo_model == "luwu" else sa.feetech_set()
            self.joints = [sa.Joint(ps, servo_scale) for _ in range(NUM_JOINTS)]

    def now_ms(self) -> float:
        return (time.monotonic() - self.last_cmd) * 1000.0

    def send(self, obj):
        self.out.append(dumps(obj))

    def error(self, rid, code, message):
        self.errors += 1
        self.send({"id": rid, "error": {"code": code, "message": message}})

    def line(self, raw: bytes):
        text = raw.strip()
        if not text:
            return
        try:
            req = json.loads(text)
        except (ValueError, UnicodeDecodeError):
            return self.error(None, -32700, "parse error")
        if not isinstance(req, dict):
            return self.error(None, -32600, "not an object")
        rid = req.get("id")
        valid_id = isinstance(rid, int) and not isinstance(rid, bool) and rid > 0
        method = req.get("method")
        if not isinstance(method, str):
            return self.error(rid if valid_id else None, -32600, "no method")
        if not valid_id:
            return self.error(None, -32600, "id must be a positive integer")
        params = req.get("params", {})
        if params is None:
            params = {}
        if not isinstance(params, dict):
            return self.error(rid, -32602, "params must be an object")
        handler = {"hello": self.hello, "cmd": self.cmd, "reboot": self.reboot,
                   "stats": self.stats}.get(method)
        if handler is None:
            return self.error(rid, -32601, "method not found")
        handler(rid, params)

    def hello(self, rid, p):
        log(f"fake: hello from a host: {json.dumps(p)}")
        joints = p.get("joints")
        if joints is not None and joints != NUM_JOINTS:
            return self.error(rid, -32602, f"this firmware drives {NUM_JOINTS} joints")
        hold, limp = p.get("watchdog_hold_ms", self.hold_ms), p.get("watchdog_limp_ms", self.limp_ms)
        for v in (hold, limp):
            if not isinstance(v, int) or isinstance(v, bool) or v <= 0:
                return self.error(rid, -32602, "watchdog durations must be positive integers")
        if limp <= hold:
            return self.error(rid, -32602, "watchdog_limp_ms must exceed watchdog_hold_ms")
        # The session (protocol 6): `present` only narrows, `write` only on a writable build;
        # absent `write` is read-only. All or nothing, as the rest of hello.
        present = p.get("present", self.build_present)
        if not isinstance(present, int) or isinstance(present, bool) or present < 0:
            return self.error(rid, -32602, "present must be a bit mask of joints (an integer)")
        if present & ~self.build_present:
            return self.error(rid, -32602, f"present {present:#06x} names joints this build does not "
                                           f"drive ({self.build_present:#06x})")
        write = p.get("write", False)
        if write is None:
            write = False
        if not isinstance(write, bool):
            return self.error(rid, -32602, "write must be a bool")
        if write and not self.build_writable:
            return self.error(rid, -32602, "write refused: this build is read-only "
                                           "(COPROC_FEETECH_READ_ONLY=1); flash a writable build")
        if (present, write) != (self.session_present, self.session_writable):
            # A changed session turns torque off on the joints of the one before, first.
            if self.torque is not False:
                log("fake: torque off (the session changed)")
            self.torque = False
            if self.mode == "following":
                self.mode = "holding"
            self.session_present, self.session_writable = present, write
            log(f"fake: session present {present:#06x}, {'writable' if write else 'read-only'}")
        self.hold_ms, self.limp_ms = hold, limp
        # Fake servos and a fake IMU, and it says so as the firmware's fakes do (coproc.md §3.2.1).
        self.send({"id": rid, "result": {"protocol": PROTOCOL, "firmware": "coproc_tool.py fake",
                                         "bus": self.bus(),
                                         "imu": {"driver": "fake", "state": "running", "ready": True}}})

    def bus(self) -> dict:
        bus = {"driver": "fake", "present": self.session_present, "writable": self.session_writable}
        if self.joints is not None:
            # The control registers as a 0.18 board reads them back (coproc.md §6.5).
            bus.update({"ctl_reads": self.seq, "ctl_replies": self.seq,
                        "ctl_known": self.session_present, "torque_read": self.torque_mask(),
                        "ctl_mismatch": 0, "kp_read": self.p(), "kd_read": 0,
                        "limit_read": self.limit()})
        return bus

    def p(self) -> int:
        return self.sa.kp_from_xl330(self.kp) if self.kp is not None else 32  # the EPROM's P

    def limit(self) -> int:
        return self.sa.torque_limit_from_pwm(self.pwm) if self.pwm is not None else 1000

    def torque_mask(self) -> int:
        return self.session_present if self.torque else 0

    def stats(self, rid, p):
        # The same objects as hello's, no identity, and nothing changed (coproc.md §3.2).
        self.send({"id": rid, "result": {"bus": self.bus(),
                                         "imu": {"driver": "fake", "state": "running", "ready": True}}})

    def cmd(self, rid, p):
        targets = p.get("targets")
        clamped = None
        if targets is not None:
            if not isinstance(targets, list) or len(targets) != NUM_JOINTS:
                n = len(targets) if isinstance(targets, list) else "no"
                return self.error(rid, -32602, f"targets has {n} entries, not {NUM_JOINTS}")
            out = []
            for i, x in enumerate(targets):
                if not isinstance(x, (int, float)) or isinstance(x, bool):
                    return self.error(rid, -32602, f"targets[{i}] is not a number")
                if abs(x) > math.pi:
                    clamped = i if clamped is None else clamped
                    x = math.copysign(math.pi, x)
                out.append(float(x))
            targets = out
        kp, torque, pwm = p.get("kp"), p.get("torque"), p.get("pwm")
        if kp is not None and not (isinstance(kp, int) and not isinstance(kp, bool) and 0 <= kp <= 65535):
            return self.error(rid, -32602, "kp must be an integer 0..65535 or null")
        if torque is not None and not isinstance(torque, bool):
            return self.error(rid, -32602, "torque must be a bool or null")
        if pwm is not None and not (isinstance(pwm, int) and not isinstance(pwm, bool) and pwm >= 0):
            return self.error(rid, -32602, "pwm must be a non-negative integer or null")

        self.simulate()  # the joints up to the moment this cmd lands
        self.cmds += 1
        if self.cmds == 1:
            log(f"fake: first cmd: {json.dumps(p)}")
        self.last_cmd = time.monotonic()
        self.watchdog = "ok"
        self.applied = rid
        self.applied_at = time.monotonic()
        # A read-only session refuses gain, torque limit and torque on (goals with them, since
        # torque never comes on): the cmd is still applied, and answered code 1.
        refused = not self.session_writable and (kp is not None or pwm is not None or torque is True)
        if not self.session_writable:
            kp = pwm = None
            if torque is True:
                torque = None
        if kp is not None:
            self.kp = kp
        if pwm is not None:
            self.pwm = min(pwm, GOAL_PWM_MAX)
        want = self.torque
        if torque is not None:
            if torque:
                self.latched_off = False
            want = torque
        if self.latched_off:
            want = False
        if targets is not None:
            self.targets = targets
            self.mode = "following"
        elif self.mode == "following":
            self.mode = "holding"
            if self.joints is not None:
                self.targets = [j.q for j in self.joints]
        if self.joints is not None and want and not self.torque and self.mode != "following":
            # Torque coming on while holding: the goals are where the joints are (the core's rule).
            self.targets = [j.q for j in self.joints]
        if want and self.mode == "following" and self.joints is None:
            self.positions = list(self.targets)
        elif want and self.mode == "untouched":
            self.mode = "holding"
        if want != self.torque:
            log(f"fake: torque {'on' if want else 'off'}")
        self.torque = want if want is not None else self.torque
        if refused:
            self.error(rid, 1, "read-only session: goals, torque on, gain and torque limit are "
                               "refused (hello without \"write\":true, or a read-only build)")
        elif clamped is not None:
            self.error(rid, -32602, f"targets[{clamped}] outside the joint's limits; clamped")
        elif pwm is not None and pwm > GOAL_PWM_MAX:
            self.error(rid, -32602, "pwm above 885; clamped")

    def reboot(self, rid, p):
        servo = p.get("servo")
        if not isinstance(servo, int) or isinstance(servo, bool) or servo not in JOINT_IDS:
            return self.error(rid, -32602, f"no servo {servo}")
        log(f"fake: reboot servo {servo}")
        # The servo is back limp behind the rest: torque is unknown until the next cmd sets it.
        self.torque = None
        self.send({"id": rid, "result": {}})

    def tick(self):
        quiet = self.now_ms()
        if quiet >= self.limp_ms:
            if self.watchdog != "limp":
                self.watchdog = "limp"
                self.latched_off = True
                if self.mode == "following":
                    self.mode = "holding"
                if self.torque is not False:
                    log("fake: torque off")
                self.torque = False
                log("fake: watchdog limp")
        elif quiet >= self.hold_ms and self.watchdog == "ok":
            self.watchdog = "hold"
            if self.mode == "following":
                self.mode = "holding"  # positions stay where they are: holding them
                if self.joints is not None:
                    self.targets = [j.q for j in self.joints]
            log("fake: watchdog hold")

    def simulate(self):
        """The simulated joints up to now: following their targets while torque is on."""
        now = time.monotonic()
        if self.joints is None:
            self.sim_at = now
            return
        dt = now - self.sim_at
        on = bool(self.torque)
        cap = self.limit() / 1000.0
        used = 0.0
        for i, j in enumerate(self.joints):
            # A joint outside the session is never written: it never gets torque.
            used = j.advance(dt, self.targets[i], self.p(), cap, 7.4,
                             on and bool(self.session_present >> i & 1))
        self.sim_at += used
        self.positions = [j.q for j in self.joints]

    def state(self):
        self.seq += 1
        n = self.seq
        self.simulate()

        def session(xs):
            # A joint outside the session is not read: 0, as the firmware reports it.
            return [x if self.session_present >> i & 1 else 0.0 for i, x in enumerate(xs)]

        params = {
            "seq": n,
            "positions": session(self.positions),
            "velocities": session([j.dq for j in self.joints] if self.joints else [0.0] * NUM_JOINTS),
            "currents_ma": session([40.0 if self.torque else 0.0] * NUM_JOINTS),
            # The gyro moves in its last digit: a frozen gyro is how a stopped sampler shows.
            "imu": {"gyro": [0.0, 0.0, (n % 8) * 1e-4], "gravity": [0.0, 0.0, -1.0], "quat": [1.0, 0.0, 0.0, 0.0]},
            "imu_ready": True,
            "watchdog": self.watchdog,
            # None (null) until a cmd has set it: unknown, as the firmware reports at boot.
            "torque": self.torque,
        }
        if self.applied is not None:
            params["applied"] = self.applied
        now = time.monotonic()
        # Readings made as they are read: their age is 0 (coproc.md §3.3.1 `age_us`).
        params["age_us"] = {"servo": 0, "imu": 0}
        if self.applied_at is not None:
            params["age_us"]["cmd"] = int((now - self.applied_at) * 1e6)
        if now >= self.next_slow:
            self.next_slow = now + 1.0
            params["slow"] = {"volts": 7.6, "temps_c": [30.0] * NUM_JOINTS}
            if self.joints is not None:
                params["slow"]["volts"] = 7.4
                params["slow"]["torque_read"] = self.torque_mask()
            params["hw"] = [0] * NUM_JOINTS
        self.send({"method": "state", "params": params})


def run_fake(args, ready=None):
    master, slave = os.openpty()
    # Raw, so nothing written before a host configures the port is echoed back to us; and the
    # slave held open, so the master never sees a hang-up between hosts.
    tty.setraw(slave)
    os.set_blocking(master, False)
    path = os.ttyname(slave)
    if args.link:
        try:
            os.unlink(args.link)
        except FileNotFoundError:
            pass
        os.symlink(path, args.link)
    print(path, flush=True)
    if ready:
        ready(path)
    fake = Fake(args.rate, getattr(args, "servo_model", None), getattr(args, "servo_scale", 1.0),
                getattr(args, "present", ALL_JOINTS), getattr(args, "read_only", False))
    fake.send({"method": "hello", "params": {"protocol": PROTOCOL}})
    buf = b""
    discarding = False
    dropped = 0
    next_state = time.monotonic()
    report = time.monotonic() + 5
    try:
        while True:
            timeout = max(0.0, next_state - time.monotonic())
            r, _, _ = select.select([master], [], [], timeout)
            if r:
                try:
                    chunk = os.read(master, 4096)
                except OSError as e:
                    if e.errno != errno.EIO:
                        raise
                    chunk = b""
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    if discarding:
                        # The end of an over-long line: discarded whole, answered once.
                        discarding = False
                        fake.error(None, -32700, "line too long; discarded")
                    else:
                        fake.line(line)
                if len(buf) > MAX_LINE:
                    discarding = True
                    buf = b""
            now = time.monotonic()
            fake.simulate()
            fake.tick()
            if now >= next_state:
                fake.state()
                # Absolute deadlines, so the rate does not drift below the period by the time
                # each loop takes.
                next_state += fake.period
                if next_state < now:
                    next_state = now + fake.period
            for line in fake.out:
                try:
                    os.write(master, line)
                except BlockingIOError:
                    # No host reading: drop, and discard the stale backlog so a host that opens
                    # the port later reads fresh frames.
                    termios.tcflush(slave, termios.TCIFLUSH)
                    dropped += 1
            fake.out.clear()
            if now >= report:
                report = now + 5
                log(f"fake: {fake.cmds} cmds applied (last {fake.applied}), {fake.seq} states, "
                    f"{fake.errors} errors, {dropped} dropped, watchdog {fake.watchdog}, "
                    f"torque {fake.torque}, kp {fake.kp}")
    except KeyboardInterrupt:
        pass
    finally:
        if args.link:
            try:
                os.unlink(args.link)
            except FileNotFoundError:
                pass


# --------------------------------------------------------------------------------------------
# check: the host's side


BAUDS = {b: getattr(termios, f"B{b}") for b in (9600, 115200, 230400, 460800, 500000, 576000, 921600,
                                                1000000, 2000000) if hasattr(termios, f"B{b}")}


class Link:
    """A serial port as raw bytes. termios first; pyserial when installed and termios cannot set
    the speed (macOS has no B1000000, for instance). USB CDC ignores the speed either way."""

    def __init__(self, path: str, baud: int):
        self.serial = None
        if baud not in BAUDS:
            try:
                import serial  # type: ignore
            except ImportError:
                serial = None
            if serial is not None:
                self.serial = serial.Serial(path, baud, timeout=0.05)
                return
            log(f"check: termios cannot set {baud} baud and pyserial is not installed; "
                "leaving the port's speed as it is (fine for USB CDC)")
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        if os.isatty(self.fd):
            tty.setraw(self.fd)
            if baud in BAUDS:
                attrs = termios.tcgetattr(self.fd)
                attrs[4] = attrs[5] = BAUDS[baud]
                termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            termios.tcflush(self.fd, termios.TCIOFLUSH)

    def read(self) -> bytes:
        if self.serial is not None:
            return self.serial.read(4096)
        r, _, _ = select.select([self.fd], [], [], 0.05)
        return os.read(self.fd, 4096) if r else b""

    def write(self, data: bytes):
        if self.serial is not None:
            self.serial.write(data)
            return
        os.write(self.fd, data)


class Host:
    """Sends requests, and keeps everything heard with the time it arrived (host receive time, the
    clock the real host measures age by)."""

    def __init__(self, link: Link, present: int | None = None, write: bool = False):
        self.link = link
        # The session every hello from this host asks for (coproc.md §3.1.1): `present` None is the
        # build's joints; `write` False is read-only.
        self.present = present
        self.write = write
        self.next_id = 0
        self.cv = threading.Condition()
        self.states: list[tuple[float, dict]] = []
        self.answers: list[tuple[float, dict]] = []
        self.hellos: list[tuple[float, dict]] = []
        self.garbled = 0
        self.closed = False
        threading.Thread(target=self._listen, daemon=True).start()

    def _listen(self):
        buf = b""
        while True:
            try:
                chunk = self.link.read()
            except OSError:
                break
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                t = time.monotonic()
                if not line.strip():
                    continue
                try:
                    msg = json.loads(line)
                except ValueError:
                    with self.cv:
                        self.garbled += 1
                    continue
                with self.cv:
                    if isinstance(msg, dict) and "id" in msg:
                        self.answers.append((t, msg))
                    elif isinstance(msg, dict) and msg.get("method") == "state":
                        self.states.append((t, msg.get("params")))
                    elif isinstance(msg, dict) and msg.get("method") == "hello":
                        self.hellos.append((t, msg.get("params")))
                    self.cv.notify_all()
        with self.cv:
            self.closed = True
            self.cv.notify_all()

    def send_raw(self, data: bytes) -> float:
        self.link.write(data)
        return time.monotonic()

    def hello(self, params: dict | None = None) -> tuple[int, float]:
        """A hello carrying this host's session, so a later one (a counters read, a duration
        change) asks for the same session and does not turn torque off by changing it."""
        p = {"protocol": PROTOCOL, **(params or {})}
        if self.present is not None:
            p["present"] = self.present
        if self.write:
            p["write"] = True
        return self.request("hello", p)

    def request(self, method: str, params) -> tuple[int, float]:
        self.next_id += 1
        rid = self.next_id
        t = self.send_raw(dumps({"id": rid, "method": method, "params": params}))
        return rid, t

    def wait(self, pred, timeout: float):
        deadline = time.monotonic() + timeout
        with self.cv:
            while True:
                hit = pred()
                if hit is not None:
                    return hit
                left = deadline - time.monotonic()
                if left <= 0 or self.closed:
                    return None
                self.cv.wait(left)

    def answer(self, rid, timeout=1.0, after=0.0):
        def find():
            for t, a in self.answers:
                if t >= after and a.get("id") == rid:
                    return a
            return None
        return self.wait(find, timeout)

    def state_after(self, t0: float, pred=lambda s: True, timeout=1.0):
        def find():
            for t, s in self.states:
                if t > t0 and pred(s):
                    return t, s
            return None
        return self.wait(find, timeout)

    def latest(self) -> dict | None:
        with self.cv:
            return self.states[-1][1] if self.states else None

    def cmd(self, targets=None, kp=None, torque=None, pwm=None) -> tuple[int, float]:
        params = {"kp": kp, "torque": torque, "pwm": pwm}
        if targets is not None:
            params["targets"] = targets
        return self.request("cmd", params)

    def stream_cmds(self, seconds: float, targets, torque=None, period=0.02):
        """A host's tick: the whole desired state every 20 ms. Returns the ids sent."""
        ids = []
        end = time.monotonic() + seconds
        nxt = time.monotonic()
        while time.monotonic() < end:
            ids.append(self.cmd(targets=targets, torque=torque)[0])
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
        return ids


def numbers(v, n) -> bool:
    return (isinstance(v, list) and len(v) == n
            and all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in v))


def shape_problems(s) -> list[str]:
    """What `duck-control/src/coproc.rs`'s `StateFrame` would refuse, or misread, in a state."""
    p = []
    if not isinstance(s, dict):
        return ["params is not an object"]
    if not (isinstance(s.get("seq"), int) and s["seq"] >= 0):
        p.append("seq missing or not a non-negative integer")
    for k in ("positions", "velocities"):
        if not numbers(s.get(k), NUM_JOINTS):
            p.append(f"{k} is not {NUM_JOINTS} numbers")
    imu = s.get("imu")
    if not isinstance(imu, dict):
        p.append("imu missing")
    else:
        for k, n in (("gyro", 3), ("gravity", 3), ("quat", 4)):
            if not numbers(imu.get(k), n):
                p.append(f"imu.{k} is not {n} numbers")
    # Optional members: absent is meaningful to the host, null is a parse failure for some.
    if "currents_ma" in s and not numbers(s["currents_ma"], NUM_JOINTS):
        p.append("currents_ma present but not 15 numbers (absent it must be, not null or zeros)")
    if "imu_ready" in s and not isinstance(s["imu_ready"], bool):
        p.append("imu_ready present but not a bool")
    if "applied" in s and not (isinstance(s["applied"], int) and s["applied"] > 0):
        p.append("applied present but not a positive integer")
    if "torque" in s and s["torque"] not in (None, True, False):
        p.append(f"torque {s['torque']!r} is not true/false/null")
    if "watchdog" in s and s["watchdog"] not in ("ok", "hold", "limp"):
        p.append(f"watchdog {s['watchdog']!r} is not ok/hold/limp")
    if "slow" in s:
        sl = s["slow"]
        if not (isinstance(sl, dict) and numbers([sl.get("volts")], 1) and numbers(sl.get("temps_c"), NUM_JOINTS)):
            p.append("slow present but not {volts, temps_c[15]}")
    if "hw" in s:
        hw = s["hw"]
        if not (isinstance(hw, list) and len(hw) == NUM_JOINTS
                and all(isinstance(x, int) and not isinstance(x, bool) and 0 <= x <= 255 for x in hw)):
            p.append("hw present but not 15 integers 0..255")
    if "age_us" in s:
        ages = s["age_us"]
        if not (isinstance(ages, dict) and all(
                isinstance(v, int) and not isinstance(v, bool) and v >= 0 for v in ages.values())):
            p.append("age_us present but not an object of non-negative integers")
    return p


def imu_problems(s) -> list[str]:
    """What a converged IMU must be (§3.3.1, coproc.md §6.6): gravity a unit vector, quat a unit
    quaternion, and the two the same orientation — gravity is world down seen from the trunk,
    q⁻¹·[0,0,-1]·q. Only for a state whose `imu_ready` is true."""
    imu = s.get("imu") or {}
    g, q = imu.get("gravity"), imu.get("quat")
    if not (numbers(g, 3) and numbers(q, 4)):
        return ["imu.gravity or imu.quat missing"]
    p = []
    gn = math.sqrt(sum(x * x for x in g))
    qn = math.sqrt(sum(x * x for x in q))
    if abs(gn - 1) > 0.01:
        p.append(f"|gravity| {gn:.4f} is not 1")
    if abs(qn - 1) > 0.01:
        p.append(f"|quat| {qn:.4f} is not 1")
    if qn > 0:
        down = quat_rotate_inverse([x / qn for x in q], [0.0, 0.0, -1.0])
        err = max(abs(a - b) for a, b in zip(down, g))
        if err > 0.02:
            p.append(f"gravity {fmt3(g)} is not quat's down {fmt3(down)}")
    return p


def quat_rotate_inverse(q, v):
    """q⁻¹·v·q, q scalar first: a world vector seen in the frame q maps to the world."""
    w, x, y, z = q
    t = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])]
    return [v[0] - w * t[0] + (y * t[2] - z * t[1]),
            v[1] - w * t[1] + (z * t[0] - x * t[2]),
            v[2] - w * t[2] + (x * t[1] - y * t[0])]


def euler_deg(q):
    """Roll, pitch, yaw (degrees, Z-Y-X) of q trunk → world, scalar first."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return [math.degrees(a) for a in (roll, pitch, yaw)]


def fmt3(v, f="+.3f"):
    return "[" + ",".join(format(x, f) for x in v) + "]"


class Report:
    def __init__(self):
        self.failed = 0

    def __call__(self, ok: bool, name: str, detail: str = ""):
        if not ok:
            self.failed += 1
        print(f"{'PASS' if ok else 'FAIL'} {name}{': ' + detail if detail else ''}", flush=True)
        return ok


def timed(h: Host, t0: float, step: str, expect_ms: float, period_ms: float, timeout: float):
    """When, after the last cmd at `t0`, the first state reporting `step` arrived."""
    hit = h.state_after(t0, lambda s: s.get("watchdog") == step, timeout)
    return None if hit is None else (hit[0] - t0) * 1000.0


def run_check(args) -> int:
    ok = Report()
    h = Host(Link(args.port, args.baud), args.present, args.write)
    time.sleep(0.1)

    # --- hello (§3.1.1, §3.2.1) -----------------------------------------------------------
    rid, t = h.hello({"joints": NUM_JOINTS,
                      "watchdog_hold_ms": DEFAULT_HOLD_MS, "watchdog_limp_ms": DEFAULT_LIMP_MS})
    a = h.answer(rid, timeout=1.0)
    hello = (a or {}).get("result") if isinstance((a or {}).get("result"), dict) else None
    print(session_line(hello, h))
    ok(hello is not None and isinstance(hello.get("protocol"), int),
       "hello is answered with a result carrying protocol", json.dumps(a) if a else "no answer within 1 s")
    theirs = hello.get("protocol") if hello else None
    if hello and theirs != PROTOCOL:
        print(f"NOTE the co-processor speaks protocol {theirs}, the host {PROTOCOL}: "
              "served, not refused (§3.2.1)")
    # The session (protocol 6): what was asked is what the board says it opened. A board before 6
    # ignores both fields, and its session is whatever its build is.
    session = (hello or {}).get("bus") if isinstance((hello or {}).get("bus"), dict) else {}
    writable = args.write
    if isinstance(theirs, int) and theirs >= 6 and "writable" in session:
        ok(session["writable"] is args.write,
           "the session is " + ("writable, as hello asked" if args.write else "read-only (no --write)"),
           f"bus.writable {session['writable']!r}")
        writable = session["writable"] is True
        if args.present is not None:
            ok(session.get("present") == args.present, "the session's present is hello's",
               present_line(session.get("present")))
    elif isinstance(theirs, int) and theirs < 6:
        writable = True  # no session: the build's own, as before 0.22
        print("NOTE a co-processor before protocol 6 has no session: --present and --write mean nothing to it")

    # --- the stream (§3.3.1, §6.2-3) ------------------------------------------------------
    t0 = time.monotonic()
    time.sleep(args.window)
    with h.cv:
        window = [(t, s) for t, s in h.states if t > t0]
    n = len(window)
    rate = (n - 1) / (window[-1][0] - window[0][0]) if n >= 2 else 0.0
    ok(rate >= args.min_rate * 0.98, f"state streams at >= {args.min_rate:g} Hz",
       f"{rate:.1f} Hz over {n} frames")
    bad = [(i, p) for i, (_, s) in enumerate(window) for p in shape_problems(s)]
    ok(n > 0 and not bad, "every state has the shape the host parses",
       f"{len(bad)} problems, first: {bad[0][1]}" if bad else f"{n} frames")
    seqs = [s.get("seq") for _, s in window]
    steps = [b - a for a, b in zip(seqs, seqs[1:]) if isinstance(a, int) and isinstance(b, int)]
    off = [d for d in steps if d != 1]
    ok(n > 1 and not off, "seq counts up by one per frame",
       f"{len(off)} steps that were not +1 (repeats {sum(1 for d in off if d == 0)}, "
       f"backwards {sum(1 for d in off if d < 0)}, gaps {sum(1 for d in off if d > 1)})" if off else
       f"{seqs[0]}..{seqs[-1]}" if seqs else "")
    gyros = {json.dumps(s.get("imu", {}).get("gyro")) for _, s in window}
    ok(len(gyros) > 1, "the gyro is not a frozen block (§3.3.1)", f"{len(gyros)} distinct readings")
    slows = sum(1 for _, s in window if "slow" in s)
    ok(slows >= 1, "slow arrives about once a second", f"{slows} in {args.window:g} s")
    ok("imu_ready" in (window[-1][1] if window else {}), "imu_ready is reported",
       f"{(window[-1][1] or {}).get('imu_ready')}" if window else "")
    ready = [s for _, s in window if s.get("imu_ready") is True]
    if ready:
        bad_imu = [p for s in ready for p in imu_problems(s)]
        ok(not bad_imu, "a ready IMU's gravity and quat are unit and agree (§6.6)",
           f"{len(bad_imu)} problems, first: {bad_imu[0]}" if bad_imu else f"{len(ready)} ready frames")
    else:
        print("NOTE no frame with imu_ready true in the window: the IMU is starting or resting "
              "(about 1.4 s after a BMI270 board starts, if it lies still), or it failed — "
              "`stats` prints its `imu` counters")
    reports_torque = bool(window) and all("torque" in (s or {}) for _, s in window)
    ok(reports_torque, "every state reports torque (protocol 2)",
       f"{(window[-1][1] or {}).get('torque')}" if reports_torque else
       "absent: a protocol 1 co-processor; the latch can only be checked with --move")

    here = h.latest()
    if not here or shape_problems(here):
        print("FAIL no usable state to take a pose from; stopping here")
        return 1
    pose = [float(x) for x in here["positions"]]

    # --- applied (§3.1, §3.3.1) ------------------------------------------------------------
    # torque null: nothing is enabled yet, the targets are where the robot already is.
    ids, worst = [], 0
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
        rid, _ = h.cmd(targets=pose)
        if rid % 5 == 0:
            h.next_id += 1  # a gap: a failed write used an id (§3.1)
        ids.append(rid)
        s = h.latest() or {}
        if isinstance(s.get("applied"), int):
            worst = max(worst, rid - s["applied"])
        time.sleep(0.02)
    last = ids[-1]
    hit = h.state_after(time.monotonic() - 1.0, lambda s: s.get("applied") == last, timeout=0.2)
    ok(hit is not None, "applied reaches the last cmd id sent, ids with gaps",
       f"last id {last}, worst lag {worst} cmds" if hit else f"never saw applied={last}; last state "
       f"says {(h.latest() or {}).get('applied')}")
    ok(worst <= 10, "applied never trails the host by more than ten cmds", f"worst {worst}")
    with h.cv:
        during = [s.get("watchdog") for t, s in h.states if t > end - 0.9 and t < end]
    ok(during and all(w == "ok" for w in during), "watchdog is ok while cmds flow",
       f"{sorted(set(during))}")

    # A smaller id is a newer host, not a stale cmd (§3.5).
    t = h.send_raw(dumps({"id": 3, "method": "cmd", "params": {"targets": pose, "kp": None,
                                                                "torque": None, "pwm": None}}))
    ok(h.state_after(t, lambda s: s.get("applied") == 3, timeout=0.2) is not None,
       "a smaller id (a new host) is applied, not ignored")

    # --- errors (§3.4, §6.7) ----------------------------------------------------------------
    def code_of(a):
        return (a or {}).get("error", {}).get("code") if isinstance((a or {}).get("error"), dict) else None

    rid, t = h.request("no_such_method", {})
    a = h.answer(rid)
    ok(code_of(a) == -32601, "an unknown method is answered -32601 with its id", json.dumps(a))

    # `stats` (protocol 4): hello's counters, changing nothing; a firmware before 0.16 says -32601.
    rid, t = h.request("stats", {})
    a = h.answer(rid)
    res = (a or {}).get("result")
    ok(isinstance(res, dict) or code_of(a) == -32601,
       "stats is answered with a result (or -32601 on a firmware before 0.16)", json.dumps(a))
    if isinstance(res, dict):
        ok("protocol" not in res and all(isinstance(res.get(k), dict) for k in ("bus", "imu")
                                          if k in res),
           "a stats result carries counter objects and no identity", json.dumps(res)[:200])
        bus = res.get("bus")
        if isinstance(bus, dict) and "present" in bus:
            ok(isinstance(bus["present"], int) and 0 <= bus["present"] < (1 << NUM_JOINTS),
               "bus.present is a bitmask of the joints", f"{bus['present']}")

    before = (h.latest() or {}).get("applied")
    rid, t = h.cmd(targets=pose[:-1])
    a = h.answer(rid)
    ok(code_of(a) == -32602, "a cmd with 14 targets is answered -32602", json.dumps(a))
    s = h.state_after(t + 0.03, timeout=0.2)
    ok(s is not None and s[1].get("applied") == before, "a refused cmd is not applied",
       f"applied {s[1].get('applied') if s else None}, before {before}")

    rid, t = h.request("cmd", {"kp": "high"})
    ok(code_of(h.answer(rid)) == -32602, "a cmd with a non-integer kp is answered -32602")

    # A hello naming a joint no build drives is refused, and changes nothing (protocol 6).
    if isinstance(theirs, int) and theirs >= 6:
        # Sent as they are (not through h.hello, which would put this host's session over them).
        rid, t = h.request("hello", {"protocol": PROTOCOL, "present": 1 << NUM_JOINTS})
        a = h.answer(rid)
        ok(code_of(a) == -32602, "a hello whose present names a joint outside the build is answered -32602",
           json.dumps(a))
        rid, t = h.request("hello", {"protocol": PROTOCOL, "write": "yes"})
        a = h.answer(rid)
        ok(code_of(a) == -32602, "a hello whose write is not a bool is answered -32602", json.dumps(a))

    rid, t = h.request("reboot", {"servo": 99})
    a = h.answer(rid)
    ok(code_of(a) == -32602, "a reboot of an unknown servo is answered -32602", json.dumps(a))

    t = h.send_raw(dumps({"id": h.next_id + 1, "params": {}}))
    h.next_id += 1
    a = h.answer(h.next_id, after=t)
    ok(code_of(a) == -32600, "a request without a method is answered -32600", json.dumps(a))

    t = h.send_raw(b"{not json\n")
    a = h.wait(lambda: next((x for tt, x in h.answers if tt >= t and x.get("id") is None), None), 0.5)
    ok(code_of(a) == -32700, "a line that is not JSON is answered -32700", json.dumps(a))

    # 4 KB in one write: ~65 USB packets back to back, whose receive interrupts hold the board's
    # loop for milliseconds — enough to cost the IMU a sample, and to land in `read_max_us`
    # (coproc.md §6.6, "What read_max_us counts"). --skip-overlong leaves it out.
    if args.skip_overlong:
        print("SKIP the over-long line (--skip-overlong)")
    else:
        t = h.send_raw(b"{\"pad\":\"" + b"x" * (4 * MAX_LINE) + b"\"}\n")
        rid, _ = h.request("no_such_method", {})
        ok(code_of(h.answer(rid)) == -32601, "an over-long line costs one line: the next is served")
    ok(h.state_after(time.monotonic(), timeout=0.2) is not None, "the stream carries on after bad lines")

    # --- the watchdog (§5) -----------------------------------------------------------------
    if args.skip_watchdog:
        print("SKIP watchdog checks (--skip-watchdog)")
        return finish(ok, h)
    period_ms = 1000.0 / max(rate, 1.0)
    pose = [float(x) for x in (h.latest() or {"positions": pose})["positions"]]

    def time_steps(hold_ms, limp_ms, label):
        h.stream_cmds(0.4, pose, torque=True)
        _, t_last = h.cmd(targets=pose, torque=True)
        dt_hold = timed(h, t_last, "hold", hold_ms, period_ms, hold_ms / 1000 + 1.0)
        dt_limp = timed(h, t_last, "limp", limp_ms, period_ms, limp_ms / 1000 + 1.0)
        slack = period_ms + args.slack_ms
        # EARLY_MS early is accepted: the board's millis() and this host's clock tick apart, and
        # the message prints the range actually accepted.
        ok(dt_hold is not None and hold_ms - EARLY_MS <= dt_hold <= hold_ms + slack,
           f"hold {label} after the last cmd",
           f"{dt_hold:.0f} ms (want {hold_ms - EARLY_MS}..{hold_ms + slack:.0f})"
           if dt_hold is not None else "never reported hold")
        ok(dt_limp is not None and limp_ms - EARLY_MS <= dt_limp <= limp_ms + slack,
           f"limp {label} after the last cmd",
           f"{dt_limp:.0f} ms (want {limp_ms - EARLY_MS}..{limp_ms + slack:.0f})"
           if dt_limp is not None else "never reported limp")

    time_steps(DEFAULT_HOLD_MS, DEFAULT_LIMP_MS, "at the default 100 ms / 2 s")

    # The durations hello gives are the ones used (§3.1.1): not the firmware's own.
    rid, _ = h.hello({"joints": NUM_JOINTS, "watchdog_hold_ms": 150, "watchdog_limp_ms": 800})
    ok(h.answer(rid) is not None and "result" in h.answer(rid), "a hello with other durations is accepted")
    time_steps(150, 800, "at hello's 150 ms / 800 ms")
    rid, _ = h.hello({"joints": NUM_JOINTS,
                      "watchdog_hold_ms": DEFAULT_HOLD_MS, "watchdog_limp_ms": DEFAULT_LIMP_MS})
    h.answer(rid)

    # The latch (§5): after limp, torque stays off until a cmd says true. Read from `torque`, with
    # targets at the pose the robot is in, so a real robot is checked without being moved. With
    # --move, the same steps aim joint 0 a little away as well, and the joint is a second witness:
    # a limp joint stays, a stiff one follows.
    s = h.latest() or {}
    pose = [float(x) for x in s.get("positions", pose)]
    ok(s.get("torque") is False, "after limp, state reports torque false", f"torque {s.get('torque')!r}")
    aim = list(pose)
    if args.move:
        aim[0] = pose[0] + (args.nudge if pose[0] + args.nudge <= math.pi else -args.nudge)

    def step(seconds, torque):
        """Stream cmds, then the first state that has applied the last of them."""
        t0 = time.monotonic()
        last = h.stream_cmds(seconds, aim, torque=torque)[-1]
        hit = h.state_after(t0, lambda s: s.get("applied") == last, timeout=0.2)
        s = hit[1] if hit else (h.latest() or {})
        return s, abs(float(s.get("positions", pose)[0]) - pose[0])

    s, moved = step(0.5, None)
    ok(s.get("watchdog") == "ok", "a cmd after limp returns the watchdog to ok", f"{s.get('watchdog')}")
    ok(s.get("torque") is False, "after limp, a cmd with torque null leaves torque off",
       f"torque {s.get('torque')!r}")
    if args.move:
        ok(moved < args.nudge / 2, "--move: and joint 0 stays put",
           f"joint 0 moved {moved:.3f} rad toward a target {args.nudge} rad away")
    s, moved = step(0.3, False)
    ok(s.get("torque") is False, "torque false keeps it off", f"torque {s.get('torque')!r}")
    if args.move:
        ok(moved < args.nudge / 2, "--move: and joint 0 stays put", f"joint 0 moved {moved:.3f} rad")
    with h.cv:
        heard = len(h.answers)
    s, moved = step(0.6, True)
    if writable:
        ok(s.get("torque") is True, "torque true brings it back", f"torque {s.get('torque')!r}")
        if args.move:
            ok(moved >= args.nudge / 2, "--move: and joint 0 follows its target",
               f"joint 0 moved {moved:.3f} rad of {args.nudge}")
    else:
        # A read-only session (§3.1.1): torque on is refused — the cmd applied, answered code 1 —
        # and nothing moves. `--write` checks the other side.
        with h.cv:
            refusals = [x for _, x in h.answers[heard:] if code_of(x) == 1]
        ok(s.get("torque") is False, "read-only session: torque true is refused, torque stays off",
           f"torque {s.get('torque')!r}")
        ok(bool(refusals), "read-only session: and the cmd is answered code 1, saying why",
           json.dumps(refusals[0]) if refusals else "no code 1 answer")
        if args.move:
            ok(moved < args.nudge / 2, "--move: and joint 0 stays put", f"joint 0 moved {moved:.3f} rad")
    # Leave it limp, which is where the watchdog would leave it anyway.
    h.cmd(targets=pose, torque=False)
    return finish(ok, h)


def hello_result(h: Host) -> dict | None:
    """The hello answer's result (§3.2.1: members beyond `protocol` are allowed). A hello without
    durations changes no setting, and it asks for this host's session again, so not that either."""
    rid, _ = h.hello()
    a = h.answer(rid, timeout=1.0)
    result = (a or {}).get("result")
    return result if isinstance(result, dict) else None


def counters_result(h: Host, quiet: bool = False) -> dict | None:
    """The board's counters: the `stats` answer's result (firmware 0.16, coproc.md §3.2), which
    changes nothing, or — a firmware that answers method-not-found — the hello answer's, which says
    so on stderr once unless `quiet`. `None` when neither answers."""
    rid, _ = h.request("stats", {})
    a = h.answer(rid, timeout=1.0)
    result = (a or {}).get("result")
    if isinstance(result, dict):
        return result
    err = (a or {}).get("error")
    if isinstance(err, dict) and err.get("code") == -32601:
        if not quiet:
            log("note: no `stats` request on this firmware (before 0.16); reading the counters "
                "from hello, which is only as new as this hello")
        return hello_result(h)
    return hello_result(h) if a is None else None


def present_line(mask) -> str:
    """`bus.present` in words: the mask, and which joints it names."""
    if not isinstance(mask, int) or isinstance(mask, bool):
        return "present: not reported (a firmware before 0.16)"
    joints = [str(i) for i in range(NUM_JOINTS) if mask >> i & 1]
    return f"present {mask:#06x}: joints {', '.join(joints) if joints else 'none'} (JOINT_IDS order)"


def session_line(result: dict | None, h: Host | None = None) -> str:
    """The session the board says this host has (protocol 6, coproc.md §3.1.1): its joints and
    whether it writes, from a hello or `stats` answer's `bus`; and what was asked, when it differs."""
    bus = (result or {}).get("bus")
    if not isinstance(bus, dict):
        line = "session: not reported (no `bus` in the answer)"
    else:
        w = bus.get("writable")
        mode = ("writable" if w is True else "read-only" if w is False else
                "mode not reported (a firmware before 0.22)")
        line = f"session: {present_line(bus.get('present'))}, {mode}"
    if h is not None:
        asked = (f"present {h.present:#06x}" if h.present is not None else "the build's joints")
        line += f" (asked: {asked}, {'write' if h.write else 'read-only'})"
    return line


def link_stats(h: Host) -> dict | None:
    """The `link` counters from a hello answer."""
    result = hello_result(h)
    return result.get("link") if result else None


# `bus` members that are monotonic counts since boot (coproc.md §3.2.1, §6.5): over a run these, and
# only these, are reported as a difference. Everything else a `bus` carries is a value and is shown
# as of the end of the run: the masks (`stale`, `present`, `ctl_known`, `torque_read`, `ctl_mismatch`),
# the read-back registers (`kp_read`, `kd_read`, `limit_read`), the maxima and minima (`*_max_us`,
# `*_us_min`, `deadline_us`; none resets per answer, so they are since boot), and `driver`. A member
# not named here is a value, never a count: a new state-valued member then shows as it stands, and a
# new counter shows its since-boot total until it is added.
BUS_COUNTERS = {"cycles", "replies", "timeouts", "bad_checksum", "bad_frames", "echo_seen", "queue_full",
                "refused", "reboots", "bad_echo", "bad_short", "bad_long", "bad_id", "bad_len", "bad_dup",
                "junk_bytes", "cut", "late_bytes", "late_packets", "first_us_hist", "rx_bytes",
                "rx_overflow", "uart_rx_bytes", "uart_overrun", "uart_framing", "uart_break",
                "ctl_reads", "ctl_replies"}


def bus_delta(after: dict, before: dict | None) -> dict:
    """`after` with every count in BUS_COUNTERS made the run's (since `before`); every other member
    as it stands in `after`. A count missing from `before` (an older firmware) shows its total."""
    if not before:
        return dict(after)
    out = {}
    for k, v in after.items():
        b = before.get(k)
        if k not in BUS_COUNTERS or b is None:
            out[k] = v
        elif isinstance(v, list) and isinstance(b, list) and len(v) == len(b):
            out[k] = [x - y for x, y in zip(v, b)]
        elif (isinstance(v, (int, float)) and isinstance(b, (int, float))
              and not isinstance(v, bool) and not isinstance(b, bool)):
            out[k] = v - b
        else:
            out[k] = v
    return out


def bus_diagnosis(b: dict) -> list[str]:
    """What the Feetech driver's diagnosis (firmware 0.11, coproc.md §6.5) says about lost answers:
    the counters in words, then which of the README's two causes they point to. Empty for a driver
    without it (the fake, a firmware before 0.11)."""
    if "cut" not in b:
        return []
    g = lambda k: b.get(k, 0) or 0  # noqa: E731
    lines = []
    cycles, replies = g("cycles"), g("replies")
    pct = f"{100.0 * replies / cycles:.1f} %" if cycles else "-"
    lines.append(f"answers: {replies} of {cycles} reads ({pct}), timeouts {g('timeouts')}, "
                 f"cut mid-answer {g('cut')}, late bytes {g('late_bytes')} "
                 f"(whole late answers {g('late_packets')}, latest {g('late_us_max')} us after the request)")
    lines.append(f"bad frames {g('bad_frames')} = echo {g('bad_echo')} + short {g('bad_short')} + "
                 f"long {g('bad_long')} + id {g('bad_id')} + len {g('bad_len')} + dup {g('bad_dup')}; "
                 f"junk bytes {g('junk_bytes')}; bad checksum {g('bad_checksum')}")
    hist = b.get("first_us_hist") or []
    labels = ["<100", "<200", "<500", "<1000", "<2000", ">=2000"]
    h = " ".join(f"{lab}:{n}" for lab, n in zip(labels, hist))
    lines.append(f"timing after the request: first byte {g('first_us_min')}..{g('first_us_max')} us "
                 f"[{h}], all answers in {g('done_us_min')}..{g('done_us_max')} us, "
                 f"deadline {g('deadline_us')} us")
    lost = None
    if "uart_rx_bytes" in b and "rx_bytes" in b:
        lost = g("uart_rx_bytes") - g("rx_bytes")
        lines.append(f"receive path: the UART received {g('uart_rx_bytes')} bytes, the port took "
                     f"{g('rx_bytes')} ({lost} lost on the board: 0 with the DMA ring, firmware "
                     f"0.12; through mbed's driver, a `mbedrx` build, up to 32 may be in transit), "
                     f"ring overflow {g('rx_overflow')}; UART errors: overrun "
                     f"{g('uart_overrun')}, framing {g('uart_framing')}, break {g('uart_break')}")
    elif "rx_bytes" in b:
        lines.append(f"receive path: the port took {g('rx_bytes')} bytes, ring overflow "
                     f"{g('rx_overflow')} (no hardware count: COPROC_FEETECH_UART_PROBE 0)")
    verdict = []
    if (lost is not None and lost > 32) or g("rx_overflow") > 0:
        verdict.append("(a) bytes lost on the board's receive path, after the UART had them")
    if g("late_bytes") > 0 or g("first_us_max") > g("deadline_us") > 0:
        verdict.append("(b) answers still arriving after the read's deadline: rebuild with a larger "
                       "COPROC_FEETECH_DEADLINE_MARGIN_US")
    if g("uart_framing") or g("uart_break") or g("uart_overrun"):
        verdict.append("the UART flagged errors: signal or level on the line (a scope)")
    if not verdict and g("cut") > 0 and lost is not None and lost <= 32:
        verdict.append("answers cut, nothing late and nothing lost on the board: bytes that never "
                       "reached the UART (wiring, levels, the adapter's direction switching)")
    if not verdict and cycles and replies == cycles:
        verdict.append("every read answered")
    lines.append("points to: " + ("; ".join(verdict) if verdict else "nothing conclusive"))
    return lines


# The CPU meter's stages (firmware 0.13, coproc.md §6.7), in the order of `cpu.us` and `cpu.min_ns`.
CPU_STAGES = ["other", "drain", "bus", "imu", "tick", "pump", "gap", "wait"]


def cpu_report(after: dict, before: dict | None, host_s: float) -> list[str]:
    """Where the loop's time went between two `cpu` reads (coproc.md §6.7 owns the definitions).

    Per stage: its share of the wall time (measured), and its work — the time above `passes` x its
    cheapest pass since boot (an estimate). Busy is the stages' work over the wall time; spin is the
    rest, less `wait`. Counters wrap at 2^32, so every difference is taken modulo 2^32 (runs under
    71 minutes)."""
    if not before:
        return ["cpu (needs a run, --seconds N, for percentages) " + json.dumps(after)]
    m32 = 1 << 32
    d = lambda a, b: ((a or 0) - (b or 0)) % m32  # noqa: E731
    us_a, us_b = after.get("us") or [], before.get("us") or []
    mins = after.get("min_ns") or []
    n = min(len(us_a), len(us_b))
    if n == 0:
        return ["cpu: no stage totals"]
    passes = d(after.get("passes"), before.get("passes"))
    us = [d(us_a[i], us_b[i]) for i in range(n)]
    wall = sum(us)
    if wall == 0 or passes == 0:
        return [f"cpu: no time measured over the run (passes {passes})"]
    names = CPU_STAGES + [f"stage{i}" for i in range(len(CPU_STAGES), n)]
    floor = [passes * (mins[i] if i < len(mins) else 0) / 1000.0 for i in range(n)]
    work = [max(0.0, us[i] - floor[i]) for i in range(n)]
    wait_i = CPU_STAGES.index("wait")
    busy = sum(w for i, w in enumerate(work) if i != wait_i)
    wait = us[wait_i] if wait_i < n else 0
    spin = wall - busy - wait
    pct = lambda x: 100.0 * x / wall  # noqa: E731
    lines = [f"cpu over the run (clock {after.get('clock')}): busy {pct(busy):.1f} % (estimate: "
             f"work above each stage's cheapest pass), spinning {pct(spin):.1f} %"
             + (f", waiting {pct(wait):.1f} %" if wait else "")
             + f"; {passes} passes, {passes / (wall / 1e6):.0f} a second, mean {wall / passes:.1f} us"]
    rows = []
    for i in range(n):
        if us[i] == 0 and (i >= len(mins) or mins[i] == 0):
            continue
        if i == wait_i:
            rows.append(f"{names[i]} {pct(us[i]):.1f} % (idle by definition)")
            continue
        rows.append(f"{names[i]} {pct(us[i]):.1f} % (work {pct(work[i]):.1f} %, "
                    f"cheapest {(mins[i] if i < len(mins) else 0) / 1000.0:.2f} us)")
    lines.append("cpu by stage, share of wall time: " + "; ".join(rows))
    cover = f"the meter saw {wall / 1e6:.3f} s of {host_s:.3f} s on the host's clock"
    if "os_uptime_us" in after and "os_uptime_us" in before:
        up = d(after["os_uptime_us"], before["os_uptime_us"])
        idle = d(after.get("os_idle_us"), before.get("os_idle_us"))
        cover += (f", {up / 1e6:.3f} s of mbed's uptime; mbed's idle thread ran {idle / 1e3:.1f} ms "
                  f"({100.0 * idle / up if up else 0:.2f} %: the loop blocked, time the cycle count "
                  f"does not see)")
    lines.append("cpu " + cover)
    if "rx_isr_us" in after and "rx_isr_us" in before:
        isr = d(after["rx_isr_us"], before["rx_isr_us"])
        lines.append(f"cpu USB receive interrupt: {pct(isr):.2f} % over "
                     f"{d(after.get('rx_isrs'), before.get('rx_isrs'))} interrupts (inside the "
                     f"stages above, not beside them)")
    return lines


def drdy_report(imu: dict | None, before_imu: dict | None, link: dict | None,
                before_link: dict | None) -> list[str]:
    """Pacing by the BMI270's data-ready (firmware 0.15, coproc.md §4 and §6.6), in words: whether
    frames are paced, and the bench's check that the pin is the data-ready — over a run, as many
    edges as samples the chip made (`samples` + `missed`), and no mismatch. Empty for a firmware or
    a driver without it."""
    if not isinstance(imu, dict) or "drdy" not in imu:
        return []
    g = lambda d, k: (d or {}).get(k, 0) or 0  # noqa: E731
    d = lambda k: g(imu, k) - g(before_imu, k) if before_imu else g(imu, k)  # noqa: E731
    edges = d("drdy_edges")
    made = d("samples") + d("missed")
    span = "over the run" if before_imu else "since boot"
    lines = [f"drdy {imu['drdy']}: {edges} edges {span} against {made} samples the chip made "
             f"(samples {d('samples')} + missed {d('missed')}; equal, give or take the start, when "
             f"the pin is the data-ready), mismatch {d('drdy_mismatch')} samples, edge vs sensor "
             f"time up to {g(imu, 'drdy_skew_us_max')} us since boot"]
    if isinstance(link, dict) and "frames_paced" in link:
        fl = lambda k: g(link, k) - g(before_link, k) if before_link else g(link, k)  # noqa: E731
        lines.append(f"drdy frames paced {fl('frames_paced')} of {fl('frames')} sent {span}")
    verdict = {"paced": "frames start on every second data-ready edge: servos and IMU at one instant",
               "free (no edge)": "no edge on the pin (not wired, or not this pin): the 0.14 schedule",
               "waiting": "the BMI270 is starting, or running and no edge has come yet",
               "no capture": "the board could not set its capture up (a GPIOTE channel, a PPI "
                             "channel or TIMER2 taken): the 0.14 schedule",
               "off": "built without pacing (COPROC_IMU_DRDY_PACING 0): the 0.14 schedule"}
    lines.append("drdy means: " + verdict.get(imu["drdy"], "an unknown state"))
    return lines


# The diagnostic build's frame stages (COPROC_DIAG_FRAME_STAGES, coproc.md §6.6), in the order a
# paced frame reaches them.
DIAG_STAGES = ["notice", "imu_bus", "imu_in", "servo_in", "release", "taken", "built", "stamped", "queued"]
DIAG_MEANING = {
    "notice": "the loop saw the edge (servo read asked, IMU read starting)",
    "imu_bus": "the IMU read's bus end",
    "imu_in": "the IMU sample taken and fused",
    "servo_in": "the servo read seen done",
    "release": "both reads in: the frame released",
    "taken": "readings taken: formatting starts",
    "built": "the frame formatted, all but age_us",
    "stamped": "`age_us` stamped (= age_us.imu)",
    "queued": "the line queued for USB",
}


def diag_report(diag: dict) -> list[str]:
    """Where paced frames' time went since the window began (the diagnostic build, coproc.md §6.6):
    each stage's µs after the frame's data-ready edge, min / p50 / p95 / max, and its p50 step from
    the stage before."""
    st = diag.get("after_edge_us") if isinstance(diag.get("after_edge_us"), dict) else {}
    lines = [f"diag {diag.get('frames', 0)} paced frames in the window, µs after the edge "
             f"(min / p50 / p95 / max; {diag.get('bucket_us', '?')} µs buckets; +p50 step):"]
    prev = None
    for k in DIAG_STAGES:
        v = st.get(k)
        if not (isinstance(v, list) and len(v) == 4):
            continue
        step = f"  +{v[1] - prev}" if prev is not None and k != "servo_in" else ""
        lines.append(f"diag   {k:<9} {v[0]:>6} / {v[1]:>6} / {v[2]:>6} / {v[3]:>6}{step:<9} {DIAG_MEANING[k]}")
        if k != "servo_in":
            prev = v[1]
    w = diag.get("usb_wait_us")
    if isinstance(w, list) and len(w) == 4:
        lines.append(f"diag   usb_wait  {w[0]:>6} / {w[1]:>6} / {w[2]:>6} / {w[3]:>6}           "
                     "queued -> last byte handed to USB (not after the edge; outside age_us)")
    return lines


def run_stats(args) -> int:
    h = Host(Link(args.port, args.baud))
    time.sleep(0.1)
    result = counters_result(h)
    stats = result.get("link") if result else None
    if stats is None:
        print("no `link` in the answer: a co-processor without the counters, or no answer")
        return 1
    # `stats` changes nothing, so this is the session whoever said hello last opened.
    print(session_line(result))
    before_bus = result.get("bus") if isinstance(result.get("bus"), dict) else None
    before_imu = result.get("imu") if isinstance(result.get("imu"), dict) else None
    before_link = stats
    before_cpu = result.get("cpu") if isinstance(result.get("cpu"), dict) else None
    t_before = time.monotonic()
    if args.seconds > 0:
        # A run: the counts over it, with the host idle (it only listens) or, with --stream, sending
        # robotd's cmd traffic — to see whether the USB link's receive work costs the servo bus.
        print(f"{'streaming cmds' if args.stream else 'idle'} for {args.seconds:g} s ...", flush=True)
        end = time.monotonic() + args.seconds
        nxt = time.monotonic()
        sent = 0
        while time.monotonic() < end:
            if args.stream:
                # Full-precision targets, torque, gain and cap untouched: nothing moves, and the
                # firmware reads them as it reads robotd's.
                targets = [math.sin(0.1 * sent + j) * 0.5 for j in range(NUM_JOINTS)]
                h.cmd(targets=targets)
                sent += 1
            nxt += 0.02
            time.sleep(max(0.0, nxt - time.monotonic()))
        time.sleep(0.2)
        t_after = time.monotonic()
        result = counters_result(h, quiet=True) or result
        stats = result.get("link") or stats
        if args.stream:
            with h.cv:
                errors = sum(1 for _, a in h.answers if "error" in a)
            print(f"sent {sent} cmds, {errors} answered with an error")
    print(json.dumps(stats))
    # What the long answers cost the loop, and what a frame waited behind them (firmware 0.17,
    # coproc.md §6.1): the bench's check that a `stats` answer costs no frame.
    if "answer_max_us" in stats:
        print(f"answers: the longest took {stats['answer_max_us']} us of the loop (the last "
              f"{stats.get('answer_us')} us); a frame waited in the USB queue up to "
              f"{stats.get('tx_frame_max_us')} us")
    # The servo bus driver's counters (firmware 0.6 with the Feetech driver built in; since 0.9 the
    # fake's too, `driver` "fake"). Over a run, its counts are the run's.
    if isinstance(result.get("bus"), dict):
        bus = bus_delta(result["bus"], before_bus) if args.seconds > 0 else result["bus"]
        print(("bus over the run (counts as differences; masks, read-backs and maxima as at the end, "
               "maxima since boot) " if args.seconds > 0 else "bus ") + json.dumps(bus))
        print("bus " + present_line(result["bus"].get("present")))
        for line in bus_diagnosis(bus):
            print("bus " + line)
    # The IMU driver's (firmware 0.7 with the BMI270 driver built in; since 0.9 the fake's too).
    if isinstance(result.get("imu"), dict):
        print("imu " + json.dumps(result["imu"]))
        run = args.seconds > 0
        for line in drdy_report(result["imu"], before_imu if run else None, stats,
                                before_link if run else None):
            print("imu " + line)
    # The CPU meter (firmware 0.13): over a run, where the loop's time went.
    if isinstance(result.get("cpu"), dict):
        if args.seconds > 0:
            for line in cpu_report(result["cpu"], before_cpu, t_after - t_before):
                print(line)
        else:
            print(cpu_report(result["cpu"], None, 0.0)[0])
    elif args.seconds > 0:
        print("cpu: not measured (a firmware before 0.13)")
    # The diagnostic build's frame stages: over a run, exactly the run's frames (each report starts
    # a new window); without --seconds, those since the last report.
    if isinstance(result.get("diag"), dict):
        for line in diag_report(result["diag"]):
            print(line)
    return 0


def watch_imu(h: "Host", args) -> int:
    """Listen only: the IMU as the host reads it — gyro, gravity, the attitude as roll/pitch/yaw,
    and when `imu_ready` changes. For the IMU bench (coproc-firmware/README.md): lay the board
    flat, tilt it, spin it, and compare with what each should read."""
    end = time.monotonic() + args.seconds
    t0 = time.monotonic()
    last_ready = None
    while time.monotonic() < end:
        time.sleep(args.every)
        p = h.latest()
        if p is None:
            print("no state yet (a bus read failing: `stats` says why)")
            continue
        imu = p.get("imu") or {}
        ready = p.get("imu_ready")
        if ready != last_ready:
            print(f"-- imu_ready {ready} at {time.monotonic() - t0:.2f} s into watch")
            last_ready = ready
        gyro, gravity, quat = imu.get("gyro"), imu.get("gravity"), imu.get("quat")
        if not (numbers(gyro, 3) and numbers(gravity, 3) and numbers(quat, 4)):
            print(f"seq {p.get('seq')} | imu malformed: {json.dumps(imu)}")
            continue
        roll, pitch, yaw = euler_deg(quat)
        print(f"seq {p.get('seq')} | ready {ready!s:5} | gyro {fmt3(gyro)} rad/s | "
              f"gravity {fmt3(gravity)} | roll {roll:+7.2f} pitch {pitch:+7.2f} yaw {yaw:+7.2f} deg")
    return 0


def watch_session(h: Host, j: int, open_session: bool) -> bool:
    """Whether joint `j`'s readings may be printed. A joint the board's session does not read is 0
    in `state`, which is not a reading, and a session lasts until the next `hello` (coproc.md
    §3.1.1): after a `step`, it is that step's joint alone. Asks `stats`, which changes nothing. A
    `hello` is sent only with `--open-session` and only for a joint outside the session: read-only,
    on that joint alone (a present joint that never answers means no `state` at all), and never
    while the board reports torque on, since a changed session turns torque off."""
    rid, _ = h.request("stats", {})
    a = h.answer(rid, timeout=1.5)
    result = (a or {}).get("result")
    bus = result.get("bus") if isinstance(result, dict) else None
    present = bus.get("present") if isinstance(bus, dict) else None
    if not isinstance(present, int):
        why = ("no answer to `stats`" if a is None else
               "no `bus.present` in the answer to `stats`: a firmware before 0.16")
        log(f"watch: cannot tell whether joint {j} is read ({why}); a joint the board does not "
            "read shows 0 rad, 0 mA, 0 C")
        return True
    print(session_line(result), flush=True)
    if present >> j & 1:
        return True
    if not isinstance(bus.get("writable"), bool):  # before 0.22: no sessions, `present` is the build's
        log(f"watch: refused: this build does not read joint {j}; flash one whose "
            "COPROC_FEETECH_PRESENT names it")
        return False
    if not open_session:
        log(f"watch: refused: joint {j} is not in the board's session, so it is not read and the 0 "
            "reported for it is not a reading. A session lasts until the next hello (a `step` leaves "
            "one on its own joint). Add --open-session to open a read-only one on this joint; a "
            "changed session turns torque off, so not while a host is driving")
        return False
    if (h.latest() or {}).get("torque") is True:
        log("watch: refused: torque is on (a host is driving), and opening a session would turn it "
            "off: stop that host first")
        return False
    h.present = 1 << j
    rid, _ = h.hello()  # no `write`, no durations: read-only, and the watchdog's stay
    a = h.answer(rid, timeout=1.5)
    result = (a or {}).get("result")
    if not isinstance(result, dict):
        err = (a or {}).get("error")
        log(f"watch: refused: the board would not open a session on joint {j}: "
            f"{err.get('message') if isinstance(err, dict) else 'no hello answer within 1.5 s'}")
        return False
    with h.cv:
        h.states.clear()  # frames from the session before read 0 for this joint
    print(session_line(result, h), flush=True)
    return True


def run_watch(args) -> int:
    """Listen only: print one joint's readings a few times a second, sending no `cmd` — only the
    `stats` that says whether the joint is read (`watch_session`; `--open-session` adds a read-only
    `hello`). For a servo bench where nothing may move — a co-processor with no `cmd` goes limp at
    its watchdog, and a read-only build cannot do otherwise. Turn the horn by hand and watch the
    angle and speed. With `--imu`, the IMU instead, sending nothing."""
    j = args.joint
    if not args.imu and not 0 <= j < NUM_JOINTS:
        log(f"watch: refused: --joint {j} is not 0..{NUM_JOINTS - 1}")
        return 2
    h = Host(Link(args.port, args.baud))
    if args.imu:
        return watch_imu(h, args)
    time.sleep(0.1)
    if not watch_session(h, j, args.open_session):
        return 1
    end = time.monotonic() + args.seconds
    slow = None
    last_seq = None
    while time.monotonic() < end:
        time.sleep(args.every)
        p = h.latest()
        if p is None:
            print("no state yet (a bus read failing: `stats` says why)")
            continue
        if p.get("slow"):
            slow = p["slow"]
        seq = p.get("seq")
        cur = p.get("currents_ma")
        hw = p.get("hw")
        print(f"seq {seq}{' (repeat)' if seq == last_seq else ''} | joint {j}: "
              f"{p['positions'][j]:+.4f} rad {p['velocities'][j]:+.3f} rad/s"
              + (f" {cur[j]:.0f} mA" if cur else "")
              + (f" | {slow['volts']:.2f} V {slow['temps_c'][j]:.0f} C" if slow else "")
              + (f" | hw {hw[j]:#04x}" if hw else "")
              + f" | torque {p.get('torque')} watchdog {p.get('watchdog')}")
        last_seq = seq
    return 0


def pct(xs: list[float], q: float) -> float:
    """The q-th percentile (0..100) of `xs`, nearest rank."""
    s = sorted(xs)
    return s[min(len(s) - 1, max(0, math.ceil(q / 100.0 * len(s)) - 1))]


def summary_ms(name: str, xs: list[float]) -> str:
    if not xs:
        return f"{name:<26} none"
    return (f"{name:<26} n {len(xs):5d} | min {min(xs):6.2f} mean {sum(xs) / len(xs):6.2f} "
            f"p50 {pct(xs, 50):6.2f} p95 {pct(xs, 95):6.2f} p99 {pct(xs, 99):6.2f} max {max(xs):6.2f} ms")


def run_ages(args) -> int:
    """How old a frame's readings are when it leaves the board, from its `age_us` (coproc.md §4),
    and how regularly frames arrive here — the board's half of the measurement robotd completes
    (`robotctl health`'s `ages` lines). Listens only; with `--stream`, also sends robotd's every-tick
    `cmd` (torque null, no targets: nothing moves, and a read-only build sends nothing to the
    servos), which keeps the watchdog `ok` and adds the link's round trip: a cmd's send to the first
    frame that reports it applied, less the frame's `age_us.cmd` (the board's time in between)."""
    h = Host(Link(args.port, args.baud), args.present)
    time.sleep(0.2)
    before = hello_result(h) or {}
    print(session_line(before, h))
    with h.cv:
        start = len(h.states)
    sent: dict[int, float] = {}
    t0 = time.monotonic()
    end = t0 + args.seconds
    nxt = t0
    while time.monotonic() < end:
        if args.stream:
            # Stamped before the write: a co-processor can apply the cmd before write() returns.
            t = time.monotonic()
            rid, _ = h.cmd()
            sent[rid] = t
            nxt += 0.02
            time.sleep(max(0.0, nxt - time.monotonic()))
        else:
            time.sleep(0.05)
    with h.cv:
        got = h.states[start:]
    after = hello_result(h) or {}
    servo, imu, apart, gaps, rtt = [], [], [], [], []
    missing = 0
    last_t, last_seq, seq_gaps = None, None, 0
    seen_applied = set()
    for t, p in got:
        a = p.get("age_us") if isinstance(p, dict) else None
        if not isinstance(a, dict):
            missing += 1
        else:
            if isinstance(a.get("servo"), int):
                servo.append(a["servo"] / 1000.0)
            if isinstance(a.get("imu"), int):
                imu.append(a["imu"] / 1000.0)
            if isinstance(a.get("servo"), int) and isinstance(a.get("imu"), int):
                apart.append((a["servo"] - a["imu"]) / 1000.0)
            rid = p.get("applied")
            if isinstance(a.get("cmd"), int) and rid in sent and rid not in seen_applied:
                seen_applied.add(rid)
                rtt.append((t - sent[rid]) * 1000.0 - a["cmd"] / 1000.0)
        if last_t is not None:
            gaps.append((t - last_t) * 1000.0)
        seq = p.get("seq") if isinstance(p, dict) else None
        if isinstance(seq, int) and isinstance(last_seq, int) and seq != last_seq + 1:
            seq_gaps += 1
        last_t, last_seq = t, seq
    print(f"{len(got)} state frames in {args.seconds:.0f} s, {seq_gaps} seq gaps"
          + (f", {missing} without age_us (a firmware before 0.14)" if missing else ""))
    print(summary_ms("servo age at emission", servo))
    print(summary_ms("imu age at emission", imu))
    print(summary_ms("servo - imu (one instant?)", apart))
    # The distance between the two instants, whichever came first (coproc.md §4: paced, the
    # request's time, ~0.1 ms for one servo, ~0.25 for fifteen; unpaced, 0-8 ms and drifting).
    dist = [abs(x) for x in apart]
    print(summary_ms("|servo - imu|", dist))
    if dist:
        bounds = [0.25, 0.5, 1.0, 2.0, 5.0]
        counts = [0] * (len(bounds) + 1)
        for x in dist:
            counts[next((i for i, b in enumerate(bounds) if x < b), len(bounds))] += 1
        labels = [f"<{b:g}" for b in bounds] + [f">={bounds[-1]:g}"]
        print("|servo - imu| ms:".ljust(27) + " ".join(
            f"{lab}:{n} ({100.0 * n / len(dist):.1f} %)" for lab, n in zip(labels, counts)))
    print(summary_ms("frame inter-arrival here", gaps))
    if args.stream:
        print(summary_ms("link round trip", rtt))
        if rtt and servo:
            half = max(0.0, pct(rtt, 50)) / 2.0
            est = [s + half for s in servo]
            print(f"servo age at receipt here, estimated (+ half the median round trip): "
                  f"p50 {pct(est, 50):.2f} p95 {pct(est, 95):.2f} max {max(est):.2f} ms")
    else:
        print("(--stream adds the link's round trip, as robotd measures it)")
    for line in drdy_report(after.get("imu"), before.get("imu"), after.get("link"),
                            before.get("link")):
        print(line)
    if after and "drdy" not in (after.get("imu") or {}):
        print("drdy: not reported (a firmware before 0.15, or an IMU without pacing)")
    return 0 if got and not missing else 1


def stress_traffic(args) -> dict | None:
    """robotd's traffic on the link: a `cmd` with fifteen full-precision targets every 20 ms while
    the co-processor streams, and every second a burst of back-to-back `cmd`s, as a host that
    stalled and caught up sends. Torque is left alone (null). Every refusal is a damaged line.

    Returns what `stress` and `bench` print from, or None when hello went unanswered."""
    import random
    h = Host(Link(args.port, args.baud), args.present)
    time.sleep(0.1)
    rid, _ = h.hello({"joints": NUM_JOINTS,
                      "watchdog_hold_ms": DEFAULT_HOLD_MS, "watchdog_limp_ms": DEFAULT_LIMP_MS})
    first = h.answer(rid, timeout=1.0)
    if first is None:
        return None
    # On stderr: `bench --json` keeps stdout for its one row.
    log(session_line(first.get("result") if isinstance(first.get("result"), dict) else None, h))
    firmware = str((first.get("result") or {}).get("firmware", "?"))
    before = link_stats(h) or {}
    with h.cv:
        answers_before = len(h.answers)
    sent = 0
    sizes: list[int] = []
    rng = random.Random(1)
    end = time.monotonic() + args.seconds
    nxt = time.monotonic()
    next_burst = nxt + 1.0
    while time.monotonic() < end:
        targets = [rng.uniform(-1.0, 1.0) for _ in range(NUM_JOINTS)]  # ~19 digits, as serde writes
        n = 1
        if args.burst and time.monotonic() >= next_burst:
            n, next_burst = args.burst, next_burst + 1.0
        params = {"kp": None, "torque": None, "pwm": None, "targets": targets}
        for _ in range(n):
            rid, _ = h.request("cmd", params)
            # Without the newline, as the firmware's "(N-byte line)" counts.
            sizes.append(len(dumps({"id": rid, "method": "cmd", "params": params})) - 1)
            sent += 1
        nxt += 0.02
        time.sleep(max(0.0, nxt - time.monotonic()))
    time.sleep(0.2)
    after = link_stats(h) or {}
    with h.cv:
        errors = [a for _, a in h.answers[answers_before:] if "error" in a]
    return {"firmware": firmware, "sent": sent, "sizes": sizes, "errors": errors,
            "before": before, "after": after}


def is_peak(k: str) -> bool:
    """Peaks and maxima are since boot; every other `link` member is a count."""
    return k.endswith("_peak") or k.endswith("_max_us")


def run_stress(args) -> int:
    r = stress_traffic(args)
    if r is None:
        print("FAIL no answer to hello")
        return 1
    sent, sizes, errors, before, after = r["sent"], r["sizes"], r["errors"], r["before"], r["after"]
    for a in errors[:10]:
        print(f"refused: {json.dumps(a)}")
    print(f"sent {sent} cmds of {min(sizes, default=0)}..{max(sizes, default=0)} bytes "
          f"(without the newline), {len(errors)} refused")
    if before and after:
        # Peaks and maxima are since boot; everything else is a count, reported over the run.
        delta = {k: after[k] - before.get(k, 0) for k in after if not is_peak(k)}
        peaks = {k: after[k] for k in after if is_peak(k)}
        print(f"link counters over the run: {json.dumps(delta)}")
        print(f"link peaks since boot: {json.dumps(peaks)} (rx_peak 256 = the USB driver's ring "
              f"filled; rx_ring_full > 0 = the firmware's ring did)")
    print(f"{'FAILED' if errors else 'PASSED'}: {len(errors)} refused cmd(s)")
    return 1 if errors else 0


def run_bench(args) -> int:
    """One row for a board build (coproc.md §6.2): stats, stress, stats, summarised on one line.
    Peaks are since boot, so a freshly flashed board gives a row that is this run's alone."""
    r = stress_traffic(args)
    if r is None:
        print("FAIL no answer to hello")
        return 1
    before, after, errors = r["before"], r["after"], r["errors"]
    if not after:
        print("FAIL no `link` in the hello answer after the run")
        return 1

    def d(k):
        return after.get(k, 0) - before.get(k, 0)

    # "(N-byte line)" in a refusal: how long the damaged line arrived. Against the cmds sent, the
    # shortfall says how much was lost (64 = a whole USB packet).
    lens = sorted(int(m.group(1)) for a in errors
                  for m in [re.search(r"\((\d+)-byte line\)", str((a.get("error") or {}).get("message", "")))] if m)
    sizes = r["sizes"]
    typical = sorted(sizes)[len(sizes) // 2] if sizes else 0
    short = sorted({typical - n for n in lens})
    row = {
        "firmware": r["firmware"],
        "seconds": args.seconds,
        "sent": r["sent"],
        "refused": len(errors),
        "garbled": d("garbled"),
        "rx_size_fixed": d("rx_size_fixed"),
        # The cmds the firmware read with its in-place scanner; every stress cmd should be one.
        "fast_cmds": d("fast_cmds"),
        "rx_peak": after.get("rx_peak"),
        "rx_ring_peak": after.get("rx_ring_peak"),
        "rx_ring_full": d("rx_ring_full"),
        **{k: after.get(k) for k in ("loop_max_us", "drain_max_us", "tick_max_us", "pump_max_us",
                                     "gap_max_us", "rx_isr_max_us")},
        "short_by": short[:8],
    }
    if args.json:
        print(json.dumps(row))
    else:
        print(" | ".join(f"{k} {v}" for k, v in row.items()))
    return 1 if errors else 0


# --------------------------------------------------------------------------------------------
# step: one joint's step response, torque on, for the bench (README "Bringing up one servo" step 5)

# Hard limits no flag lifts: the bench's free horn, a 0.05 rad step, a few kp.
STEP_MAX_AMPLITUDE = 0.3     # rad
STEP_MAX_WINDOW = 0.5        # rad around the start pose
STEP_MAX_KP = 300            # robotd's XL330 units: P 11 on the firmware's mapping
STEP_PWM_SOFT_MAX = 500      # above it only with --allow-pwm-above-500
STEP_LIMP_MS = 500           # the board's own last resort, sent in hello (robotd's is 2000)
STEP_CONFIRM = "torque on"   # what the operator types
STEP_VOLTS = (6.0, 8.6)      # a 2S supply; outside it the run is refused
STEP_MAX_TEMP_C = 60.0
# ±π is the encoder's 0/4095 boundary (`radToSteps`, core/feetech_bus.cpp, with JOINT_ZERO_STEPS 0),
# and the core clamps targets there. A start keeps the whole abort window short of it (every target is
# inside the window), and this much more for what the horn travels before an abort turns torque off.
STEP_WRAP_GUARD = 0.1        # rad


class StepAbort(Exception):
    pass


def step_plan(args) -> list[tuple[int, float]]:
    """(kp, offset from the start pose) for every step, in order."""
    amplitudes = [args.amplitude] + ([0.1, 0.2] if args.large_steps else [])
    plan = []
    for kp in args.kp:
        for a in amplitudes:
            plan += [(kp, a), (kp, 0.0), (kp, -a), (kp, 0.0)]
    return plan


def wrap_limit(window: float) -> float:
    """The largest |angle| a commanded path may reach when the joint may stray `window` rad beyond
    it before an abort, and travel STEP_WRAP_GUARD more before the abort lands: short of ±π."""
    return math.pi - window - STEP_WRAP_GUARD


def step_start_problem(joint: int, q: float, window: float, when: str = "starts",
                       tool: str = "step") -> str | None:
    """Why `step` (or `sweep`) will not run from `q`, too close to ±π for its abort window, or None."""
    limit = wrap_limit(window)
    if abs(q) <= limit:
        return None
    return (f"joint {joint} {when} at {q:+.4f} rad, too close to ±π, where the encoder wraps "
            f"between 0 and 4095 (the {window:g} rad abort window and {STEP_WRAP_GUARD:g} rad more "
            f"must stay short of it): with torque off, turn the horn to within ±{limit:.2f} rad "
            f"(`watch --joint {joint}` shows it) and run {tool} again")


# The bench tools that enable torque (`step`, `sweep`) share what follows: the session, the checks
# before the prompt, the prompt, the read-back of gain and cap, and the confirmed torque off.

STEP_FRAME_GAP_S = 0.25      # no `state` for this long is a dead link: abort


def joints_text(joints) -> str:
    return f"joint {joints[0]}" if len(joints) == 1 else f"joints {', '.join(str(j) for j in joints)}"


def joints_mask(joints) -> int:
    return sum(1 << j for j in joints)


def stop_on_signals():
    """SIGTERM and SIGHUP end a bench run as Ctrl-C does: torque off first."""
    import signal

    def term(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, term)
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, term)


def ignore_stop_signals():
    """While torque is being turned off: a second Ctrl-C must not cut it short."""
    import signal
    for sig in (signal.SIGINT, signal.SIGTERM) + ((signal.SIGHUP,) if hasattr(signal, "SIGHUP") else ()):
        signal.signal(sig, signal.SIG_IGN)


def recording_held(out: str, names) -> list[str]:
    return [n for n in names if os.path.exists(os.path.join(out, n))]


def open_bench_session(args, joints, tool: str):
    """A writable session of `joints` alone (coproc.md §3.1.1), the board's limp time STEP_LIMP_MS:
    the board turns torque off on whatever the last session drove, and no other servo on the bus
    can get torque from this run. Returns (Host, what the board said) or None, having said why."""
    mask = joints_mask(joints)
    jt = joints_text(joints)
    h = Host(Link(args.port, args.baud), present=mask, write=True)
    time.sleep(0.2)
    rid, _ = h.hello({"joints": NUM_JOINTS, "watchdog_hold_ms": DEFAULT_HOLD_MS,
                      "watchdog_limp_ms": STEP_LIMP_MS})
    a = h.answer(rid, timeout=1.5)
    hello = (a or {}).get("result")
    if isinstance((a or {}).get("error"), dict):
        # A read-only build refuses `write`; a build without this joint refuses `present`.
        log(f"{tool}: refused: the board would not open a writable session on {jt}: "
            f"{a['error'].get('message')} (README step 5)")
        return None
    if not isinstance(hello, dict):
        log(f"{tool}: refused: no hello answer ({json.dumps(a) if a else 'none within 1.5 s'})")
        return None
    firmware = str(hello.get("firmware", ""))
    protocol = hello.get("protocol")
    stats = counters_result(h, quiet=True) or {}
    bus = stats.get("bus") or hello.get("bus") or {}
    driver = bus.get("driver")
    log(f"{tool}: firmware {firmware!r}, protocol {protocol}, bus driver {driver!r}")
    log(f"{tool}: " + session_line({"bus": bus}, h))
    if not isinstance(protocol, int) or protocol < 6:
        log(f"{tool}: refused: this needs protocol 6 (firmware 0.22), whose hello narrows the "
            f"session to the joints driven — on an older board every servo of a writable build "
            f"could get torque. Flash 0.22 first")
        return None
    if bus.get("writable") is not True:
        log(f"{tool}: refused: the session is not writable (bus.writable {bus.get('writable')!r}, "
            f"driver {driver!r}): a read-only build? Flash one with --define "
            "COPROC_FEETECH_READ_ONLY=0 (README step 5)")
        return None
    if driver == "fake":
        if not args.allow_fake:
            log(f"{tool}: refused: the bus is a fake (add --allow-fake for a dry run)")
            return None
        log(f"{tool}: DRY RUN against a fake bus")
    elif driver != "feetech":
        log(f"{tool}: refused: bus driver {driver!r} is not the writable Feetech driver")
        return None
    present = bus.get("present")
    if present != mask:
        log(f"{tool}: refused: the session is not {jt} alone ({present_line(present)})")
        return None
    return h, {"firmware": firmware, "protocol": protocol, "driver": driver, "present": present}


def bench_preflight(h: Host, joints, volts_range, max_temp: float):
    """The checks before the prompt that every torque-enabling bench run makes: a `slow` with
    `torque_read` (up to 2.5 s), torque off as the board and the servos say, the supply inside
    `volts_range`, each joint below `max_temp`, no `hw` bits, and a frame no older than
    STEP_FRAME_GAP_S. Returns (problems, the `slow` state, the newest state)."""
    mask = joints_mask(joints)
    got = h.state_after(time.monotonic() - 0.05,
                        lambda s: "slow" in s and "torque_read" in (s.get("slow") or {}), timeout=2.5)
    if got is None:
        return ["no `slow` with `torque_read` within 2.5 s"], None, None
    st = got[1]
    slow = st["slow"]
    volts = slow.get("volts")
    temps = slow.get("temps_c") or [0] * NUM_JOINTS
    hw = st.get("hw") or [0] * NUM_JOINTS
    problems = []
    if st.get("torque") is True or slow.get("torque_read", 0) & mask:
        problems.append("torque is already on (someone else is driving): stop it first")
    if not isinstance(volts, (int, float)) or not volts_range[0] <= volts <= volts_range[1]:
        problems.append(f"supply {volts} V is outside {volts_range[0]}..{volts_range[1]} V")
    for j in joints:
        if temps[j] >= max_temp:
            problems.append(f"joint {j} is at {temps[j]} °C")
        if hw[j]:
            problems.append(f"joint {j} reports hardware error bits {hw[j]:#04x}")
    with h.cv:
        last_t, latest = h.states[-1] if h.states else (0.0, None)
    if latest is None or time.monotonic() - last_t > STEP_FRAME_GAP_S:
        problems.append(f"no `state` in the last {STEP_FRAME_GAP_S:g} s: the readings are stale")
    return problems, st, latest


def confirm_torque_on(tool: str) -> bool:
    """The owner types STEP_CONFIRM at the prompt, or nothing that moves is sent. Never bypassable:
    there is no flag for it."""
    print(f"Horn free, nothing attached, supply current-limited? Type '{STEP_CONFIRM}' to start: ",
          end="", flush=True)
    try:
        answer = sys.stdin.readline().strip()
    except KeyboardInterrupt:
        answer = ""
    if answer != STEP_CONFIRM:
        log(f"{tool}: not confirmed; nothing was sent that moves")
        return False
    return True


def bench_readback(h: Host, mask: int, want_p: int, limit: int, stream, timeout=3.0) -> dict:
    """Hold while the board reads the servos back until Kp, Kd 0 and the torque limit are what
    was sent, on every joint of `mask` (`ctl_known` covers them, none in `ctl_mismatch`; `kp_read`
    is the first known joint's). `stream(seconds)` keeps cmds flowing, checking every frame, while
    the `stats` answer comes (protocol 5 has `stats`): with torque on, a wait without them is a
    watchdog hold, and a lost answer would be a limp."""
    end = time.monotonic() + timeout
    seen = None
    while time.monotonic() < end:
        stream(0.4)
        rid, _ = h.request("stats", {})
        a = None
        t_answer = time.monotonic() + 1.0
        while a is None and time.monotonic() < t_answer:
            stream(0.02)
            a = h.answer(rid, timeout=0)
        b = ((a or {}).get("result") or {}).get("bus") or {}
        seen = {k: b.get(k) for k in ("kp_read", "kd_read", "limit_read", "ctl_mismatch")}
        known = b.get("ctl_known")
        if (b.get("kp_read") == want_p and b.get("kd_read") == 0
                and b.get("limit_read") == limit and not (b.get("ctl_mismatch") or 0) & mask
                and (known is None or known & mask == mask)):
            return b
    raise StepAbort(f"the servo does not hold P {want_p}, D 0, limit {limit}: read back {seen}")


def reads_torque_on(h: Host, mask: int, since: float) -> bool:
    """Whether any `slow` received after `since` reads torque on for every joint of `mask`. Only
    `slow` carries it, about once a second, so every frame since counts, not only the newest."""
    with h.cv:
        return any(t > since and isinstance(s, dict)
                   and (s.get("slow") or {}).get("torque_read", 0) & mask == mask
                   for t, s in h.states)


def bench_torque_off(h: Host, mask: int, pose, tool: str) -> bool:
    """Torque off, holding where the joints are, until both the board (`torque`) and the servos
    (`slow.torque_read`, which only a `slow` frame carries) say off, from frames received after the
    first off: up to 3 s. False, having said what is left, if not confirmed."""
    off = False
    try:
        here = h.latest() or {}
        hold_pose = [float(x) for x in here.get("positions", pose)]
        sent_off = time.monotonic()
        deadline = sent_off + 3.0
        while time.monotonic() < deadline:
            h.cmd(targets=hold_pose, torque=False)
            with h.cv:
                after = [s for t, s in h.states if t > sent_off + 0.05 and isinstance(s, dict)]
            said_off = any(s.get("torque") is False for s in after)
            read_off = any("torque_read" in (s.get("slow") or {})
                           and not s["slow"]["torque_read"] & mask for s in after)
            if said_off and read_off:
                off = True
                break
            time.sleep(0.05)
    except Exception as e:  # the link is gone: the board's watchdog is what is left
        log(f"{tool}: could not send torque off ({type(e).__name__}: {e})")
    if off:
        print(f"{tool}: torque off, read back from the servo", flush=True)
    else:
        log(f"{tool}: WARNING torque off NOT confirmed by the servo. This tool has stopped sending "
            f"cmds: the board's watchdog turns torque off {STEP_LIMP_MS} ms after the last one. "
            "Cut the servo supply if the horn is still stiff.")
    return off


STEP_RECORDING_FILES = ("run.json", "frames.csv", "report.txt")  # what `step` writes into --out


def step_check_args(args) -> str | None:
    """Why these arguments are refused, or None."""
    if not 0 <= args.joint < NUM_JOINTS:
        return f"--joint {args.joint} is not 0..{NUM_JOINTS - 1}"
    if not args.kp or any(not 1 <= k <= STEP_MAX_KP for k in args.kp):
        return f"every --kp must be 1..{STEP_MAX_KP}"
    amplitudes = [args.amplitude] + ([0.1, 0.2] if args.large_steps else [])
    if any(not 0 < a <= STEP_MAX_AMPLITUDE for a in amplitudes):
        return f"step amplitudes must be in (0, {STEP_MAX_AMPLITUDE}] rad"
    if not max(amplitudes) + 0.02 <= args.window <= STEP_MAX_WINDOW:
        return (f"--window must cover the largest step plus 0.02 rad and be at most "
                f"{STEP_MAX_WINDOW} rad")
    if not 0 < args.pwm <= GOAL_PWM_MAX:
        return f"--pwm must be 1..{GOAL_PWM_MAX}"
    if args.pwm > STEP_PWM_SOFT_MAX and not args.allow_pwm_above_500:
        return f"--pwm {args.pwm} is above {STEP_PWM_SOFT_MAX}: add --allow-pwm-above-500 to mean it"
    if not 0.3 <= args.hold <= 5.0:
        return "--hold must be 0.3..5 s"
    return None


def run_step(args) -> int:
    """A scripted, guarded step response of one joint. Torque comes on only after every check
    passed and the operator typed the confirmation; it goes off at the end, on any error, on
    Ctrl-C or SIGTERM. If this process dies or the link drops, the board's watchdog turns torque
    off STEP_LIMP_MS after the last cmd — the limp time this tool sends in hello."""
    if not args.i_am_at_the_bench:
        log("step: refused. This enables torque on a servo. Run it at the bench, horn free and "
            "nothing attached, with the supply current-limited, and add --i-am-at-the-bench.")
        return 2
    why = step_check_args(args)
    if why:
        log(f"step: refused: {why}")
        return 2
    # Before connecting, so a refused re-run touches neither the board nor the old recording.
    out = args.out or time.strftime("step-%Y%m%d-%H%M%S")
    held = recording_held(out, STEP_RECORDING_FILES)
    if held:
        log(f"step: refused: {out} already holds a recording ({', '.join(held)}); give a new --out")
        return 2
    import step_analysis as sa
    j = args.joint
    plan = step_plan(args)
    limit = sa.torque_limit_from_pwm(args.pwm)
    stop_on_signals()

    opened = open_bench_session(args, [j], "step")
    if opened is None:
        return 1
    h, board = opened
    firmware, protocol, driver, present = (board[k] for k in ("firmware", "protocol", "driver", "present"))

    problems, st, latest = bench_preflight(h, [j], STEP_VOLTS, STEP_MAX_TEMP_C)
    if st is not None:
        volts, temp = st["slow"].get("volts"), (st["slow"].get("temps_c") or [0] * NUM_JOINTS)[j]
    if latest is not None:
        start = float(latest["positions"][j])
        wrap = step_start_problem(j, start, args.window)
        if wrap:
            problems.append(wrap)
    if problems:
        for p in problems:
            log(f"step: refused: {p}")
        return 1
    pose = [float(x) for x in latest["positions"]]

    print(f"step plan, joint {j} (servo {JOINT_IDS[j]}), start {start:+.4f} rad, supply {volts} V, "
          f"{temp} °C:")
    print(f"  kp {', '.join(str(k) for k in args.kp)} → P "
          f"{', '.join(str(sa.kp_from_xl330(k)) for k in args.kp)}; pwm {args.pwm} → torque limit "
          f"{limit / 10:.1f} %; D 0")
    print(f"  {len(plan)} steps of {args.hold:g} s: offsets "
          f"{sorted({round(o, 3) for _, o in plan})} rad; abort beyond ±{args.window} rad of the start, "
          f"on a hold that moves more than {args.still} rad, on hw bits, {STEP_MAX_TEMP_C:g} °C, a "
          f"watchdog step, or {STEP_FRAME_GAP_S:g} s without a frame")
    print(f"  torque off at the end, on any error and on Ctrl-C; if this process dies, the board "
          f"goes limp {STEP_LIMP_MS} ms after the last cmd")
    if not confirm_torque_on("step"):
        return 1

    segments = []
    begun = time.monotonic()
    state = {"torque_on": False, "holds": 0, "on_since": 0.0}

    def check(s, phase):
        if s is None:
            raise StepAbort("no state at all")
        if h.closed:
            raise StepAbort("the link closed")
        with h.cv:
            last_t = h.states[-1][0] if h.states else 0.0
        if time.monotonic() - last_t > STEP_FRAME_GAP_S:
            raise StepAbort(f"no frame for {STEP_FRAME_GAP_S:g} s")
        q = float(s["positions"][j])
        if abs(q - start) > args.window:
            raise StepAbort(f"joint at {q:+.4f} rad, beyond ±{args.window} of the start ({phase})")
        wd = s.get("watchdog")
        state["holds"] = state["holds"] + 1 if state["torque_on"] and wd == "hold" else 0
        if state["torque_on"] and (wd == "limp" or state["holds"] >= 3):
            raise StepAbort(f"board watchdog {wd} ({phase}): cmds are not reaching it")
        hwj = (s.get("hw") or [0] * NUM_JOINTS)[j]
        if hwj:
            raise StepAbort(f"hardware error bits {hwj:#04x} ({phase})")
        sl = s.get("slow") or {}
        if sl.get("temps_c") and sl["temps_c"][j] >= STEP_MAX_TEMP_C:
            raise StepAbort(f"{sl['temps_c'][j]} °C ({phase})")
        # A frame that left before torque on reached the board still says off: judge only those
        # received 0.1 s after the first torque-on cmd.
        if state["torque_on"] and last_t > state["on_since"] + 0.1 and s.get("torque") is False:
            raise StepAbort(f"the board reports torque off ({phase})")
        return q

    def stream(seconds, targets, torque, kp=None, pwm=None, phase=""):
        """cmds every 20 ms for `seconds`, checking every frame; returns the first cmd's id."""
        first = None
        end = time.monotonic() + seconds
        nxt = time.monotonic()
        while time.monotonic() < end:
            rid, _ = h.cmd(targets=targets, kp=kp, torque=torque, pwm=pwm)
            first = first or rid
            kp = pwm = None  # sent once; null after is "leave it"
            check(h.latest(), phase)
            nxt += 0.02
            time.sleep(max(0.0, nxt - time.monotonic()))
        return first

    def readback(want_p, targets, torque, phase):
        return bench_readback(h, 1 << j, want_p, limit,
                              lambda seconds: stream(seconds, targets, torque, phase=phase))

    result_code = 0
    abort_reason = None
    meta_readback = {}
    try:
        # 1. Gain and cap, torque still off: nothing moves, and they are read back first.
        p0 = sa.kp_from_xl330(args.kp[0])
        stream(0.5, pose, False, kp=args.kp[0], pwm=args.pwm, phase="gain, torque off")
        meta_readback[args.kp[0]] = readback(p0, pose, False, "gain, torque off")
        # 2. Torque on, holding where it is.
        latest = h.latest()
        pose = [float(x) for x in latest["positions"]]
        hold_at = pose[j]
        # The horn may have been turned since the check before the prompt.
        wrap = step_start_problem(j, hold_at, args.window, "is now")
        if wrap:
            raise StepAbort(wrap)
        state["torque_on"] = True
        state["on_since"] = time.monotonic()
        print(f"step: torque on at {hold_at:+.4f} rad", flush=True)
        # Holding, cmds every 20 ms and every frame checked, until a `slow` received since torque
        # on reads it on. One that left before the cmd landed still says off: that is not an
        # answer, only the deadline is.
        t_end = time.monotonic() + 2.5
        while not reads_torque_on(h, 1 << j, state["on_since"]):
            if time.monotonic() >= t_end:
                raise StepAbort("the servo does not read torque on")
            stream(0.1, pose, True, phase="torque on")
        q = check(h.latest(), "hold")
        if abs(q - hold_at) > args.still:
            raise StepAbort(f"moved {q - hold_at:+.4f} rad when torque came on")
        stream(1.0, pose, True, phase="hold")
        q = check(h.latest(), "hold")
        if abs(q - hold_at) > args.still:
            raise StepAbort(f"moved {q - hold_at:+.4f} rad while holding")
        # 3. The steps.
        current_kp = args.kp[0]
        held = hold_at
        for kp, offset in plan:
            if kp != current_kp:
                stream(0.1, [*pose[:j], held, *pose[j + 1:]], True, kp=kp, phase=f"kp {kp}")
                meta_readback[kp] = readback(sa.kp_from_xl330(kp), [*pose[:j], held, *pose[j + 1:]],
                                             True, f"kp {kp}")
                current_kp = kp
            target = hold_at + offset
            targets = [*pose[:j], target, *pose[j + 1:]]
            sent_at = time.monotonic()
            print(f"step: kp {kp} (P {sa.kp_from_xl330(kp)}) → {target:+.4f} rad", flush=True)
            rid = stream(args.hold, targets, True, phase=f"kp {kp} step to {target:+.4f}")
            segments.append({"kp": kp, "p": sa.kp_from_xl330(kp), "pwm": args.pwm, "limit": limit,
                             "from": held, "target": target, "cmd_id": rid, "sent_at": sent_at,
                             "hold": args.hold})
            held = target
    except StepAbort as e:
        abort_reason = str(e)
        log(f"step: ABORT: {e}")
        result_code = 1
    except KeyboardInterrupt:
        abort_reason = "interrupted"
        log("step: interrupted")
        result_code = 130
    except Exception as e:  # anything: torque off first, then the traceback
        abort_reason = f"{type(e).__name__}: {e}"
        log(f"step: ERROR: {abort_reason}")
        result_code = 1
    finally:
        ignore_stop_signals()
        off = bench_torque_off(h, 1 << j, pose, "step")
        if not off:
            result_code = result_code or 1

    # The recording.
    with h.cv:
        states = [(t, s) for t, s in h.states if t >= begun]
    frames = []
    last_volts = None
    for t, s in states:
        if not isinstance(s, dict) or "positions" not in s:
            continue
        sl = s.get("slow") or {}
        ages = s.get("age_us") or {}
        if "volts" in sl:
            last_volts = sl["volts"]
        frames.append({
            "t": t, "seq": s.get("seq"), "applied": s.get("applied"),
            "age_servo": ages.get("servo"), "age_cmd": ages.get("cmd"),
            "pos": s["positions"][j], "vel": s["velocities"][j],
            "cur": (s.get("currents_ma") or [None] * NUM_JOINTS)[j],
            "torque": s.get("torque"), "watchdog": s.get("watchdog"),
            "volts": sl.get("volts"), "temp": (sl.get("temps_c") or [None] * NUM_JOINTS)[j],
            "torque_read": (sl["torque_read"] >> j & 1) if "torque_read" in sl else None,
        })
    rec = {"format": "microduck-step/1",
           "meta": {"joint": j, "servo_id": JOINT_IDS[j], "firmware": firmware, "protocol": protocol,
                    "bus_driver": driver, "session": {"present": present, "writable": True},
                    "start": start, "volts": volts, "volts_last": last_volts,
                    "temp_c": temp, "kp": args.kp, "p": [sa.kp_from_xl330(k) for k in args.kp],
                    "pwm": args.pwm, "torque_limit": limit, "readback": meta_readback,
                    "hold": args.hold, "window": args.window, "watchdog_limp_ms": STEP_LIMP_MS,
                    "started": time.strftime("%Y-%m-%d %H:%M:%S"), "abort": abort_reason,
                    "torque_off_confirmed": off, "host_clock": "time.monotonic"},
           "segments": segments, "frames": frames}
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "run.json"), "w") as f:
        json.dump(rec, f)
    with open(os.path.join(out, "frames.csv"), "w") as f:
        cols = list(frames[0].keys()) if frames else []
        f.write(",".join(cols) + "\n")
        for fr in frames:
            f.write(",".join("" if fr[c] is None else str(fr[c]) for c in cols) + "\n")
    print(f"step: {len(frames)} frames, {len(segments)} steps → {out}/run.json, frames.csv", flush=True)
    if segments and not args.no_analysis:
        try:
            result = sa.analyse(rec)
            text = sa.report(rec, result)
            with open(os.path.join(out, "report.txt"), "w") as f:
                f.write(text + "\n")
            print(text)
            if sa.plot(rec, result, os.path.join(out, "steps.png")):
                print(f"plot: {out}/steps.png")
        except Exception as e:
            log(f"step: the analysis failed ({type(e).__name__}: {e}); the recording is kept")
    return result_code


# --------------------------------------------------------------------------------------------
# sweep: break in loose servos, torque on, for the bench (README "Breaking in a servo")

SWEEP_RECORDING_FILES = ("run.json",)  # what `sweep` writes into --out
SWEEP_MAX_SPEED = 6.0        # rad/s: the sinusoid's peak, amplitude × 2πf; no flag lifts it
SWEEP_MAX_RAMP_SPEED = 1.0   # rad/s: the move to the centre, at most
SWEEP_MIN_RAMP_S = 2.0       # the move to the centre takes at least this long
SWEEP_SETTLE_S = 0.5         # held at the centre after the move there, and after the sweep
SWEEP_SLOW_STALE_S = 5.0     # no `slow` (volts, temperatures) for this long: stop
SWEEP_MAX_MINUTES = 240.0
SWEEP_MAX_TEMP_C = 70.0      # --max-temp may lower the stop, not raise it past this
SWEEP_TICK_S = 0.02          # a cmd every 20 ms, as robotd and `step`


def sweep_joints(text: str) -> list[int]:
    """`--joints 9,7,13`: joint indices in JOINT_IDS order, as `step --joint`."""
    try:
        joints = [int(x) for x in text.split(",") if x.strip()]
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is not a comma-separated list of joint indices")
    if not joints:
        raise argparse.ArgumentTypeError("no joints")
    if len(set(joints)) != len(joints):
        raise argparse.ArgumentTypeError(f"{text!r} names a joint twice")
    bad = [j for j in joints if not 0 <= j < NUM_JOINTS]
    if bad:
        raise argparse.ArgumentTypeError(f"joints {bad} are not 0..{NUM_JOINTS - 1}")
    return joints


def sweep_range_problem(centre: float, amplitude: float, window: float) -> str | None:
    """Why the sweep's path, centre ± amplitude, comes too close to ±π, or None. The joint may
    stray `window` beyond the path before the run stops, and travel STEP_WRAP_GUARD more before
    torque off lands (as `step`'s start guard, `step_start_problem`): all of it short of the wrap."""
    limit = wrap_limit(window)
    if abs(centre) + amplitude <= limit:
        return None
    return (f"centre {centre:+g} ± amplitude {amplitude:g} reaches {abs(centre) + amplitude:.3f} rad, "
            f"too close to ±π, where the encoder wraps between 0 and 4095: |centre| + amplitude "
            f"must be at most π − window {window:g} − {STEP_WRAP_GUARD:g} = {limit:.3f} rad")


def sweep_far_side_problem(joint: int, q: float, centre: float, when: str = "starts") -> str | None:
    """Why the move from `q` to the centre is refused: the short way round crosses ±π. The move
    itself is a straight line in angle and never crosses the wrap, but it would then go the long
    way, more than half a turn, which is not what the owner expects to see."""
    if abs(q - centre) <= math.pi:
        return None
    return (f"joint {joint} {when} at {q:+.4f} rad, on the far side of ±π from the centre "
            f"{centre:+g}: the short way there crosses the encoder's wrap. With torque off, turn the "
            f"horn by hand to the centre's side (`watch --joint {joint}` shows it) and run sweep again")


def sweep_ramp_seconds(starts, centre: float, speed: float) -> float:
    """How long the move to the centre takes: every joint together, none faster than `speed`."""
    far = max((abs(centre - q) for q in starts), default=0.0)
    return max(SWEEP_MIN_RAMP_S, far / speed)


def sweep_ramp_target(q0: float, centre: float, t: float, seconds: float) -> float:
    """The straight line from `q0` to the centre over `seconds`: constant speed, |centre − q0| /
    seconds, at most --ramp-speed."""
    f = min(1.0, max(0.0, t / seconds))
    return q0 + (centre - q0) * f


def sweep_envelope(t: float, seconds: float, ramp: float) -> float:
    """The amplitude's share at `t` into a sweep of `seconds`: 0 → 1 over the first `ramp`,
    1 → 0 over the last."""
    return max(0.0, min(1.0, t / ramp, (seconds - t) / ramp))


def sweep_target(t: float, args) -> float:
    """The sweep's target at `t` s into it: centre + envelope × amplitude × sin(2πft). It starts
    and ends at the centre, and never leaves centre ± amplitude."""
    seconds = args.minutes * 60.0
    env = sweep_envelope(t, seconds, args.ramp_seconds)
    return args.centre + env * args.amplitude * math.sin(2 * math.pi * args.freq * min(t, seconds))


def sweep_check_args(args) -> str | None:
    """Why these arguments are refused, or None."""
    if not 0 < args.amplitude:
        return "--amplitude must be above 0"
    if not 0 < args.freq:
        return "--freq must be above 0"
    peak = args.amplitude * 2 * math.pi * args.freq
    if peak > SWEEP_MAX_SPEED:
        return (f"amplitude {args.amplitude:g} rad at {args.freq:g} Hz peaks at {peak:.2f} rad/s, above "
                f"{SWEEP_MAX_SPEED:g}")
    if not 0.1 <= args.window <= STEP_MAX_WINDOW:
        return f"--window must be 0.1..{STEP_MAX_WINDOW} rad"
    why = sweep_range_problem(args.centre, args.amplitude, args.window)
    if why:
        return why
    if not 0 < args.minutes <= SWEEP_MAX_MINUTES:
        return f"--minutes must be above 0 and at most {SWEEP_MAX_MINUTES:g}"
    if not 1.0 <= args.ramp_seconds or 2 * args.ramp_seconds > args.minutes * 60.0:
        return "--ramp-seconds must be at least 1, and the ramp in and out fit in --minutes"
    if not 0 < args.ramp_speed <= SWEEP_MAX_RAMP_SPEED:
        return f"--ramp-speed must be above 0 and at most {SWEEP_MAX_RAMP_SPEED:g} rad/s"
    if not 1 <= args.kp <= STEP_MAX_KP:
        return f"--kp must be 1..{STEP_MAX_KP}"
    if not 0 < args.pwm <= GOAL_PWM_MAX:
        return f"--pwm must be 1..{GOAL_PWM_MAX}"
    if args.pwm > STEP_PWM_SOFT_MAX and not args.allow_pwm_above_500:
        return f"--pwm {args.pwm} is above {STEP_PWM_SOFT_MAX}: add --allow-pwm-above-500 to mean it"
    if not args.max_error > 0:
        return "--max-error must be above 0"
    if args.error_window * args.freq < 1.0:
        return "--error-window must cover at least one period, 1 / --freq"
    if not 0 < args.max_temp <= SWEEP_MAX_TEMP_C:
        return f"--max-temp must be above 0 and at most {SWEEP_MAX_TEMP_C:g} °C"
    if not STEP_VOLTS[0] <= args.min_volts < STEP_VOLTS[1]:
        return f"--min-volts must be {STEP_VOLTS[0]}..{STEP_VOLTS[1]} V"
    if not args.every > 0 or not args.sample > 0:
        return "--every and --sample must be above 0"
    return None


def run_sweep(args) -> int:
    """Break in loose servos: several joints swept together, a sinusoid about a centre, for
    minutes. `step`'s guards throughout (they share the session, the checks before the prompt,
    the prompt, the read-back and the confirmed torque off); then, after torque on, a move to the
    centre at a bounded speed, the amplitude ramped in, the sweep, the amplitude ramped out, torque
    off. It stops, torque off first, on anything it can see going wrong. If this process dies or
    the link drops, the board's watchdog turns torque off STEP_LIMP_MS after the last cmd."""
    if not args.i_am_at_the_bench:
        log("sweep: refused. This enables torque on servos. Run it at the bench, horns free and "
            "nothing attached, with the supply current-limited, and add --i-am-at-the-bench.")
        return 2
    why = sweep_check_args(args)
    if why:
        log(f"sweep: refused: {why}")
        return 2
    out = args.out or time.strftime("sweep-%Y%m%d-%H%M%S")
    held = recording_held(out, SWEEP_RECORDING_FILES)
    if held:
        log(f"sweep: refused: {out} already holds a recording ({', '.join(held)}); give a new --out")
        return 2
    import step_analysis as sa
    joints = args.joints
    mask = joints_mask(joints)
    jt = joints_text(joints)
    c, amp = args.centre, args.amplitude
    seconds = args.minutes * 60.0
    limit = sa.torque_limit_from_pwm(args.pwm)
    p = sa.kp_from_xl330(args.kp)
    stop_on_signals()

    opened = open_bench_session(args, joints, "sweep")
    if opened is None:
        return 1
    h, board = opened

    problems, st, latest = bench_preflight(h, joints, (args.min_volts, STEP_VOLTS[1]), args.max_temp)
    starts = {}
    if latest is not None:
        for j in joints:
            q = float(latest["positions"][j])
            starts[j] = q
            why = (step_start_problem(j, q, args.window, tool="sweep")
                   or sweep_far_side_problem(j, q, c))
            if why:
                problems.append(why)
    if problems:
        for msg in problems:
            log(f"sweep: refused: {msg}")
        return 1
    slow = st["slow"]
    volts = slow.get("volts")
    temps = slow.get("temps_c") or [0] * NUM_JOINTS
    pose = [float(x) for x in latest["positions"]]
    ramp_s = sweep_ramp_seconds(starts.values(), c, args.ramp_speed)
    peak = amp * 2 * math.pi * args.freq

    print(f"sweep plan, {jt} (servos {', '.join(str(JOINT_IDS[j]) for j in joints)}), supply {volts} V:")
    for j in joints:
        print(f"  joint {j} (servo {JOINT_IDS[j]}): at {starts[j]:+.4f} rad, {temps[j]} °C")
    print(f"  kp {args.kp} → P {p}; pwm {args.pwm} → torque limit {limit / 10:.1f} %; D 0")
    print(f"  torque on where they are, {ramp_s:.1f} s to the centre {c:+g} rad (at most "
          f"{args.ramp_speed:g} rad/s), then {args.minutes:g} min of ±{amp:g} rad at {args.freq:g} Hz "
          f"(peak {peak:.2f} rad/s; path {c - amp:+.3f}..{c + amp:+.3f} rad), the amplitude ramped "
          f"in and out over {args.ramp_seconds:g} s")
    print(f"  stop beyond {args.window:g} rad of the path, on a mean tracking error above "
          f"{args.max_error:g} rad over {args.error_window:g} s, hw bits, {args.max_temp:g} °C, supply "
          f"below {args.min_volts:g} V, a watchdog step, torque off unasked, a restart, "
          f"{STEP_FRAME_GAP_S:g} s without a frame or {SWEEP_SLOW_STALE_S:g} s without a `slow`")
    print(f"  torque off at the end, on any stop and on Ctrl-C; if this process dies, the board "
          f"goes limp {STEP_LIMP_MS} ms after the last cmd")
    if not confirm_torque_on("sweep"):
        return 1

    begun = time.monotonic()
    started_wall = time.strftime("%Y-%m-%d %H:%M:%S")
    hellos_before = len(h.hellos)
    lo = {j: min(starts[j], c - amp) for j in joints}
    hi = {j: max(starts[j], c + amp) for j in joints}
    mon = {
        "torque_on": False, "on_since": 0.0, "read_on_at": None, "holds": 0,
        "seen": len(h.states), "sent": {}, "last_slow_t": time.monotonic(),
        "volts": volts, "temps": {j: temps[j] for j in joints},
        "err": {j: [] for j in joints},            # (t, |error|) over the error window
        "judge_from": None,                        # tracking is judged from here on
        "bucket": {j: {"err": [], "cur": []} for j in joints},  # since the last sample
        "report": {j: {"err": 0.0, "cur": []} for j in joints},  # since the last progress line
        "q": dict(starts), "phase": "gain, torque off", "envelope": 0.0,
    }
    samples = []
    readback = {}

    def judge(t, s):
        """One frame, every frame (a `slow` or an `hw` must not be skipped)."""
        if not isinstance(s, dict) or "positions" not in s:
            return
        phase = mon["phase"]
        for j in joints:
            q = float(s["positions"][j])
            mon["q"][j] = q
            # Before torque on a horn turned by hand is checked once, just before (`is now`).
            if mon["torque_on"] and not lo[j] - args.window <= q <= hi[j] + args.window:
                raise StepAbort(f"joint {j} at {q:+.4f} rad, beyond {args.window:g} rad of its path "
                                f"{lo[j]:+.3f}..{hi[j]:+.3f} ({phase})")
        wd = s.get("watchdog")
        mon["holds"] = mon["holds"] + 1 if mon["torque_on"] and wd == "hold" else 0
        if mon["torque_on"] and (wd == "limp" or mon["holds"] >= 3):
            raise StepAbort(f"board watchdog {wd} ({phase}): cmds are not reaching it")
        hw = s.get("hw")
        if hw:
            bad = {j: hw[j] for j in joints if hw[j]}
            if bad:
                raise StepAbort("hardware error bits " + ", ".join(
                    f"joint {j} {b:#04x}" for j, b in bad.items()) + f" ({phase})")
        sl = s.get("slow")
        if isinstance(sl, dict):
            mon["last_slow_t"] = t
            v = sl.get("volts")
            if isinstance(v, (int, float)):
                mon["volts"] = v
                if v < args.min_volts:
                    raise StepAbort(f"supply {v} V, below {args.min_volts:g} V ({phase})")
            for j in joints:
                temp = (sl.get("temps_c") or [0] * NUM_JOINTS)[j]
                mon["temps"][j] = temp
                if temp >= args.max_temp:
                    raise StepAbort(f"joint {j} at {temp} °C, at or above {args.max_temp:g} ({phase})")
            tr = sl.get("torque_read")
            if mon["read_on_at"] is not None and t > mon["read_on_at"] and tr is not None \
                    and tr & mask != mask:
                off = [j for j in joints if not tr >> j & 1]
                raise StepAbort(f"{joints_text(off)} read torque off from the servo, unasked "
                                f"(a servo reset?) ({phase})")
        # A frame that left before torque on reached the board still says off: judge only those
        # received 0.1 s after the first torque-on cmd.
        if mon["torque_on"] and t > mon["on_since"] + 0.1 and s.get("torque") is False:
            raise StepAbort(f"the board reports torque off ({phase})")
        cur = s.get("currents_ma")
        for j in joints:
            if cur is not None:
                mon["bucket"][j]["cur"].append(abs(cur[j]))
                mon["report"][j]["cur"].append(abs(cur[j]))
        # Tracking: against the target of the cmd this frame says it applied, so the link's lag
        # is not counted as the servo's.
        sent = mon["sent"].get(s.get("applied"))
        if sent is None or mon["judge_from"] is None:
            return
        for j in joints:
            e = abs(mon["q"][j] - sent[j])
            mon["bucket"][j]["err"].append(e)
            mon["report"][j]["err"] = max(mon["report"][j]["err"], e)
            errs = mon["err"][j]
            errs.append((t, e))
            while errs and errs[0][0] < t - args.error_window:
                errs.pop(0)
            if t - mon["judge_from"] >= args.error_window:
                mean = sum(x for _, x in errs) / len(errs)
                if mean > args.max_error:
                    raise StepAbort(f"joint {j} does not follow: mean tracking error {mean:.3f} rad "
                                    f"over {args.error_window:g} s, above {args.max_error:g} (jammed?) "
                                    f"({phase})")

    def check():
        """Every frame received since the last call, and the link's health."""
        if h.closed:
            raise StepAbort("the link closed")
        now = time.monotonic()
        with h.cv:
            fresh = h.states[mon["seen"]:]
            last_t = h.states[-1][0] if h.states else 0.0
            # A long run keeps only what the next call and torque off need.
            if len(h.states) > 2000:
                del h.states[:len(h.states) - 1000]
            mon["seen"] = len(h.states)
            restarted = len(h.hellos) > hellos_before
        if now - last_t > STEP_FRAME_GAP_S:
            raise StepAbort(f"no frame for {STEP_FRAME_GAP_S:g} s")
        if restarted:
            raise StepAbort("the co-processor restarted (an unprompted hello)")
        for t, s in fresh:
            judge(t, s)
        if now - mon["last_slow_t"] > SWEEP_SLOW_STALE_S:
            raise StepAbort(f"no `slow` for {SWEEP_SLOW_STALE_S:g} s: supply and temperatures unknown")

    def targets_for(t_fn, t):
        x = list(pose)
        for j in joints:
            x[j] = t_fn(j, t)
        return x

    def sample(now, elapsed_sweep):
        rec = {"t": round(now - begun, 3), "phase": mon["phase"],
               "amplitude": round(mon["envelope"] * amp, 4), "volts": mon["volts"], "joints": {}}
        for j in joints:
            b = mon["bucket"][j]
            rec["joints"][str(j)] = {
                "q": round(mon["q"][j], 4), "temp_c": mon["temps"][j],
                "current_ma": round(sum(b["cur"]) / len(b["cur"]), 1) if b["cur"] else None,
                "err_max": round(max(b["err"]), 4) if b["err"] else None,
                "err_mean": round(sum(b["err"]) / len(b["err"]), 4) if b["err"] else None,
            }
            b["err"], b["cur"] = [], []
        samples.append(rec)

    def progress(elapsed):
        parts = []
        for j in joints:
            r = mon["report"][j]
            cur = f" {sum(r['cur']) / len(r['cur']):.0f} mA" if r["cur"] else ""
            parts.append(f"j{j} {mon['temps'][j]} °C{cur} err≤{r['err']:.2f}")
            mon["report"][j] = {"err": 0.0, "cur": []}
        print(f"sweep: {elapsed:5.0f} s of {seconds:g}, ±{mon['envelope'] * amp:.2f} rad | "
              + " | ".join(parts) + f" | {mon['volts']} V", flush=True)

    clock = {"next_sample": begun + args.sample, "next_report": None}

    def drive(duration, t_fn, torque, phase, kp=None, pwm=None, sweeping=False):
        """cmds every 20 ms for `duration`, the targets t_fn(joint, t) at t s into it, checking
        every frame; a sample every --sample s, and while sweeping a line every --every s."""
        mon["phase"] = phase
        t0 = time.monotonic()
        nxt = t0
        while True:
            now = time.monotonic()
            t = now - t0
            if t >= duration:
                break
            targets = targets_for(t_fn, t)
            rid, _ = h.cmd(targets=targets, kp=kp, torque=torque, pwm=pwm)
            kp = pwm = None  # sent once; null after is "leave it"
            mon["sent"][rid] = {j: targets[j] for j in joints}
            mon["sent"].pop(rid - 200, None)
            if sweeping:
                mon["envelope"] = sweep_envelope(t, seconds, args.ramp_seconds)
            check()
            if now >= clock["next_sample"]:
                clock["next_sample"] += args.sample
                sample(now, t)
            if sweeping:
                if clock["next_report"] is None:
                    clock["next_report"] = now + args.every
                elif now >= clock["next_report"]:
                    clock["next_report"] += args.every
                    progress(t)
            nxt += SWEEP_TICK_S
            time.sleep(max(0.0, nxt - time.monotonic()))

    hold = lambda j, t: pose[j]  # noqa: E731

    result_code = 0
    stop = None
    completed = False
    swept = 0.0
    try:
        # 1. Gain and cap, torque still off: nothing moves, and they are read back first.
        drive(0.5, hold, False, "gain, torque off", kp=args.kp, pwm=args.pwm)
        readback = bench_readback(h, mask, p, limit,
                                  lambda s: drive(s, hold, False, "gain, torque off"))
        # 2. Torque on, holding where they are; the horns may have been turned since the prompt.
        latest = h.latest()
        pose = [float(x) for x in latest["positions"]]
        for j in joints:
            why = (step_start_problem(j, pose[j], args.window, "is now", tool="sweep")
                   or sweep_far_side_problem(j, pose[j], c, "is now"))
            if why:
                raise StepAbort(why)
            starts[j] = pose[j]
            lo[j], hi[j] = min(pose[j], c - amp), max(pose[j], c + amp)
        ramp_s = sweep_ramp_seconds(starts.values(), c, args.ramp_speed)
        mon["torque_on"] = True
        mon["on_since"] = time.monotonic()
        print("sweep: torque on, holding " + ", ".join(f"joint {j} at {pose[j]:+.4f}" for j in joints),
              flush=True)
        t_end = time.monotonic() + 2.5
        while not reads_torque_on(h, mask, mon["on_since"]):
            if time.monotonic() >= t_end:
                raise StepAbort("the servos do not read torque on")
            drive(0.1, hold, True, "torque on")
        with h.cv:
            mon["read_on_at"] = max((t for t, s in h.states if isinstance(s, dict)
                                     and (s.get("slow") or {}).get("torque_read", 0) & mask == mask),
                                    default=time.monotonic())
        mon["judge_from"] = time.monotonic()
        # 3. To the centre, every joint together, none faster than --ramp-speed; settle there.
        print(f"sweep: to the centre {c:+g} rad over {ramp_s:.1f} s", flush=True)
        drive(ramp_s, lambda j, t: sweep_ramp_target(starts[j], c, t, ramp_s), True, "to the centre")
        drive(SWEEP_SETTLE_S, lambda j, t: c, True, "at the centre")
        # 4. The sweep: the amplitude in, held, out.
        print(f"sweep: sweeping ±{amp:g} rad at {args.freq:g} Hz for {args.minutes:g} min", flush=True)
        sweep_t0 = time.monotonic()
        try:
            drive(seconds, lambda j, t: sweep_target(t, args), True, "sweep", sweeping=True)
        finally:
            swept = time.monotonic() - sweep_t0
        mon["envelope"] = 0.0
        drive(SWEEP_SETTLE_S, lambda j, t: c, True, "at the centre, after")
        completed = True
        stop = "completed"
    except StepAbort as e:
        stop = str(e)
        log(f"sweep: STOP: {e}")
        result_code = 1
    except KeyboardInterrupt:
        stop = "interrupted"
        log("sweep: interrupted")
        result_code = 130
    except Exception as e:  # anything: torque off first, then the traceback
        stop = f"{type(e).__name__}: {e}"
        log(f"sweep: ERROR: {stop}")
        result_code = 1
    finally:
        ignore_stop_signals()
        off = bench_torque_off(h, mask, pose, "sweep")
        if not off:
            result_code = result_code or 1

    rec = {"format": "microduck-sweep/1",
           "meta": {"joints": joints, "servo_ids": [JOINT_IDS[j] for j in joints],
                    "firmware": board["firmware"], "protocol": board["protocol"],
                    "bus_driver": board["driver"],
                    "session": {"present": board["present"], "writable": True},
                    "start": {str(j): starts[j] for j in joints},
                    "temp_c": {str(j): temps[j] for j in joints}, "volts": volts,
                    "centre": c, "amplitude": amp, "freq": args.freq, "minutes": args.minutes,
                    "ramp_seconds": args.ramp_seconds, "ramp_speed": args.ramp_speed,
                    "to_centre_seconds": ramp_s, "kp": args.kp, "p": p, "pwm": args.pwm,
                    "torque_limit": limit, "readback": readback, "window": args.window,
                    "max_error": args.max_error, "error_window": args.error_window,
                    "max_temp": args.max_temp, "min_volts": args.min_volts,
                    "sample_seconds": args.sample, "watchdog_limp_ms": STEP_LIMP_MS,
                    "started": started_wall, "ended": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "swept_seconds": round(swept, 1), "stop": stop, "completed": completed,
                    "torque_off_confirmed": off},
           "samples": samples}
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "run.json"), "w") as f:
        json.dump(rec, f, indent=1)
    print(f"sweep: {stop}; {swept:.0f} s swept, {len(samples)} samples → {out}/run.json", flush=True)
    return result_code


def finish(ok: Report, h: Host) -> int:
    if h.hellos:
        print(f"NOTE heard {len(h.hellos)} unprompted hello(s) during the run: the co-processor started or restarted")
    if h.garbled:
        print(f"NOTE {h.garbled} lines from the co-processor were not JSON")
    print(f"{'FAILED' if ok.failed else 'PASSED'}: {ok.failed} check(s) failed")
    return 1 if ok.failed else 0


def joint_mask(text: str) -> int:
    """A `--present` mask: a bit per joint in JOINT_IDS order, decimal or 0x…."""
    try:
        mask = int(text, 0)
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is not an integer (e.g. 0x1000)")
    if not 0 <= mask <= ALL_JOINTS:
        raise argparse.ArgumentTypeError(f"{text} is not a mask of the {NUM_JOINTS} joints (0..0x7fff)")
    return mask


def add_session_args(p, write: bool = False):
    """The session a subcommand's hello asks for (protocol 6, coproc.md §3.1.1)."""
    p.add_argument("--present", type=joint_mask,
                   help="narrow the session to these joints, a bit per joint in JOINT_IDS order "
                        "(e.g. 0x1000 for joint 12); a subset of the build's. Default: the build's")
    if write:
        p.add_argument("--write", action="store_true",
                       help="ask for a writable session (torque, goals, gain); without it the "
                            "session is read-only and the checks expect the refusals")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="mode", required=True)
    f = sub.add_parser("fake", help="a fake co-processor on a pty; prints the pty's path")
    f.add_argument("--link", help="also make this path a symlink to the pty")
    f.add_argument("--rate", type=float, default=50.0, help="state frames a second (default 50)")
    f.add_argument("--servo-model", choices=("feetech", "luwu"),
                   help="every joint a simulated HD-1910 on a free horn (step_analysis.py's BAM M6 "
                        "with that parameter set), for dry-running `step`")
    f.add_argument("--servo-scale", type=float, default=1.0,
                   help="with --servo-model: the servo's gain relative to the set's (0.5: as kp/256)")
    f.add_argument("--present", type=joint_mask, default=ALL_JOINTS,
                   help="the build's joints, a bit per joint (as COPROC_FEETECH_PRESENT; default 0x7FFF)")
    f.add_argument("--read-only", action="store_true",
                   help="a build compiled read-only (as COPROC_FEETECH_READ_ONLY=1): no session writes")
    c = sub.add_parser("check", help="check a co-processor against the protocol")
    c.add_argument("--port", help="the co-processor's serial port; omitted, a fake is started and checked")
    c.add_argument("--baud", type=int, default=1_000_000, help="serial speed (USB CDC ignores it)")
    c.add_argument("--min-rate", type=float, default=50.0, help="minimum state rate, Hz (§3.3.1: 50)")
    c.add_argument("--window", type=float, default=2.0, help="seconds of stream to measure")
    c.add_argument("--slack-ms", type=float, default=40.0,
                   help="watchdog timing tolerance beyond one state period, for the link's latency")
    c.add_argument("--move", action="store_true",
                   help="also check the latch by moving joint 0 (put a real robot on a stand)")
    c.add_argument("--nudge", type=float, default=0.05, help="rad joint 0 is moved by --move")
    c.add_argument("--skip-watchdog", action="store_true", help="skip the checks that enable torque")
    add_session_args(c, write=True)
    c.add_argument("--skip-overlong", action="store_true",
                   help="skip the over-long line (4 KB in one write): on the board its USB receive "
                        "interrupts hold the loop for milliseconds, which the IMU's since-boot "
                        "read_max_us, missed and drdy_mismatch then show (coproc.md §6.6)")
    st = sub.add_parser("stats", help="print the link counters a co-processor reports in its hello result")
    st.add_argument("--port", required=True)
    st.add_argument("--baud", type=int, default=1_000_000)
    st.add_argument("--seconds", type=float, default=0.0,
                    help="read the counters, wait this long, read them again and report the run's")
    st.add_argument("--stream", action="store_true",
                    help="with --seconds: send robotd's cmd traffic (50 Hz, torque untouched) "
                         "meanwhile, instead of only listening")
    w = sub.add_parser("watch", help="listen only: one joint's angle, speed, current, volts, "
                                     "temperature and hw (or with --imu the IMU), a few times a "
                                     "second; sends no cmd")
    w.add_argument("--port", required=True)
    w.add_argument("--baud", type=int, default=1_000_000)
    w.add_argument("--joint", type=int, default=0, help="index in JOINT_NAMES order (0..14)")
    w.add_argument("--seconds", type=float, default=30.0)
    w.add_argument("--every", type=float, default=0.2, help="seconds between lines")
    w.add_argument("--imu", action="store_true",
                   help="the IMU instead of a joint: gyro, gravity, roll/pitch/yaw, imu_ready")
    w.add_argument("--open-session", action="store_true",
                   help="if the board's session does not read --joint (a `step` leaves one on its "
                        "own joint), send a read-only hello for that joint alone; a changed session "
                        "turns torque off, and it is refused while torque is on")
    ag = sub.add_parser("ages", help="the board's age_us over a run, and frame regularity (firmware 0.14)")
    ag.add_argument("--port", required=True)
    ag.add_argument("--baud", type=int, default=1_000_000)
    ag.add_argument("--seconds", type=float, default=30.0)
    ag.add_argument("--stream", action="store_true",
                    help="send robotd's cmd every 20 ms (torque null, no targets) and measure the round trip")
    add_session_args(ag)
    sr = sub.add_parser("stress", help="robotd's cmd traffic, with bursts; every refusal is a damaged line")
    sr.add_argument("--port", required=True)
    sr.add_argument("--baud", type=int, default=1_000_000)
    sr.add_argument("--seconds", type=float, default=30.0)
    sr.add_argument("--burst", type=int, default=5,
                    help="cmds sent back to back once a second (0: none)")
    add_session_args(sr)
    b = sub.add_parser("bench", help="stats, stress, stats on one port, summarised on one line "
                                     "(firmware, refused, rx_size_fixed, peaks)")
    b.add_argument("--port", required=True)
    b.add_argument("--baud", type=int, default=1_000_000)
    b.add_argument("--seconds", type=float, default=30.0)
    b.add_argument("--burst", type=int, default=5, help="as for stress")
    b.add_argument("--json", action="store_true", help="the row as one JSON object")
    add_session_args(b)
    sp = sub.add_parser("step", help="TORQUE ON: one joint's step response at a few kp, recorded "
                                     "and analysed (README step 5; needs --i-am-at-the-bench)")
    sp.add_argument("--port", required=True)
    sp.add_argument("--baud", type=int, default=1_000_000)
    sp.add_argument("--joint", type=int, required=True, help="index in JOINT_NAMES order (0..14)")
    sp.add_argument("--i-am-at-the-bench", action="store_true",
                    help="required: you are at the servo, horn free, supply current-limited")
    sp.add_argument("--kp", type=int, nargs="+", default=[50, 100, 200],
                    help=f"robotd's XL330-unit gains to step at, each 1..{STEP_MAX_KP} (default 50 100 200)")
    sp.add_argument("--pwm", type=int, default=300,
                    help=f"duty cap out of 885 (default 300: torque limit 33.9 %%); above "
                         f"{STEP_PWM_SOFT_MAX} only with --allow-pwm-above-500")
    sp.add_argument("--allow-pwm-above-500", action="store_true")
    sp.add_argument("--amplitude", type=float, default=0.05,
                    help=f"rad of the small steps (default 0.05; at most {STEP_MAX_AMPLITUDE})")
    sp.add_argument("--large-steps", action="store_true", help="also steps of 0.1 and 0.2 rad")
    sp.add_argument("--window", type=float, default=0.35,
                    help=f"abort beyond this many rad of the start pose (at most {STEP_MAX_WINDOW})")
    sp.add_argument("--still", type=float, default=0.03,
                    help="abort if torque on or the hold moves the joint more than this, rad")
    sp.add_argument("--hold", type=float, default=1.0, help="seconds per step (0.3..5)")
    sp.add_argument("--out", help="directory for run.json, frames.csv, report.txt (default step-DATE)")
    sp.add_argument("--no-analysis", action="store_true", help="record only")
    sp.add_argument("--allow-fake", action="store_true",
                    help="dry run against a fake bus (`fake --servo-model`)")
    sw = sub.add_parser("sweep", help="TORQUE ON: break in loose servos, a sinusoid on several joints "
                                      "for minutes (README \"Breaking in a servo\"; needs "
                                      "--i-am-at-the-bench)")
    sw.add_argument("--port", required=True)
    sw.add_argument("--baud", type=int, default=1_000_000)
    sw.add_argument("--joints", type=sweep_joints, required=True,
                    help="indices in JOINT_NAMES order, comma-separated (e.g. 9,7,13: servos 34, 32, 13)")
    sw.add_argument("--i-am-at-the-bench", action="store_true",
                    help="required: you are at the servos, horns free, supply current-limited")
    sw.add_argument("--centre", "--center", type=float, default=0.0,
                    help="rad the sinusoid is about (default 0)")
    sw.add_argument("--amplitude", type=float, default=1.5,
                    help="rad either side of the centre (default 1.5); |centre| + amplitude at most "
                         "π − --window − 0.1")
    sw.add_argument("--freq", type=float, default=0.5,
                    help=f"Hz (default 0.5); amplitude × 2π × freq at most {SWEEP_MAX_SPEED:g} rad/s")
    sw.add_argument("--minutes", type=float, default=15.0,
                    help="of sweeping, the ramps included (default 15)")
    sw.add_argument("--ramp-seconds", type=float, default=5.0,
                    help="the amplitude ramps in and out over this many s (default 5)")
    sw.add_argument("--ramp-speed", type=float, default=0.5,
                    help=f"rad/s of the move to the centre after torque on, at most "
                         f"{SWEEP_MAX_RAMP_SPEED:g} (default 0.5; it takes at least {SWEEP_MIN_RAMP_S:g} s)")
    sw.add_argument("--kp", type=int, default=200,
                    help=f"robotd's XL330-unit gain, 1..{STEP_MAX_KP} (default 200: P 7, step's highest)")
    sw.add_argument("--pwm", type=int, default=300,
                    help=f"duty cap out of 885 (default 300: torque limit 33.9 %%); above "
                         f"{STEP_PWM_SOFT_MAX} only with --allow-pwm-above-500")
    sw.add_argument("--allow-pwm-above-500", action="store_true")
    sw.add_argument("--window", type=float, default=0.4,
                    help=f"stop when a joint is this many rad beyond its path (0.1..{STEP_MAX_WINDOW}, "
                         "default 0.4)")
    sw.add_argument("--max-error", type=float, default=0.5,
                    help="stop when a joint's mean tracking error over --error-window exceeds this, "
                         "rad (default 0.5: a jammed servo)")
    sw.add_argument("--error-window", type=float, default=2.0,
                    help="s the tracking error is averaged over, at least one period (default 2)")
    sw.add_argument("--max-temp", type=float, default=60.0,
                    help=f"stop when a joint reaches this, °C (default 60, at most {SWEEP_MAX_TEMP_C:g})")
    sw.add_argument("--min-volts", type=float, default=6.6,
                    help="stop when the supply drops below this, V (default 6.6)")
    sw.add_argument("--every", type=float, default=10.0, help="s between progress lines (default 10)")
    sw.add_argument("--sample", type=float, default=1.0,
                    help="s between the run record's samples (default 1)")
    sw.add_argument("--out", help="directory for run.json (default sweep-DATE)")
    sw.add_argument("--allow-fake", action="store_true",
                    help="dry run against a fake bus (`fake --servo-model`)")
    args = ap.parse_args()

    if args.mode == "step":
        return run_step(args)  # handles Ctrl-C itself: torque off first, then exit 130
    if args.mode == "sweep":
        return run_sweep(args)  # the same
    quiet = {"bench": run_bench, "stats": run_stats, "watch": run_watch, "ages": run_ages,
             "stress": run_stress}
    if args.mode in quiet:
        # Listen-only or torque-untouched: Ctrl-C is the normal way to stop them, and ends quietly.
        try:
            return quiet[args.mode](args)
        except KeyboardInterrupt:
            print(f"{args.mode}: interrupted", file=sys.stderr)
            return 130

    if args.mode == "fake":
        run_fake(args)
        return 0
    if args.port:
        return run_check(args)
    proc = subprocess.Popen([sys.executable, os.path.abspath(__file__), "fake"], stdout=subprocess.PIPE,
                            text=True)
    try:
        args.port = proc.stdout.readline().strip()
        print(f"checking a fake co-processor at {args.port}", flush=True)
        return run_check(args)
    finally:
        proc.terminate()
        proc.wait()


if __name__ == "__main__":
    sys.exit(main())
