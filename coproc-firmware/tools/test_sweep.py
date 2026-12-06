"""Tests for `coproc_tool.py sweep` (README "Breaking in a servo"): its planning on its own, and the
whole run against `coproc_tool.py fake --servo-model feetech`, with faults injected into the fake.
Nothing here opens a real serial port.

    python3 -m unittest coproc-firmware/tools/test_sweep.py      (from the repository root)
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import coproc_tool as ct  # noqa: E402

TOOL = os.path.join(HERE, "coproc_tool.py")
JOINTS = "9,7,13"


def args(**kw):
    a = dict(centre=0.0, amplitude=1.5, freq=0.5, minutes=15.0, ramp_seconds=5.0, ramp_speed=0.5,
             kp=200, pwm=300, allow_pwm_above_500=False, window=0.4, max_error=0.5, error_window=2.0,
             max_temp=60.0, min_volts=6.6, every=10.0, sample=1.0)
    a.update(kw)
    return argparse.Namespace(**a)


class Planning(unittest.TestCase):
    def test_the_defaults_are_accepted(self):
        self.assertIsNone(ct.sweep_check_args(args()))

    def test_the_path_stays_short_of_the_wrap(self):
        # π − window 0.4 − guard 0.1 = 2.642 rad: |centre| + amplitude may reach it, not pass it.
        self.assertAlmostEqual(ct.wrap_limit(0.4), math.pi - 0.5)
        self.assertIsNone(ct.sweep_range_problem(0.0, 2.64, 0.4))
        self.assertIsNone(ct.sweep_range_problem(-1.1, 1.5, 0.4))
        for centre, amp, window in ((0.0, 2.65, 0.4), (1.2, 1.5, 0.4), (-1.2, 1.5, 0.4),
                                    (0.0, 2.6, 0.5)):
            why = ct.sweep_range_problem(centre, amp, window)
            self.assertIsNotNone(why, (centre, amp, window))
            self.assertIn("too close to ±π", why)
        self.assertIn("2.642 rad", ct.sweep_range_problem(1.2, 1.5, 0.4))
        self.assertIsNotNone(ct.sweep_check_args(args(centre=1.2)))

    def test_caps(self):
        for kw in (dict(amplitude=2.0), dict(freq=0.7),  # above 6 rad/s at the peak
                   dict(ramp_speed=1.5), dict(ramp_speed=0), dict(kp=301), dict(pwm=501),
                   dict(window=0.6), dict(window=0.05), dict(max_temp=75), dict(min_volts=5.5),
                   dict(error_window=1.0), dict(minutes=0.1, ramp_seconds=4), dict(ramp_seconds=0.5),
                   dict(minutes=0), dict(max_error=0), dict(amplitude=0), dict(freq=0)):
            self.assertIsNotNone(ct.sweep_check_args(args(**kw)), kw)
        self.assertIsNone(ct.sweep_check_args(args(pwm=600, allow_pwm_above_500=True)))
        self.assertIsNone(ct.sweep_check_args(args(amplitude=2.6, freq=0.25, error_window=4.0)))

    def test_joints_are_indices(self):
        self.assertEqual(ct.sweep_joints("9,7,13"), [9, 7, 13])
        for bad in ("", "9,9", "15", "-1", "a"):
            with self.assertRaises(argparse.ArgumentTypeError, msg=bad):
                ct.sweep_joints(bad)

    def test_the_far_side_of_the_wrap(self):
        self.assertIsNone(ct.sweep_far_side_problem(9, 2.6, 0.0))
        self.assertIsNone(ct.sweep_far_side_problem(9, -2.6, 0.5))
        why = ct.sweep_far_side_problem(9, 2.6, -0.6)
        self.assertIn("far side of ±π", why)
        self.assertIn("turn the horn by hand", why)

    def test_the_move_to_the_centre_is_slow_and_straight(self):
        self.assertEqual(ct.sweep_ramp_seconds([0.0, 0.1], 0.0, 0.5), ct.SWEEP_MIN_RAMP_S)
        self.assertAlmostEqual(ct.sweep_ramp_seconds([2.5, -0.3], 0.0, 0.5), 5.0)
        starts = [2.5, -0.3, 1.0]
        T = ct.sweep_ramp_seconds(starts, 0.0, 0.5)
        dt = 0.001
        for q0 in starts:
            path = [ct.sweep_ramp_target(q0, 0.0, i * dt, T) for i in range(int(T / dt) + 10)]
            speed = max(abs(b - a) for a, b in zip(path, path[1:])) / dt
            self.assertLessEqual(speed, 0.5 + 1e-9)
            self.assertEqual(path[0], q0)
            self.assertEqual(path[-1], 0.0)
            # A straight line between two angles inside ±π never reaches ±π.
            self.assertLessEqual(max(abs(x) for x in path), abs(q0))

    def test_the_sweep_ramps_in_and_out_and_stays_on_its_path(self):
        a = args(minutes=1.0, ramp_seconds=5.0, centre=0.3)
        seconds = 60.0
        ts = [i * 0.01 for i in range(int(seconds / 0.01) + 1)]
        xs = [ct.sweep_target(t, a) for t in ts]
        self.assertAlmostEqual(xs[0], 0.3)
        self.assertAlmostEqual(xs[-1], 0.3)
        self.assertLessEqual(max(abs(x - 0.3) for x in xs), 1.5 + 1e-9)
        for t, x in zip(ts, xs):
            env = min(1.0, t / 5.0, (seconds - t) / 5.0)
            self.assertLessEqual(abs(x - 0.3), 1.5 * env + 1e-9, t)
        # Full amplitude in the middle.
        self.assertGreater(max(abs(x - 0.3) for t, x in zip(ts, xs) if 10 < t < 50), 1.49)

    def test_nothing_on_the_command_line_skips_the_prompt(self):
        p = subprocess.run([sys.executable, TOOL, "sweep", "--help"], capture_output=True, text=True)
        self.assertEqual(p.returncode, 0)
        for word in ("--yes", "confirm", "--no-prompt", "--force", "--torque"):
            self.assertNotIn(word, p.stdout)


# `coproc_tool.py fake` with its Fake replaced by one that logs every cmd it receives (to
# $SWEEP_CMD_LOG) and injects argv[1]'s fault $SWEEP_FAULT_AFTER s after torque first came on.
FAKE_SWEEP = r'''
import json, os, sys, time
sys.path.insert(0, sys.argv[2])
import coproc_tool as ct

FAULT = sys.argv[1]
LOG = os.environ.get("SWEEP_CMD_LOG")
AFTER = float(os.environ.get("SWEEP_FAULT_AFTER", "3"))


def turn(fake, q):
    for j in fake.joints:
        j.q = j.q_smooth = q
    fake.positions = [q] * ct.NUM_JOINTS


class Sweep(ct.Fake):
    on_at = None
    jam_q = None
    restarted = False

    def __init__(self, *a):
        super().__init__(*a)
        q = {"near-pi": -3.0, "far-side": 2.6, "turned": 2.0, "offset": 1.0}.get(FAULT)
        if q is not None:
            turn(self, q)

    def faulted(self):
        return self.on_at is not None and time.monotonic() - self.on_at >= AFTER

    def cmd(self, rid, p):
        super().cmd(rid, p)
        if p.get("torque") is True and self.on_at is None:
            self.on_at = time.monotonic()
        if FAULT == "turned" and self.cmds == 1:
            turn(self, 2.75)
        if FAULT == "torque-drop" and self.faulted():
            self.torque = False  # the board lost torque, and says so
        if LOG:
            with open(LOG, "a") as f:
                f.write(json.dumps({"t": time.monotonic(), "id": rid, "torque": p.get("torque"),
                                    "kp": p.get("kp"), "pwm": p.get("pwm"),
                                    "targets": p.get("targets")}) + "\n")

    def simulate(self):
        super().simulate()
        if FAULT == "jam" and self.joints is not None and self.faulted():
            j = self.joints[7]
            if self.jam_q is None:
                self.jam_q = j.q
            j.q = j.q_smooth = self.jam_q
            j.dq = 0.0
            self.positions[7] = self.jam_q

    def state(self):
        if self.faulted():
            if FAULT == "silent":
                return
            if FAULT == "slow-stale":
                self.next_slow = float("inf")
            if FAULT == "restart" and not self.restarted:
                self.restarted = True
                self.send({"method": "hello", "params": {"protocol": ct.PROTOCOL}})
        n = len(self.out)
        super().state()
        if not self.faulted():
            return
        msg = json.loads(self.out[n])
        par = msg["params"]
        slow = par.get("slow")
        if FAULT == "hot" and slow:
            slow["temps_c"][13] = 71.0
        if FAULT == "low-volts" and slow:
            slow["volts"] = 6.2
        if FAULT == "hw" and "hw" in par:
            par["hw"][7] = 0x20
        if FAULT == "limp":
            par["watchdog"] = "limp"
        if FAULT == "reset" and slow and "torque_read" in slow:
            slow["torque_read"] &= ~(1 << 7)
        self.out[n] = ct.dumps(msg)


ct.Fake = Sweep
sys.argv = [ct.__file__, "fake", *sys.argv[3:]]
sys.exit(ct.main())
'''


class FakeSweep(unittest.TestCase):
    """`coproc_tool.py sweep` against the simulated HD-1910s, every cmd logged."""

    fault = "none"
    build = ()
    after = 3.0

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="sweep-test-")
        self.pty = os.path.join(self.dir, "pty")
        self.log = os.path.join(self.dir, "cmds.jsonl")
        env = dict(os.environ, SWEEP_CMD_LOG=self.log, SWEEP_FAULT_AFTER=str(self.after))
        self.fake = subprocess.Popen(
            [sys.executable, "-c", FAKE_SWEEP, self.fault, HERE, "--rate", "100", "--servo-model",
             "feetech", "--link", self.pty, *self.build],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, env=env)
        self.fake.stdout.readline()  # the pty's path: the fake is up
        deadline = time.monotonic() + 5
        while not os.path.exists(self.pty) and time.monotonic() < deadline:
            time.sleep(0.05)
        self.out = os.path.join(self.dir, "out")

    def tearDown(self):
        self.fake.terminate()
        self.fake.wait(5)
        self.fake.stdout.close()
        shutil.rmtree(self.dir, ignore_errors=True)

    def argv(self, *extra, bench=True):
        return [sys.executable, TOOL, "sweep", "--port", self.pty, "--joints", JOINTS, "--out", self.out,
                *(("--i-am-at-the-bench", "--allow-fake") if bench else ()), *extra]

    def sweep(self, *extra, confirm="torque on\n", minutes="0.25", bench=True, timeout=120):
        return subprocess.run(self.argv("--minutes", minutes, "--ramp-seconds", "1", "--every", "2",
                                        *extra, bench=bench),
                              input=confirm, capture_output=True, text=True, timeout=timeout)

    def cmds(self) -> list[dict]:
        if not os.path.exists(self.log):
            return []
        with open(self.log) as f:
            return [json.loads(line) for line in f]

    def record(self) -> dict:
        with open(os.path.join(self.out, "run.json")) as f:
            return json.load(f)

    def assert_never_torqued(self, p):
        self.assertNotEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertNotIn("sweep: torque on", p.stdout)
        self.assertFalse(any(c["torque"] is True for c in self.cmds()))
        self.assertFalse(os.path.exists(os.path.join(self.out, "run.json")))

    def assert_stopped_with_torque_off(self, p, why, confirmed=True):
        self.assertEqual(p.returncode, 1, p.stdout + p.stderr)
        self.assertIn(f"sweep: STOP: ", p.stderr)
        self.assertIn(why, p.stderr)
        cmds = self.cmds()
        last_on = max(i for i, c in enumerate(cmds) if c["torque"] is True)
        self.assertTrue(any(c["torque"] is False for c in cmds[last_on + 1:]))
        self.assertIs(cmds[-1]["torque"], False)
        rec = self.record()
        self.assertIn(why, rec["meta"]["stop"])
        self.assertFalse(rec["meta"]["completed"])
        self.assertIs(rec["meta"]["torque_off_confirmed"], confirmed)
        if confirmed:
            self.assertIn("sweep: torque off, read back from the servo", p.stdout)
        return rec


class SweepRuns(FakeSweep):
    def test_a_whole_run_ramps_out_and_ends_with_torque_off(self):
        p = self.sweep(minutes="0.1")
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertIn("sweep: torque off, read back from the servo", p.stdout)
        self.assertIn("sweep: completed", p.stdout)
        self.assertRegex(p.stdout, r"sweep: +\d+ s of 6, ±\d\.\d\d rad \| j9 30\.0 °C \d+ mA err≤")
        # The session was the three joints alone, writable.
        self.assertIn("session: present 0x2280: joints 7, 9, 13 (JOINT_IDS order), writable", p.stderr)
        cmds = self.cmds()
        # Gain and cap first, torque off; then on; the last cmd is off.
        first_kp = next(c for c in cmds if c["kp"] is not None)
        self.assertEqual((first_kp["kp"], first_kp["pwm"], first_kp["torque"]), (200, 300, False))
        self.assertLess(cmds.index(first_kp), next(i for i, c in enumerate(cmds) if c["torque"]))
        self.assertIs(cmds[-1]["torque"], False)
        on = [c for c in cmds if c["torque"] is True]
        for j in (9, 7, 13):
            xs = [c["targets"][j] for c in on]
            self.assertLessEqual(max(abs(x) for x in xs), 1.5 + 1e-9)
            self.assertGreater(max(xs), 1.4)  # full amplitude was reached
            self.assertLess(min(xs), -1.4)
            # Ramped out: the last second on is at the centre, after a shrinking swing.
            end = on[-1]["t"]
            self.assertLess(max(abs(c["targets"][j]) for c in on if c["t"] > end - 0.4), 1e-9)
            tail = [abs(c["targets"][j]) for c in on if end - 1.1 < c["t"] < end - 0.5]
            self.assertLess(max(tail), 1.0)
        # Joints outside the session are never moved by the targets.
        self.assertEqual({c["targets"][0] for c in cmds if c["targets"]}, {0.0})
        rec = self.record()
        self.assertEqual(rec["format"], "microduck-sweep/1")
        meta = rec["meta"]
        self.assertEqual((meta["joints"], meta["servo_ids"], meta["p"], meta["torque_limit"]),
                         ([9, 7, 13], [34, 32, 13], 7, 339))
        self.assertEqual(meta["session"], {"present": 0x2280, "writable": True})
        self.assertEqual((meta["stop"], meta["completed"], meta["torque_off_confirmed"]),
                         ("completed", True, True))
        self.assertAlmostEqual(meta["swept_seconds"], 6.0, delta=0.5)
        self.assertEqual(meta["readback"]["kp_read"], 7)
        for k in ("started", "ended", "centre", "amplitude", "freq", "minutes", "max_temp", "min_volts"):
            self.assertIn(k, meta)
        samples = rec["samples"]
        self.assertGreater(len(samples), 8)
        s = next(s for s in samples if s["phase"] == "sweep" and s["amplitude"] > 1.0)
        for j in ("9", "7", "13"):
            self.assertEqual(s["joints"][j]["temp_c"], 30.0)
            self.assertEqual(s["joints"][j]["current_ma"], 40.0)
            self.assertLess(s["joints"][j]["err_mean"], 0.5)
            self.assertGreater(s["joints"][j]["err_max"], 0.0)
        self.assertEqual(s["volts"], 7.4)

    def test_a_wrong_confirmation_enables_nothing(self):
        for answer in ("", "yes\n", "Torque on\n", "torque on please\n"):
            p = self.sweep(confirm=answer)
            self.assert_never_torqued(p)
            self.assertIn("not confirmed", p.stderr)
            self.assertFalse(any(c["kp"] is not None for c in self.cmds()))

    def test_refused_without_the_bench_flag(self):
        p = self.sweep(bench=False)
        self.assertEqual(p.returncode, 2)
        self.assertIn("--i-am-at-the-bench", p.stderr)
        self.assertEqual(self.cmds(), [])

    def test_a_path_too_close_to_the_wrap_is_refused_before_connecting(self):
        for extra in (("--amplitude", "2.65", "--freq", "0.25"), ("--centre", "1.2")):
            p = self.sweep(*extra)
            self.assertEqual(p.returncode, 2, p.stdout + p.stderr)
            self.assertIn("too close to ±π", p.stderr)
            self.assertNotIn("Type 'torque on'", p.stdout)
            self.assertEqual(self.cmds(), [])

    def test_refused_when_out_already_holds_a_recording(self):
        os.makedirs(self.out)
        with open(os.path.join(self.out, "run.json"), "w") as f:
            f.write("precious")
        p = self.sweep()
        self.assertEqual(p.returncode, 2, p.stdout + p.stderr)
        self.assertIn("already holds a recording (run.json)", p.stderr)
        with open(os.path.join(self.out, "run.json")) as f:
            self.assertEqual(f.read(), "precious")

    def test_ctrl_c_turns_torque_off_and_exits_130(self):
        proc = subprocess.Popen(self.argv("--minutes", "1", "--ramp-seconds", "1"), stdin=subprocess.PIPE,
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        proc.stdin.write("torque on\n")
        proc.stdin.flush()
        seen = ""
        deadline = time.monotonic() + 30
        while "sweep: sweeping" not in seen and time.monotonic() < deadline:
            seen += proc.stdout.readline()
        self.assertIn("sweep: sweeping", seen)
        time.sleep(1.0)
        proc.send_signal(signal.SIGINT)
        out, err = proc.communicate(timeout=30)
        self.assertEqual(proc.returncode, 130, seen + out + err)
        self.assertIn("sweep: interrupted", err)
        self.assertNotIn("Traceback", err)
        self.assertIn("sweep: torque off, read back from the servo", out)
        self.assertIs(self.cmds()[-1]["torque"], False)
        meta = self.record()["meta"]
        self.assertEqual(meta["stop"], "interrupted")
        self.assertTrue(meta["torque_off_confirmed"])


class SweepFromAnAngle(FakeSweep):
    fault = "offset"  # every horn at +1.0 rad

    def test_the_move_to_the_centre_is_speed_bounded(self):
        p = self.sweep("--ramp-speed", "0.4", minutes="0.05", timeout=60)
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertIn("sweep: to the centre +0 rad over 2.5 s", p.stdout)
        on = [c for c in self.cmds() if c["torque"] is True]
        for j in (9, 7, 13):
            # Torque comes on holding where the horn is.
            self.assertAlmostEqual(on[0]["targets"][j], 1.0, delta=0.01)
            pts = [(c["t"], c["targets"][j]) for c in on]
            reached = next(i for i, (_, x) in enumerate(pts) if abs(x) < 1e-9)
            ramp = pts[:reached + 1]  # torque on to the centre
            self.assertGreaterEqual(ramp[-1][0] - ramp[0][0], 2.4)
            # Over every 0.2 s, as the fake received them: no faster than 0.4 rad/s (+10 % for
            # the link's jitter).
            fastest = 0.0
            for i, (t0, x0) in enumerate(ramp):
                later = [(t1, x1) for t1, x1 in ramp[i + 1:] if t1 - t0 >= 0.2]
                if later:
                    t1, x1 = later[0]
                    fastest = max(fastest, abs(x1 - x0) / (t1 - t0))
            self.assertLess(fastest, 0.44, j)
            self.assertGreater(fastest, 0.3, j)  # and it did move


class SweepStartNearTheWrap(FakeSweep):
    fault = "near-pi"

    def test_refused_before_the_prompt(self):
        p = self.sweep()
        self.assertEqual(p.returncode, 1, p.stdout + p.stderr)
        self.assertIn("sweep: refused: joint 9 starts at -3.0000 rad", p.stderr)
        self.assertIn("turn the horn to within ±2.64 rad", p.stderr)
        self.assertNotIn("Type 'torque on'", p.stdout)
        self.assert_never_torqued(p)


class SweepStartOnTheFarSide(FakeSweep):
    fault = "far-side"  # +2.6 rad, a centre of −0.6: 3.2 rad apart, the short way crosses ±π

    def test_refused_before_the_prompt(self):
        p = self.sweep("--centre", "-0.6", "--amplitude", "1.0")
        self.assertEqual(p.returncode, 1, p.stdout + p.stderr)
        self.assertIn("sweep: refused: joint 9 starts at +2.6000 rad, on the far side of ±π", p.stderr)
        self.assertIn("turn the horn by hand", p.stderr)
        self.assertNotIn("Type 'torque on'", p.stdout)
        self.assert_never_torqued(p)


class SweepTurnedAfterThePrompt(FakeSweep):
    fault = "turned"

    def test_checked_again_before_torque_comes_on(self):
        p = self.sweep()
        self.assertEqual(p.returncode, 1, p.stdout + p.stderr)
        self.assertIn("sweep: STOP: joint 9 is now at +2.7500 rad", p.stderr)
        self.assertNotIn("sweep: torque on", p.stdout)
        self.assertFalse(any(c["torque"] is True for c in self.cmds()))
        self.assertTrue(self.record()["meta"]["torque_off_confirmed"])


class SweepOutsideTheBuild(FakeSweep):
    build = ("--present", "0x7800")  # joints 11..14

    def test_refused(self):
        p = self.sweep()
        self.assertEqual(p.returncode, 1, p.stdout + p.stderr)
        self.assertIn("would not open a writable session on joints 9, 7, 13", p.stderr)
        self.assertIn("names joints this build does not drive", p.stderr)
        self.assert_never_torqued(p)


def stop_case(fault, why, confirmed=True, after=3.0):
    """A run that a fault `after` s into torque on must stop, torque off first, exit 1."""
    def test(self):
        p = self.sweep()
        self.assert_stopped_with_torque_off(p, why, confirmed)
    return type(f"SweepStopsOn_{fault.replace('-', '_')}", (FakeSweep,),
                {"fault": fault, "after": after, f"test_{fault.replace('-', '_')}": test})


SweepStopsHot = stop_case("hot", "joint 13 at 71.0 °C, at or above 60")
SweepStopsLowVolts = stop_case("low-volts", "supply 6.2 V, below 6.6 V")
SweepStopsHwBits = stop_case("hw", "hardware error bits joint 7 0x20")
SweepStopsTorqueDrop = stop_case("torque-drop", "the board reports torque off")
SweepStopsLimp = stop_case("limp", "board watchdog limp")
SweepStopsReset = stop_case("reset", "joint 7 read torque off from the servo, unasked")
SweepStopsJam = stop_case("jam", "joint 7 does not follow: mean tracking error", after=4.0)
# Without `slow` the servos' torque cannot be read back: torque off is sent and not confirmed.
SweepStopsSlowStale = stop_case("slow-stale", "no `slow` for 5 s", confirmed=False)
SweepStopsRestart = stop_case("restart", "the co-processor restarted")
# No frames at all: torque off is sent, but nothing can confirm it — the board's watchdog is left.
SweepStopsSilent = stop_case("silent", "no frame for 0.25 s", confirmed=False)


if __name__ == "__main__":
    unittest.main()
