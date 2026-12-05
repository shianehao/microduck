"""Tests for step_analysis.py and `coproc_tool.py step`, on synthetic data and the fake co-processor.
Nothing here opens a real serial port.

    python3 -m unittest coproc-firmware/tools/test_step.py      (from the repository root)
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import step_analysis as sa  # noqa: E402

TOOL = os.path.join(HERE, "coproc_tool.py")


class Mapping(unittest.TestCase):
    def test_kp_and_torque_limit_match_the_firmware(self):
        # feetech::kpFromXl330 and torqueLimitFromPwm (test_feetech_bus.cpp checks the same values).
        self.assertEqual([sa.kp_from_xl330(k) for k in (1, 50, 100, 200, 300)], [1, 2, 4, 7, 11])
        self.assertEqual(sa.kp_from_xl330(100000), 254)
        self.assertEqual(sa.torque_limit_from_pwm(300), 339)
        self.assertEqual(sa.torque_limit_from_pwm(885), 1000)


class ParamSets(unittest.TestCase):
    """The replica's derived figures, from the parameters as embedded."""

    def test_luwu(self):
        ps = sa.luwu_set()
        self.assertAlmostEqual(ps.stall_torque(), 0.91, delta=0.01)
        self.assertAlmostEqual(ps.stiffness(5), 1.03, delta=0.01)
        self.assertAlmostEqual(ps.saturation_error(5), 0.88, delta=0.01)
        self.assertFalse(ps.assumed)

    def test_feetech(self):
        ps = sa.feetech_set()
        self.assertAlmostEqual(ps.stall_torque(), 1.37, delta=0.01)
        self.assertAlmostEqual(ps.stiffness(5), 1.15, delta=0.01)
        self.assertAlmostEqual(ps.saturation_error(5), 1.19, delta=0.01)
        self.assertIn("friction_base", ps.assumed)
        self.assertEqual(ps.max_velocity, float("inf"))

    def test_a_json_file_replaces_the_reconstruction(self):
        with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
            json.dump(dict(sa.LUWU_M6, actuator="hd1910"), f)
        try:
            ps = sa.feetech_set(f.name)
            self.assertEqual(ps.assumed, ())
            self.assertAlmostEqual(ps.error_gain, sa.HD1910_ERROR_GAIN * sa.LUWU_M6["error_gain_ratio"])
        finally:
            os.unlink(f.name)


class Model(unittest.TestCase):
    def step(self, ps, p, amplitude, seconds=1.0):
        j = sa.Joint(ps)
        for _ in range(int(seconds / 0.1)):
            j.advance(0.1, amplitude, p, sa.torque_limit_from_pwm(300) / 1000, 7.4, True)
        return j.q

    def test_low_gain_small_step_sticks(self):
        # P 2 on a 0.05 rad error is a duty of 1.6 %: below static friction on either set.
        for ps in (sa.luwu_set(), sa.feetech_set()):
            self.assertLess(abs(self.step(ps, 2, 0.05)), 0.005, ps.name)

    def test_higher_gain_reaches_near_the_target(self):
        for ps in (sa.luwu_set(), sa.feetech_set()):
            q = self.step(ps, 7, 0.05)
            self.assertGreater(q, 0.02, ps.name)
            self.assertLess(q, 0.05 + 1e-3, ps.name)

    def test_less_friction_lets_a_low_gain_step_move(self):
        # What the bench showed on 2026-12-04: P 2 moved 94 % of 0.05 rad. A set with a twentieth of
        # its friction does too; its static loss scales with it.
        ps = sa.feetech_set()
        low = ps.with_friction(0.05)
        self.assertGreater(abs(self.step(low, 2, 0.05)), 0.04)
        self.assertAlmostEqual(low.static_friction(), 0.05 * ps.static_friction())
        self.assertEqual(low["kt"], ps["kt"])
        self.assertEqual(ps.with_friction(1.0).data, ps.data)

    def test_torque_off_does_not_move(self):
        j = sa.Joint(sa.feetech_set())
        j.advance(0.2, 0.3, 11, 1.0, 7.4, False)
        self.assertEqual(j.q, 0.0)


class Metrics(unittest.TestCase):
    def test_peak_speed_is_not_doubled_by_two_step_jumps(self):
        # The HD-1910's reading moves two steps at a time at these speeds: a 0.15 rad/s ramp read
        # at 100 Hz is 0, 2, 2, 4, 4 … steps. Frame to frame that is 0.31 rad/s; a slope is 0.15.
        t = np.arange(0.0, 0.4, 0.01)
        two = 2 * sa.RAD_PER_STEP
        q = np.floor(0.15 * t / two) * two
        self.assertAlmostEqual(np.max(np.diff(q) / np.diff(t)), 0.307, delta=0.01)
        # A slope over a window still sees a jump more or less at its ends: within 0.04 rad/s.
        self.assertAlmostEqual(sa.peak_slope(t, q), 0.15, delta=0.04)
        self.assertAlmostEqual(sa.peak_slope(t, -q), -0.15, delta=0.04)

    def test_errors_are_against_the_goal_as_sent(self):
        # ±0.05 rad from −0.383495 rad is ±32.6 steps; the firmware sends 33.
        self.assertAlmostEqual(sa.sent_goal(-0.333495), -217 * sa.RAD_PER_STEP)
        self.assertAlmostEqual(sa.sent_goal(-0.433495), -283 * sa.RAD_PER_STEP)
        rec = sa.synthesize(sa.feetech_set(), 1.0, kps=(200,), amplitudes=(0.05,), noise=0.0)
        run = sa.Run(rec)
        m = sa.metrics(run, run.segments[0])
        self.assertAlmostEqual(m["goal_sent"], 33 * sa.RAD_PER_STEP)
        self.assertAlmostEqual(m["steady_steps"], m["steady_error"] / sa.RAD_PER_STEP)

    def test_at_bound(self):
        self.assertTrue(sa.at_bound(3.0, (0.2, 3.0)))
        self.assertTrue(sa.at_bound(0.0, (0.0, 0.06)))
        self.assertTrue(sa.at_bound(0.0003, (0.0, 0.06)))
        self.assertFalse(sa.at_bound(0.01, (0.0, 0.06)))
        self.assertFalse(sa.at_bound(1.0, sa.SCALE_BOUNDS))


class Recovery(unittest.TestCase):
    """Synthetic runs of a known set and mapping: the analysis must name both."""

    def check(self, ps, scale, want_set, want_mapping):
        rec = sa.synthesize(ps, scale, kps=(100, 200), noise=0.0005, seed=3)
        result = sa.analyse(rec)
        self.assertEqual(result["param_set"], want_set, result["combos"])
        self.assertEqual(result["mapping"], want_mapping, result["combos"])
        self.assertAlmostEqual(result["sets"][want_set]["best_scale"], scale, delta=0.1 * scale)
        best = result["combos"][result["best"]]["rmse"]
        nxt = sorted(c["rmse"] for k, c in result["combos"].items() if k != result["best"])[0]
        self.assertGreater(nxt, 1.5 * best)
        text = sa.report(rec, result)
        self.assertIn(f"verdict: {want_set} parameters, gain mapping {want_mapping}", text)
        # With the friction fitted too, the published friction is found again (phi about 1).
        refit = result["refit_sets"][want_set]
        self.assertAlmostEqual(refit["scale"], scale, delta=0.15 * scale)
        self.assertGreater(refit["phi"], 0.5)
        self.assertLess(refit["phi"], 2.0)
        return result

    def test_feetech_at_kp_128(self):
        result = self.check(sa.feetech_set(), 1.0, "feetech", "kp/128")
        # The simple model, given Feetech's back-EMF damping, finds the same gain.
        self.assertAlmostEqual(result["simple"]["feetech"]["scale"], 1.0, delta=0.15)

    def test_luwu_at_kp_256(self):
        self.check(sa.luwu_set(), 0.5, "luwu", "kp/256")

    def test_a_servo_with_little_friction(self):
        # The bench's case: a servo with a few percent of the set's friction. As published every
        # hypothesis misses and the scale is pushed up; with the friction fitted the right mapping
        # wins clearly, at its scale, linear in P, with the friction found.
        ps = sa.feetech_set().with_friction(0.04)
        rec = sa.synthesize(ps, 1.0, kps=(50, 100, 200), noise=0.0005, seed=5, delay=0.008)
        result = sa.analyse(rec)
        self.assertEqual((result["param_set"], result["mapping"]), ("feetech", "kp/128"),
                         result["refit"])
        best = result["refit"][result["refit_best"]]["rmse"]
        self.assertGreater(result["combos"][result["best"]]["rmse"], 3 * best)
        self.assertGreater(result["sets"]["feetech"]["best_scale"], 1.5)
        refit = result["refit_sets"]["feetech"]
        self.assertAlmostEqual(refit["scale"], 1.0, delta=0.1)
        self.assertGreater(refit["phi"], 0.02)
        self.assertLess(refit["phi"], 0.08)
        self.assertAlmostEqual(refit["delay"], 0.008, delta=0.006)
        for kp, s in result["per_kp"]["feetech"].items():
            self.assertAlmostEqual(s, 1.0, delta=0.12, msg=kp)
        self.assertGreater(result["refit"]["feetech kp/256"]["rmse"], 1.5 * best)
        self.assertIn("the sets' own friction dominates", sa.report(rec, result))

    def test_metrics_of_a_clean_step(self):
        rec = sa.synthesize(sa.feetech_set(), 1.0, kps=(200,), noise=0.0)
        run = sa.Run(rec)
        m = sa.metrics(run, run.segments[0])
        self.assertEqual(m["p"], 7)
        self.assertGreater(m["moved_fraction"], 0.5)
        self.assertGreater(m["rise_time"], 0.01)
        self.assertLess(m["rise_time"], 0.5)
        self.assertGreater(m["peak_velocity"], 0)


class Pooling(unittest.TestCase):
    """Several recordings analysed together: each keeps its own timeline, cmd ids and supply."""

    def two(self, vin_b=7.4):
        ps = sa.feetech_set()
        # Same cmd ids and host clock in both (the synthesiser restarts them): the recordings must
        # not be mixed up by either.
        a = sa.synthesize(ps, 1.0, kps=(100,), noise=0.0005, seed=3)
        b = sa.synthesize(ps, 1.0, kps=(200,), noise=0.0005, seed=4, vin=vin_b)
        a["meta"]["started"], b["meta"]["started"] = "first", "second"
        return a, b

    def test_steps_are_windowed_and_started_by_their_own_recording(self):
        a, b = self.two(vin_b=6.8)
        pool = sa.Pool([a, b])
        self.assertEqual(sorted({s["run_index"] for s in pool.segments}), [0, 1])
        segs = sa.usable(pool)
        arr = sa.seg_arrays(pool, segs)
        for j, s in enumerate(segs):
            run = pool.runs[s["run_index"]]
            self.assertEqual(pool.window(s)[1].tolist(), run.window(s)[1].tolist())
            self.assertEqual((arr["q0"][j], arr["dq0"][j]), run.initial(s))
            self.assertEqual(arr["vin"][j], run.vin)
        self.assertEqual(sorted(set(arr["vin"].tolist())), [6.8, 7.4])
        self.assertAlmostEqual(pool.vin, 7.1)

    def test_pooled_recovers_the_scale_like_one_does(self):
        a, b = self.two()
        result = sa.analyse([a, b], labels=["a.json", "b.json"])
        self.assertEqual((result["param_set"], result["mapping"]), ("feetech", "kp/128"),
                         result["refit"])
        self.assertAlmostEqual(result["refit_sets"]["feetech"]["scale"], 1.0, delta=0.15)
        self.assertEqual([r["steps"] for r in result["recordings"]], [4, 4])
        self.assertEqual({m["recording"] for m in result["steps"]}, {1, 2})
        text = sa.report([a, b], result)
        self.assertIn("POOLED from 2 recordings", text)
        for want in ("[1] a.json: started first", "[2] b.json: started second", "kp 100", "kp 200",
                     "4 of 4 steps used", "  [2]  200"):
            self.assertIn(want, text)

    def test_each_step_is_simulated_at_its_own_supply(self):
        # The second recording is of a servo on 6.8 V: averaged, or taken as 7.4 V, its gain
        # would read about 8 % off; at its own supply the pooled fit finds 1.
        a, b = self.two(vin_b=6.8)
        result = sa.analyse([a, b])
        self.assertAlmostEqual(result["refit_sets"]["feetech"]["scale"], 1.0, delta=0.12)
        self.assertEqual([r["vin"] for r in result["recordings"]], [7.4, 6.8])
        self.assertIn("supply 6.80–7.40 V", sa.report([a, b], result))

    def test_one_path_is_exactly_what_it_was(self):
        rec = sa.synthesize(sa.feetech_set(), 1.0, kps=(100,), noise=0.0005, seed=3)
        result = sa.analyse(rec)
        again = sa.analyse([rec])
        self.assertEqual(json.dumps(result, default=float), json.dumps(again, default=float))
        text = sa.report(rec, result)
        self.assertEqual(text, sa.report([rec], again))
        self.assertNotIn("recordings", result)
        self.assertNotIn("recording", result["steps"][0])
        self.assertNotIn("POOLED", text)
        self.assertTrue(text.startswith("step response: joint 12 (servo 12), firmware synthetic"))
        self.assertIn("\n  kp   P   amp ", text)

    def test_different_servos_are_refused(self):
        a, b = self.two()
        b["meta"]["servo_id"] = 13
        with self.assertRaises(ValueError):
            sa.Pool([a, b])

    def test_main_takes_several_paths(self):
        a, b = self.two()
        with tempfile.TemporaryDirectory() as d:
            paths = []
            for i, r in enumerate((a, b)):
                paths.append(os.path.join(d, f"run{i}.json"))
                with open(paths[-1], "w") as f:
                    json.dump(r, f)
            out = os.path.join(d, "out.json")
            p = subprocess.run([sys.executable, os.path.join(HERE, "step_analysis.py"), *paths,
                                "--json", out], capture_output=True, text=True)
            self.assertEqual(p.returncode, 0, p.stderr)
            self.assertIn(f"[2] {paths[1]}:", p.stdout)
            with open(out) as f:
                self.assertEqual(len(json.load(f)["recordings"]), 2)


# `coproc_tool.py fake` with its Fake replaced by a subclass of it (argv[1]: which one), for the
# timings the plain fake does not produce.
FAKE_VARIANT = r'''
import json, sys, time
sys.path.insert(0, sys.argv[2])
import coproc_tool as ct

class BenchTiming(ct.Fake):
    """The bench's `slow` timing, made certain: once cmds flow, `slow` rides only on frames that
    follow a cmd, so a host that stops sending to wait for one never sees it. And the servo reads
    back late: each `slow` says what the previous one would have, so the first after torque on
    still says off."""
    cmds_seen = 0
    reported = 0

    def state(self):
        fresh = self.cmds != self.cmds_seen
        self.cmds_seen = self.cmds
        due = self.next_slow
        if self.cmds and not fresh:
            self.next_slow = float("inf")
        n = len(self.out)
        super().state()
        if self.next_slow == float("inf"):
            self.next_slow = due
        msg = json.loads(self.out[n])
        slow = msg["params"].get("slow")
        if slow is not None and "torque_read" in slow:
            slow["torque_read"], self.reported = self.reported, slow["torque_read"]
            self.out[n] = ct.dumps(msg)

class NeverOn(ct.Fake):
    """A servo that never reads torque on, whatever the board writes."""
    def torque_mask(self):
        return 0

class NeverWritable(ct.Fake):
    """A board that accepts `write` and still answers the session read-only."""
    def bus(self):
        return dict(super().bus(), writable=False)

def turn(fake, q):
    """Every simulated horn at `q`, as if turned by hand."""
    for j in fake.joints:
        j.q = j.q_smooth = q
    fake.positions = [q] * ct.NUM_JOINTS

class NearPi(ct.Fake):
    """Horns resting near the encoder's wrap, as eleven of fifteen did on the bench."""
    def __init__(self, *a):
        super().__init__(*a)
        turn(self, -3.0)

class TurnedAfterThePrompt(ct.Fake):
    """A start `step` accepts, and a horn turned toward the wrap by the time cmds flow."""
    def __init__(self, *a):
        super().__init__(*a)
        turn(self, 2.65)
    def cmd(self, rid, p):
        super().cmd(rid, p)
        if self.cmds == 1:
            turn(self, 2.75)

ct.Fake = {"bench-timing": BenchTiming, "never-on": NeverOn, "never-writable": NeverWritable,
           "near-pi": NearPi, "turned": TurnedAfterThePrompt}[sys.argv[1]]
sys.argv = [ct.__file__, "fake", *sys.argv[3:]]
sys.exit(ct.main())
'''


class FakeStep(unittest.TestCase):
    """`coproc_tool.py step` against `coproc_tool.py fake --servo-model feetech`."""

    variant = None  # a FAKE_VARIANT name, or the plain fake
    build = ()  # the fake's build: `--present MASK`, `--read-only`

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="step-test-")
        self.pty = os.path.join(self.dir, "pty")
        fake = ["fake", "--rate", "100", "--servo-model", "feetech", "--link", self.pty, *self.build]
        cmd = ([sys.executable, TOOL, *fake] if self.variant is None else
               [sys.executable, "-c", FAKE_VARIANT, self.variant, HERE, *fake[1:]])
        self.fake = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        self.fake.stdout.readline()  # the pty's path: the fake is up
        deadline = time.monotonic() + 5
        while not os.path.exists(self.pty) and time.monotonic() < deadline:
            time.sleep(0.05)

    def tearDown(self):
        self.fake.terminate()
        self.fake.wait(5)
        self.fake.stdout.close()
        shutil.rmtree(self.dir, ignore_errors=True)

    def step(self, *extra, confirm="torque on\n", timeout=120):
        out = os.path.join(self.dir, "out")
        p = subprocess.run([sys.executable, TOOL, "step", "--port", self.pty, "--joint", "12",
                            "--out", out, *extra], input=confirm, capture_output=True, text=True,
                           timeout=timeout)
        return p, out


class StepTool(FakeStep):
    def test_dry_run_records_and_ends_with_torque_off(self):
        p, out = self.step("--i-am-at-the-bench", "--allow-fake", "--kp", "200", "--hold", "0.5")
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertIn("torque off, read back from the servo", p.stdout)
        with open(os.path.join(out, "run.json")) as f:
            rec = json.load(f)
        self.assertEqual(rec["format"], "microduck-step/1")
        meta = rec["meta"]
        self.assertEqual((meta["joint"], meta["servo_id"], meta["p"], meta["torque_limit"]),
                         (12, 12, [7], 339))
        self.assertTrue(meta["torque_off_confirmed"])
        self.assertIsNone(meta["abort"])
        # The session was joint 12 alone, writable (coproc.md §3.1.1), and the opening said so.
        self.assertEqual(meta["session"], {"present": 1 << 12, "writable": True})
        self.assertIn("session: present 0x1000: joints 12 (JOINT_IDS order), writable", p.stderr)
        self.assertEqual(meta["readback"]["200"]["kp_read"], 7)
        targets = [round(s["target"] - meta["start"], 3) for s in rec["segments"]]
        self.assertEqual(targets, [0.05, 0.0, -0.05, 0.0])
        self.assertTrue(all(s["cmd_id"] for s in rec["segments"]))
        frames = rec["frames"]
        self.assertGreater(len(frames), 150)
        self.assertIs(frames[-1]["torque"], False)
        moved = max(f["pos"] for f in frames) - meta["start"]
        self.assertGreater(moved, 0.02)  # the simulated servo followed the step
        self.assertLess(moved, 0.06)
        self.assertTrue(os.path.exists(os.path.join(out, "frames.csv")))
        with open(os.path.join(out, "report.txt")) as f:
            self.assertIn("verdict:", f.read())

    def assert_never_torqued(self, p, out):
        self.assertNotEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertNotIn("step: torque on at", p.stdout)
        self.assertFalse(os.path.exists(os.path.join(out, "run.json")))

    def test_refused_without_the_bench_flag(self):
        p, out = self.step("--allow-fake")
        self.assert_never_torqued(p, out)
        self.assertIn("--i-am-at-the-bench", p.stderr)

    def test_refused_on_a_fake_bus_without_allow_fake(self):
        p, out = self.step("--i-am-at-the-bench")
        self.assert_never_torqued(p, out)
        self.assertIn("fake", p.stderr)

    def test_a_wrong_confirmation_enables_nothing(self):
        for answer in ("", "yes\n", "Torque on\n", "torque on please\n"):
            p, out = self.step("--i-am-at-the-bench", "--allow-fake", confirm=answer)
            self.assert_never_torqued(p, out)
            self.assertIn("not confirmed", p.stderr)

    def test_refused_when_out_already_holds_a_recording(self):
        for name in ("run.json", "frames.csv", "report.txt"):
            out = os.path.join(self.dir, "out")
            shutil.rmtree(out, ignore_errors=True)
            os.makedirs(out)
            path = os.path.join(out, name)
            with open(path, "w") as f:
                f.write("precious")
            for extra in (("--allow-fake",), ()):  # dry run or not: refused before the board
                p, _ = self.step("--i-am-at-the-bench", *extra)
                self.assertEqual(p.returncode, 2, p.stdout + p.stderr)
                self.assertIn(f"step: refused: {out} already holds a recording ({name})", p.stderr)
                self.assertIn("give a new --out", p.stderr)
                self.assertNotIn("step: torque on at", p.stdout)
                self.assertNotIn("torque on", p.stdout)  # not even the prompt
                with open(path) as f:
                    self.assertEqual(f.read(), "precious")
                self.assertEqual(os.listdir(out), [name])

    def test_nothing_is_sent_when_out_is_taken(self):
        out = os.path.join(self.dir, "out")
        os.makedirs(out)
        with open(os.path.join(out, "run.json"), "w") as f:
            f.write("{}")
        # No board at all: a refusal before connecting does not care that the port is missing.
        p = subprocess.run([sys.executable, TOOL, "step", "--port", os.path.join(self.dir, "nope"),
                            "--joint", "12", "--out", out, "--i-am-at-the-bench", "--allow-fake"],
                           input="torque on\n", capture_output=True, text=True, timeout=30)
        self.assertEqual(p.returncode, 2, p.stdout + p.stderr)
        self.assertIn("already holds a recording", p.stderr)

    def test_an_existing_empty_or_unrelated_directory_is_fine(self):
        out = os.path.join(self.dir, "out")
        os.makedirs(out)
        with open(os.path.join(out, "notes.txt"), "w") as f:
            f.write("unrelated")
        p, _ = self.step("--i-am-at-the-bench", "--allow-fake", "--kp", "200", "--hold", "0.5")
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertTrue(os.path.exists(os.path.join(out, "run.json")))
        self.assertTrue(os.path.exists(os.path.join(out, "notes.txt")))

    def test_caps(self):
        for extra in (("--amplitude", "0.31"), ("--pwm", "501"), ("--kp", "301"),
                      ("--window", "0.6"), ("--amplitude", "0.2", "--window", "0.2")):
            p, out = self.step("--i-am-at-the-bench", "--allow-fake", *extra)
            self.assert_never_torqued(p, out)
            self.assertIn("refused", p.stderr, extra)
        p, _ = self.step("--i-am-at-the-bench", "--allow-fake", "--pwm", "600", "--allow-pwm-above-500",
                         confirm="no\n")
        self.assertIn("not confirmed", p.stderr)  # past the argument checks


class StepOnOneWritableBuild(FakeStep):
    """One writable build of four servos, flashed once (README step 5): `step` narrows the session
    to its own joint, so the other three never get torque."""

    build = ("--present", "0x7800")  # joints 11..14

    def test_narrows_to_its_joint_and_the_others_stay_limp(self):
        p, out = self.step("--i-am-at-the-bench", "--allow-fake", "--kp", "200", "--hold", "0.3",
                           "--no-analysis")
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertIn("session: present 0x1000: joints 12", p.stderr)
        with open(os.path.join(out, "run.json")) as f:
            meta = json.load(f)["meta"]
        # The fake board's session was joint 12 alone: the other three are outside every write
        # (FakeSession in test_coproc_tool_session.py checks the fake keeps that).
        self.assertEqual(meta["session"]["present"], 1 << 12)
        self.assertTrue(meta["torque_off_confirmed"])

    def test_a_joint_outside_the_build_is_refused(self):
        out = os.path.join(self.dir, "out")
        p = subprocess.run([sys.executable, TOOL, "step", "--port", self.pty, "--joint", "3",
                            "--out", out, "--i-am-at-the-bench", "--allow-fake"],
                           input="torque on\n", capture_output=True, text=True, timeout=60)
        self.assertEqual(p.returncode, 1, p.stdout + p.stderr)
        self.assertIn("would not open a writable session on joint 3", p.stderr)
        self.assertIn("names joints this build does not drive", p.stderr)
        self.assertNotIn("step: torque on at", p.stdout)
        self.assertFalse(os.path.exists(os.path.join(out, "run.json")))


class StepOnAReadOnlyBuild(FakeStep):
    """A build compiled read-only stays read-only: `step` asks to write, is refused, and says why."""

    build = ("--read-only",)

    def test_refused_and_never_torqued(self):
        p, out = self.step("--i-am-at-the-bench", "--allow-fake")
        self.assertEqual(p.returncode, 1, p.stdout + p.stderr)
        self.assertIn("would not open a writable session on joint 12", p.stderr)
        self.assertIn("read-only", p.stderr)
        self.assertNotIn("step: torque on at", p.stdout)
        self.assertNotIn("Type 'torque on'", p.stdout)
        self.assertFalse(os.path.exists(os.path.join(out, "run.json")))


class StepOnANonWritableSession(FakeStep):
    """A board whose answer says the session is not writable — whatever the reason — is refused
    before anything is prompted or sent that moves."""

    variant = "never-writable"

    def test_refused_when_the_answer_says_read_only(self):
        p, out = self.step("--i-am-at-the-bench", "--allow-fake")
        self.assertEqual(p.returncode, 1, p.stdout + p.stderr)
        self.assertIn("step: refused: the session is not writable", p.stderr)
        self.assertNotIn("Type 'torque on'", p.stdout)
        self.assertFalse(os.path.exists(os.path.join(out, "run.json")))


class StepTorqueReadAtBenchTiming(FakeStep):
    """The bench run of 2026-12-04: torque_read 1 came in `slow`s that fell while cmds were being
    sent, and the first `slow` after torque on still said 0."""

    variant = "bench-timing"

    def test_a_late_torque_read_sent_while_streaming_counts(self):
        p, out = self.step("--i-am-at-the-bench", "--allow-fake", "--kp", "200", "--hold", "0.3",
                           "--no-analysis")
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertIn("torque off, read back from the servo", p.stdout)
        with open(os.path.join(out, "run.json")) as f:
            rec = json.load(f)
        self.assertIsNone(rec["meta"]["abort"])
        self.assertEqual(len(rec["segments"]), 4)
        frames = rec["frames"]
        on = next(i for i, f in enumerate(frames) if f["torque"])
        reads = [f["torque_read"] for f in frames[on:] if f["torque_read"] is not None]
        self.assertEqual(reads[:2], [0, 1])  # a stale 0 came first, and did not abort
        # cmds kept flowing while it waited: the board never held with torque on.
        first_step = rec["segments"][0]["sent_at"]
        self.assertEqual([f["watchdog"] for f in frames
                          if f["t"] < first_step and f["torque"] and f["watchdog"] != "ok"], [])


class StepServoNeverReadsTorqueOn(FakeStep):
    variant = "never-on"

    def test_aborts_and_ends_with_torque_off(self):
        p, out = self.step("--i-am-at-the-bench", "--allow-fake", "--kp", "200", "--hold", "0.3",
                           "--no-analysis")
        self.assertEqual(p.returncode, 1, p.stdout + p.stderr)
        self.assertIn("step: ABORT: the servo does not read torque on", p.stderr)
        self.assertIn("torque off, read back from the servo", p.stdout)
        with open(os.path.join(out, "run.json")) as f:
            meta = json.load(f)["meta"]
        self.assertEqual(meta["abort"], "the servo does not read torque on")
        self.assertTrue(meta["torque_off_confirmed"])


class StepStartNearTheWrap(FakeStep):
    """±π is the encoder's 0/4095: a start there is refused before the prompt."""

    variant = "near-pi"

    def test_refused_before_the_prompt(self):
        p, out = self.step("--i-am-at-the-bench", "--allow-fake")
        self.assertEqual(p.returncode, 1, p.stdout + p.stderr)
        self.assertIn("step: refused: joint 12 starts at -3.0000 rad", p.stderr)
        self.assertIn("with torque off, turn the horn to within ±2.69 rad", p.stderr)
        self.assertNotIn("Type 'torque on'", p.stdout)
        self.assertNotIn("step: torque on at", p.stdout)
        self.assertFalse(os.path.exists(os.path.join(out, "run.json")))


class StepTurnedTowardTheWrap(FakeStep):
    variant = "turned"

    def test_checked_again_before_torque_comes_on(self):
        p, out = self.step("--i-am-at-the-bench", "--allow-fake", "--no-analysis")
        self.assertEqual(p.returncode, 1, p.stdout + p.stderr)
        self.assertIn("step: ABORT: joint 12 is now at +2.7500 rad", p.stderr)
        self.assertNotIn("step: torque on at", p.stdout)
        with open(os.path.join(out, "run.json")) as f:
            rec = json.load(f)
        self.assertEqual(rec["segments"], [])
        self.assertFalse(any(f["torque"] for f in rec["frames"]))


class StartMargin(unittest.TestCase):
    def test_the_window_and_the_guard_stay_inside_the_encoders_turn(self):
        import coproc_tool as ct
        for q in (0.0, 2.69, -2.69):
            self.assertIsNone(ct.step_start_problem(0, q, 0.35), q)
        for q in (2.70, -2.70, 3.1416, -3.1416, float("nan")):
            self.assertIsNotNone(ct.step_start_problem(0, q, 0.35), q)
        # A wider abort window needs more room.
        self.assertIsNone(ct.step_start_problem(0, 2.54, ct.STEP_MAX_WINDOW))
        self.assertIsNotNone(ct.step_start_problem(0, 2.55, ct.STEP_MAX_WINDOW))


if __name__ == "__main__":
    unittest.main()
