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

    def test_torque_off_does_not_move(self):
        j = sa.Joint(sa.feetech_set())
        j.advance(0.2, 0.3, 11, 1.0, 7.4, False)
        self.assertEqual(j.q, 0.0)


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
        return result

    def test_feetech_at_kp_128(self):
        result = self.check(sa.feetech_set(), 1.0, "feetech", "kp/128")
        # The simple model, given Feetech's back-EMF damping, finds the same gain.
        self.assertAlmostEqual(result["simple"]["feetech"]["scale"], 1.0, delta=0.15)

    def test_luwu_at_kp_256(self):
        self.check(sa.luwu_set(), 0.5, "luwu", "kp/256")

    def test_metrics_of_a_clean_step(self):
        rec = sa.synthesize(sa.feetech_set(), 1.0, kps=(200,), noise=0.0)
        run = sa.Run(rec)
        m = sa.metrics(run, run.segments[0])
        self.assertEqual(m["p"], 7)
        self.assertGreater(m["moved_fraction"], 0.5)
        self.assertGreater(m["rise_time"], 0.01)
        self.assertLess(m["rise_time"], 0.5)
        self.assertGreater(m["peak_velocity"], 0)


class StepTool(unittest.TestCase):
    """`coproc_tool.py step` against `coproc_tool.py fake --servo-model feetech`."""

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="step-test-")
        self.pty = os.path.join(self.dir, "pty")
        self.fake = subprocess.Popen([sys.executable, TOOL, "fake", "--rate", "100", "--servo-model",
                                      "feetech", "--link", self.pty],
                                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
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

    def test_caps(self):
        for extra in (("--amplitude", "0.31"), ("--pwm", "501"), ("--kp", "301"),
                      ("--window", "0.6"), ("--amplitude", "0.2", "--window", "0.2")):
            p, out = self.step("--i-am-at-the-bench", "--allow-fake", *extra)
            self.assert_never_torqued(p, out)
            self.assertIn("refused", p.stderr, extra)
        p, _ = self.step("--i-am-at-the-bench", "--allow-fake", "--pwm", "600", "--allow-pwm-above-500",
                         confirm="no\n")
        self.assertIn("not confirmed", p.stderr)  # past the argument checks


if __name__ == "__main__":
    unittest.main()
