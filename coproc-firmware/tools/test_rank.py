"""Tests for `step_analysis.py --rank`: ordering, outliers, assignment, pinning, pooling by label.
Most of it runs on stubbed analyses (the fits take seconds each); one test runs the real analysis
on a short synthetic recording to prove the numbers the table reads are there.

    python3 -m unittest coproc-firmware/tools/test_rank.py      (from the repository root)
"""

from __future__ import annotations

import contextlib
import io
import json
import os
import re
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import coproc_tool as ct  # noqa: E402
import step_analysis as sa  # noqa: E402

RUST = os.path.join(HERE, "..", "..", "duck-ipc-proto", "src", "lib.rs")


def stub_recording(label: str, servo_id: int, started: str) -> dict:
    """A recording `rank` accepts (it has a step) and the stub analysis keys on; no frames."""
    return {"format": "microduck-step/1", "segments": [{"kp": 50}], "frames": [],
            "meta": {"joint": servo_id, "servo_id": servo_id, "started": started, "firmware": label}}


def fake_analysis(table: dict):
    """An `analyse` for `rank` that reads a label's numbers from `table`: {label: (friction mN·m,
    s)}, or (friction, s, P2 moved, P2 settle)."""
    def analyse(recs, luwu=None, feetech=None, labels=None, same_servo=False):
        label = recs[0]["meta"]["firmware"]
        f, s, *rest = table[label]
        moved, settle = rest if rest else (0.9, 0.5)
        return {"steps": [{"kp": 50, "moved_fraction": moved, "settling_time": settle},
                          {"kp": 100, "moved_fraction": 1.0, "settling_time": 0.2}],
                "refit_sets": {"feetech": {"static_friction": f / 1000, "scale": s},
                               "luwu": {"static_friction": f / 1000 * 0.8, "scale": s * 0.8}}}
    return analyse


def run_rank(table: dict, pins=None, ids=None) -> dict:
    ids = ids or {}
    labelled = {label: [stub_recording(label, ids.get(label, 10 + i), "2026-12-05 10:00:00")]
                for i, label in enumerate(table)}
    orig = sa.analyse
    sa.analyse = fake_analysis(table)
    try:
        return sa.rank(labelled, pins=pins)
    finally:
        sa.analyse = orig


def slots(out: dict) -> dict:
    return {a["id"]: a["label"] for a in out["assignment"] if a["label"]}


# Fifteen servos, friction 0.70 .. 1.40 mN·m in steps of 0.05, s falling with it (best first is
# s00); with `outlier` the last is 3× the rest.
def fleet(n=15, outlier=False) -> dict:
    t = {f"s{i:02}": (0.70 + 0.05 * i, 0.95 - 0.01 * i) for i in range(n)}
    if outlier:
        t[f"s{n - 1:02}"] = (3.0, 0.8)
    return t


class Constants(unittest.TestCase):
    def test_joints_match_the_rust_and_the_firmware_tool(self):
        self.assertEqual(list(sa.JOINT_IDS), ct.JOINT_IDS)
        if not os.path.exists(RUST):
            self.skipTest("duck-ipc-proto not alongside")
        with open(RUST) as f:
            src = f.read()
        names = re.search(r"JOINT_NAMES: \[&str; 15\] = \[(.*?)\];", src, re.S).group(1)
        ids = re.search(r"JOINT_IDS: \[u8; 15\] = \[(.*?)\];", src, re.S).group(1)
        self.assertEqual(list(sa.JOINT_NAMES), re.findall(r'"(\w+)"', names))
        self.assertEqual(list(sa.JOINT_IDS), [int(x) for x in re.findall(r"\d+", re.sub(r"//.*", "", ids))])

    def test_load_order_covers_every_joint_once_and_knees_first(self):
        flat = [i for g in sa.LOAD_ORDER for i in g]
        self.assertEqual(sorted(flat), sorted(sa.JOINT_IDS))
        self.assertEqual([sa.joint_name(i) for i in flat[:2]], ["right_knee", "left_knee"])
        self.assertEqual(sa.HEAD_SLOTS, (30, 31, 33, 32, 34))
        self.assertEqual([sa.joint_name(i) for i in sa.HEAD_SLOTS],
                         ["neck_pitch", "head_pitch", "head_roll", "head_yaw", "mouth"])


class Ordering(unittest.TestCase):
    def test_lowest_friction_first(self):
        out = run_rank({"a": (2.0, 0.9), "b": (0.7, 0.9), "c": (1.2, 0.9)})
        self.assertEqual([r["label"] for r in out["table"]], ["b", "c", "a"])
        self.assertEqual([r["rank"] for r in out["table"]], [1, 2, 3])

    def test_within_ten_percent_the_stiffer_goes_first(self):
        # 1.00 / 1.05 / 1.09 are one group (anchored on 1.00), by s; 1.12 is out of it.
        out = run_rank({"a": (1.00, 0.80), "b": (1.05, 0.95), "c": (1.09, 0.90), "d": (1.12, 1.2)})
        self.assertEqual([r["label"] for r in out["table"]], ["b", "c", "a", "d"])

    def test_the_order_does_not_depend_on_the_order_given(self):
        t = {"a": (1.00, 0.80), "b": (1.05, 0.95), "c": (1.09, 0.90), "d": (1.12, 1.2), "e": (0.5, 0.7)}
        want = [r["label"] for r in run_rank(t)["table"]]
        rev = dict(reversed(list(t.items())))
        self.assertEqual([r["label"] for r in run_rank(rev)["table"]], want)

    def test_columns(self):
        out = run_rank({"a": (1.0, 0.9, 0.75, 0.4)}, ids={"a": 13})
        r = out["table"][0]
        self.assertEqual((r["p2_moved"], r["p2_settle"], r["steps"]), (0.75, 0.4, 2))
        self.assertAlmostEqual(r["friction_luwu"], 0.0008)
        self.assertEqual(r["recorded_as"], [{"id": 13, "joint": 13}])
        text = sa.rank_report(out)
        self.assertIn("0.75", text)
        self.assertIn("13", text)


class Outliers(unittest.TestCase):
    def test_flagged_over_twice_the_median_and_only_given_head_or_mouth(self):
        out = run_rank(fleet(15, outlier=True))
        flagged = [r["label"] for r in out["table"] if r["outlier"]]
        self.assertEqual(flagged, ["s14"])
        self.assertEqual(out["table"][-1]["label"], "s14")
        self.assertEqual(slots(out)[34], "s14")
        self.assertIn("outlier: head/mouth only", sa.rank_report(out))
        # the rest take the load order in rank order, the best two to the knees
        self.assertEqual((slots(out)[13], slots(out)[23]), ("s00", "s01"))

    def test_several_outliers_take_the_head_heaviest_first_and_never_a_leg(self):
        t = {f"g{i}": (1.0 + 0.05 * i, 0.9) for i in range(10)}
        t.update({"o0": (3.0, 0.8), "o1": (3.5, 0.8), "o2": (4.0, 0.8)})
        out = run_rank(t)
        s = slots(out)
        # best outlier to the heaviest head slot, the worst nearest the mouth
        self.assertEqual((s[30], s[31], s[33]), ("o0", "o1", "o2"))
        legs = {i for g in sa.LOAD_ORDER[:5] for i in g}
        self.assertFalse({s[i] for i in legs} & {"o0", "o1", "o2"})
        self.assertEqual(out["unfilled"], [32, 34])
        self.assertEqual(out["notes"], [])

    def test_extra_non_outliers_fill_head_slots_before_outliers_do(self):
        t = fleet(15)
        t["s13"], t["s14"] = (3.0, 0.8), (3.5, 0.8)
        out = run_rank(t)
        s = slots(out)
        self.assertEqual([s[i] for i in (30, 31, 33)], ["s10", "s11", "s12"])
        self.assertEqual((s[32], s[34]), ("s13", "s14"))

    def test_the_real_bench_batch(self):
        fr = [0.62, 0.65, 0.80, 0.82, 1.03, 1.10, 1.23, 1.70, 2.68, 3.22, 3.40, 3.41, 3.69, 5.73, 11.17]
        t = {f"f{f:.2f}": (f, 0.9 - 0.01 * i) for i, f in enumerate(fr)}
        out = run_rank(t)
        s = slots(out)
        order = [i for g in sa.LOAD_ORDER[:5] for i in g]
        self.assertEqual([s[i] for i in order], [f"f{f:.2f}" for f in fr[:10]])
        self.assertEqual(s[20], "f3.22")
        self.assertEqual([s[i] for i in (30, 31, 33, 32, 34)],
                         ["f3.40", "f3.41", "f3.69", "f5.73", "f11.17"])
        self.assertEqual(out["unfilled"], [])
        self.assertEqual(out["unassigned"], [])
        self.assertNotIn("no slot for", sa.rank_report(out))

    def test_outliers_beyond_the_head_go_on_the_lightest_free_leg_joint_with_a_note(self):
        t = {f"g{i}": (1.0 + 0.05 * i, 0.9) for i in range(7)}
        t.update({f"o{i}": (3.0 + 0.1 * i, 0.8) for i in range(6)})
        out = run_rank(t)
        s = slots(out)
        self.assertEqual([s[i] for i in (30, 31, 33, 32, 34)], ["o0", "o1", "o2", "o3", "o4"])
        self.assertEqual(s[20], "o5")
        self.assertEqual(out["notes"], ["outlier on a leg joint: o5 → left_hip_yaw"])
        self.assertEqual(out["unfilled"], [21, 10])
        self.assertEqual(out["unassigned"], [])
        self.assertIn("note: outlier on a leg joint: o5 → left_hip_yaw", sa.rank_report(out))

    def test_no_outlier_in_a_uniform_fleet(self):
        self.assertFalse(any(r["outlier"] for r in run_rank(fleet(15))["table"]))

    def test_an_outlier_with_no_head_slot_left_is_unassigned(self):
        t = {f"o{i}": (3.0 + i * 0.1, 0.8) for i in range(6)}
        t.update({f"g{i}": (1.0, 0.9) for i in range(10)})
        out = run_rank(t)
        self.assertEqual(out["unassigned"], ["o5"])
        self.assertEqual([slots(out)[i] for i in (30, 31, 33, 32, 34)], ["o0", "o1", "o2", "o3", "o4"])
        legs = {i for g in sa.LOAD_ORDER[:5] for i in g}
        self.assertTrue(all(not s.startswith("o") for i, s in slots(out).items() if i in legs))


class Assignment(unittest.TestCase):
    def test_fifteen_in_load_order_pairs_consecutive(self):
        out = run_rank(fleet(15))
        s = slots(out)
        order = [i for g in sa.LOAD_ORDER for i in g]
        self.assertEqual([s[i] for i in order], [f"s{k:02}" for k in range(15)])
        for g in sa.LOAD_ORDER:
            if len(g) == 2:
                a, b = (int(s[i][1:]) for i in g)
                self.assertEqual(b, a + 1)
        self.assertEqual(out["unfilled"], [])
        self.assertEqual(out["unassigned"], [])

    def test_fewer_than_fifteen_fills_what_there_is(self):
        out = run_rank(fleet(5))
        s = slots(out)
        self.assertEqual(sorted(s), [12, 13, 14, 22, 23])  # knees, hip pitch pair, one ankle
        self.assertEqual(s[14], "s04")
        self.assertEqual(out["unfilled"], [24, 11, 21, 10, 20, 30, 31, 33, 32, 34])
        self.assertIn("unfilled: 24 (left_ankle)", sa.rank_report(out))

    def test_pin_is_respected_and_the_rest_flow_around_it(self):
        out = run_rank(fleet(15), pins={"s00": 34, "s05": 13})
        s = slots(out)
        self.assertEqual((s[34], s[13]), ("s00", "s05"))
        free = [f"s{k:02}" for k in range(15) if k not in (0, 5)]
        order = [i for g in sa.LOAD_ORDER for i in g if i not in (34, 13)]
        self.assertEqual([s[i] for i in order], free)
        self.assertEqual(len(set(s.values())), 15)

    def test_a_pinned_outlier_goes_where_pinned_with_a_note(self):
        out = run_rank(fleet(15, outlier=True), pins={"s14": 12})
        self.assertEqual(slots(out)[12], "s14")
        self.assertTrue(any("outlier" in n and "s14" in n for n in out["notes"]))
        self.assertNotIn(34, [i for i, s in slots(out).items() if s == "s14"])

    def test_bad_pins_are_refused(self):
        with self.assertRaises(ValueError):
            run_rank(fleet(3), pins={"nope": 13})
        with self.assertRaises(ValueError):
            run_rank(fleet(3), pins={"s00": 99})
        with self.assertRaises(ValueError):
            run_rank(fleet(3), pins={"s00": 13, "s01": 13})

    def test_renumbering_is_for_labels_whose_last_id_differs(self):
        # s00 was last recorded as 13 and gets 13: nothing to do. s01 (ID 12) goes to 23.
        out = run_rank(fleet(2), ids={"s00": 13, "s01": 12})
        self.assertEqual(out["renumber"], [{"label": "s01", "from": 12, "to": 23}])
        self.assertIn("s01: 12 → 23", sa.rank_report(out))

    def test_last_recorded_id_is_the_latest_started_not_the_last_given(self):
        recs = [stub_recording("x", 34, "2026-12-05 12:00:00"), stub_recording("x", 13, "2026-12-04 09:00:00")]
        out = {"steps": [], "refit_sets": {"feetech": {"static_friction": 0.001, "scale": 1.0},
                                           "luwu": {"static_friction": 0.001, "scale": 1.0}}}
        row = sa.rank_row("x", recs, out)
        self.assertEqual(row["last_id"], 34)
        self.assertEqual([r["id"] for r in row["recorded_as"]], [13, 34])

    def test_json_has_table_and_assignment(self):
        out = run_rank(fleet(3))
        back = json.loads(json.dumps(out, default=float))
        self.assertEqual(set(back), {"table", "assignment", "unfilled", "unassigned", "renumber", "notes"})
        self.assertEqual(len(back["assignment"]), 15)


class Pooling(unittest.TestCase):
    def two(self):
        ps = sa.feetech_set().with_friction(0.12)
        a = sa.synthesize(ps, 1.0, kps=(50,), hold=0.5, noise=0.0005, seed=3)
        b = sa.synthesize(ps, 1.0, kps=(50,), hold=0.5, noise=0.0005, seed=4)
        a["meta"].update(servo_id=13, joint=13, started="2026-12-04 10:00:00")
        b["meta"].update(servo_id=34, joint=34, started="2026-12-05 10:00:00")
        return a, b

    def test_the_default_still_refuses_and_same_servo_pools(self):
        a, b = self.two()
        with self.assertRaises(ValueError):
            sa.Pool([a, b])
        pool = sa.Pool([a, b], same_servo=True)
        self.assertEqual(len(pool.runs), 2)
        self.assertTrue(pool.pooled)

    def test_one_label_pools_recordings_made_under_two_ids(self):
        # The real analysis, once: it is what the table's numbers come from.
        a, b = self.two()
        out = sa.rank({"duckA": [a, b]})
        row = out["table"][0]
        self.assertEqual(row["steps"], 8)
        self.assertEqual(row["recorded_as"], [{"id": 13, "joint": 13}, {"id": 34, "joint": 34}])
        self.assertEqual(row["last_id"], 34)
        self.assertAlmostEqual(row["scale"], 1.0, delta=0.15)
        self.assertAlmostEqual(row["friction"] * 1000, 0.12 * 15.8, delta=0.5)
        self.assertGreater(row["p2_moved"], 0.5)
        self.assertEqual(slots(out)[13], "duckA")
        self.assertEqual(out["renumber"], [{"label": "duckA", "from": 34, "to": 13}])


class Cli(unittest.TestCase):
    def main(self, argv):
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            try:
                code = sa.main(argv)
            except SystemExit as e:
                code = e.code
        return code, out.getvalue(), err.getvalue()

    def setUp(self):
        self.orig = sa.analyse
        sa.analyse = fake_analysis({"x1": (0.8, 0.9), "x2": (1.5, 0.8), "x3": (4.0, 0.7)})
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.addCleanup(lambda: setattr(sa, "analyse", self.orig))

    def write(self, path, label, sid, started="2026-12-05 10:00:00", steps=True):
        rec = stub_recording(label, sid, started)
        if not steps:
            rec["segments"] = []
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            json.dump(rec, f)
        return path

    def test_rank_flag_with_pin_and_json(self):
        d = self.tmp.name
        p1 = self.write(f"{d}/a/run.json", "x1", 11)
        p2 = self.write(f"{d}/b/run.json", "x2", 12)
        p2b = self.write(f"{d}/c/run.json", "x2", 14, "2026-12-05 11:00:00")
        p3 = self.write(f"{d}/e/run.json", "x3", 13)
        outj = f"{d}/rank.json"
        code, out, err = self.main(["--rank", f"x1={p1}", f"x2={p2},{p2b}", f"x3={p3}",
                                    "--pin", "x3=34", "--json", outj])
        self.assertEqual(code, 0, err)
        self.assertIn("servo ranking: 3 servos", out)
        self.assertIn("x3: 13 → 34", out)
        self.assertIn("x2: 14 → 23", out)
        self.assertIn("outlier: head/mouth only", out)
        with open(outj) as f:
            data = json.load(f)
        self.assertEqual([r["label"] for r in data["table"]], ["x1", "x2", "x3"])
        self.assertEqual({a["id"]: a["label"] for a in data["assignment"]}[34], "x3")

    def test_rank_dir_labels_are_subdirectories_and_aborted_runs_are_skipped(self):
        d = f"{self.tmp.name}/classify"
        self.write(f"{d}/x1/angleA/run.json", "x1", 11)
        self.write(f"{d}/x1/angleB/run.json", "x1", 11)
        self.write(f"{d}/x1/aborted/run.json", "x1", 11, steps=False)
        self.write(f"{d}/x2/run.json", "x2", 12)
        open(f"{d}/notes.txt", "w").close()
        code, out, err = self.main(["--rank-dir", d])
        self.assertEqual(code, 0, err)
        self.assertIn("servo ranking: 2 servos", out)

    def test_usage_errors(self):
        for argv in (["--rank", "nolabel"], ["--rank", "x1=missing.json"], ["--rank-dir", "/nonexistent"],
                     ["--pin", "x1=13"], ["a.json", "--rank", "x1=b.json"]):
            code, _, err = self.main(argv)
            self.assertEqual(code, 2, argv)
            self.assertIn("error", err)
        p = self.write(f"{self.tmp.name}/a/run.json", "x1", 11)
        code, _, err = self.main(["--rank", f"x1={p}", "--pin", "x9=13"])
        self.assertEqual(code, 2)
        self.assertIn("no such label", err)


if __name__ == "__main__":
    unittest.main()
