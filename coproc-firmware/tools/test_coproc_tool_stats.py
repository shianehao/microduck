"""Tests for `coproc_tool.py stats --seconds N`: which `bus` members are shown as a difference
(counters) and which as the latest value (masks, read-backs, maxima). Synthetic answers only.

    python3 -m unittest coproc-firmware/tools/test_coproc_tool_stats.py      (from the repository root)
"""

from __future__ import annotations

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import coproc_tool as ct  # noqa: E402

BEFORE = {"driver": "feetech", "cycles": 100, "replies": 90, "timeouts": 10, "stale": 0x0001,
          "present": 0x1000, "cycle_max_us": 900, "poll_max_us": 300, "late_us_max": 40,
          "first_us_min": 80, "first_us_max": 700, "first_us_hist": [1, 2, 3, 4, 5, 6],
          "rx_bytes": 1000, "ctl_reads": 10, "ctl_replies": 9, "ctl_known": 0x1000,
          "torque_read": 0x1000, "ctl_mismatch": 0, "kp_read": 2, "kd_read": 5, "limit_read": 339}
AFTER = {"driver": "feetech", "cycles": 350, "replies": 330, "timeouts": 20, "stale": 0x0000,
         "present": 0x1000, "cycle_max_us": 950, "poll_max_us": 300, "late_us_max": 60,
         "first_us_min": 70, "first_us_max": 710, "first_us_hist": [2, 4, 6, 8, 10, 12],
         "rx_bytes": 4000, "ctl_reads": 30, "ctl_replies": 29, "ctl_known": 0x1000,
         "torque_read": 0x1000, "ctl_mismatch": 0x1000, "kp_read": 2, "kd_read": 5, "limit_read": 339}


class BusDelta(unittest.TestCase):
    def test_counters_are_differences(self):
        d = ct.bus_delta(AFTER, BEFORE)
        self.assertEqual(d["cycles"], 250)
        self.assertEqual(d["replies"], 240)
        self.assertEqual(d["timeouts"], 10)
        self.assertEqual(d["rx_bytes"], 3000)
        self.assertEqual(d["ctl_reads"], 20)
        self.assertEqual(d["ctl_replies"], 20)
        self.assertEqual(d["first_us_hist"], [1, 2, 3, 4, 5, 6])

    def test_masks_readbacks_and_maxima_are_the_latest_value(self):
        d = ct.bus_delta(AFTER, BEFORE)
        for k in ("driver", "stale", "present", "ctl_known", "torque_read", "ctl_mismatch",
                  "kp_read", "kd_read", "limit_read", "cycle_max_us", "poll_max_us", "late_us_max",
                  "first_us_min", "first_us_max"):
            self.assertEqual(d[k], AFTER[k], k)
        self.assertEqual(d["ctl_known"], 0x1000)  # the bench's report: this came out 0
        self.assertEqual(d["kp_read"], 2)

    def test_unlisted_member_defaults_to_latest_value(self):
        d = ct.bus_delta({"cycles": 5, "new_state": 7}, {"cycles": 2, "new_state": 3})
        self.assertEqual(d, {"cycles": 3, "new_state": 7})

    def test_member_missing_from_the_first_answer(self):
        before = {k: v for k, v in BEFORE.items() if k not in ("ctl_reads", "kp_read", "cycles")}
        d = ct.bus_delta(AFTER, before)
        self.assertEqual(d["ctl_reads"], AFTER["ctl_reads"])  # a count with no start: its total
        self.assertEqual(d["cycles"], AFTER["cycles"])
        self.assertEqual(d["kp_read"], 2)
        self.assertEqual(d["replies"], 240)

    def test_no_first_answer_and_booleans(self):
        self.assertEqual(ct.bus_delta(AFTER, None), AFTER)
        self.assertEqual(ct.bus_delta({"cycles": True}, {"cycles": False}), {"cycles": True})

    def test_every_counter_is_a_member_the_firmware_writes(self):
        src = open(os.path.join(HERE, "..", "core", "coproc.cpp")).read()
        for k in ct.BUS_COUNTERS:
            self.assertIn(f'"{k}"', src, k)


if __name__ == "__main__":
    unittest.main()
