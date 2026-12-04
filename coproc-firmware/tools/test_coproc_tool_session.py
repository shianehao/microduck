"""Tests for the session in `coproc_tool.py` (protocol 6, coproc.md §3.1.1): the fake co-processor's
model of hello's `present` and `write`, the hellos the tool sends, and `check --present/--write`
against the fake. `step`'s own narrowing is in test_step.py. Nothing here opens a real serial port.

    python3 -m unittest coproc-firmware/tools/test_coproc_tool_session.py      (from the repository root)
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import coproc_tool as ct  # noqa: E402

TOOL = os.path.join(HERE, "coproc_tool.py")


def fake(present=ct.ALL_JOINTS, read_only=False):
    return ct.Fake(50.0, present=present, read_only=read_only)


def say(f: ct.Fake, method: str, rid: int, params: dict) -> list[dict]:
    """One request line to the fake; what it answered (its `state`s are not produced here)."""
    f.out.clear()
    f.line(ct.dumps({"id": rid, "method": method, "params": params}))
    return [json.loads(x) for x in f.out]


def cmd(torque=None, kp=None, pwm=None):
    return {"targets": [0.1] * ct.NUM_JOINTS, "kp": kp, "torque": torque, "pwm": pwm}


class FakeSession(unittest.TestCase):
    def test_absent_fields_are_the_builds_joints_read_only(self):
        f = fake(present=0x7800)
        (a,) = say(f, "hello", 1, {"protocol": 5})  # a host from before protocol 6
        self.assertEqual(a["result"]["bus"]["present"], 0x7800)
        self.assertIs(a["result"]["bus"]["writable"], False)
        (a,) = say(f, "cmd", 2, cmd(torque=True, kp=120))
        self.assertEqual(a["error"]["code"], 1)
        self.assertIn("write", a["error"]["message"])
        self.assertIsNot(f.torque, True)
        self.assertEqual(f.applied, 2)  # applied all the same: the watchdog is fed

    def test_present_narrows_and_may_not_widen(self):
        f = fake(present=0x7800)
        (a,) = say(f, "hello", 1, {"protocol": 6, "present": 0x1000, "write": True})
        self.assertEqual(a["result"]["bus"]["present"], 0x1000)
        self.assertIs(a["result"]["bus"]["writable"], True)
        for bad in (0x0001, 0x8000, -1, "0x1000", True):
            (a,) = say(f, "hello", 2, {"protocol": 6, "present": bad, "write": True})
            self.assertEqual(a["error"]["code"], -32602, bad)
        self.assertEqual(f.session_present, 0x1000)
        f.positions = [0.5] * ct.NUM_JOINTS
        f.out.clear()
        f.state()
        positions = json.loads(f.out[0])["params"]["positions"]
        self.assertEqual(positions[12], 0.5)
        self.assertEqual(positions[0], 0.0)

    def test_a_read_only_build_refuses_write(self):
        f = fake(read_only=True)
        (a,) = say(f, "hello", 1, {"protocol": 6, "write": True, "watchdog_hold_ms": 40,
                                   "watchdog_limp_ms": 300})
        self.assertEqual(a["error"]["code"], -32602)
        self.assertIn("read-only", a["error"]["message"])
        self.assertEqual(f.hold_ms, ct.DEFAULT_HOLD_MS)  # all or nothing
        (a,) = say(f, "hello", 2, {"protocol": 6})
        self.assertIs(a["result"]["bus"]["writable"], False)

    def test_writes_and_a_changed_session_turns_torque_off(self):
        f = fake()
        say(f, "hello", 1, {"protocol": 6, "write": True})
        self.assertEqual(say(f, "cmd", 2, cmd(torque=True, kp=120, pwm=300)), [])
        self.assertIs(f.torque, True)
        self.assertEqual(f.kp, 120)
        say(f, "hello", 3, {"protocol": 6, "write": True})  # the same session: left alone
        self.assertIs(f.torque, True)
        say(f, "hello", 4, {"protocol": 6, "write": True, "present": 0x1000})
        self.assertIs(f.torque, False)


class Hellos(unittest.TestCase):
    """Every hello a Host sends carries its session, so a later one does not change it."""

    class Recorder:
        def __init__(self):
            self.sent = []

        def read(self):
            import time
            time.sleep(0.01)
            return b""

        def write(self, data):
            self.sent.append(json.loads(data))

    def test_a_host_asks_for_its_session_every_time(self):
        link = self.Recorder()
        h = ct.Host(link, present=0x1000, write=True)
        h.hello({"joints": ct.NUM_JOINTS, "watchdog_hold_ms": 100, "watchdog_limp_ms": 500})
        h.hello()
        for m in link.sent:
            self.assertEqual(m["params"]["protocol"], ct.PROTOCOL)
            self.assertEqual(m["params"]["present"], 0x1000)
            self.assertIs(m["params"]["write"], True)
        self.assertEqual(link.sent[0]["params"]["watchdog_limp_ms"], 500)

    def test_by_default_the_builds_joints_read_only(self):
        link = self.Recorder()
        ct.Host(link).hello()
        self.assertNotIn("present", link.sent[0]["params"])
        self.assertNotIn("write", link.sent[0]["params"])

    def test_present_masks_are_parsed_and_bounded(self):
        self.assertEqual(ct.joint_mask("0x7800"), 0x7800)
        self.assertEqual(ct.joint_mask("4096"), 4096)
        for bad in ("0x8000", "-1", "joint12"):
            with self.assertRaises(Exception):
                ct.joint_mask(bad)

    def test_the_session_line(self):
        line = ct.session_line({"bus": {"present": 0x1000, "writable": False}},
                               ct.Host(self.Recorder(), present=0x1000))
        self.assertIn("present 0x1000: joints 12", line)
        self.assertIn("read-only", line)
        self.assertIn("mode not reported", ct.session_line({"bus": {"present": 1}}))


class CheckSession(unittest.TestCase):
    """`check` against the fake it starts: read-only by default, verifying the refusals; `--write`
    and `--present`, verifying torque comes back and the mask is the one asked for."""

    def check(self, *extra):
        p = subprocess.run([sys.executable, TOOL, "check", "--skip-overlong", *extra],
                           capture_output=True, text=True, timeout=120)
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        return p.stdout

    def test_read_only_by_default(self):
        out = self.check()
        self.assertIn("read-only (asked: the build's joints, read-only)", out)
        self.assertIn("PASS read-only session: torque true is refused, torque stays off", out)
        self.assertIn("PASS read-only session: and the cmd is answered code 1", out)
        self.assertNotIn("torque true brings it back", out)

    def test_write_and_present(self):
        out = self.check("--write", "--present", "0x1000")
        self.assertIn("session: present 0x1000: joints 12 (JOINT_IDS order), writable", out)
        self.assertIn("PASS the session's present is hello's", out)
        self.assertIn("PASS torque true brings it back", out)


if __name__ == "__main__":
    unittest.main()
