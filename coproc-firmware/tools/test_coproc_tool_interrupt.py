"""Ctrl-C on the listen-only subcommands ends quietly: one line on stderr, exit 130, no traceback.
`step` and `sweep` have their own handling (torque off first, then 130), tested in test_step.py
and test_sweep.py.

    python3 -m unittest coproc-firmware/tools/test_coproc_tool_interrupt.py      (from the repository root)
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import time
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import coproc_tool as ct  # noqa: E402

TOOL = os.path.join(HERE, "coproc_tool.py")


class QuietInterrupt(unittest.TestCase):
    def test_main_catches_keyboard_interrupt(self):
        for mode, extra in (("watch", []), ("stats", []), ("ages", []), ("stress", []), ("bench", [])):
            with self.subTest(mode=mode):
                with mock.patch.object(ct, f"run_{mode}", side_effect=KeyboardInterrupt), \
                        mock.patch.object(sys, "argv", ["coproc_tool.py", mode, "--port", "x", *extra]), \
                        mock.patch("sys.stderr") as err:
                    self.assertEqual(ct.main(), 130)
                written = "".join(c.args[0] for c in err.write.call_args_list)
                self.assertIn(f"{mode}: interrupted", written)

    def test_watch_against_the_fake_on_sigint(self):
        fake = subprocess.Popen([sys.executable, TOOL, "fake"], stdout=subprocess.PIPE, text=True)
        try:
            port = fake.stdout.readline().strip()
            self.assertTrue(port)
            w = subprocess.Popen([sys.executable, TOOL, "watch", "--port", port, "--seconds", "30"],
                                 stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            time.sleep(1.5)  # past the hello, into the loop
            w.send_signal(signal.SIGINT)
            out, err = w.communicate(timeout=10)
            self.assertEqual(w.returncode, 130, err)
            self.assertNotIn("Traceback", err)
            self.assertIn("watch: interrupted", err)
        finally:
            fake.kill()
            fake.wait()


if __name__ == "__main__":
    unittest.main()
