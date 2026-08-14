import os
import signal
import subprocess
import sys
import unittest
from unittest import mock

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if SRC not in sys.path: sys.path.insert(0, SRC)

import plan_and_fly


class FakeProcess:
    pid = 4321
    def __init__(self): self.waits = 0
    def poll(self): return None
    def wait(self, timeout):
        self.waits += 1
        if self.waits <= 2: raise subprocess.TimeoutExpired("fake", timeout)


class ProcessCleanupTests(unittest.TestCase):
    def test_stop_targets_owned_pgid_and_never_pkill_by_default(self):
        proc = FakeProcess()
        kills = []
        with mock.patch.object(plan_and_fly.os, "getpgid", return_value=9876), \
             mock.patch.object(plan_and_fly.os, "killpg", side_effect=lambda pgid, sig: kills.append((pgid, sig))), \
             mock.patch.object(plan_and_fly.subprocess, "run") as run:
            plan_and_fly.stop_sitl(proc, force_cleanup=False)
        self.assertEqual(kills, [(9876, signal.SIGTERM), (9876, signal.SIGKILL)])
        run.assert_not_called()

    def test_launch_refuses_occupied_port_without_starting_process(self):
        # CI sandboxes may forbid listening sockets, so fake the port-occupancy boundary.
        # Safety contract: launch_sitl must not reach Popen when the port is occupied.
        with mock.patch.object(plan_and_fly, "_port_is_open", return_value=True), \
             mock.patch.object(plan_and_fly.subprocess, "Popen") as popen:
            with self.assertRaisesRegex(RuntimeError, "in use"):
                plan_and_fly.launch_sitl(35, 139)
            popen.assert_not_called()

    def test_main_turns_launch_error_into_exit_code(self):
        with mock.patch.object(sys, "argv", ["plan_and_fly.py", "Tokyo"]), \
             mock.patch.object(plan_and_fly, "geocode", return_value=(35, 139, "fake")), \
             mock.patch.object(plan_and_fly, "launch_sitl", side_effect=RuntimeError("port busy")):
            self.assertEqual(plan_and_fly.main(), 1)


if __name__ == "__main__": unittest.main()
