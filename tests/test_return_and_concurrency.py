import os
import sys
import threading
import unittest
from unittest import mock

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if SRC not in sys.path: sys.path.insert(0, SRC)

import flight_service
import patrol_spine


class Mode:
    def __init__(self, name): self.name = name


class ReturnVehicle:
    def __init__(self, armed=True, disarm_at=None):
        self.armed = armed
        self.mode = Mode("RTL")
        self.last_heartbeat = 0
        self._closed = False
        self.disarm_at = disarm_at
        self.polls = 0


class ReturnTests(unittest.TestCase):
    def run_wait(self, vehicle, timeout=4, land_after=2):
        clock = [0.0]
        modes = []
        def now(): return clock[0]
        def sleep(seconds):
            clock[0] += seconds
            vehicle.polls += 1
            if vehicle.disarm_at is not None and clock[0] >= vehicle.disarm_at:
                vehicle.armed = False
        def wait_mode(v, name, timeout=15):
            modes.append(name); v.mode = Mode(name)
        with mock.patch.object(patrol_spine.time, "time", side_effect=now), \
             mock.patch.object(patrol_spine.time, "sleep", side_effect=sleep), \
             mock.patch.object(patrol_spine, "_wait_mode", side_effect=wait_mode):
            patrol_spine._wait_disarmed(vehicle, timeout=timeout, land_after=land_after)
        return modes

    def test_low_altitude_does_not_count_while_armed(self):
        vehicle = ReturnVehicle(armed=True)
        vehicle.altitude = 0
        with self.assertRaisesRegex(RuntimeError, "disarm not confirmed"):
            self.run_wait(vehicle)

    def test_timeout_never_reports_landing_confirmation(self):
        with self.assertRaisesRegex(RuntimeError, "landing/disarm not confirmed"):
            self.run_wait(ReturnVehicle(armed=True))

    def test_disarm_is_success(self):
        self.assertEqual(self.run_wait(ReturnVehicle(armed=True, disarm_at=1)), [])

    def test_land_fallback_fires_once(self):
        modes = self.run_wait(ReturnVehicle(armed=True, disarm_at=3.5), timeout=5, land_after=2)
        self.assertEqual(modes, ["LAND"])


class ConcurrencyTests(unittest.TestCase):
    def test_only_one_simultaneous_start_succeeds(self):
        manager = flight_service.FlightManager()
        release = threading.Event()
        manager._run = lambda *args: release.wait(1)
        barrier = threading.Barrier(3)
        outcomes = []
        def invoke():
            barrier.wait()
            try:
                manager.start(lat=35, lon=139, connect_str="fake")
                outcomes.append("ok")
            except RuntimeError:
                outcomes.append("error")
        threads = [threading.Thread(target=invoke) for _ in range(2)]
        for thread in threads: thread.start()
        barrier.wait()
        for thread in threads: thread.join()
        release.set()
        self.assertCountEqual(outcomes, ["ok", "error"])


if __name__ == "__main__": unittest.main()
