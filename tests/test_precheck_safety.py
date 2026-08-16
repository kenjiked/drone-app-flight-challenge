import os
import sys
import unittest
from unittest import mock

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if SRC not in sys.path: sys.path.insert(0, SRC)

import flight_service
from dronekit import LocationGlobal


class EnvMixin:
    def degraded(self, value):
        return mock.patch.dict(os.environ, {"DRONE_ALLOW_DEGRADED": value} if value else {}, clear=True)


class PrecheckTests(unittest.TestCase, EnvMixin):
    def run_precheck(self):
        manager = flight_service.FlightManager()
        with mock.patch.object(flight_service.geo_safety, "osm_hazards_near", side_effect=OSError("offline")), \
             mock.patch.object(flight_service.geo_safety, "weather_now", side_effect=OSError("offline")), \
             mock.patch.object(flight_service.geo_safety, "daylight_status",
                               return_value={"ok": True, "why": None, "sunrise": "05:00", "sunset": "18:00"}), \
             mock.patch.object(flight_service.geo_safety, "fetch_elevations",
                               side_effect=lambda points: [10.0] * len(points)):
            return manager.precheck(50, 20, lat=35.0, lon=139.0)

    def test_external_failure_is_fail_closed_by_default(self):
        with self.degraded(None): result = self.run_precheck()
        self.assertFalse(result["ok"])
        self.assertFalse(result["degraded"])

    def test_explicit_degraded_mode_allows_with_reasons(self):
        with self.degraded("1"): result = self.run_precheck()
        self.assertTrue(result["ok"])
        self.assertTrue(result["degraded"])
        self.assertTrue(result["degraded_reasons"])


class StickyParameters(dict):
    def __init__(self, failures=()):
        super().__init__(); self.failures = set(failures)
    def __setitem__(self, key, value):
        if key not in self.failures: super().__setitem__(key, value)


class SafetyParameterTests(unittest.TestCase, EnvMixin):
    def invoke(self, failures, degraded=None):
        manager = flight_service.FlightManager()
        vehicle = type("Vehicle", (), {"parameters": StickyParameters(failures), "armed": False})()
        clock = [0.0]
        def now(): return clock[0]
        def sleep(seconds): clock[0] += seconds
        with self.degraded(degraded), mock.patch.object(flight_service.time, "time", side_effect=now), \
             mock.patch.object(flight_service.time, "sleep", side_effect=sleep):
            manager._apply_safety_parameters(vehicle, LocationGlobal(35, 139, 20),
                                             [[35.0001, 139.0001]], 20)
        return manager, vehicle

    def test_required_failure_blocks_before_arm(self):
        with self.assertRaisesRegex(RuntimeError, "will not arm"):
            self.invoke({"FENCE_ENABLE"})

    def test_required_failure_only_continues_when_degraded(self):
        manager, vehicle = self.invoke({"FENCE_ENABLE"}, "1")
        self.assertFalse(vehicle.armed)
        self.assertTrue(manager.snapshot()["degraded"])
        events = [e for e in manager.snapshot()["events"] if "SAFETY DEGRADED" in e["text"]]
        self.assertTrue(events)
        self.assertTrue(all(e["sev"] <= 3 for e in events))

    def test_optional_failure_does_not_block(self):
        manager, _ = self.invoke({"RTL_ALT_M"})
        self.assertFalse(manager.snapshot()["degraded"])


if __name__ == "__main__": unittest.main()
