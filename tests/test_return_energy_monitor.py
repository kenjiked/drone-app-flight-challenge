import os
import sys
import unittest
from unittest import mock

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if SRC not in sys.path:
    sys.path.insert(0, SRC)

import flight_service


class Value:
    pass


class Mode:
    def __init__(self, name):
        self.name = name


class FakeVehicle:
    def __init__(self, lat, lon, altitude, battery):
        self.attitude = Value()
        self.attitude.roll = 0.0
        self.attitude.pitch = 0.0
        self.location = Value()
        self.location.global_frame = Value()
        self.location.global_frame.lat = lat
        self.location.global_frame.lon = lon
        self.location.global_relative_frame = Value()
        self.location.global_relative_frame.alt = altitude
        self.battery = Value()
        self.battery.level = battery
        self.commands = Value()
        self.commands.next = 1
        self.mode = Mode("AUTO")
        self.armed = True
        self.ekf_ok = True
        self.gps_0 = Value()
        self.gps_0.fix_type = 3
        self.gps_0.satellites_visible = 12
        self.is_armable = True
        self.system_status = Value()
        self.system_status.state = "ACTIVE"


class ReturnEnergyMonitorTests(unittest.TestCase):
    HOME_LAT = 35.0
    HOME_LON = 139.0

    def assess(self, distance_m, battery, altitude=20.0, repeats=1):
        manager = flight_service.FlightManager()
        manager._set(home_lat=self.HOME_LAT, home_lon=self.HOME_LON, phase="patrol")
        # At this latitude, this conversion is accurate enough for threshold tests.
        lon = self.HOME_LON + distance_m / (111320.0 * 0.819152)
        vehicle = FakeVehicle(self.HOME_LAT, lon, altitude, battery)
        center = Value()
        center.lat = self.HOME_LAT
        center.lon = self.HOME_LON
        rtl_requests = []

        def request_mode(v, name):
            rtl_requests.append(name)
            v.mode = Mode(name)

        clock = [1000.0]
        with mock.patch.object(flight_service.time, "time", side_effect=lambda: clock[0]), \
             mock.patch.object(flight_service, "distance_to_current_waypoint", return_value=50), \
             mock.patch.object(flight_service, "_wait_mode", side_effect=request_mode):
            for _ in range(repeats):
                manager._push_telemetry(vehicle, center, 10000)
                clock[0] += 1.0
        return manager.snapshot(), rtl_requests

    def test_far_and_low_battery_requests_rtl_only_once(self):
        state, requests = self.assess(1000, 20, repeats=3)
        self.assertLess(state["return_margin"], flight_service.RETURN_MARGIN_RTL)
        self.assertEqual(requests, ["RTL"])

    def test_near_and_high_battery_does_not_intervene(self):
        state, requests = self.assess(100, 80)
        self.assertTrue(state["return_margin_ok"])
        self.assertEqual(requests, [])

    def test_unknown_battery_is_unknown_and_does_not_intervene(self):
        state, requests = self.assess(1000, None)
        self.assertIsNone(state["return_margin"])
        self.assertIsNone(state["return_margin_ok"])
        self.assertEqual(requests, [])

    def test_warning_margin_does_not_request_rtl(self):
        state, requests = self.assess(500, 20)
        self.assertGreaterEqual(state["return_margin"], flight_service.RETURN_MARGIN_RTL)
        self.assertLess(state["return_margin"], flight_service.RETURN_MARGIN_WARN)
        self.assertFalse(state["return_margin_ok"])
        self.assertTrue(any(event["text"] == "Return margin is getting low"
                            for event in state["events"]))
        self.assertEqual(requests, [])


if __name__ == "__main__":
    unittest.main()
