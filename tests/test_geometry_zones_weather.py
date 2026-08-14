import io
import json
import math
import os
import sys
import unittest
from unittest import mock

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if SRC not in sys.path:
    sys.path.insert(0, SRC)

import geo_safety
import patrol_spine
from dronekit import LocationGlobal


class GeometryTests(unittest.TestCase):
    def test_longitude_only_distance_uses_latitude_correction(self):
        a = LocationGlobal(35.6812, 139.7671, 0)
        b = LocationGlobal(35.6812, 139.7771, 0)
        expected = geo_safety.haversine_m(a.lat, a.lon, b.lat, b.lon)
        self.assertAlmostEqual(patrol_spine.get_distance_metres(a, b), expected, places=6)
        self.assertGreater(expected, 900)
        self.assertLess(expected, 910)

    def test_location_offset_round_trip_components(self):
        origin = LocationGlobal(35.6812, 139.7671, 10)
        moved = patrol_spine.get_location_metres(origin, 120, 80)
        north_only = patrol_spine.get_location_metres(origin, 120, 0)
        east_only = patrol_spine.get_location_metres(origin, 0, 80)
        self.assertAlmostEqual(patrol_spine.get_distance_metres(origin, north_only), 120, delta=0.3)
        self.assertAlmostEqual(patrol_spine.get_distance_metres(origin, east_only), 80, delta=0.3)
        self.assertAlmostEqual(patrol_spine.get_distance_metres(origin, moved), math.hypot(120, 80), delta=0.4)

    def test_square_sides_and_diagonals(self):
        corners = geo_safety.square_corners(35.6812, 139.7671, 100)
        for i in range(4):
            a, b = corners[i], corners[(i + 1) % 4]
            self.assertAlmostEqual(geo_safety.haversine_m(a[0], a[1], b[0], b[1]), 100, delta=0.3)
        self.assertAlmostEqual(geo_safety.haversine_m(*corners[0], *corners[2]), math.sqrt(2) * 100, delta=0.4)

    def test_waypoint_cache_bounds_returns_none(self):
        class Commands(list): pass
        commands = Commands(); commands.next = 2
        vehicle = type("Vehicle", (), {"commands": commands})()
        self.assertIsNone(patrol_spine.distance_to_current_waypoint(vehicle))


class ZoneTests(unittest.TestCase):
    def setUp(self):
        self.old = geo_safety.CAUTION_ZONES
        geo_safety.CAUTION_ZONES = [("test", "zone", [[0, 0], [0, 2], [2, 2], [2, 0]])]

    def tearDown(self):
        geo_safety.CAUTION_ZONES = self.old

    def test_edge_crossing_with_all_vertices_outside(self):
        self.assertTrue(geo_safety.zones_hit([[-1, 1], [3, 1]]))

    def test_zone_fully_inside_route(self):
        self.assertTrue(geo_safety.zones_hit([[-1, -1], [-1, 3], [3, 3], [3, -1]]))

    def test_far_route_does_not_hit(self):
        self.assertEqual(geo_safety.zones_hit([[10, 10], [10, 11], [11, 11]]), [])

    def test_boundary_touch_counts_as_hit(self):
        # Contract: treat a vertex or edge touching the boundary as an intersection.
        self.assertTrue(geo_safety.zones_hit([[-1, -1], [0, 0], [-1, 1]]))


class WeatherTests(unittest.TestCase):
    class Response(io.BytesIO):
        def __enter__(self): return self
        def __exit__(self, *args): return False

    def call(self, payload):
        response = self.Response(json.dumps(payload).encode())
        with mock.patch("urllib.request.urlopen", return_value=response):
            return geo_safety.weather_now(35, 139)

    def test_missing_fields_are_not_zero_weather(self):
        with self.assertRaises(ValueError):
            self.call({"current": {}})

    def test_invalid_and_nonfinite_values_rejected(self):
        base = {"time": "2026-08-14T12:00", "wind_speed_10m": 1,
                "wind_gusts_10m": 2, "precipitation": 0}
        for bad in ("wind", float("nan"), float("inf")):
            obj = dict(base); obj["wind_speed_10m"] = bad
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.call({"current": obj})

    def test_valid_weather_parses(self):
        got = self.call({"current": {"time": "2026-08-14T12:00", "wind_speed_10m": "1.5",
                                     "wind_gusts_10m": 3, "precipitation": 0.2}})
        self.assertEqual(got, {"wind": 1.5, "gust": 3.0, "rain": 0.2})


if __name__ == "__main__":
    unittest.main()
