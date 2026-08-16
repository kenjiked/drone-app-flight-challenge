import io
import json
import os
import sys
import unittest
from unittest import mock

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if SRC not in sys.path:
    sys.path.insert(0, SRC)

import flight_service
import geo_safety


class TerrainAGLTests(unittest.TestCase):
    def precheck(self, elevation_effect, altitude=20, corners=None):
        manager = flight_service.FlightManager()
        daylight = {"ok": True, "why": None, "sunrise": "06:00", "sunset": "18:00"}
        weather = {"wind": 1.0, "gust": 2.0, "rain": 0.0}
        with mock.patch.object(geo_safety, "fetch_elevations",
                               side_effect=elevation_effect) as elevation, \
             mock.patch.object(geo_safety, "osm_hazards_near", return_value={}), \
             mock.patch.object(geo_safety, "daylight_status", return_value=daylight), \
             mock.patch.object(geo_safety, "weather_now", return_value=weather):
            result = manager.precheck(
                50, altitude, lat=35.0, lon=139.0, corners=corners,
                home_lat=35.0, home_lon=139.0)
        return result, elevation

    def test_flat_terrain_has_altitude_as_agl_and_passes(self):
        result, _ = self.precheck(lambda points: [30.0] * len(points), altitude=20)
        terrain = result["checks"]["terrain"]
        self.assertTrue(terrain["ok"])
        self.assertIn("20.0 m AGL", terrain["detail"])

    def test_hill_above_flight_altitude_blocks(self):
        def hill(points):
            values = [30.0] * len(points)
            values[-1] = 51.0
            return values
        result, _ = self.precheck(hill, altitude=20)
        terrain = result["checks"]["terrain"]
        self.assertFalse(terrain["ok"])
        self.assertEqual(terrain["level"], "block")
        self.assertIn("-1.0 m AGL", terrain["detail"])

    def test_clearance_just_below_threshold_warns_without_blocking(self):
        def slope(points):
            values = [30.0] * len(points)
            values[-1] = 40.1
            return values
        result, _ = self.precheck(slope, altitude=20)
        terrain = result["checks"]["terrain"]
        self.assertFalse(terrain["ok"])
        self.assertEqual(terrain["level"], "warn")
        self.assertTrue(result["ok"])

    def test_fetch_failure_is_unknown_and_blocked(self):
        result, _ = self.precheck(OSError("offline"))
        terrain = result["checks"]["terrain"]
        self.assertEqual(terrain["status"], "UNKNOWN")
        self.assertEqual(terrain["level"], "block")
        self.assertFalse(terrain["ok"])
        self.assertNotIn("clears", terrain["label"].lower())

    def test_mismatched_response_count_is_unknown_and_blocked(self):
        class Response(io.BytesIO):
            def __enter__(self):
                return self

            def __exit__(self, *args):
                return False

        response = Response(json.dumps({"elevation": [30.0]}).encode("utf-8"))
        with mock.patch("urllib.request.urlopen", return_value=response):
            with self.assertRaisesRegex(ValueError, "count does not match"):
                geo_safety.fetch_elevations([[35.0, 139.0], [35.1, 139.1]])

        def mismatch(points):
            raise ValueError("elevation response count does not match request")
        result, _ = self.precheck(mismatch)
        terrain = result["checks"]["terrain"]
        self.assertEqual(terrain["status"], "UNKNOWN")
        self.assertEqual(terrain["level"], "block")

    def test_large_polygon_never_exceeds_sixty_samples(self):
        corners = [[35.0 + (i % 2) * 0.5, 139.0 + (i // 2) * 0.5]
                   for i in range(80)]
        result, elevation = self.precheck(
            lambda points: [30.0] * len(points), corners=corners)
        self.assertIn("terrain", result["checks"])
        self.assertLessEqual(len(elevation.call_args.args[0]), 60)

    def test_elevation_api_is_called_once_per_precheck(self):
        _, elevation = self.precheck(lambda points: [30.0] * len(points))
        self.assertEqual(elevation.call_count, 1)


if __name__ == "__main__":
    unittest.main()
