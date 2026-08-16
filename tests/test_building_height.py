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


class BuildingHeightNormalizationTests(unittest.TestCase):
    def test_supported_height_formats_and_levels(self):
        cases = [
            ({"height": "30"}, 30.0, False),
            ({"height": "30 m"}, 30.0, False),
            ({"height": "30m"}, 30.0, False),
            ({"height": "98'"}, 98 * 0.3048, False),
            ({"height": "98 ft"}, 98 * 0.3048, False),
            ({"building:levels": "10"}, 30.0, True),
        ]
        for tags, expected, estimated in cases:
            with self.subTest(tags=tags):
                height, is_estimated = geo_safety.normalize_building_height(tags)
                self.assertAlmostEqual(height, expected)
                self.assertEqual(is_estimated, estimated)

    def test_invalid_height_is_unknown_not_zero_or_levels_fallback(self):
        height, estimated = geo_safety.normalize_building_height(
            {"height": "abc", "building:levels": "10"})
        self.assertIsNone(height)
        self.assertFalse(estimated)
        self.assertNotEqual(height, 0.0)


class BuildingPrecheckTests(unittest.TestCase):
    def precheck(self, hazards=None, error=None, altitude=20):
        manager = flight_service.FlightManager()
        daylight = {"ok": True, "why": None, "sunrise": "06:00", "sunset": "18:00"}
        weather = {"wind": 1.0, "gust": 2.0, "rain": 0.0}
        effect = error if error is not None else None
        with mock.patch.object(flight_service.geo_safety, "osm_hazards_near",
                               return_value=hazards, side_effect=effect) as overpass, \
             mock.patch.object(flight_service.geo_safety, "daylight_status", return_value=daylight), \
             mock.patch.object(flight_service.geo_safety, "weather_now", return_value=weather), \
             mock.patch.object(flight_service.geo_safety, "fetch_elevations",
                               side_effect=lambda points: [10.0] * len(points)):
            result = manager.precheck(50, altitude, lat=35.0, lon=139.0)
        return result, overpass

    def test_building_above_flight_altitude_warns(self):
        hazards = {"buildings": {"count": 1, "unknown_count": 0,
                                  "max_height_m": 35.0, "estimated": False,
                                  "name": "Test Tower"}}
        result, _ = self.precheck(hazards=hazards, altitude=20)
        building = result["checks"]["building"]
        self.assertFalse(building["ok"])
        self.assertEqual(building["level"], "warn")
        self.assertIn("35.0 m", building["detail"])

    def test_levels_estimate_is_disclosed(self):
        hazards = {"buildings": {"count": 1, "unknown_count": 0,
                                  "max_height_m": 15.0, "estimated": True,
                                  "name": "building"}}
        result, _ = self.precheck(hazards=hazards, altitude=30)
        self.assertIn("estimated from building levels", result["checks"]["building"]["detail"])

    def test_overpass_failure_is_unknown_and_blocked(self):
        result, _ = self.precheck(error=OSError("offline"))
        building = result["checks"]["building"]
        self.assertFalse(building["ok"])
        self.assertEqual(building["status"], "UNKNOWN")
        self.assertEqual(building["level"], "block")
        self.assertNotIn("route clears", building["label"].lower())

    def test_partial_unknown_heights_warn_without_blocking(self):
        hazards = {"buildings": {"count": 38, "unknown_count": 23,
                                  "max_height_m": 45.0, "estimated": False,
                                  "name": "Known Tower"}}
        result, _ = self.precheck(hazards=hazards, altitude=60)
        building = result["checks"]["building"]
        self.assertTrue(building["ok"])
        self.assertEqual(building["level"], "warn")
        self.assertNotEqual(building.get("status"), "UNKNOWN")
        self.assertIn("23 of 38 buildings have no height data", building["detail"])

    def test_all_unknown_heights_warn_without_blocking(self):
        hazards = {"buildings": {"count": 12, "unknown_count": 12,
                                  "max_height_m": None, "estimated": False,
                                  "name": None}}
        result, _ = self.precheck(hazards=hazards, altitude=20)
        building = result["checks"]["building"]
        self.assertTrue(building["ok"])
        self.assertEqual(building["level"], "warn")
        self.assertNotEqual(building.get("status"), "UNKNOWN")
        self.assertIn("12 nearby buildings", building["detail"])

    def test_known_building_above_altitude_still_warns(self):
        hazards = {"buildings": {"count": 2, "unknown_count": 1,
                                  "max_height_m": 35.0, "estimated": False,
                                  "name": "Known Tower"}}
        result, _ = self.precheck(hazards=hazards, altitude=20)
        building = result["checks"]["building"]
        self.assertFalse(building["ok"])
        self.assertEqual(building["level"], "warn")
        self.assertIn("35.0 m", building["detail"])

    def test_no_nearby_buildings_is_ok(self):
        hazards = {"buildings": {"count": 0, "unknown_count": 0,
                                  "max_height_m": None, "estimated": False,
                                  "name": None}}
        result, _ = self.precheck(hazards=hazards, altitude=20)
        building = result["checks"]["building"]
        self.assertTrue(building["ok"])
        self.assertEqual(building["level"], "warn")
        self.assertIn("No building", building["detail"])

    def test_precheck_uses_one_overpass_round_trip(self):
        result, overpass = self.precheck(hazards={})
        self.assertIn("building", result["checks"])
        self.assertEqual(overpass.call_count, 1)


class SharedOverpassBuildingParsingTests(unittest.TestCase):
    class Response(io.BytesIO):
        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

    def test_buildings_are_parsed_in_the_shared_request(self):
        payload = {"elements": [
            {"type": "way", "tags": {"building": "yes", "height": "30m"}},
            {"type": "way", "tags": {"building": "yes", "building:levels": "12"}},
            {"type": "way", "tags": {"building": "yes", "height": "abc"}},
        ]}
        response = self.Response(json.dumps(payload).encode("utf-8"))
        with mock.patch("urllib.request.urlopen", return_value=response) as urlopen:
            hazards = geo_safety.osm_hazards_near([[35.0, 139.0]], 35.0, 139.0, 300)
        self.assertEqual(urlopen.call_count, 1)
        self.assertEqual(hazards["buildings"]["max_height_m"], 36.0)
        self.assertTrue(hazards["buildings"]["estimated"])
        self.assertEqual(hazards["buildings"]["unknown_count"], 1)

    def test_building_radius_is_independent_from_shared_hazard_radius(self):
        response = self.Response(json.dumps({"elements": []}).encode("utf-8"))
        with mock.patch("urllib.request.urlopen", return_value=response) as urlopen:
            geo_safety.osm_hazards_near([[35.0, 139.0]], 35.0, 139.0, 987)

        request = urlopen.call_args.args[0]
        query = request.data.decode("utf-8")
        from urllib.parse import parse_qs
        query = parse_qs(query)["data"][0]
        building_clause = ('nwr["building"](around:%d,35.000000,139.000000)'
                           % geo_safety.BUILDING_SEARCH_M)
        self.assertIn(building_clause, query)
        self.assertNotIn('nwr["building"](around:987,', query)
        self.assertIn(".route_hazards out geom;", query)
        self.assertIn(".nearby_buildings out tags center;", query)
        self.assertEqual(urlopen.call_count, 1)


if __name__ == "__main__":
    unittest.main()
