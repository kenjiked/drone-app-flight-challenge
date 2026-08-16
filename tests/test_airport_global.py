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


class AirportGlobalTests(unittest.TestCase):
    SYDNEY = (-33.8568, 151.2153)

    def precheck(self, overpass_result):
        manager = flight_service.FlightManager()
        daylight = {"ok": True, "why": None, "sunrise": "06:00", "sunset": "18:00"}
        weather = {"wind": 1.0, "gust": 2.0, "rain": 0.0}
        with mock.patch.object(flight_service.geo_safety, "osm_hazards_near",
                               **overpass_result) as overpass, \
             mock.patch.object(flight_service.geo_safety, "daylight_status",
                               return_value=daylight), \
             mock.patch.object(flight_service.geo_safety, "weather_now",
                               return_value=weather), \
             mock.patch.object(flight_service.geo_safety, "fetch_elevations",
                               side_effect=lambda points: [10.0] * len(points)):
            result = manager.precheck(50, 20, lat=self.SYDNEY[0], lon=self.SYDNEY[1])
        return result, overpass

    def test_sydney_overpass_failure_is_unknown_and_blocked(self):
        result, _ = self.precheck({"side_effect": OSError("offline")})
        airport = result["checks"]["airport"]
        self.assertEqual(airport["status"], "UNKNOWN")
        self.assertEqual(airport["level"], "block")
        self.assertFalse(airport["ok"])
        self.assertNotEqual(airport["label"], "No airport is nearby")

    def test_airport_five_km_away_is_detected_as_warning(self):
        # A point about 5 km east; route corners make the nearest distance just under 5 km.
        hazards = {"airport": ("Sydney Test Aerodrome", 5000.0)}
        result, _ = self.precheck({"return_value": hazards})
        airport = result["checks"]["airport"]
        self.assertFalse(airport["ok"])
        self.assertEqual(airport["level"], "warn")
        self.assertEqual(airport["label"], "An airport is nearby")
        self.assertIn("Sydney Test Aerodrome", airport["detail"])

    def test_successful_empty_airport_result_can_report_none_nearby(self):
        result, _ = self.precheck({"return_value": {}})
        airport = result["checks"]["airport"]
        self.assertTrue(airport["ok"])
        self.assertEqual(airport["label"], "No airport is nearby")
        self.assertNotIn("status", airport)

    def test_precheck_calls_overpass_once(self):
        _, overpass = self.precheck({"return_value": {}})
        self.assertEqual(overpass.call_count, 1)


class OverpassAirportParsingTests(unittest.TestCase):
    class Response(io.BytesIO):
        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

    def test_shared_query_parses_aerodrome_without_extra_request(self):
        payload = {"elements": [{
            "type": "node", "lat": -33.8568, "lon": 151.2694,
            "tags": {"aeroway": "aerodrome", "name": "Sydney Test Aerodrome"},
        }]}
        response = self.Response(json.dumps(payload).encode("utf-8"))
        with mock.patch("urllib.request.urlopen", return_value=response) as urlopen:
            hazards = flight_service.geo_safety.osm_hazards_near(
                [[-33.8568, 151.2153]], -33.8568, 151.2153, 300)
        self.assertEqual(urlopen.call_count, 1)
        self.assertEqual(hazards["airport"][0], "Sydney Test Aerodrome")
        self.assertLess(hazards["airport"][1], 5000)


if __name__ == "__main__":
    unittest.main()
