import io
import json
import os
import sys
import unittest
from urllib.error import HTTPError
from unittest import mock

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if SRC not in sys.path:
    sys.path.insert(0, SRC)

import geo_safety


class Response(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False


def http_error(code):
    return HTTPError("https://overpass.example/api/interpreter", code,
                     "test error", {}, None)


class OverpassRetryTests(unittest.TestCase):
    def call_hazards(self):
        return geo_safety.osm_hazards_near(
            [[35.0, 139.0]], 35.0, 139.0, 300)

    def test_504_then_second_mirror_success(self):
        payload = json.dumps({"elements": []}).encode("utf-8")
        with mock.patch("urllib.request.urlopen", side_effect=[
                http_error(504), Response(payload)]) as urlopen:
            result = self.call_hazards()

        self.assertEqual(result["buildings"]["count"], 0)
        self.assertEqual(urlopen.call_count, 2)
        self.assertEqual(urlopen.call_args_list[0].args[0].full_url,
                         geo_safety.OVERPASS_ENDPOINTS[0])
        self.assertEqual(urlopen.call_args_list[1].args[0].full_url,
                         geo_safety.OVERPASS_ENDPOINTS[1])

    def test_all_mirrors_504_raises(self):
        with mock.patch("urllib.request.urlopen", side_effect=[
                http_error(504) for _ in geo_safety.OVERPASS_ENDPOINTS]) as urlopen:
            with self.assertRaises(HTTPError) as raised:
                self.call_hazards()

        self.assertEqual(raised.exception.code, 504)
        self.assertEqual(urlopen.call_count, len(geo_safety.OVERPASS_ENDPOINTS))

    def test_http_400_does_not_try_mirrors(self):
        with mock.patch("urllib.request.urlopen",
                        side_effect=http_error(400)) as urlopen:
            with self.assertRaises(HTTPError) as raised:
                self.call_hazards()

        self.assertEqual(raised.exception.code, 400)
        self.assertEqual(urlopen.call_count, 1)


if __name__ == "__main__":
    unittest.main()
