#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Convert an address or place name to latitude/longitude (geocoding).

Uses the free Nominatim service (OpenStreetMap); no API key is required.
- Estimating coordinates from a screenshot is inaccurate and unsafe, so it is
  not used (design decision D3). Address geocoding is mature and accurate, so
  this implementation uses it instead (D2).
- If the network is unavailable or the request fails, use the built-in FALLBACK
  table so the demo can continue.

Usage:
  python3 src/geocode.py "Tokyo Station"
  python3 src/geocode.py "Nagoya Castle"
"""
from __future__ import print_function

import json
import sys
import urllib.parse
import urllib.request

NOMINATIM = "https://nominatim.openstreetmap.org/search"
# Nominatim blocks Python's default user agent, so always identify this client.
USER_AGENT = "drone-app-flight-challenge/0.1 (team demo)"

# Representative demo locations used when the online lookup fails.
FALLBACK = {
    "東京駅": (35.681236, 139.767125),  # Keep Japanese query for existing offline demos.
    "tokyo station": (35.681236, 139.767125),
    "名古屋駅": (35.170694, 136.881637),  # Keep Japanese query for existing offline demos.
    "大阪駅": (34.702485, 135.495951),  # Keep Japanese query for existing offline demos.
}


def geocode(address, timeout=6):
    """Convert address to (lat, lon, source), where source is online or fallback.

    Raise RuntimeError when neither source can resolve the address.
    """
    # 1) Online lookup (Nominatim)
    try:
        q = urllib.parse.urlencode({"q": address, "format": "json", "limit": 1})
        req = urllib.request.Request(NOMINATIM + "?" + q,
                                     headers={"User-Agent": USER_AGENT})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            data = json.load(r)
        if data:
            return float(data[0]["lat"]), float(data[0]["lon"]), "online"
        print("  (online: no match) trying the fallback table", file=sys.stderr)
    except Exception as e:
        print("  (online lookup failed: %s) trying the fallback table" % type(e).__name__,
              file=sys.stderr)

    # 2) Built-in fallback table
    key = address.strip().lower()
    for k, v in FALLBACK.items():
        if k.lower() == key:
            return v[0], v[1], "fallback"

    raise RuntimeError("Could not geocode address: %r" % address)


def main():
    if len(sys.argv) < 2:
        print('usage: python3 src/geocode.py "address or place name"')
        sys.exit(2)
    address = " ".join(sys.argv[1:])
    lat, lon, source = geocode(address)
    print("%s -> lat=%.6f lon=%.6f (%s)" % (address, lat, lon, source))
    # Print a machine-readable line last for use by other scripts (lat,lon).
    print("%.6f,%.6f" % (lat, lon))


if __name__ == "__main__":
    main()
