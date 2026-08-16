#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Offline, dependency-free route safety checks based on maps and regulations.

Collects the real checks used by precheck:
  - Fence compatibility (A): patrol corners fit within the vehicle geofence.
  - Airport/airspace proximity (B): OSM aerodromes and heliports near the route.
  - No-fly zones (D): intersection with bundled sample restricted polygons.
  - Terrain clearance: live Open-Meteo elevation samples along the route.

The bundled dataset is intentionally minimal but adequate for the demo. Building
height is obtained from the shared OpenStreetMap query.
"""
from __future__ import print_function

import math
import re
import logging

# Terrain clearance is based on height above the local ground, not sea level.
TERRAIN_AGL_WARN_M = 10.0
TERRAIN_MAX_POINTS = 60
ELEVATION_ENDPOINT = "https://api.open-meteo.com/v1/elevation"
ELEVATION_TIMEOUT_S = 15

# Match safety/patrol_safety.parm; Lua intervenes early at FENCE_RADIUS * 0.9.
FENCE_RADIUS_M = 150.0
FENCE_FRAC = 0.9

# Airport proximity warning threshold [m], a demo proxy for real airspace classes.
AIRPORT_WARN_M = 5000.0
# Airport search radius [m] used inside the shared Overpass hazard query.
AIRPORT_SEARCH_M = 20000.0

# --- Major Japanese airports (name, latitude, longitude); demo-only data ---
# This Japan-only list may add a nearby-airport warning when Overpass is unavailable.
# It must never be used as evidence that no airport is nearby.
AIRPORTS = [
    ("Tokyo Haneda", 35.5494, 139.7798),
    ("Narita", 35.7720, 140.3929),
    ("Chubu Centrair", 34.8584, 136.8054),
    ("Nagoya Komaki", 35.2549, 136.9243),
    ("Osaka Itami", 34.7855, 135.4382),
    ("Kansai", 34.4273, 135.2440),
    ("Kobe", 34.6328, 135.2238),
    ("New Chitose", 42.7752, 141.6923),
    ("Fukuoka", 33.5859, 130.4506),
    ("Naha", 26.1958, 127.6459),
    ("Sendai", 38.1397, 140.9169),
    ("Hiroshima", 34.4361, 132.9196),
    ("Kagoshima", 31.8034, 130.7194),
    ("Takamatsu", 34.2142, 134.0156),
    ("Kumamoto", 32.8373, 130.8551),
]

# Railway proximity warning [m]; horizontal distance matters for crash risk.
RAIL_WARN_M = 60.0

# Power-line proximity warning [m] for contact and electromagnetic interference.
POWER_WARN_M = 60.0

# Proximity warning [m] for schools, hospitals, and other populated facilities.
CROWD_WARN_M = 100.0

# Approximate distance [m] beyond which VLOS from home becomes difficult.
VLOS_WARN_M = 200.0

# Proximity warning [m] for heritage and sensitive sites; inside a site is 0 m.
CULTURE_WARN_M = 50.0

# Required vertical margin above the tallest mapped building [m].
BUILDING_CLEARANCE_M = 10.0
# Building geometry is not needed, and only buildings close to the route matter.
BUILDING_SEARCH_M = 150.0

# Keep the Overpass server-side and client-side deadlines aligned.
OVERPASS_TIMEOUT_S = 20
OVERPASS_TOTAL_TIMEOUT_S = 45
OVERPASS_ENDPOINTS = (
    "https://overpass-api.de/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
    "https://overpass.osm.ch/api/interpreter",
)
OVERPASS_TRANSIENT_HTTP_CODES = frozenset((429, 502, 503, 504))

_LOG = logging.getLogger(__name__)

_HEIGHT_RE = re.compile(
    r"^\s*(\d+(?:\.\d+)?)\s*(m|metre|metres|meter|meters|ft|feet|foot|')?\s*$",
    re.IGNORECASE)
_LEVELS_RE = re.compile(r"^\s*(\d+(?:\.\d+)?)\s*$")


def _fetch_overpass_json(data, timeout):
    """Fetch JSON from the first available mirror within the total deadline."""
    import json as _json
    import socket as _socket
    import time as _time
    import urllib.error as _error
    import urllib.request as _req

    started = _time.monotonic()
    last_error = None
    for attempt, endpoint in enumerate(OVERPASS_ENDPOINTS):
        remaining = OVERPASS_TOTAL_TIMEOUT_S - (_time.monotonic() - started)
        if remaining <= 0:
            break
        req = _req.Request(endpoint, data=data,
                           headers={"User-Agent": "drone-app-flight-challenge/1.0"})
        try:
            with _req.urlopen(req, timeout=min(timeout, remaining)) as resp:
                obj = _json.loads(resp.read().decode("utf-8"))
            _LOG.info("Overpass request succeeded: endpoint=%s retries=%d",
                      endpoint, attempt)
            return obj
        except _error.HTTPError as exc:
            if exc.code not in OVERPASS_TRANSIENT_HTTP_CODES:
                raise
            last_error = exc
        except (_socket.timeout, _error.URLError) as exc:
            last_error = exc

    if last_error is not None:
        raise last_error
    raise _socket.timeout("Overpass total timeout exceeded")


def normalize_building_height(tags):
    """Return (height_m, estimated), or (None, False) when not interpretable.

    An explicit height takes precedence. Levels are used only when height is
    absent, at 3.0 m per level. Invalid explicit heights never fall back to
    levels because doing so could understate the mapped height.
    """
    raw_height = tags.get("height")
    if raw_height is not None:
        match = _HEIGHT_RE.match(str(raw_height))
        if not match:
            return None, False
        value = float(match.group(1))
        unit = (match.group(2) or "m").lower()
        if unit in ("ft", "feet", "foot", "'"):
            value *= 0.3048
        return value, False

    raw_levels = tags.get("building:levels")
    if raw_levels is None:
        return None, False
    match = _LEVELS_RE.match(str(raw_levels))
    if not match:
        return None, False
    return float(match.group(1)) * 3.0, True

# Weather warning thresholds: wind [m/s], gust [m/s], precipitation [mm].
WIND_WARN_MS = 5.0
GUST_WARN_MS = 10.0

# English amenity labels used when an OSM element has no name tag.
AMENITY_NAMES = {"school": "school", "kindergarten": "kindergarten or nursery",
                 "hospital": "hospital", "college": "college", "university": "university"}

# --- Sample caution-zone polygons: [name, category, [[lat,lon],...]] ---
# Categories cover sensitive sites and cultural heritage where flight may be restricted.
# These are examples only; production must use official DID and heritage GIS data.
CAUTION_ZONES = [
    ("Imperial Palace", "sensitive site", [
        [35.6905, 139.7440], [35.6905, 139.7590],
        [35.6790, 139.7590], [35.6790, 139.7440],
    ]),
    ("National Diet Building", "sensitive site", [
        [35.6790, 139.7420], [35.6790, 139.7490],
        [35.6730, 139.7490], [35.6730, 139.7420],
    ]),
    # Nagoya Castle is the default demo heritage site; use a broad polygon for geocoder variance.
    ("Nagoya Castle", "cultural heritage", [
        [35.1880, 136.8970], [35.1880, 136.9080],
        [35.1780, 136.9080], [35.1780, 136.8970],
    ]),
    ("Nijo Castle", "cultural heritage", [
        [35.0155, 135.7470], [35.0155, 135.7520],
        [35.0125, 135.7520], [35.0125, 135.7470],
    ]),
]
# Backward-compatible alias for code using the former name.
NOFLY_ZONES = [(n, poly) for (n, _kind, poly) in CAUTION_ZONES]

# --- Approximate sample railway polylines: [name, [[lat,lon],...]] ---
# Used to avoid flight over or close to trains; example data only.
RAILWAYS = [
    ("JR Yamanote Line, Tokyo–Yurakucho (sample)", [
        [35.6812, 139.7671], [35.6750, 139.7636], [35.6699, 139.7630],
    ]),
    ("JR Chuo Main Line, Nagoya–Kanayama (sample)", [
        [35.1706, 136.8816], [35.1580, 136.8880], [35.1430, 136.8990],
    ]),
]


def haversine_m(lat1, lon1, lat2, lon2):
    """Return surface distance between two points in meters."""
    R = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * R * math.asin(min(1.0, math.sqrt(a)))


def terrain_sample_points(route, home, max_points=TERRAIN_MAX_POINTS):
    """Return home plus route vertices and evenly spaced points on every edge."""
    route = [[float(p[0]), float(p[1])] for p in route]
    home = [float(home[0]), float(home[1])]
    if not route or max_points < 2:
        return [home]

    # Keep every vertex whenever possible. UI routes are far below this limit;
    # for an oversized input, sample its full closed perimeter to honor the cap.
    budget = max_points - 1
    if len(route) > budget:
        lengths = [haversine_m(route[i][0], route[i][1],
                               route[(i + 1) % len(route)][0],
                               route[(i + 1) % len(route)][1])
                   for i in range(len(route))]
        total = sum(lengths)
        if total <= 0:
            return [home] + [route[0]] * budget
        points = []
        for sample_index in range(budget):
            distance = total * sample_index / float(budget)
            edge = 0
            while edge < len(lengths) - 1 and distance >= lengths[edge]:
                distance -= lengths[edge]
                edge += 1
            a, b = route[edge], route[(edge + 1) % len(route)]
            fraction = distance / lengths[edge] if lengths[edge] else 0.0
            points.append([a[0] + (b[0] - a[0]) * fraction,
                           a[1] + (b[1] - a[1]) * fraction])
        return [home] + points

    points = [list(p) for p in route]
    extra = budget - len(route)
    lengths = [haversine_m(route[i][0], route[i][1],
                           route[(i + 1) % len(route)][0],
                           route[(i + 1) % len(route)][1])
               for i in range(len(route))]
    total = sum(lengths)
    allocations = [0] * len(route)
    if total > 0 and extra:
        exact = [extra * length / total for length in lengths]
        allocations = [int(value) for value in exact]
        remainder = extra - sum(allocations)
        order = sorted(range(len(route)),
                       key=lambda i: exact[i] - allocations[i], reverse=True)
        for i in order[:remainder]:
            allocations[i] += 1
    sampled = [home]
    for i, a in enumerate(route):
        b = route[(i + 1) % len(route)]
        sampled.append(a)
        for j in range(allocations[i]):
            fraction = (j + 1.0) / (allocations[i] + 1.0)
            sampled.append([a[0] + (b[0] - a[0]) * fraction,
                            a[1] + (b[1] - a[1]) * fraction])
    return sampled


def fetch_elevations(points):
    """Fetch one validated Open-Meteo elevation value per point."""
    import json as _json
    import urllib.parse as _parse
    import urllib.request as _req

    if not points or len(points) > TERRAIN_MAX_POINTS:
        raise ValueError("invalid terrain sample count")
    latitudes = ",".join("%.7f" % float(p[0]) for p in points)
    longitudes = ",".join("%.7f" % float(p[1]) for p in points)
    url = "%s?latitude=%s&longitude=%s" % (
        ELEVATION_ENDPOINT, _parse.quote(latitudes, safe=","),
        _parse.quote(longitudes, safe=","))
    request = _req.Request(url, headers={"User-Agent": "drone-app-flight-challenge/1.0"})
    with _req.urlopen(request, timeout=ELEVATION_TIMEOUT_S) as response:
        payload = _json.loads(response.read().decode("utf-8"))
    elevations = payload.get("elevation") if isinstance(payload, dict) else None
    if not isinstance(elevations, list) or len(elevations) != len(points):
        raise ValueError("elevation response count does not match request")
    if any(isinstance(value, bool) or not isinstance(value, (int, float)) or
           not math.isfinite(float(value)) for value in elevations):
        raise ValueError("elevation response contains an invalid value")
    return [float(value) for value in elevations]


def square_corners(lat, lon, side_m):
    """Return four corners for a side_m square centered at lat/lon.

    Uses the same order and formula as patrol_spine.build_patrol_mission.
    """
    h = side_m / 2.0
    R = 6378137.0

    def offset(dN, dE):
        dlat = dN / R
        dlon = dE / (R * math.cos(math.pi * lat / 180.0))
        return [lat + dlat * 180 / math.pi, lon + dlon * 180 / math.pi]

    return [offset(h, -h), offset(h, h), offset(-h, h), offset(-h, -h)]


def corner_distance_m(side_m):
    """Return center-to-corner distance in meters (half-side * sqrt(2))."""
    return (side_m / 2.0) * math.sqrt(2.0)


def fence_limit_m():
    """Return the legacy fixed threshold: FENCE_RADIUS 150 * 0.9 = 135 m.

    This matches initial demo parm/Lua values. Planning must use the derived
    safe_return_limit_m() instead.
    """
    return FENCE_RADIUS_M * FENCE_FRAC


def safe_return_limit_m(endurance_s, cruise_mps, reserve_frac=0.4):
    """Derive the safe-return guideline in meters instead of using a fixed value.

    Take the smaller of the VLOS guideline (200 m) and the distance the reserve
    battery alone can cover from the farthest point (endurance * reserve * cruise),
    then multiply by FENCE_FRAC (0.9) for margin. This matches the Lua monitor's
    early RTL before the hard fence. Defaults yield min(200, 720*0.4*5) * 0.9 = 180 m.
    """
    batt_return_m = float(endurance_s) * float(reserve_frac) * float(cruise_mps)
    return min(VLOS_WARN_M, batt_return_m) * FENCE_FRAC


def nearest_bundled_airport(lat, lon):
    """Return the nearest demo airport for warning-only fallback use."""
    best = None
    for name, alat, alon in AIRPORTS:
        d = haversine_m(lat, lon, alat, alon)
        if best is None or d < best[1]:
            best = (name, d)
    return best


def _point_in_polygon(lat, lon, poly):
    """Test whether a point is inside poly=[[lat,lon],...] by ray casting."""
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        yi, xi = poly[i][0], poly[i][1]
        yj, xj = poly[j][0], poly[j][1]
        if ((yi > lat) != (yj > lat)) and \
           (lon < (xj - xi) * (lat - yi) / (yj - yi + 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def zones_hit(points):
    """Return caution zones touched, crossed, or contained by the route polygon."""
    def orient(a, b, c):
        return (b[1] - a[1]) * (c[0] - a[0]) - (b[0] - a[0]) * (c[1] - a[1])

    def on_segment(a, b, p):
        return (min(a[0], b[0]) - 1e-12 <= p[0] <= max(a[0], b[0]) + 1e-12 and
                min(a[1], b[1]) - 1e-12 <= p[1] <= max(a[1], b[1]) + 1e-12)

    def intersects(a, b, c, d):
        o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
        if ((o1 > 0) != (o2 > 0)) and ((o3 > 0) != (o4 > 0)):
            return True
        return ((abs(o1) < 1e-12 and on_segment(a, b, c)) or
                (abs(o2) < 1e-12 and on_segment(a, b, d)) or
                (abs(o3) < 1e-12 and on_segment(c, d, a)) or
                (abs(o4) < 1e-12 and on_segment(c, d, b)))

    hit = []
    for name, kind, poly in CAUTION_ZONES:
        point_hit = any(_point_in_polygon(p[0], p[1], poly) for p in points)
        zone_inside_route = (len(points) >= 3 and
                             any(_point_in_polygon(p[0], p[1], points) for p in poly))
        edge_hit = False
        if len(points) >= 2:
            route_edges = [(points[i], points[(i + 1) % len(points)]) for i in range(len(points))]
            zone_edges = [(poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly))]
            edge_hit = any(intersects(a, b, c, d) for a, b in route_edges for c, d in zone_edges)
        if point_hit or zone_inside_route or edge_hit:
            label = "%s:%s" % (kind, name)
            if label not in hit:
                hit.append(label)
    return hit


def _segment_distance_m(plat, plon, alat, alon, blat, blon):
    """Return shortest horizontal distance from P to segment AB in meters."""
    latref = math.radians(plat)

    def xy(lat, lon):
        x = math.radians(lon - plon) * math.cos(latref) * 6371000.0
        y = math.radians(lat - plat) * 6371000.0
        return x, y

    ax, ay = xy(alat, alon)
    bx, by = xy(blat, blon)   # P is the origin (0,0).
    dx, dy = bx - ax, by - ay
    seg2 = dx * dx + dy * dy
    if seg2 == 0.0:
        return math.hypot(ax, ay)
    t = -(ax * dx + ay * dy) / seg2      # Projection parameter for P onto AB.
    t = max(0.0, min(1.0, t))
    cx, cy = ax + t * dx, ay + t * dy
    return math.hypot(cx, cy)


def railway_near(points):
    """Return nearest bundled railway as (name, distance_m), or None."""
    best = None
    for name, line in RAILWAYS:
        for i in range(len(line) - 1):
            a, b = line[i], line[i + 1]
            for p in points:
                d = _segment_distance_m(p[0], p[1], a[0], a[1], b[0], b[1])
                if best is None or d < best[1]:
                    best = (name, d)
    return best


def _min_dist_to_line(points, line):
    """Return shortest distance in meters between points and polyline line."""
    best = None
    for i in range(len(line) - 1):
        a, b = line[i], line[i + 1]
        for p in points:
            d = _segment_distance_m(p[0], p[1], a[0], a[1], b[0], b[1])
            if best is None or d < best:
                best = d
    return best


def railway_near_online(points, center_lat, center_lon, radius_m,
                        timeout=OVERPASS_TIMEOUT_S):
    """Fetch railways from OSM Overpass and return nearest (name, distance_m).

    Return None when no railway is within the radius. Raise on fetch failure so
    the caller can fall back to bundled samples.
    """
    import urllib.parse as _parse

    r = max(200, int(radius_m))
    # Surface rail only; exclude subways and later exclude tunnel=yes.
    query = (
        "[out:json][timeout:%d];"
        '(way["railway"~"^(rail|light_rail|tram|monorail|narrow_gauge)$"]'
        "(around:%d,%f,%f););out geom tags;" % (timeout, r, center_lat, center_lon)
    )
    data = _parse.urlencode({"data": query}).encode()
    obj = _fetch_overpass_json(data, timeout)

    best = None
    for el in obj.get("elements", []):
        geom = el.get("geometry") or []
        if len(geom) < 2:
            continue
        tags0 = el.get("tags", {})
        if tags0.get("tunnel") in ("yes", "building_passage") or tags0.get("location") == "underground":
            continue   # Underground/tunnel rail has little overhead-flight risk.
        line = [[g["lat"], g["lon"]] for g in geom]
        d = _min_dist_to_line(points, line)
        if d is None:
            continue
        tags = el.get("tags", {})
        name = tags.get("name") or tags.get("railway") or "railway"
        if best is None or d < best[1]:
            best = (name, d)
    return best   # None means no railway within the radius.


def osm_hazards_near(points, center_lat, center_lon, radius_m,
                     timeout=OVERPASS_TIMEOUT_S):
    """Fetch airports, buildings, and other route hazards in one Overpass query.

    Return the nearest (name, distance_m) per category, omitting absent categories.
    Exclude subways/tunnels. Raise on failure so the caller can use fallback data.
    """
    import urllib.parse as _parse

    r = max(200, int(radius_m))
    around = "(around:%d,%f,%f)" % (r, center_lat, center_lon)
    building_around = "(around:%d,%f,%f)" % (
        int(BUILDING_SEARCH_M), center_lat, center_lon)
    airport_around = "(around:%d,%f,%f)" % (
        int(AIRPORT_SEARCH_M), center_lat, center_lon)
    amen = '"amenity"~"^(school|kindergarten|hospital|college|university)$"'
    # Heritage/sensitive sites: castles, palaces, forts, walls, archaeology, and military.
    hist = '"historic"~"^(castle|palace|fort|citywalls|city_gate|archaeological_site)$"'
    query = (
        "[out:json][timeout:%d];("
        'way["railway"~"^(rail|light_rail|tram|monorail|narrow_gauge)$"]%s;'
        'way["power"~"^(line|minor_line)$"]%s;'
        "node[%s]%s;way[%s]%s;"
        "nwr[%s]%s;"
        'nwr["heritage"]%s;'
        'nwr["military"]%s;way["landuse"="military"]%s;'
        'nwr["aeroway"~"^(aerodrome|heliport)$"]%s;'
        ")->.route_hazards;"
        '(nwr["building"]%s;)->.nearby_buildings;'
        ".route_hazards out geom;"
        ".nearby_buildings out tags center;"
        % (timeout, around, around, amen, around, amen, around,
           hist, around, around, around, around, airport_around, building_around)
    )
    data = _parse.urlencode({"data": query}).encode()
    obj = _fetch_overpass_json(data, timeout)

    res = {}
    buildings = {"count": 0, "unknown_count": 0, "max_height_m": None,
                 "estimated": False, "name": None}
    seen_buildings = set()
    for element_index, el in enumerate(obj.get("elements", [])):
        tags = el.get("tags", {})
        if "building" in tags:
            building_key = (el.get("type"), el.get("id", element_index))
            if building_key not in seen_buildings:
                seen_buildings.add(building_key)
                buildings["count"] += 1
                height_m, estimated = normalize_building_height(tags)
                if height_m is None:
                    buildings["unknown_count"] += 1
                elif (buildings["max_height_m"] is None or
                      height_m > buildings["max_height_m"]):
                    buildings["max_height_m"] = height_m
                    buildings["estimated"] = estimated
                    buildings["name"] = tags.get("name") or "building"
        if tags.get("aeroway") in ("aerodrome", "heliport"):
            cat = "airport"
            name = tags.get("name") or tags.get("iata") or tags.get("icao") or tags["aeroway"]
        elif "railway" in tags:
            if tags.get("tunnel") in ("yes", "building_passage") or tags.get("location") == "underground":
                continue
            cat, name = "railway", (tags.get("name") or "railway")
        elif "power" in tags:
            cat, name = "power", (tags.get("name") or "power line")
        elif "amenity" in tags:
            cat = "crowd"
            name = tags.get("name") or AMENITY_NAMES.get(tags["amenity"], "facility")
        elif "military" in tags or tags.get("landuse") == "military":
            cat, name = "culture", "sensitive site: " + (tags.get("name") or "military site")
        elif "historic" in tags or "heritage" in tags:
            cat, name = "culture", "cultural heritage: " + (tags.get("name") or "historic site")
        else:
            continue

        d = _element_distance_m(points, el)
        if d is None:
            continue
        cur = res.get(cat)
        if cur is None or d < cur[1]:
            res[cat] = (name, d)
    res["buildings"] = buildings
    return res


def _line_distance_m(points, line):
    """Return distance to a polyline; return 0 inside a closed site boundary."""
    d = _min_dist_to_line(points, line)
    if len(line) >= 4 and line[0] == line[-1]:
        if any(_point_in_polygon(p[0], p[1], line) for p in points):
            return 0.0
    return d


def _element_distance_m(points, el):
    """Return shortest distance from points to an OSM node/way/relation; 0 inside."""
    t = el.get("type")
    if t == "node":
        return min(haversine_m(p[0], p[1], el["lat"], el["lon"]) for p in points)
    if t == "way":
        geom = el.get("geometry") or []
        if len(geom) < 2:
            return None
        return _line_distance_m(points, [[g["lat"], g["lon"]] for g in geom])
    if t == "relation":
        best = None
        for mem in el.get("members", []):
            geom = mem.get("geometry") or []
            if len(geom) < 2:
                continue
            d = _line_distance_m(points, [[g["lat"], g["lon"]] for g in geom])
            if d is not None and (best is None or d < best):
                best = d
        return best
    return None


def daylight_status(lat, lon, duration_s):
    """Estimate whether a flight now fits between sunrise and sunset (about ±15 min).

    Return {ok, sunrise:'HH:MM', sunset:'HH:MM', why: None|'before'|'ends_after'}.
    """
    import datetime as _dt

    now = _dt.datetime.now().astimezone()
    n = now.timetuple().tm_yday
    decl = -23.44 * math.cos(math.radians(360.0 / 365.0 * (n + 10)))
    cosw = -math.tan(math.radians(lat)) * math.tan(math.radians(decl))
    cosw = max(-1.0, min(1.0, cosw))
    w = math.degrees(math.acos(cosw))          # Half-day arc [degrees]
    noon_utc_h = 12.0 - lon / 15.0             # Solar noon (UTC hour)
    base = _dt.datetime(now.year, now.month, now.day, tzinfo=_dt.timezone.utc)
    sr = (base + _dt.timedelta(hours=noon_utc_h - w / 15.0)).astimezone(now.tzinfo)
    ss = (base + _dt.timedelta(hours=noon_utc_h + w / 15.0)).astimezone(now.tzinfo)
    end = now + _dt.timedelta(seconds=float(duration_s) + 300)   # Five-minute RTL/cleanup margin

    why = None
    if now < sr:
        why = "before"
    elif end > ss:
        why = "ends_after"
    return {"ok": why is None, "sunrise": sr.strftime("%H:%M"),
            "sunset": ss.strftime("%H:%M"), "why": why}


def weather_now(lat, lon, timeout=6):
    """Return current Open-Meteo weather as {wind, gust, rain} [m/s, m/s, mm].

    The service is free and keyless. Raise on failure so the caller reports unknown.
    """
    import json as _json
    import urllib.request as _req

    url = ("https://api.open-meteo.com/v1/forecast?latitude=%f&longitude=%f"
           "&current=wind_speed_10m,wind_gusts_10m,precipitation&wind_speed_unit=ms"
           % (lat, lon))
    req = _req.Request(url, headers={"User-Agent": "drone-app-flight-challenge/1.0"})
    with _req.urlopen(req, timeout=timeout) as resp:
        obj = _json.loads(resp.read().decode("utf-8"))
    cur = obj.get("current")
    required = ("time", "wind_speed_10m", "wind_gusts_10m", "precipitation")
    if not isinstance(cur, dict) or any(k not in cur for k in required):
        raise ValueError("weather response is missing required current fields")
    try:
        values = {"wind": float(cur["wind_speed_10m"]),
                  "gust": float(cur["wind_gusts_10m"]),
                  "rain": float(cur["precipitation"])}
    except (TypeError, ValueError):
        raise ValueError("weather response contains invalid numeric fields")
    if not isinstance(cur["time"], str) or not cur["time"] or not all(math.isfinite(v) for v in values.values()):
        raise ValueError("weather response contains invalid observation data")
    return values
