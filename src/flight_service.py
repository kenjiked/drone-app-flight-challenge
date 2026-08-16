#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Flight service layer connecting the Web UI to ArduPilot SITL.

Responsibilities:
  - Provide geocoding, preflight safety checks, and patrol execution together.
  - Run flights in a worker thread and write live mode, altitude, progress,
    attitude, range, and battery telemetry to shared state. The UI reads it via
    /api/status.

This replaces placeholder UI text with live ArduPilot data while reusing patrol,
geocoding, and SITL-launch code from the existing modules.

Demo architecture (design decision D14, walking skeleton):
  browser UI -> server.py (HTTP) -> FlightManager -> DroneKit/MAVLink -> ArduPilot SITL

The flight display uses user-friendly Python monitoring. Deeper ArduPilot flight-code work is a later stage.
"""
from __future__ import print_function

import math
import os
import threading
import time
import traceback

from dronekit import connect, VehicleMode, LocationGlobal
from pymavlink import mavutil

# Reuse project modules in src.
import geo_safety
from geocode import geocode
from patrol_spine import (
    build_patrol_mission,
    build_polygon_mission,
    distance_to_current_waypoint,
    get_distance_metres,
    get_location_metres,
    _wait_mode,
    _wait_disarmed,
)
from plan_and_fly import launch_sitl, stop_sitl, wait_for_owned_sitl, SIM_HOST, SIM_PORT, CONNECT_STR

# --- Default flight parameters ---
DEFAULT_SIDE_M = 160.0   # Patrol side length (m), matching the UI slider default.
DEFAULT_ALT_M = 25.0     # Patrol altitude (m).
CRUISE_SPEED_MPS = 5.0   # Horizontal cruise speed used for estimates (m/s).
CLIMB_SPEED_MPS = 2.5    # Climb speed used for estimates (m/s).
ENDURANCE_S = 720.0      # Estimated total battery endurance (s), about 12 minutes.
NUM_CORNERS = 4          # Number of square corners (patrol points).

# Live return-energy thresholds. A margin of 1.0 is the nominal energy needed
# to fly horizontally home and descend from the current altitude.
RETURN_MARGIN_WARN = 1.5
RETURN_MARGIN_RTL = 1.2


def _clean_corners(corners):
    """Validate UI polygon vertices and return float pairs for 3+ points, else None."""
    if not corners:
        return None
    try:
        pts = [[float(p[0]), float(p[1])] for p in corners]
    except (TypeError, ValueError, IndexError):
        return None
    return pts if len(pts) >= 3 else None


class FlightManager(object):
    """Hold one vehicle's flight state and run its flight in another thread.

    The UI only calls start(), stop(), precheck(), and snapshot(). A lock protects
    self._state shared across threads.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._thread = None
        self._stop_flag = False
        self._sitl = None
        self._vehicle = None
        self._telemetry_failures = {}
        self._return_margin_band = None
        self._return_margin_rtl_requested = False
        self._state = self._initial_state()

    # ------------------------------------------------------------------ State
    def _initial_state(self):
        return {
            "phase": "idle",        # idle/geocoding/launching/connecting/prearm/takeoff/patrol/rtl/done/error
            "message": "Ready",
            "address": None,
            "lat": None,          # Patrol-center/address latitude
            "lon": None,          # Patrol-center/address longitude
            "home_lat": None,     # Takeoff/landing home latitude
            "home_lon": None,     # Takeoff/landing home longitude
            "veh_lat": None,      # Live vehicle latitude
            "veh_lon": None,      # Live vehicle longitude
            "corners": None,      # Patrol-route corner [lat,lon] list
            "geocode_source": None,
            # --- ArduPilot internals shown during flight ---
            "ekf_ok": None,       # Whether the EKF position estimate is healthy
            "gps_fix": None,      # GPS fix type (3 means 3D fix, etc.)
            "gps_sats": None,     # Number of tracked satellites
            "armable": None,      # Whether every pre-arm check has passed
            "sys_status": None,   # Vehicle system state such as STANDBY/ACTIVE
            "events": [],         # ArduPilot STATUSTEXT event log
            "side_m": DEFAULT_SIDE_M,
            "alt_m": DEFAULT_ALT_M,
            "connected": False,
            "mode": None,
            "armed": False,
            "alt": 0.0,             # Current altitude (m)
            "battery": None,        # Remaining battery (%) or None
            "wp_index": 0,          # Active patrol point (1..NUM_CORNERS)
            "wp_total": NUM_CORNERS,
            "wp_distance": None,    # Distance to next point (m)
            "attitude_ok": None,    # Whether attitude is within the safe range
            "in_range": None,       # Whether the vehicle is inside the patrol range
            "battery_ok": None,     # Whether battery level is safe
            "return_margin": None,  # Remaining-flight-time / estimated return time
            "return_margin_ok": None,  # True/False, or None when it cannot be assessed
            "error": None,
            "started_at": None,
            "finished_at": None,
            "max_alt": 0.0,        # Maximum in-flight altitude for the flight log
            "flight_log": None,    # Flight-log text generated after flight
            "degraded": False,
            "degraded_reasons": [],
            "telemetry_updated_at": {},
        }

    def _set(self, **kw):
        with self._lock:
            self._state.update(kw)

    def snapshot(self):
        """Return a copy of state for the UI."""
        with self._lock:
            return dict(self._state)

    def _add_event(self, severity, text):
        """Append an ArduPilot message such as STATUSTEXT, retaining the latest 60."""
        with self._lock:
            evs = self._state.get("events") or []
            evs = evs[-59:] + [{"sev": int(severity), "text": str(text),
                                "t": round(time.time() - (self._state.get("started_at") or time.time()), 1)}]
            self._state["events"] = evs

    def is_running(self):
        with self._lock:
            phase = self._state["phase"]
        return phase not in ("idle", "done", "error")

    def _build_flight_log(self, result):
        """Generate a draft text flight log of the records required by aviation law."""
        import datetime
        s = self.snapshot()

        def fmt(ts):
            if not ts:
                return "-"
            return datetime.datetime.fromtimestamp(ts).strftime("%Y-%m-%d %H:%M:%S")

        dur = "-"
        if s.get("started_at") and s.get("finished_at"):
            d = int(s["finished_at"] - s["started_at"])
            dur = "%d min %02d sec" % (d // 60, d % 60)

        lines = [
            "DIY Patrol Drone — Flight Log",
            "=" * 44,
            "Flight time : %s to %s (%s)" % (fmt(s.get("started_at")), fmt(s.get("finished_at")), dur),
            "Location    : %s (%.6f, %.6f)" % (s.get("address") or "-",
                                                s.get("lat") or 0.0, s.get("lon") or 0.0),
            "Home        : %.6f, %.6f" % (s.get("home_lat") or 0.0, s.get("home_lon") or 0.0),
            "Route       : %d-point perimeter patrol (side %dm, altitude %dm)" % (
                s.get("wp_total") or 0, round(s.get("side_m") or 0), round(s.get("alt_m") or 0)),
            "Max altitude: %.1fm" % (s.get("max_alt") or 0.0),
            "Result      : %s" % result,
            "Vehicle     : ArduCopter (SITL simulation)",
            "",
            "Timeline (key vehicle messages):",
        ]
        for e in s.get("events") or []:
            lines.append("  +%ss  %s" % (e.get("t"), e.get("text")))
        lines += [
            "",
            "For hardware flights, aviation law requires creating and retaining a flight log.",
            "This record was generated automatically as a draft.",
        ]
        return "\n".join(lines)

    # ------------------------------------------------- 1) One-shot UI geocoding
    def geocode(self, address):
        """Resolve address to (lat,lon,source) for the UI without starting a flight."""
        lat, lon, source = geocode(address)
        return {"address": address, "lat": lat, "lon": lon, "source": source}

    # -------------------------------------------------- 3) Preflight safety check
    def precheck(self, side_m, alt_m, lat=None, lon=None, corners=None,
                 home_lat=None, home_lon=None):
        """Run user-friendly preflight checks and return real numeric estimates.

        Check battery/endurance, altitude limits, fence compatibility, airport
        proximity, and sample no-fly polygons. Each result is {ok,label,detail,level}.
        Only level='block' affects overall clearance; warnings remain advisory.
        Location checks are omitted without lat/lon. Three or more corners are
        assessed as their true polygon shape (UI C). See safety-design section 8.
        """
        side_m = float(side_m)
        alt_m = float(alt_m)
        corners = _clean_corners(corners)
        # Safe return = min(200 m VLOS, reserve-only return distance) * 0.9 (default 180 m).
        fence_lim = geo_safety.safe_return_limit_m(ENDURANCE_S, CRUISE_SPEED_MPS)

        if corners:
            # Polygon: centroid, farthest-vertex range, and perimeter plus outbound/return path.
            clat = sum(c[0] for c in corners) / len(corners)
            clon = sum(c[1] for c in corners) / len(corners)
            lat, lon = clat, clon
            corner_m = max(geo_safety.haversine_m(clat, clon, c[0], c[1]) for c in corners)
            perim = 0.0
            for i in range(len(corners)):
                a, b = corners[i], corners[(i + 1) % len(corners)]
                perim += geo_safety.haversine_m(a[0], a[1], b[0], b[1])
            horizontal = perim + 2 * corner_m
            zone_points = [[clat, clon]] + corners
            zone_route = corners
        else:
            # Square: center-to-corner + four sides + closure + diagonal return.
            half = side_m / 2.0
            diag = half * math.sqrt(2)
            horizontal = diag + 4 * side_m + side_m + diag
            corner_m = geo_safety.corner_distance_m(side_m)
            zone_points = None
            if lat is not None and lon is not None:
                zone_points = [[float(lat), float(lon)]] + \
                    geo_safety.square_corners(float(lat), float(lon), side_m)
                zone_route = zone_points[1:]

        est_time = horizontal / CRUISE_SPEED_MPS + alt_m / CLIMB_SPEED_MPS * 2
        batt_ok = est_time < ENDURANCE_S * 0.6   # Round trip plus margin (60%).

        # The fence is home-centered, so conservatively include home-to-center distance.
        if home_lat is not None and home_lon is not None and lat is not None and lon is not None:
            corner_m += geo_safety.haversine_m(float(home_lat), float(home_lon), lat, lon)
        fence_ok = corner_m <= fence_lim

        checks = {
            "battery": {
                "ok": batt_ok, "level": "block",
                "label": "The planned battery estimate is within the limit" if batt_ok
                         else "The planned battery estimate exceeds the limit",
                "detail": "Planned estimate: about %d min for the patrol and return / about %d min nominal endurance (%d%% used)" % (
                    round(est_time / 60), round(ENDURANCE_S / 60),
                    round(est_time / ENDURANCE_S * 100)),
            },
            "altitude": {
                "ok": 10.0 <= alt_m <= 60.0, "level": "block",
                "label": "The altitude is within the safe range" if 10.0 <= alt_m <= 60.0
                         else "The altitude is outside the safe range",
                "detail": "Altitude %dm (safe range: 10–60 m)" % round(alt_m),
            },
            "fence": {
                "ok": fence_ok, "level": "block",
                "label": "The patrol area allows a comfortable return" if fence_ok
                         else "The patrol area is too large for a comfortable return",
                "detail": ("Farthest point %dm ≤ %dm guideline (0.9 × the smaller of %dm VLOS and battery reserve)"
                           % (round(corner_m), round(fence_lim), round(geo_safety.VLOS_WARN_M)))
                    if fence_ok else
                    ("Farthest point %dm > %dm guideline (from %dm VLOS and battery reserve). "
                     "The drone may turn back early — make the area smaller."
                     % (round(corner_m), round(fence_lim), round(geo_safety.VLOS_WARN_M))),
            },
        }

        # Advisory VLOS distance from the takeoff point, intentionally looser than the fence.
        vlos_ok = corner_m <= geo_safety.VLOS_WARN_M
        checks["vlos"] = {
            "ok": vlos_ok, "level": "warn",
            "label": "The drone should remain visible" if vlos_ok
                     else "The drone may be difficult to see",
            "detail": ("Farthest point %dm (within the %dm VLOS guideline)"
                       % (round(corner_m), round(geo_safety.VLOS_WARN_M)))
                if vlos_ok else
                ("Farthest point %dm — fly from closer by so you can keep the drone in sight"
                 % round(corner_m)),
        }
        order = ["battery", "altitude", "fence", "vlos"]

        # Location-based checks run after the address is resolved.
        if lat is not None and lon is not None:
            lat = float(lat); lon = float(lon)
            # Fetch airports, buildings, rail, power, populated facilities, and
            # sensitive sites in one OSM query. Airports use a 20 km radius.
            # On failure, use bundled rail samples and explicitly mark other data unverified.
            pts = zone_points or [[lat, lon]]
            search_r = max(300.0, corner_m + 200.0)

            # Flight altitude is relative to takeoff, so compare it with the
            # elevation change from home at sampled points along the route.
            terrain_home = [float(home_lat), float(home_lon)] \
                if home_lat is not None and home_lon is not None else [lat, lon]
            terrain_points = geo_safety.terrain_sample_points(zone_route, terrain_home)
            try:
                elevations = geo_safety.fetch_elevations(terrain_points)
                home_elevation = elevations[0]
                agl_values = [alt_m - (elevation - home_elevation)
                              for elevation in elevations]
                min_agl = min(agl_values)
                if min_agl < 0:
                    checks["terrain"] = {
                        "ok": False, "level": "block",
                        "label": "The route intersects the terrain",
                        "detail": "Minimum terrain clearance is %.1f m AGL; a negative value means ground collision"
                                  % min_agl,
                    }
                elif min_agl < geo_safety.TERRAIN_AGL_WARN_M:
                    checks["terrain"] = {
                        "ok": False, "level": "warn",
                        "label": "The route is too close to the terrain",
                        "detail": "Minimum terrain clearance is %.1f m AGL (%.1f m recommended)"
                                  % (min_agl, geo_safety.TERRAIN_AGL_WARN_M),
                    }
                else:
                    checks["terrain"] = {
                        "ok": True, "level": "warn",
                        "label": "The route clears the terrain",
                        "detail": "Minimum terrain clearance is %.1f m AGL (%.1f m recommended)"
                                  % (min_agl, geo_safety.TERRAIN_AGL_WARN_M),
                    }
            except Exception:
                checks["terrain"] = {
                    "ok": False, "level": "block", "status": "UNKNOWN",
                    "label": "Terrain clearance could not be checked",
                    "detail": "Elevation data could not be verified. Do not assume the route is clear.",
                }
            order.append("terrain")

            try:
                hz = geo_safety.osm_hazards_near(pts, lat, lon, search_r)
            except Exception:
                hz = None

            if hz is None:
                # The bundled list is Japan-only and can warn, but cannot establish
                # that an airport is absent. Failed global lookup is always UNKNOWN.
                sample = geo_safety.nearest_bundled_airport(lat, lon)
                sample_warning = sample and sample[1] < geo_safety.AIRPORT_WARN_M
                checks["airport"] = {
                    "ok": False, "level": "block", "status": "UNKNOWN",
                    "label": "Airport proximity could not be checked",
                    "detail": ("[SAMPLE — UNVERIFIED] airport %s is about %.1f km away; "
                               "global airport data could not be checked"
                               % (sample[0], sample[1] / 1000.0))
                        if sample_warning else
                        "Global airport data could not be checked. Do not assume the route is clear.",
                }
            else:
                near = hz.get("airport")
                if near is None:
                    checks["airport"] = {
                        "ok": True, "level": "warn",
                        "label": "No airport is nearby",
                        "detail": "No aerodrome or heliport within %d km (OpenStreetMap)"
                                  % round(geo_safety.AIRPORT_SEARCH_M / 1000.0),
                    }
                else:
                    aname, adist = near
                    airport_ok = adist > geo_safety.AIRPORT_WARN_M
                    checks["airport"] = {
                        "ok": airport_ok, "level": "warn",
                        "label": "No airport is nearby" if airport_ok else "An airport is nearby",
                        "detail": ("Nearest airport (%s) is about %.1f km away" %
                                   (aname, adist / 1000.0)) if airport_ok else
                                  ("Airport %s is about %.1f km away — permission may be required nearby"
                                   % (aname, adist / 1000.0)),
                    }
            order.append("airport")

            if hz is None:
                checks["building"] = {
                    "ok": False, "level": "block", "status": "UNKNOWN",
                    "label": "Building heights could not be checked",
                    "detail": "OpenStreetMap building data could not be checked. Do not assume the route is clear.",
                }
            else:
                buildings = hz.get("buildings", {})
                building_count = buildings.get("count", 0)
                unknown_count = buildings.get("unknown_count", 0)
                max_height = buildings.get("max_height_m")
                if max_height is None and building_count:
                    checks["building"] = {
                        "ok": True, "level": "warn",
                        "label": "Nearby building heights could not be confirmed",
                        "detail": ("No building height data is available for %d nearby building%s; "
                                   "heights could not be confirmed")
                                  % (unknown_count, "" if unknown_count == 1 else "s"),
                    }
                elif max_height is None:
                    checks["building"] = {
                        "ok": True, "level": "warn",
                        "label": "No mapped building is near the route",
                        "detail": "No building within %dm (OpenStreetMap)"
                                  % round(geo_safety.BUILDING_SEARCH_M),
                    }
                else:
                    margin = alt_m - max_height
                    building_ok = margin >= geo_safety.BUILDING_CLEARANCE_M
                    estimate = "estimated from building levels; " if buildings.get("estimated") else ""
                    unknown_detail = ("; %d of %d buildings have no height data"
                                      % (unknown_count, building_count)) if unknown_count else ""
                    checks["building"] = {
                        "ok": building_ok, "level": "warn",
                        "label": "The route clears nearby buildings" if building_ok
                                 else "The route is too close to a nearby building height",
                        "detail": ("Tallest known building nearby is %.1f m "
                                   "(%sflight margin %.1f m; %.1f m required)%s"
                                   % (max_height, estimate, margin,
                                      geo_safety.BUILDING_CLEARANCE_M, unknown_detail)),
                    }
            order.append("building")

            # Combine bundled sensitive/heritage sites with OSM data.
            hit = geo_safety.zones_hit(zone_route)
            if hz is not None:
                cul = hz.get("culture")
                if cul and cul[1] < geo_safety.CULTURE_WARN_M and cul[0] not in hit:
                    hit.append(cul[0])
            nofly_ok = len(hit) == 0
            checks["nofly"] = {
                "ok": nofly_ok, "level": "warn",
                "label": "The route avoids sensitive and heritage sites" if nofly_ok
                         else "The route crosses a sensitive or heritage site",
                "detail": "The route avoids palaces, castles, and historic sites (OpenStreetMap + demo data)"
                    if nofly_ok else
                    ("The route is over or very close to %s — permission or special care may be required (such as DIPS)"
                     % ", ".join(hit)),
            }
            order.append("nofly")

            if hz is not None:
                for key, warn_m, ok_label, ng_label, kind in (
                        ("railway", geo_safety.RAIL_WARN_M,
                         "The route avoids trains", "The route is too close to trains", "railway"),
                        ("power",   geo_safety.POWER_WARN_M,
                         "The route stays clear of power lines", "The route is too close to power lines", "power line"),
                        ("crowd",   geo_safety.CROWD_WARN_M,
                         "The route avoids schools and hospitals", "The route is too close to a school or hospital", "facility")):
                    item = hz.get(key)
                    if item is None:
                        checks[key] = {"ok": True, "level": "warn", "label": ok_label,
                                       "detail": "No %s within %dm (OpenStreetMap)"
                                                 % (kind, round(search_r))}
                    else:
                        name, d = item
                        ok = d >= warn_m
                        checks[key] = {"ok": ok, "level": "warn",
                                       "label": ok_label if ok else ng_label,
                                       "detail": ("%s is about %d m away (nearest %s)"
                                                  % (name, round(d), kind)) if ok else
                                                 ("%s is about %d m away — overhead or nearby flight is unsafe; move the route"
                                                  % (name, round(d)))}
                    order.append(key)
            else:
                rail = geo_safety.railway_near(pts)   # Offline fallback sample.
                if rail:
                    rname, rdist = rail
                    rail_ok = rdist >= geo_safety.RAIL_WARN_M
                    checks["railway"] = {
                        "ok": rail_ok, "level": "warn",
                        "label": "The route avoids trains" if rail_ok
                                 else "The route is too close to trains",
                        "detail": "[SAMPLE — UNVERIFIED] nearest railway %s is about %dm away" % (rname, round(rdist))
                            if rail_ok else
                            "[SAMPLE — UNVERIFIED] railway %s is about %dm away — move the route" % (rname, round(rdist)),
                    }
                    order.append("railway")
                checks["hazard_offline"] = {
                    "ok": False, "level": "block", "status": "UNKNOWN",
                    "label": "Power lines, populated facilities, and heritage sites could not be checked",
                    "detail": "These checks were unavailable offline and run automatically with an internet connection.",
                }
                order.append("hazard_offline")

            # Daylight check, with sunrise/sunset estimates accurate to about ±15 min.
            dl = geo_safety.daylight_status(lat, lon, est_time)
            if dl["why"] == "before":
                dl_detail = "It is before sunrise (%s); night flight is generally not permitted" % dl["sunrise"]
            elif dl["why"] == "ends_after":
                dl_detail = ("Sunset is %s and the flight may finish after dark — finish while it is light"
                             % dl["sunset"])
            else:
                dl_detail = "The flight is in daylight, with time before sunset at %s" % dl["sunset"]
            checks["daylight"] = {"ok": dl["ok"], "level": "warn",
                                  "label": "The flight stays within daylight" if dl["ok"]
                                           else "The flight may extend into darkness",
                                  "detail": dl_detail}
            order.append("daylight")

            # Weather (wind/rain); explicitly mark unavailable data as unverified.
            try:
                w = geo_safety.weather_now(lat, lon)
                reasons = []
                if w["wind"] >= geo_safety.WIND_WARN_MS:
                    reasons.append("strong wind (%.1f m/s)" % w["wind"])
                if w["gust"] >= geo_safety.GUST_WARN_MS:
                    reasons.append("gust risk (%.1f m/s)" % w["gust"])
                if w["rain"] > 0:
                    reasons.append("rain (%.1f mm)" % w["rain"])
                wx_ok = not reasons
                checks["weather"] = {
                    "ok": wx_ok, "level": "warn",
                    "label": "The weather is suitable for flight" if wx_ok
                             else "The weather is not suitable for flight",
                    "detail": ("Wind %.1f m/s, gusts %.1f m/s, no rain" % (w["wind"], w["gust"]))
                        if wx_ok else
                        (", ".join(reasons) + " — wait for better weather"),
                }
            except Exception:
                checks["weather"] = {
                    "ok": False, "level": "block", "status": "UNKNOWN",
                    "label": "Weather could not be checked",
                    "detail": "Weather could not be checked. Do not fly in strong wind or rain.",
                }
            order.append("weather")

        # Unavailable external safety data is UNKNOWN; only explicit opt-in permits degraded operation.
        unknown = [k for k, c in checks.items() if c.get("status") == "UNKNOWN"]
        for k in unknown:
            checks[k]["status"] = "UNKNOWN"
            checks[k]["level"] = "block"
        degraded = bool(unknown) and os.environ.get("DRONE_ALLOW_DEGRADED") == "1"
        all_ok = all(c["ok"] for c in checks.values() if c.get("level") == "block")
        if degraded:
            all_ok = all(c["ok"] for k, c in checks.items()
                         if c.get("level") == "block" and
                         (k not in unknown or k == "terrain"))
            for k in unknown:
                if k != "terrain":
                    checks[k]["level"] = "warn"
        return {"ok": all_ok, "checks": checks, "order": order,
                "est_time_s": round(est_time), "est_distance_m": round(horizontal),
                "degraded": degraded, "degraded_reasons": unknown}

    # -------------------------------------------------------- 4) Execute (start)
    def start(self, address=None, lat=None, lon=None, side_m=DEFAULT_SIDE_M,
              alt_m=DEFAULT_ALT_M, connect_str=None, corners=None,
              home_lat=None, home_lon=None):
        """Start a patrol and return immediately while a worker thread runs it.

        With connect_str, connect to running SITL (useful for showing --map).
        Otherwise launch SITL with home_lat/lon as home. Without home, retain the
        existing behavior of using the patrol center. Three or more corners select
        that polygon perimeter instead of a square (UI C).
        """
        corners = _clean_corners(corners)
        with self._lock:
            if self._state["phase"] not in ("idle", "done", "error") or \
                    (self._thread is not None and self._thread.is_alive()):
                raise RuntimeError("A flight is already in progress")
            self._stop_flag = False
            self._return_margin_band = None
            self._return_margin_rtl_requested = False
            self._state = self._initial_state()
            self._state.update(side_m=float(side_m), alt_m=float(alt_m), address=address,
                               lat=lat, lon=lon, phase="geocoding", message="Getting ready...",
                               started_at=time.time())
            if home_lat is not None and home_lon is not None:
                self._state.update(home_lat=float(home_lat), home_lon=float(home_lon))
            self._thread = threading.Thread(
                target=self._run,
                args=(address, lat, lon, float(side_m), float(alt_m), connect_str, corners,
                      home_lat, home_lon), daemon=True)
            self._thread.start()
        return self.snapshot()

    def stop(self):
        """Stop the flight, request RTL, and clean up."""
        self._stop_flag = True
        return self.snapshot()

    # ------------------------------------------------------ Worker-thread implementation
    def _run(self, address, lat, lon, side_m, alt_m, connect_str, corners=None,
             home_lat=None, home_lon=None):
        half = side_m / 2.0
        try:
            # 1) Geocode the address unless the UI supplied coordinates.
            if lat is None or lon is None:
                self._set(phase="geocoding", message="Finding that location...")
                lat, lon, source = geocode(address or "")
                self._set(lat=lat, lon=lon, geocode_source=source)
            else:
                self._set(geocode_source="ui")

            # For polygon UI C, use centroid as center and farthest vertex as range.
            if corners:
                clat = sum(c[0] for c in corners) / len(corners)
                clon = sum(c[1] for c in corners) / len(corners)
                lat, lon = clat, clon
                half = max(geo_safety.haversine_m(clat, clon, c[0], c[1]) for c in corners)
                self._set(lat=lat, lon=lon)

            # Takeoff/landing point (home); default to the area center.
            hlat = home_lat if home_lat is not None else lat
            hlon = home_lon if home_lon is not None else lon
            self._set(home_lat=hlat, home_lon=hlon)

            safety = self.precheck(side_m, alt_m, lat=lat, lon=lon, corners=corners,
                                   home_lat=hlat, home_lon=hlon)
            if not safety["ok"]:
                raise RuntimeError("The preflight safety check did not pass")
            if safety.get("degraded"):
                reasons = safety.get("degraded_reasons") or []
                self._set(degraded=True, degraded_reasons=reasons)
                for reason in reasons:
                    self._add_event(3, "SAFETY DEGRADED: %s" % reason)

            # 2) Connect to existing SITL or launch it automatically.
            target = connect_str
            if target:
                self._set(phase="connecting", message="Connecting to ArduPilot...")
            else:
                self._set(phase="launching", message="Starting the simulator... (about 30 seconds)")
                self._sitl = launch_sitl(hlat, hlon)   # Use takeoff/landing point as SITL home.
                if not wait_for_owned_sitl(self._sitl, SIM_HOST, SIM_PORT):
                    raise RuntimeError("Simulator startup failed")
                target = CONNECT_STR
                self._set(phase="connecting", message="Connecting to ArduPilot...")

            self._vehicle = connect(target, wait_ready=True)
            self._set(connected=True)
            # Subscribe to ArduPilot STATUSTEXT, including safety-layer notices.
            self._vehicle.add_message_listener(
                "STATUSTEXT",
                lambda veh, name, m: self._add_event(m.severity, m.text))
            self._add_event(6, "Connected; started monitoring ArduPilot status")

            center = LocationGlobal(lat, lon, alt_m)
            self._fly(self._vehicle, center, half, alt_m, corners=corners)

            if not self._stop_flag:
                self._set(phase="done", message="Patrol complete — the drone returned safely.",
                          finished_at=time.time())
                self._set(flight_log=self._build_flight_log("Complete (returned as planned)"))
            else:
                # _fly returns only after confirming disarm.
                self._set(phase="done", message="Patrol stopped — the drone returned safely.",
                          finished_at=time.time())
                self._set(flight_log=self._build_flight_log("Stopped early (automatic return)"))
        except Exception as e:
            self._set(phase="error",
                      message="Something went wrong: %s" % e,
                      error="%s\n%s" % (e, traceback.format_exc()),
                      finished_at=time.time())
            self._set(flight_log=self._build_flight_log("Failed: %s" % e))
        finally:
            self._cleanup()

    def _fly(self, vehicle, center, half, alt_m, corners=None):
        """Take off, patrol in AUTO, and return while publishing telemetry each second.

        Follow the polygon perimeter when corners are supplied; otherwise use a square.
        """
        # Wait for GPS/EKF readiness.
        self._set(phase="prearm", message="Getting the drone ready... waiting for GPS")
        t0 = time.time()
        while not vehicle.is_armable:
            if self._stop_flag:
                raise RuntimeError("Stopped before takeoff")
            self._push_telemetry(vehicle, center, half)
            if time.time() - t0 > 120:
                raise RuntimeError("The drone is not ready; check that GPS reception is available")
            time.sleep(1)

        # Build and upload a polygon or square mission.
        self._set(message="Sending the patrol route to the drone...")
        if corners:
            num_corners = build_polygon_mission(vehicle, corners, alt_m)
            route = [[c[0], c[1]] for c in corners]
        else:
            num_corners = build_patrol_mission(vehicle, center, half, alt_m)
            # Keep the same order and coordinates as build_patrol_mission.
            corner_locs = [
                get_location_metres(center,  half, -half),
                get_location_metres(center,  half,  half),
                get_location_metres(center, -half,  half),
                get_location_metres(center, -half, -half),
            ]
            route = [[c.lat, c.lon] for c in corner_locs]
        # Publish actual route coordinates and point count for map rendering.
        self._set(corners=route, wp_total=num_corners)
        self._add_event(6, "Mission sent: takeoff + %d patrol points + return" % num_corners)

        # Integrate safety Step 1 by fitting vehicle parameters to this plan.
        # The home-centered fence covers the farthest point plus 30 m; altitude adds 15 m.
        self._set(message="Sending safety settings to the drone...")
        self._apply_safety_parameters(vehicle, center, route, alt_m)

        # Arm and take off.
        self._set(phase="takeoff", message="Taking off...")
        self._add_event(6, "Requested arm and takeoff to %dm in GUIDED" % round(alt_m))
        _wait_mode(vehicle, "GUIDED")
        vehicle.armed = True
        arm_deadline = time.time() + 45
        while not vehicle.armed:
            if self._stop_flag:
                break
            if time.time() >= arm_deadline:
                raise RuntimeError("Could not confirm arming; review the pre-arm checks")
            self._push_telemetry(vehicle, center, half)
            time.sleep(1)
        if not self._stop_flag:
            vehicle.simple_takeoff(alt_m)
        t0 = time.time()
        while True:
            if self._stop_flag:
                break
            self._push_telemetry(vehicle, center, half)
            cur = vehicle.location.global_relative_frame.alt or 0.0
            if cur >= alt_m * 0.95:
                break
            if time.time() - t0 > 60:   # Prevent hangs: no climb within 60 seconds is abnormal.
                raise RuntimeError("Takeoff failed because altitude did not increase")
            time.sleep(1)

        # Patrol in AUTO.
        if not self._stop_flag:
            self._set(phase="patrol", message="Patrolling...")
        self._add_event(6, "Switched to AUTO: running patrol mission")
        if not self._stop_flag:
            vehicle.commands.next = 0
            _wait_mode(vehicle, "AUTO")
        last_seq = 1 + num_corners + 1   # takeoff(1) + corners(num) + close(1)
        # Robust completion: final seq, stall near final WP, or safety timeout.
        # This prevents commands.next from leaving the flight display stuck after completion.
        patrol_deadline = time.time() + 90 + num_corners * 45
        prev_next, stall = -1, 0
        while not self._stop_flag:
            if self._stop_flag:
                break
            self._push_telemetry(vehicle, center, half)
            # Detect fence/battery failsafe intervention and explain RTL/LAND plainly.
            mode_name = vehicle.mode.name if vehicle.mode else ""
            if mode_name in ("RTL", "LAND"):
                self._add_event(4, "Safety system activated: switched automatically to %s" % mode_name)
                self._set(message="Heading back automatically to keep the flight safe...")
                break
            nxt = vehicle.commands.next
            if nxt >= last_seq:
                self._add_event(6, "Patrol mission complete (%d points)" % num_corners)
                break
            # Near the end, treat a 10-second stall after all WPs as completion.
            if nxt == prev_next:
                stall += 1
            else:
                stall, prev_next = 0, nxt
            if nxt >= (1 + num_corners) and stall >= 10:
                self._add_event(6, "Patrol mission complete (wait detected at final point)")
                break
            if time.time() > patrol_deadline:
                self._add_event(4, "Patrol timed out; returning for safety")
                break
            time.sleep(1)

        # Request RTL unless a safety system has already selected LAND.
        self._set(phase="rtl", message="Heading back automatically...")
        cur_mode = vehicle.mode.name if vehicle.mode else ""
        if cur_mode != "LAND" and cur_mode != "RTL":
            self._add_event(6, "Switched to RTL: returning to the takeoff point")
            _wait_mode(vehicle, "RTL")
        _wait_disarmed(
            vehicle,
            on_poll=lambda: self._push_telemetry(vehicle, center, half),
            on_land_fallback=lambda: self._add_event(4, "RTL completion unconfirmed; switched to LAND"),
        )
        self._add_event(6, "Landing and disarm confirmed; patrol finished")

    def _apply_safety_parameters(self, vehicle, center, route, alt_m):
        """Write required/optional vehicle safety parameters and verify by readback."""
        required = {}
        optional = {}
        try:
            st = self.snapshot()
            hlat = st.get("home_lat")
            hlon = st.get("home_lon")
            if hlat is None or hlon is None:
                hlat, hlon = center.lat, center.lon
            fence_r = max(geo_safety.haversine_m(hlat, hlon, c[0], c[1]) for c in route) + 30.0
            fence_alt = alt_m + 15.0
            rtl_alt_m = max(alt_m, 15.0)
            required = {
                "FENCE_ACTION": 1,                  # Automatic RTL on breach
                "FENCE_TYPE": 3,                    # Circle + maximum altitude
                "FENCE_RADIUS": float(round(fence_r)),
                "FENCE_ALT_MAX": float(round(fence_alt)),
                "FENCE_ENABLE": 1,                  # Enable last
                "FS_GCS_ENABLE": 1,                 # Lost link -> automatic RTL
                "BATT_FS_LOW_ACT": 2,               # Low battery -> automatic RTL
            }
            optional = {"RTL_ALT_M": float(round(rtl_alt_m)), "FS_GCS_TIMEOUT": 10}
            failures = []
            for k, v in list(required.items()) + list(optional.items()):
                deadline = time.time() + 8
                confirmed = False
                while time.time() < deadline:
                    try:
                        cur = vehicle.parameters.get(k)
                        if cur is None or abs(float(cur) - float(v)) >= 1e-3:
                            vehicle.parameters[k] = v
                            time.sleep(0.5)
                            cur = vehicle.parameters.get(k)
                        if cur is not None and abs(float(cur) - float(v)) < 1e-3:
                            confirmed = True
                            break
                    except Exception:
                        time.sleep(0.5)
                if not confirmed:
                    failures.append(k)
            required_failures = [k for k in failures if k in required]
            if required_failures:
                raise RuntimeError("Could not verify required safety parameters: %s" % ", ".join(required_failures))
            if failures:
                self._add_event(4, "Could not verify optional safety parameters: %s" % ", ".join(failures))
            self._add_event(6, "Safety settings applied: fence radius %dm, altitude limit %dm, RTL altitude %dm, link/battery failsafes enabled"
                            % (round(fence_r), round(fence_alt), round(rtl_alt_m)))
        except Exception as e:
            reason = str(e)
            if os.environ.get("DRONE_ALLOW_DEGRADED") != "1":
                raise RuntimeError("Safety settings could not be verified; the vehicle will not arm: %s" % reason)
            reasons = list(self.snapshot().get("degraded_reasons") or [])
            reasons.append(reason)
            self._set(degraded=True, degraded_reasons=reasons)
            self._add_event(3, "SAFETY DEGRADED: %s" % reason)

    def _push_telemetry(self, vehicle, center, half):
        """Read live vehicle data and update state and safety assessment."""
        now = time.time()
        updates, stamps, failed = {}, dict(self.snapshot().get("telemetry_updated_at") or {}), []

        def read_item(name, keys, reader):
            try:
                values = reader()
                updates.update(values)
                stamps[name] = now
                self._telemetry_failures[name] = 0
            except Exception:
                updates.update((key, None) for key in keys)
                stamps[name] = now
                self._telemetry_failures[name] = self._telemetry_failures.get(name, 0) + 1
                if self._telemetry_failures[name] == 3:
                    failed.append(name)

        read_item("attitude", ("attitude_ok",), lambda: {
            "attitude_ok": abs(vehicle.attitude.roll) < 0.52 and abs(vehicle.attitude.pitch) < 0.52})
        def altitude():
            alt = vehicle.location.global_relative_frame.alt
            if alt is None: raise ValueError("altitude unavailable")
            return {"alt": round(alt, 1),
                    "max_alt": round(max(alt, self.snapshot().get("max_alt") or 0.0), 1)}
        read_item("altitude", ("alt",), altitude)
        def position():
            loc = vehicle.location.global_frame
            if loc is None or loc.lat is None or loc.lon is None: raise ValueError("position unavailable")
            return {"veh_lat": loc.lat, "veh_lon": loc.lon,
                    "in_range": get_distance_metres(loc, center) <= half * math.sqrt(2) * 1.3}
        read_item("position", ("veh_lat", "veh_lon", "in_range"), position)
        def battery():
            level = vehicle.battery.level if vehicle.battery else None
            if level is None: raise ValueError("battery unavailable")
            return {"battery": level, "battery_ok": level > 20}
        read_item("battery", ("battery", "battery_ok"), battery)
        def mission():
            total = self.snapshot().get("wp_total", NUM_CORNERS)
            nxt = vehicle.commands.next
            dist = distance_to_current_waypoint(vehicle)
            return {"wp_index": max(0, min(total, nxt - 1)),
                    "wp_distance": round(dist) if dist is not None else None}
        read_item("mission", ("wp_index", "wp_distance"), mission)
        def basics():
            gps = vehicle.gps_0
            return {"mode": vehicle.mode.name if vehicle.mode else None,
                    "armed": bool(vehicle.armed), "ekf_ok": vehicle.ekf_ok,
                    "gps_fix": gps.fix_type if gps else None,
                    "gps_sats": gps.satellites_visible if gps else None,
                    "armable": bool(vehicle.is_armable),
                    "sys_status": vehicle.system_status.state if vehicle.system_status else None}
        read_item("vehicle", ("mode", "armed", "ekf_ok", "gps_fix", "gps_sats", "armable", "sys_status"), basics)
        # Current attempt time records when UNKNOWN was established; successful values also get freshness time.
        for name in self._telemetry_failures:
            stamps[name] = now
        updates["telemetry_updated_at"] = stamps
        self._set(**updates)
        self._monitor_return_margin(vehicle, updates)
        for name in failed:
            self._add_event(4, "Could not read %s telemetry three times in a row" % name)

    def _monitor_return_margin(self, vehicle, telemetry):
        """Assess measured battery against the current horizontal-and-descent trip home."""
        state = self.snapshot()
        level = telemetry.get("battery")
        lat = telemetry.get("veh_lat")
        lon = telemetry.get("veh_lon")
        alt = telemetry.get("alt")
        home_lat = state.get("home_lat")
        home_lon = state.get("home_lon")

        if None in (level, lat, lon, alt, home_lat, home_lon):
            margin = None
            margin_ok = None
            band = "unknown"
        else:
            horizontal_m = geo_safety.haversine_m(lat, lon, home_lat, home_lon)
            time_to_home_s = (horizontal_m / CRUISE_SPEED_MPS +
                              max(0.0, float(alt)) / CLIMB_SPEED_MPS)
            # At the home point on the ground, no return energy is required.
            time_to_home_s = max(time_to_home_s, 0.001)
            remaining_flight_s = ENDURANCE_S * max(0.0, float(level)) / 100.0
            margin = remaining_flight_s / time_to_home_s
            margin_ok = margin >= RETURN_MARGIN_WARN
            band = ("rtl" if margin < RETURN_MARGIN_RTL else
                    "warn" if margin < RETURN_MARGIN_WARN else "ok")

        self._set(return_margin=margin, return_margin_ok=margin_ok)

        if band != self._return_margin_band:
            if band == "unknown":
                self._add_event(4, "Return margin cannot be checked")
            elif band == "warn":
                self._add_event(4, "Return margin is getting low")
            elif band == "rtl":
                self._add_event(3, "Return margin is too low; requesting RTL")
            self._return_margin_band = band

        # Unknown telemetry is deliberately fail-closed in the UI, but it is not
        # enough evidence by itself to command an automatic return.
        if (band == "rtl" and bool(vehicle.armed) and
                not self._return_margin_rtl_requested):
            self._return_margin_rtl_requested = True
            _wait_mode(vehicle, "RTL")

    def _cleanup(self):
        v = self._vehicle
        self._vehicle = None
        if v is not None:
            try:
                v.close()
            except Exception:
                pass
        self._set(connected=False)
        sitl = self._sitl
        self._sitl = None
        if sitl is not None:
            stop_sitl(sitl)


# Module-wide singleton; the demo controls one vehicle.
manager = FlightManager()
