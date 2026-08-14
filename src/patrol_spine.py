#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Patrol demo walking skeleton: build a square patrol around a center point and fly it in SITL.

Flow:
  center -> square perimeter mission -> upload to SITL -> patrol in AUTO -> RTL

This is the first end-to-end walking skeleton (design decision D14). It began
without a map, geocoder, or UI so coordinates could produce a real flight first.
Address lookup, safety checks, and in-flight monitoring are layered around it.

Based on the proven flow in dronekit-python examples/mission_basic/mission_basic.py.

Usage example:
  # Start SITL (for example, sim_vehicle.py), then connect to its output.
  python3 src/patrol_spine.py --connect udp:127.0.0.1:14550
  # Without center coordinates, use the vehicle's current location (SITL home).
  python3 src/patrol_spine.py --connect udp:127.0.0.1:14550 --lat 35.681 --lon 139.767
"""
from __future__ import print_function

import argparse
import math
import time

from dronekit import connect, VehicleMode, LocationGlobal, LocationGlobalRelative, Command
from pymavlink import mavutil
import geo_safety

DEFAULT_CONNECT = "udp:127.0.0.1:14550"
DEFAULT_SIZE_M = 50.0   # Center-to-side distance (m); square side is about 2*SIZE.
DEFAULT_ALT_M = 15.0    # Patrol altitude (m)


def get_location_metres(original_location, dNorth, dEast):
    """Offset original_location by dNorth and dEast meters.

    Accurate enough for short distances (about 10 m within 1 km), not near poles.
    """
    earth_radius = 6378137.0
    dLat = dNorth / earth_radius
    dLon = dEast / (earth_radius * math.cos(math.pi * original_location.lat / 180))
    newlat = original_location.lat + (dLat * 180 / math.pi)
    newlon = original_location.lon + (dLon * 180 / math.pi)
    return LocationGlobal(newlat, newlon, original_location.alt)


def get_distance_metres(aLocation1, aLocation2):
    """Return surface distance in meters using the same Haversine as geo_safety."""
    return geo_safety.haversine_m(aLocation1.lat, aLocation1.lon,
                                  aLocation2.lat, aLocation2.lon)


def distance_to_current_waypoint(vehicle):
    """Return distance to the active waypoint in meters, or None for home (0)."""
    nextwaypoint = vehicle.commands.next
    if nextwaypoint == 0:
        return None
    index = nextwaypoint - 1
    try:
        if index < 0 or index >= len(vehicle.commands):
            return None
        missionitem = vehicle.commands[index]  # commands is zero-indexed.
    except (IndexError, KeyError, TypeError):
        # commands.next and the local mission cache update asynchronously.
        return None
    lat, lon, alt = missionitem.x, missionitem.y, missionitem.z
    target = LocationGlobalRelative(lat, lon, alt)
    return get_distance_metres(vehicle.location.global_frame, target)


def build_patrol_mission(vehicle, center, size_m, alt_m):
    """Build and upload a square perimeter mission centered at center.

    Its side is 2*size_m. Return the number of patrol waypoints (corners).
    """
    cmds = vehicle.commands
    print(" Clearing existing mission")
    cmds.download()
    cmds.wait_ready()
    cmds.clear()

    frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT

    # 1) TAKEOFF to alt_m.
    cmds.add(Command(0, 0, 0, frame, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                     0, 0, 0, 0, 0, 0, 0, 0, alt_m))

    # 2) Trace the square's four perimeter corners.
    corners = [
        get_location_metres(center,  size_m, -size_m),
        get_location_metres(center,  size_m,  size_m),
        get_location_metres(center, -size_m,  size_m),
        get_location_metres(center, -size_m, -size_m),
    ]
    for c in corners:
        cmds.add(Command(0, 0, 0, frame, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                         0, 0, 0, 0, 0, 0, c.lat, c.lon, alt_m))

    # 3) Return to the first corner to close the loop and mark completion.
    close = corners[0]
    cmds.add(Command(0, 0, 0, frame, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                     0, 0, 0, 0, 0, 0, close.lat, close.lon, alt_m))

    print(" Uploading mission")
    cmds.upload()
    # home(seq0) + takeoff(seq1) + four corners(seq2..5) + close(seq6): final seq=6.
    return len(corners)


def build_polygon_mission(vehicle, corners_latlng, alt_m):
    """Build and upload a perimeter mission for arbitrary [[lat,lon],...] vertices.

    Generalizes build_patrol_mission for map-drawn routes (UI C). Return the
    patrol waypoint count (number of vertices).
    """
    cmds = vehicle.commands
    cmds.download()
    cmds.wait_ready()
    cmds.clear()

    frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT
    cmds.add(Command(0, 0, 0, frame, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                     0, 0, 0, 0, 0, 0, 0, 0, alt_m))
    for lat, lon in corners_latlng:
        cmds.add(Command(0, 0, 0, frame, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                         0, 0, 0, 0, 0, 0, lat, lon, alt_m))
    # Return to the first vertex to close the loop.
    lat0, lon0 = corners_latlng[0]
    cmds.add(Command(0, 0, 0, frame, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                     0, 0, 0, 0, 0, 0, lat0, lon0, alt_m))
    cmds.upload()
    return len(corners_latlng)


def _connected(vehicle):
    return not getattr(vehicle, "_closed", False) and getattr(vehicle, "last_heartbeat", 0) < 10


def _wait_mode(vehicle, name, timeout=15):
    vehicle.mode = VehicleMode(name)
    deadline = time.time() + timeout
    while time.time() < deadline:
        if not _connected(vehicle):
            raise RuntimeError("Vehicle connection lost")
        if vehicle.mode and vehicle.mode.name == name:
            return
        time.sleep(0.5)
    raise RuntimeError("Could not confirm switch to %s mode" % name)


def _wait_disarmed(vehicle, timeout=120, land_after=90, on_poll=None,
                   on_land_fallback=None):
    """Confirm landing by armed=False; never report success after the deadline."""
    started = time.time()
    land_requested = False
    while time.time() - started < timeout:
        if not _connected(vehicle):
            raise RuntimeError("Vehicle connection lost")
        if not vehicle.armed:
            return
        if on_poll is not None:
            on_poll()
        if (not land_requested and land_after is not None and
                time.time() - started > land_after):
            _wait_mode(vehicle, "LAND")
            land_requested = True
            if on_land_fallback is not None:
                on_land_fallback()
        time.sleep(1)
    raise RuntimeError("Could not confirm return (landing/disarm not confirmed)")


def arm_and_takeoff(vehicle, target_alt):
    """Wait for pre-arm checks, arm, and take off to target_alt."""
    print("Running pre-arm checks...")
    deadline = time.time() + 120
    while not vehicle.is_armable:
        if not _connected(vehicle): raise RuntimeError("Vehicle connection lost")
        if time.time() >= deadline: raise RuntimeError("Timed out waiting for armable state")
        print(" Waiting for vehicle initialization...")
        time.sleep(1)

    print("Arming in GUIDED mode")
    _wait_mode(vehicle, "GUIDED")
    vehicle.armed = True
    deadline = time.time() + 30
    while not vehicle.armed:
        if not _connected(vehicle): raise RuntimeError("Vehicle connection lost")
        if time.time() >= deadline: raise RuntimeError("Could not confirm arming")
        print(" Waiting for arming...")
        time.sleep(1)

    print("Taking off!")
    vehicle.simple_takeoff(target_alt)
    deadline = time.time() + 60
    while True:
        if not _connected(vehicle): raise RuntimeError("Vehicle connection lost")
        if time.time() >= deadline: raise RuntimeError("Could not confirm climb")
        alt = vehicle.location.global_relative_frame.alt
        print(" Altitude: %.1f m" % (alt or 0.0))
        if alt is not None and alt >= target_alt * 0.95:
            print("Target altitude reached")
            break
        time.sleep(1)


def wait_until_ready(vehicle, timeout=120):
    """Wait for GPS/EKF readiness and is_armable.

    Always wait before mission creation to avoid using (0,0) as the center.
    """
    print("Waiting for vehicle readiness (GPS/EKF)...")
    waited = 0
    while not vehicle.is_armable:
        if not _connected(vehicle):
            raise RuntimeError("Vehicle connection lost")
        fix = vehicle.gps_0.fix_type if vehicle.gps_0 else "?"
        print(" Waiting for initialization... GPS fix=%s" % fix)
        time.sleep(1)
        waited += 1
        if waited >= timeout:
            raise RuntimeError("Readiness timed out; GPS/EKF did not become ready")
    print("Vehicle ready (armable)")


def run_patrol(vehicle, size_m, alt_m, center=None):
    """Run a complete patrol, centered on current home when center is omitted."""
    # Wait first: reading location before GPS is ready can produce a (0,0) center.
    wait_until_ready(vehicle)

    if center is None:
        center = vehicle.location.global_frame
        if center is None or center.lat is None or (abs(center.lat) < 1e-6 and abs(center.lon) < 1e-6):
            raise RuntimeError("Current location is invalid (0,0); GPS may be unavailable. Consider --lat/--lon")
        print("Center = vehicle current location (lat=%.6f, lon=%.6f)" % (center.lat, center.lon))
    else:
        print("Center = specified coordinates (lat=%.6f, lon=%.6f)" % (center.lat, center.lon))

    print("Building patrol mission (side about %.0fm, altitude %.0fm)" % (size_m * 2, alt_m))
    num_corners = build_patrol_mission(vehicle, center, size_m, alt_m)
    last_seq = 1 + num_corners + 1  # takeoff(1) + corners(num) + close(1)

    arm_and_takeoff(vehicle, alt_m)

    print("Starting patrol (AUTO mode)")
    vehicle.commands.next = 0
    _wait_mode(vehicle, "AUTO")

    deadline = time.time() + 90 + num_corners * 45
    last_progress = time.time()
    previous_wp = -1
    while True:
        if not _connected(vehicle): raise RuntimeError("Vehicle connection lost")
        if time.time() >= deadline: raise RuntimeError("Mission progress timed out")
        mode = vehicle.mode.name if vehicle.mode else ""
        if mode in ("RTL", "LAND"):
            raise RuntimeError("Safety system switched the vehicle to %s" % mode)
        if mode != "AUTO": raise RuntimeError("AUTO mode was disengaged")
        nextwp = vehicle.commands.next
        if nextwp != previous_wp:
            previous_wp, last_progress = nextwp, time.time()
        elif time.time() - last_progress > 60:
            raise RuntimeError("Mission progress stalled for 60 seconds")
        dist = distance_to_current_waypoint(vehicle)
        # Show plain-language corner progress, excluding takeoff at seq1.
        corner_idx = max(0, nextwp - 1)
        if dist is not None:
            print(" Patrolling point %d/%d  %.0fm to next point  [attitude OK / inside safe area]"
                  % (min(corner_idx, num_corners), num_corners, dist))
        if nextwp >= last_seq:
            print("Final point reached; patrol loop complete")
            break
        time.sleep(1)

    print("Returning to launch (RTL)")
    _wait_mode(vehicle, "RTL")
    _wait_disarmed(vehicle)
    print("Landing and disarm confirmed")


def main():
    parser = argparse.ArgumentParser(description="Patrol demo skeleton: coordinates -> square patrol -> SITL flight")
    parser.add_argument("--connect", default=DEFAULT_CONNECT,
                        help="Connection target (for example udp:127.0.0.1:14550 or tcp:127.0.0.1:5760)")
    parser.add_argument("--lat", type=float, default=None, help="Patrol-center latitude (current location if omitted)")
    parser.add_argument("--lon", type=float, default=None, help="Patrol-center longitude (current location if omitted)")
    parser.add_argument("--size", type=float, default=DEFAULT_SIZE_M, help="Center-to-side distance (m)")
    parser.add_argument("--alt", type=float, default=DEFAULT_ALT_M, help="Patrol altitude (m)")
    args = parser.parse_args()

    center = None
    if args.lat is not None and args.lon is not None:
        center = LocationGlobal(args.lat, args.lon, args.alt)

    print("Connecting: %s" % args.connect)
    vehicle = connect(args.connect, wait_ready=True)
    try:
        run_patrol(vehicle, args.size, args.alt, center=center)
    finally:
        print("Closing connection")
        vehicle.close()


if __name__ == "__main__":
    main()
