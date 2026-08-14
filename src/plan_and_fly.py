#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Patrol a location from one address: a one-command, nontechnical workflow.

The command automatically performs these steps; the user only supplies an address:
  1. Convert the address to coordinates (geocode.py)
  2. Launch SITL with those coordinates as home
  3. Connect and fly the patrol mission (patrol_spine.py)
  4. Clean up by stopping SITL

Usage:
  python3 src/plan_and_fly.py "Nagoya Castle"
  python3 src/plan_and_fly.py            # Prompt for an address

Note: This is a demo. The in-flight "attitude OK / inside safe area" display is
      still static placeholder text. A later implementation replaces it with
      real safety monitoring (layer 3).
"""
from __future__ import print_function

import os
import signal
import socket
import subprocess
import sys
import time
import argparse

# Import project modules from src; this script's directory is on the import path.
from geocode import geocode
from patrol_spine import run_patrol
from dronekit import connect

ARDUPILOT_DIR = os.path.expanduser("~/GitHub/ardupilot")
SIM_VEHICLE = os.path.join(ARDUPILOT_DIR, "Tools/autotest/sim_vehicle.py")
CONNECT_STR = "tcp:127.0.0.1:5760"
SIM_HOST, SIM_PORT = "127.0.0.1", 5760

PATROL_SIZE_M = 40.0   # Distance from the center to each side (m)
PATROL_ALT_M = 15.0    # Patrol altitude (m)


def _port_is_open(host, port):
    try:
        with socket.create_connection((host, port), timeout=0.5):
            return True
    except OSError:
        return False


def launch_sitl(lat, lon):
    """Launch ArduCopter SITL at the specified home coordinates."""
    if _port_is_open(SIM_HOST, SIM_PORT):
        raise RuntimeError("SITL port %d is already in use" % SIM_PORT)
    cmd = [sys.executable, SIM_VEHICLE, "-v", "ArduCopter", "--no-mavproxy",
           "--custom-location=%f,%f,0,0" % (lat, lon), "-w"]
    return subprocess.Popen(
        cmd, cwd=ARDUPILOT_DIR,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,  # A new process group allows clean group shutdown.
    )


def wait_for_owned_sitl(proc, host=SIM_HOST, port=SIM_PORT, timeout=90):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if proc.poll() is not None:
            return False
        if _port_is_open(host, port):
            return proc.poll() is None
        time.sleep(1)
    return False


def stop_sitl(proc, force_cleanup=False):
    """Stop SITL and child processes such as arducopter as one group."""
    if proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                print("Warning: forced SITL shutdown, but confirmation timed out.",
                      file=sys.stderr)
        except ProcessLookupError:
            proc.wait(timeout=1)
    if force_cleanup:
        for pat in ("build/sitl/bin/arducopter", "sim_vehicle.py"):
            subprocess.run(["pkill", "-9", "-f", pat],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("address", nargs="*")
    parser.add_argument("--force-cleanup", action="store_true",
                        help="Explicitly run legacy broad SITL cleanup, including unowned processes")
    args = parser.parse_args()
    address = " ".join(args.address).strip()
    if not address:
        try:
            address = input("Where should the drone patrol? (address or place name): ").strip()
        except EOFError:
            address = ""
    if not address:
        print("No address was entered.")
        return 2

    print("1) Converting the address to coordinates...")
    lat, lon, source = geocode(address)
    print("   %s -> latitude %.6f, longitude %.6f (%s)" % (address, lat, lon, source))

    print("2) Starting the simulator at that location... (about 30 seconds)")
    try:
        sitl = launch_sitl(lat, lon)
    except RuntimeError as e:
        print("   Could not start the simulator: %s" % e, file=sys.stderr)
        return 1
    try:
        if not wait_for_owned_sitl(sitl):
            print("   Simulator startup failed.")
            return 1
        print("   Simulator ready")

        print("3) Connecting and starting the patrol...")
        vehicle = connect(CONNECT_STR, wait_ready=True)
        try:
            run_patrol(vehicle, PATROL_SIZE_M, PATROL_ALT_M)  # No center means current location (the address).
        finally:
            vehicle.close()

        print("4) Patrol complete.")
        return 0
    finally:
        print("   Shutting down the simulator...")
        stop_sitl(sitl, force_cleanup=args.force_cleanup)


if __name__ == "__main__":
    sys.exit(main())
