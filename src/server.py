#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DIY Patrol Drone web backend, using only the Python standard library.

An HTTP server connecting the browser UI (ui/app.html) to ArduPilot SITL.
It uses Python's http.server instead of dependencies such as Flask, keeping the
demo simple and usable offline.

Endpoints:
  GET  /                -> serve ui/app.html
  GET  /api/status      -> return live flight state as JSON
  POST /api/geocode     -> {address} -> {lat,lon,source} (1: find location)
  POST /api/precheck    -> {side,alt} -> safety results (3: preflight check)
  POST /api/start       -> {address,lat,lon,side,alt,connect?} start patrol (4)
  POST /api/stop        -> request RTL and stop

Usage:
  python3 src/server.py                 # Open http://127.0.0.1:8000
  DRONE_CONNECT=tcp:127.0.0.1:5760 python3 src/server.py   # Connect to running SITL

Demo flow:
  Enter address in browser -> launch/connect SITL -> patrol in AUTO -> show live data.
"""
from __future__ import print_function

import json
import os
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# Make project modules under src importable.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flight_service import manager, DEFAULT_SIDE_M, DEFAULT_ALT_M  # noqa: E402

HOST = os.environ.get("DRONE_HOST", "127.0.0.1")
PORT = int(os.environ.get("DRONE_PORT", "8000"))
# If set, connect to existing SITL instead of launching it (useful with --map).
FORCE_CONNECT = os.environ.get("DRONE_CONNECT")

UI_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ui")
UI_FILE = os.path.join(UI_DIR, "app.html")


class Handler(BaseHTTPRequestHandler):
    # Keep request logging quiet; remove this override for default logging.
    def log_message(self, fmt, *args):
        sys.stderr.write("  %s - %s\n" % (self.address_string(), fmt % args))

    # ---------------------------------------------------------------- helpers
    def _send_json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_file(self, path, content_type):
        try:
            with open(path, "rb") as f:
                body = f.read()
        except OSError:
            self.send_error(404, "not found")
            return
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self):
        length = int(self.headers.get("Content-Length", 0) or 0)
        if length == 0:
            return {}
        raw = self.rfile.read(length)
        try:
            return json.loads(raw.decode("utf-8"))
        except ValueError:
            return {}

    # -------------------------------------------------------------------- GET
    def do_GET(self):
        if self.path in ("/", "/index.html", "/app.html"):
            self._send_file(UI_FILE, "text/html; charset=utf-8")
        elif self.path == "/mockup.html":
            self._send_file(os.path.join(UI_DIR, "mockup.html"), "text/html; charset=utf-8")
        elif self.path == "/api/status":
            self._send_json(manager.snapshot())
        elif self.path == "/api/config":
            self._send_json({"side_m": DEFAULT_SIDE_M, "alt_m": DEFAULT_ALT_M,
                             "auto_launch": FORCE_CONNECT is None})
        else:
            self.send_error(404, "not found")

    # ------------------------------------------------------------------- POST
    def do_POST(self):
        try:
            if self.path == "/api/geocode":
                data = self._read_json()
                addr = (data.get("address") or "").strip()
                if not addr:
                    return self._send_json({"error": "Address is empty"}, 400)
                self._send_json(manager.geocode(addr))

            elif self.path == "/api/precheck":
                data = self._read_json()
                side = float(data.get("side", DEFAULT_SIDE_M))
                alt = float(data.get("alt", DEFAULT_ALT_M))
                self._send_json(manager.precheck(
                    side, alt, lat=data.get("lat"), lon=data.get("lon"),
                    corners=data.get("corners"),
                    home_lat=data.get("home_lat"), home_lon=data.get("home_lon")))

            elif self.path == "/api/start":
                data = self._read_json()
                self._send_json(manager.start(
                    address=(data.get("address") or None),
                    lat=data.get("lat"),
                    lon=data.get("lon"),
                    side_m=float(data.get("side", DEFAULT_SIDE_M)),
                    alt_m=float(data.get("alt", DEFAULT_ALT_M)),
                    connect_str=FORCE_CONNECT,
                    corners=data.get("corners"),
                    home_lat=data.get("home_lat"),
                    home_lon=data.get("home_lon"),
                ))

            elif self.path == "/api/stop":
                self._send_json(manager.stop())

            else:
                self.send_error(404, "not found")
        except Exception as e:
            self._send_json({"error": str(e)}, 400)


def main():
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    mode = ("Connect to running SITL (%s)" % FORCE_CONNECT) if FORCE_CONNECT else "Launch SITL automatically"
    print("=" * 56)
    print(" DIY Patrol Drone — web server started")
    print("  URL   : http://%s:%d" % (HOST, PORT))
    print("  Mode   : %s" % mode)
    print("  Stop   : Ctrl+C")
    print("=" * 56)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        try:
            manager.stop()
        except Exception:
            pass
        server.server_close()


if __name__ == "__main__":
    main()
