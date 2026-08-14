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

import hmac
import json
import os
import secrets
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

# Make project modules under src importable.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flight_service import manager, DEFAULT_SIDE_M, DEFAULT_ALT_M  # noqa: E402

HOST = os.environ.get("DRONE_HOST", "127.0.0.1")
PORT = int(os.environ.get("DRONE_PORT", "8000"))
# If set, connect to existing SITL instead of launching it (useful with --map).
FORCE_CONNECT = os.environ.get("DRONE_CONNECT")
TOKEN = os.environ.get("DRONE_TOKEN") or secrets.token_urlsafe(32)
MAX_BODY_BYTES = 64 * 1024
READ_TIMEOUT_SECONDS = 10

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

    def _forbidden(self, reason):
        self.log_error("request rejected: %s", reason)
        self._send_json({"error": "Forbidden"}, 403)

    def _request_path(self):
        return urlsplit(self.path).path

    def _expected_authorities(self):
        return {"127.0.0.1:%d" % PORT, "localhost:%d" % PORT,
                "%s:%d" % (HOST, PORT)}

    def _valid_host(self):
        host = self.headers.get("Host", "").lower()
        return host in {item.lower() for item in self._expected_authorities()}

    def _valid_origin(self):
        origin = self.headers.get("Origin")
        if not origin:
            return True
        parsed = urlsplit(origin)
        return (parsed.scheme == "http" and not parsed.path and
                parsed.netloc.lower() in
                {item.lower() for item in self._expected_authorities()})

    def _validate_request(self, is_post=False):
        if not self._valid_host():
            self._forbidden("invalid Host header")
            return False
        if self._request_path().startswith("/api/"):
            supplied = self.headers.get("X-Drone-Token", "")
            if not supplied or not hmac.compare_digest(supplied, TOKEN):
                self._forbidden("invalid API token")
                return False
        if is_post:
            if not self._valid_origin():
                self._forbidden("invalid Origin header")
                return False
            content_type = self.headers.get("Content-Type", "").split(";", 1)[0].strip().lower()
            if content_type != "application/json":
                self._forbidden("invalid Content-Type")
                return False
            if self.headers.get("Transfer-Encoding"):
                self._forbidden("unsupported Transfer-Encoding")
                return False
        return True

    def _read_json(self):
        try:
            length = int(self.headers.get("Content-Length", 0) or 0)
        except ValueError:
            self._send_json({"error": "Invalid request"}, 400)
            return None
        if length < 0:
            self._send_json({"error": "Invalid request"}, 400)
            return None
        if length > MAX_BODY_BYTES:
            self._send_json({"error": "Request too large"}, 413)
            return None
        if length == 0:
            return {}
        raw = self.rfile.read(length)
        try:
            return json.loads(raw.decode("utf-8"))
        except ValueError:
            return {}

    # -------------------------------------------------------------------- GET
    def do_GET(self):
        if not self._validate_request():
            return
        path = self._request_path()
        if path in ("/", "/index.html", "/app.html"):
            self._send_file(UI_FILE, "text/html; charset=utf-8")
        elif path == "/mockup.html":
            self._send_file(os.path.join(UI_DIR, "mockup.html"), "text/html; charset=utf-8")
        elif path == "/api/status":
            self._send_json(manager.snapshot())
        elif path == "/api/config":
            self._send_json({"side_m": DEFAULT_SIDE_M, "alt_m": DEFAULT_ALT_M,
                             "auto_launch": FORCE_CONNECT is None})
        else:
            self.send_error(404, "not found")

    # ------------------------------------------------------------------- POST
    def do_POST(self):
        if not self._validate_request(is_post=True):
            return
        path = self._request_path()
        try:
            if path == "/api/geocode":
                data = self._read_json()
                if data is None:
                    return
                addr = (data.get("address") or "").strip()
                if not addr:
                    return self._send_json({"error": "Address is empty"}, 400)
                self._send_json(manager.geocode(addr))

            elif path == "/api/precheck":
                data = self._read_json()
                if data is None:
                    return
                side = float(data.get("side", DEFAULT_SIDE_M))
                alt = float(data.get("alt", DEFAULT_ALT_M))
                self._send_json(manager.precheck(
                    side, alt, lat=data.get("lat"), lon=data.get("lon"),
                    corners=data.get("corners"),
                    home_lat=data.get("home_lat"), home_lon=data.get("home_lon")))

            elif path == "/api/start":
                data = self._read_json()
                if data is None:
                    return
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

            elif path == "/api/stop":
                data = self._read_json()
                if data is None:
                    return
                self._send_json(manager.stop())

            else:
                self.send_error(404, "not found")
        except Exception as e:
            self._send_json({"error": str(e)}, 400)


class DroneHTTPServer(ThreadingHTTPServer):
    def get_request(self):
        request, client_address = super().get_request()
        request.settimeout(READ_TIMEOUT_SECONDS)
        return request, client_address


def main():
    server = DroneHTTPServer((HOST, PORT), Handler)
    mode = ("Connect to running SITL (%s)" % FORCE_CONNECT) if FORCE_CONNECT else "Launch SITL automatically"
    print("=" * 56)
    print(" DIY Patrol Drone — web server started")
    display_host = "127.0.0.1" if HOST == "0.0.0.0" else HOST
    print("  URL   : http://%s:%d/?t=%s" % (display_host, PORT, TOKEN))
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
