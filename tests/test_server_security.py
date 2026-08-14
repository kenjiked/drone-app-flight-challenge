import io
import os
import sys
import unittest
from email.message import Message

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if SRC not in sys.path:
    sys.path.insert(0, SRC)

import server


class ServerSecurityTests(unittest.TestCase):
    def request(self, method, path, headers=None, body=b""):
        handler = server.Handler.__new__(server.Handler)
        handler.command = method
        handler.path = path
        handler.requestline = "%s %s HTTP/1.1" % (method, path)
        handler.request_version = "HTTP/1.1"
        handler.client_address = ("127.0.0.1", 12345)
        handler.close_connection = True
        handler.headers = Message()
        handler.headers["Host"] = "127.0.0.1:%d" % server.PORT
        for name, value in (headers or {}).items():
            if name in handler.headers:
                handler.headers.replace_header(name, value)
            else:
                handler.headers[name] = value
        if body and "Content-Length" not in handler.headers:
            handler.headers["Content-Length"] = str(len(body))
        handler.rfile = io.BytesIO(body)
        handler.wfile = io.BytesIO()
        handler.do_GET() if method == "GET" else handler.do_POST()
        return int(handler.wfile.getvalue().split(b" ", 2)[1])

    def test_api_token_is_required(self):
        self.assertEqual(self.request("GET", "/api/status"), 403)
        self.assertEqual(self.request("GET", "/api/status",
                                     {"X-Drone-Token": server.TOKEN}), 200)

    def test_host_is_checked_independently(self):
        self.assertEqual(self.request("GET", "/api/status",
                                     {"Host": "attacker.example",
                                      "X-Drone-Token": server.TOKEN}), 403)

    def test_post_requires_json_and_rejects_foreign_origin(self):
        token = {"X-Drone-Token": server.TOKEN}
        self.assertEqual(self.request("POST", "/api/stop", token, b"{}"), 403)
        token.update({"Content-Type": "application/json",
                      "Origin": "https://attacker.example"})
        self.assertEqual(self.request("POST", "/api/stop", token, b"{}"), 403)

    def test_oversized_body_is_rejected(self):
        headers = {"X-Drone-Token": server.TOKEN,
                   "Content-Type": "application/json",
                   "Content-Length": str(server.MAX_BODY_BYTES + 1)}
        self.assertEqual(self.request("POST", "/api/stop", headers), 413)

    def test_chunked_body_is_rejected(self):
        headers = {"X-Drone-Token": server.TOKEN,
                   "Content-Type": "application/json",
                   "Transfer-Encoding": "chunked"}
        self.assertEqual(self.request("POST", "/api/stop", headers), 403)


if __name__ == "__main__":
    unittest.main()
