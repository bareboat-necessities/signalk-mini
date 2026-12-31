"""Local Signal K discovery, initial state and two successive subscriptions."""
import base64
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import struct
import subprocess
import sys
import threading
from pathlib import Path
import tempfile


class Mock(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def do_GET(self):
        if self.headers.get("Authorization") != "Bearer local-test":
            self.send_error(401)
            return
        if self.path == self.server.block:
            self.server.marker.touch()
            self.server.release.wait()
            self.close_connection = True
            return
        origin = "127.0.0.1:%d" % self.server.server_port
        if self.path == "/signalk":
            self.reply({"endpoints": {"v1": {
                "signalk-http": "http://" + origin + "/api/",
                "signalk-ws": "ws://" + origin + "/stream"}}})
        elif self.path == "/api/":
            self.reply({"self": "vessels.boat", "vessels": {"boat": {
                "environment": {"depth": {"belowTransducer": {"value": 7}}}}}})
        elif self.path == "/stream?subscribe=none":
            self.stream()
        else:
            self.send_error(404)

    def reply(self, value):
        data = json.dumps(value).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def stream(self):
        key = self.headers["Sec-WebSocket-Key"] + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
        self.send_response(101)
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", base64.b64encode(hashlib.sha1(key.encode()).digest()).decode())
        self.end_headers()
        self.close_connection = True
        opcode, length = self.rfile.read(2)
        assert opcode == 129 and length & 128
        length &= 127
        if length == 126:
            length = struct.unpack("!H", self.rfile.read(2))[0]
        mask = self.rfile.read(4)
        request = json.loads(bytes(b ^ mask[i % 4] for i, b in enumerate(self.rfile.read(length))))
        paths = [item["path"] for item in request["subscribe"]]
        assert paths == ["navigation.position", "navigation.speedOverGround"]
        self.server.connections += 1
        if self.server.connections == 1:
            # Mini acknowledges a subscription by streaming all paths.
            self.send_value("boat", "environment.depth.belowKeel", 4)
            # Leave an unfinished text message behind before closing.
            self.wfile.write(b'\x01\x03{"x' + b"\x88\x00")
            return
        for key in ("boat", "urn:mrn:imo:mmsi:234567890"):
            self.send_value(key, paths[0], {"latitude": 12.25 if key == "boat" else 50, "longitude": 4})
        self.send_value("boat", paths[1], 1)
        # Report back to the test thread so a handler exception cannot pass.
        if self.rfile.read(1) == b"":
            self.server.clean_close.set()

    def send_value(self, key, path, value):
        data = json.dumps({"context": "vessels." + key, "updates": [{"source": {"label": "gps"},
                           "values": [{"path": path, "value": value}]}]}).encode()
        header = bytes([129, len(data)]) if len(data) < 126 else struct.pack("!BBH", 129, 126, len(data))
        self.wfile.write(header + data)


with ThreadingHTTPServer(("127.0.0.1", 0), Mock) as server:
    server.block = None
    server.connections = 0
    server.clean_close = threading.Event()
    threading.Thread(target=server.serve_forever, daemon=True).start()
    subprocess.run([sys.argv[1], "http://127.0.0.1:%d/signalk" % server.server_port], check=True)
    assert server.connections == 2 and server.clean_close.wait(2), "unexpected subscription or close"
    server.shutdown()

for stage in ("/signalk", "/api/", "/stream?subscribe=none"):
    with tempfile.TemporaryDirectory() as tmp, ThreadingHTTPServer(("127.0.0.1", 0), Mock) as server:
        server.block = stage
        server.marker = Path(tmp) / "blocked"
        server.release = threading.Event()
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            url = "http://127.0.0.1:%d/signalk" % server.server_port
            subprocess.run([sys.argv[1], url, stage, str(server.marker)], check=True, timeout=5)
            assert server.marker.exists()
        finally:
            server.release.set()
            server.shutdown()
