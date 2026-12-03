"""Serve the pilot's read-only monitor on the private Roboat LAN."""

import argparse
from http import HTTPStatus
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import IPv4Address, IPv4Network
import re
from urllib.parse import urlsplit


PAGES = {
    "/": "/mobile",
    "/mobile": "/mobile",
    "/mobile/": "/mobile",
    "/mobile.js": "/mobile.js",
    "/dashboard.js": "/dashboard.js",
    "/style.css": "/style.css",
    "/api/status": "/api/status",
    "/api/map": "/api/map",
}
CAMERA = re.compile(r"/api/camera/[1-9][0-9]*\.jpg")
MAX_REPLY_BYTES = 4 * 1024 * 1024


class MonitorHandler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(4)

    def log_message(self, *_args):
        # The monitor refreshes its status and camera frames frequently.
        pass

    def do_GET(self):
        if IPv4Address(self.client_address[0]) not in self.server.subnet:
            self.send_error(HTTPStatus.FORBIDDEN)
            return
        try:
            target = urlsplit(self.path)
        except ValueError:
            self.send_error(HTTPStatus.BAD_REQUEST)
            return
        route = PAGES.get(target.path)
        if CAMERA.fullmatch(target.path):
            route = target.path
        if route is None or target.scheme or target.netloc:
            self.send_error(HTTPStatus.NOT_FOUND)
            return

        connection = HTTPConnection("127.0.0.1", self.server.pilot_port, timeout=3)
        try:
            connection.request("GET", route)
            reply = connection.getresponse()
            payload = reply.read(MAX_REPLY_BYTES + 1)
            if len(payload) > MAX_REPLY_BYTES:
                self.send_error(HTTPStatus.BAD_GATEWAY, "Pilot response was too large")
                return
            status = reply.status
            content_type = reply.getheader("Content-Type", "application/octet-stream")
        except (OSError, HTTPException):
            try:
                self.send_error(HTTPStatus.BAD_GATEWAY, "Pilot service unavailable")
            except OSError:
                pass
            return
        finally:
            connection.close()

        try:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy",
                             "default-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'")
            self.end_headers()
            self.wfile.write(payload)
        except OSError:
            pass

    def do_POST(self):
        self.send_error(HTTPStatus.METHOD_NOT_ALLOWED, "This monitor is read-only")


class MonitorServer(ThreadingHTTPServer):
    def __init__(self, address, subnet, pilot_port=8080):
        self.subnet = subnet
        self.pilot_port = pilot_port
        super().__init__(address, MonitorHandler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", type=IPv4Address, required=True)
    parser.add_argument("--subnet", type=IPv4Network, required=True)
    parser.add_argument("--port", type=int, default=8082)
    parser.add_argument("--pilot-port", type=int, default=8080)
    args = parser.parse_args()
    if args.bind not in args.subnet or not args.subnet.is_private or args.bind.is_unspecified:
        parser.error("Use a specific address on the private monitor subnet.")
    with MonitorServer((str(args.bind), args.port), args.subnet, args.pilot_port) as server:
        print(f"Roboat monitor at http://{args.bind}:{server.server_port}/", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
