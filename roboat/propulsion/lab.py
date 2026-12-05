"""Serve the independent, loopback-only Roboat Propulsion Lab."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
from threading import Event, Thread
from urllib.parse import parse_qs, urlsplit

from roboat.propulsion.acquisition import acquire_adapter, poll_motor, run_simulation
from roboat.propulsion.recording import REPLAY_LIMIT, SOURCES, TrialConflict, TrialRecorder, records_csv
from roboat.telemetry.gcs_sources import poll_auxiliary


REPO = Path(__file__).resolve().parents[2]
WEB = REPO / "web"
# The recording UI lives in Ground Control's Testing tab; these pages point there.
PAGES = {
    "/": ("propulsion-test.html", "text/html"),
    "/propulsion-test.html": ("propulsion-test.html", "text/html"),
    "/style.css": ("style.css", "text/css"),
}
EXPORT = re.compile(
    r"/api/runs/([A-Za-z0-9][A-Za-z0-9_-]{0,79})/(records\.csv|records\.jsonl|report\.json|replay\.json)"
)
POSTS = ("/api/start", "/api/stop", "/api/marker", "/api/note", "/api/runs/delete")
INTEGER = re.compile(r"0|[1-9][0-9]{0,8}")
MAX_REQUEST_BYTES = 4096


class LabHandler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(2)

    def log_message(self, *_args):
        pass

    def respond(self, status, body, content_type="application/json"):
        if isinstance(body, dict):
            body = json.dumps(body, allow_nan=False)
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", f"{content_type}; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Content-Security-Policy", "default-src 'self'; object-src 'none'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(body)

    def local_request(self):
        port = self.server.server_port
        hosts = {"127.0.0.1", "localhost"} if port == 80 else {f"127.0.0.1:{port}", f"localhost:{port}"}
        host = self.headers.get("Host")
        origin = self.headers.get("Origin")
        if host not in hosts or (origin is not None and origin != f"http://{host}"):
            self.respond(403, {"error": "Use the local Propulsion Lab address."})
            return False
        return True

    def read_body(self):
        # Read an in-limit body before any reply. Closing a socket with unread
        # data makes Windows reset it, and the client loses the 403/404 reply.
        try:
            size = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            return None
        if not 0 < size <= MAX_REQUEST_BYTES:
            return None
        return self.rfile.read(size)

    def read_json(self, raw):
        if self.headers.get_content_type() != "application/json":
            raise ValueError("The request must contain JSON.")
        if raw is None:
            raise ValueError(f"The request must be 1–{MAX_REQUEST_BYTES} bytes.")
        body = json.loads(raw)
        if not isinstance(body, dict):
            raise ValueError("The request must be a JSON object.")
        return body

    def do_POST(self):
        raw = self.read_body()
        if not self.local_request():
            return
        recorder = self.server.recorder
        path = urlsplit(self.path).path
        if path not in POSTS:
            self.respond(404, {"error": "Unknown recording endpoint."})
            return
        try:
            body = self.read_json(raw)
        except (ValueError, RecursionError):
            self.respond(400, {"error": "Send a valid JSON request of at most 4096 bytes."})
            return
        try:
            if path == "/api/start":
                state = recorder.start(body)
            elif path == "/api/stop":
                state = recorder.stop()
            elif path == "/api/runs/delete":
                if set(body) != {"run_id"}:
                    raise ValueError("Send only the run id.")
                state = recorder.delete(body["run_id"])
            elif path == "/api/marker":
                if set(body) != {"label"}:
                    raise ValueError("Send only a marker label.")
                state = recorder.marker(body["label"])
            else:
                if set(body) != {"text"}:
                    raise ValueError("Send only note text.")
                state = recorder.note(body["text"])
        except TrialConflict as error:
            self.respond(409, {"error": str(error)})
        except ValueError as error:
            self.respond(400, {"error": str(error)})
        except FileNotFoundError:
            self.respond(404, {"error": "That run no longer exists."})
        except OSError:
            self.respond(503, {"error": "The Propulsion Lab could not write to its archive."})
        else:
            self.respond(200, state)

    def do_GET(self):
        if not self.local_request():
            return
        recorder = self.server.recorder
        url = urlsplit(self.path)
        path = url.path
        if path in PAGES:
            filename, content_type = PAGES[path]
            try:
                payload = (WEB / filename).read_bytes()
            except OSError:
                self.respond(404, {"error": "Dashboard asset is unavailable."})
            else:
                self.respond(200, payload, content_type)
        elif path == "/api/status":
            self.respond(200, recorder.snapshot())
        elif path == "/api/navigation":
            self.respond(200, recorder.navigation())
        elif path == "/api/runs":
            self.respond(200, {"runs": recorder.history()})
        elif match := EXPORT.fullmatch(path):
            self.export(recorder, *match.groups(), url.query)
        else:
            self.respond(404, {"error": "Unknown Propulsion Lab endpoint."})

    @staticmethod
    def page(query):
        fields = parse_qs(query, keep_blank_values=True, max_num_fields=4)
        if not set(fields) <= {"offset", "limit"} or any(len(value) != 1 for value in fields.values()):
            raise ValueError("Use one offset and one limit.")
        values = {name: value[0] for name, value in fields.items()}
        if any(not INTEGER.fullmatch(value) for value in values.values()):
            raise ValueError("Offset and limit must be nonnegative integers.")
        return int(values.get("offset", "0")), int(values.get("limit", "200"))

    def export(self, recorder, run_id, filename, query=""):
        if filename == "replay.json":
            try:
                offset, limit = self.page(query)
                if not 1 <= limit <= REPLAY_LIMIT:
                    raise ValueError(f"Limit must be between 1 and {REPLAY_LIMIT}.")
            except ValueError as error:
                self.respond(400, {"error": str(error)})
                return
        try:
            if filename == "replay.json":
                payload, content_type = recorder.replay(run_id, offset, limit), "application/json"
            elif filename == "records.csv":
                payload, content_type = records_csv(recorder.load(run_id)[1]), "text/csv"
            elif filename == "records.jsonl":
                payload = "".join(record.to_json() + "\n" for record in recorder.load(run_id)[1])
                content_type = "application/x-ndjson"
            else:
                run, records = recorder.load(run_id)
                from roboat.propulsion.analysis import analyze

                payload, content_type = {"run": run, **analyze(records)}, "application/json"
        except FileNotFoundError:
            self.respond(404, {"error": "Unknown or incomplete propulsion run."})
        except (OSError, ValueError, KeyError):
            self.respond(409, {"error": "The propulsion archive did not pass verification."})
        else:
            self.respond(200, payload, content_type)


def make_server(recorder, port):
    server = ThreadingHTTPServer(("127.0.0.1", port), LabHandler)
    server.recorder = recorder
    return server


def find_revision():
    try:
        value = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=REPO, text=True, stderr=subprocess.DEVNULL, timeout=2,
        ).strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"
    return value or "unknown"


def start_sources(recorder, args, shutdown):
    def worker(target, *args, **kwargs):
        Thread(target=target, args=(recorder, shutdown, *args), kwargs=kwargs, daemon=True).start()

    if args.simulate:
        recorder.idle_reasons.update(dict.fromkeys(
            SOURCES, "Simulation publishes only while a recording that selects this source is active.",
        ))
        worker(run_simulation)
        return
    if args.no_pilot:
        recorder.idle_reasons.update(dict.fromkeys(
            ("motor", "network", "safety"), "Pilot polling is disabled (--no-pilot).",
        ))
    if not args.gps_port:
        recorder.idle_reasons["gps"] = "No GPS port configured (--gps-port)."
    if not (args.oak_imu or args.zed or args.zed_serial is not None):
        recorder.idle_reasons["imu"] = (
            "No IMU adapter running. The OAK-D Pro W IMU needs --oak-imu; "
            "the ZED IMU needs the ZED SDK, which this boat does not use."
        )
    worker(poll_auxiliary, args.pilot_port, pilot=not args.no_pilot)
    if not args.no_pilot:
        worker(poll_motor, args.pilot_port)
    if args.gps_port:
        from roboat.sensors.gps import iter_gps

        worker(acquire_adapter, "gps", "usb-gnss", iter_gps, args.gps_port,
               baud=args.gps_baud, rate_hz=args.gps_rate_hz, sensor_settings=args.sensor_settings,
               on_gst=recorder.observe_gst)
    if args.oak_imu:
        from roboat.sensors.oak_imu import iter_oak_imu

        worker(acquire_adapter, "imu", "OAK-D Pro W IMU", iter_oak_imu, args.oak_imu)
    elif args.zed or args.zed_serial is not None:
        from roboat.sensors.zed_imu import iter_zed_imu

        worker(acquire_adapter, "imu", "zed-imu", iter_zed_imu, serial_number=args.zed_serial)


def _interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main():
    from roboat.sensors.gps import GPS_RATE_CHOICES

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8084)
    parser.add_argument("--runs", type=Path, default=REPO / "runs")
    parser.add_argument("--revision", default=os.getenv("ROBOAT_REVISION"), help="Git revision of a deployed build.")
    parser.add_argument("--simulate", action="store_true", help="Generate offline fixtures with hardware I/O disabled.")
    parser.add_argument("--pilot-port", type=int, default=8080, help="Loopback Pilot HTTP port to poll with GET.")
    parser.add_argument("--no-pilot", action="store_true", help="Disable Pilot polling for a sensor-only session.")
    parser.add_argument("--gps-port", help="GPS-only device path. Use its stable USB by-id name on Jetson.")
    parser.add_argument("--gps-baud", type=int, default=38400)
    parser.add_argument("--gps-rate-hz", type=int, choices=GPS_RATE_CHOICES, metavar="HZ",
                        help="set the u-blox navigation rate in RAM (1–10 Hz, default leaves it unchanged)")
    parser.add_argument("--zed", action="store_true", help="Enable optional ZED SDK IMU acquisition.")
    parser.add_argument("--zed-serial", type=int, help="Select a ZED camera by serial number and enable its IMU.")
    parser.add_argument("--oak-imu", type=Path, help="Read the IMU JSON published by oak_preview --imu-output.")
    parser.add_argument("--sensor-settings", type=Path, help="follow shared Ground Control GPS rate settings")
    args = parser.parse_args()
    if args.simulate and (args.gps_port or args.zed or args.zed_serial is not None or args.oak_imu):
        parser.error("Simulation cannot be combined with hardware sources.")
    if args.gps_rate_hz is not None and not args.gps_port:
        parser.error("--gps-rate-hz requires --gps-port.")
    if args.oak_imu and (args.zed or args.zed_serial is not None):
        parser.error("Choose one IMU source: --oak-imu or --zed/--zed-serial.")
    if not 1 <= args.port <= 65535 or not 1 <= args.pilot_port <= 65535 or args.gps_baud <= 0:
        parser.error("Use valid TCP ports and a positive GPS baud rate.")
    if args.port == args.pilot_port and not (args.no_pilot or args.simulate):
        parser.error("The Propulsion Lab and Pilot must use different ports.")
    if args.zed_serial is not None and args.zed_serial <= 0:
        parser.error("The ZED serial number must be positive.")

    recorder = TrialRecorder(args.runs, args.revision or find_revision(), simulated=args.simulate)
    shutdown = Event()
    signal.signal(signal.SIGTERM, _interrupt)
    with make_server(recorder, args.port) as server:
        start_sources(recorder, args, shutdown)
        print(f"Propulsion Lab: http://127.0.0.1:{args.port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            shutdown.set()
            try:
                recorder.stop(reason="service_shutdown")
            except OSError:
                print("The archive could not be finalized during shutdown.", file=sys.stderr)


if __name__ == "__main__":
    main()
