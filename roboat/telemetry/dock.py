"""Run a local ESP32 sample receiver and read-only dock display."""

import argparse
import csv
from http.server import BaseHTTPRequestHandler, HTTPServer
import io
import json
import os
from pathlib import Path
import time

from roboat.core.records import read_records
from roboat.sensors.environment import decode_sample


class SampleConflict(ValueError):
    pass


class SampleLog:
    def __init__(self, path, run_id, revision):
        self.path = path
        self.run_id = run_id
        self.revision = revision
        self.records = {}
        if path.exists():
            with path.open(encoding="utf-8") as stream:
                for record in read_records(stream):
                    if record.kind != "illuminance" or record.run_id != run_id:
                        raise ValueError("Dock log contains records for a different run or sensor type.")
                    self.records[self.identity(record)] = record

    @staticmethod
    def identity(record):
        return record.source, record.data["boot_id"], record.sequence

    def accept(self, packet, received_seconds):
        record = decode_sample(packet, self.run_id, self.revision, received_seconds)
        key = self.identity(record)
        if key in self.records:
            previous = self.records[key]
            if (record.valid, record.data["lux"], record.data["uptime_ms"]) != (
                previous.valid, previous.data["lux"], previous.data["uptime_ms"]
            ):
                raise SampleConflict("Sample identity was already used for a different reading.")
            return False
        with self.path.open("ab", buffering=0) as stream:
            checkpoint = stream.tell()
            try:
                payload = (record.to_json() + "\n").encode("utf-8")
                if stream.write(payload) != len(payload):
                    raise OSError("Incomplete sample write.")
                os.fsync(stream.fileno())
            except OSError:
                stream.truncate(checkpoint)
                raise
        self.records[key] = record
        return True

    def summary(self, now):
        groups = {}
        for record in self.records.values():
            groups.setdefault(self.identity(record)[:2], []).append(record)
        streams = []
        for (source, boot), records in sorted(groups.items()):
            records.sort(key=lambda record: record.sequence)
            latest = records[-1]
            age = max(0, now - latest.data["received_seconds"]) + latest.data["capture_age_at_send_seconds"]
            streams.append({
                "device": source, "boot": boot, "received": len(records),
                "missing": latest.sequence - records[0].sequence + 1 - len(records),
                "age_seconds": round(age, 1), "state": "stale" if age > 3 else "live",
                "lux": latest.data["lux"],
                "samples": [{"sequence": record.sequence, "lux": record.data["lux"]}
                            for record in records[-60:]],
            })
        return {"run_id": self.run_id, "streams": streams}

    def csv_text(self):
        stream = io.StringIO(newline="")
        writer = csv.writer(stream)
        writer.writerow(("device", "boot_id", "sequence", "uptime_ms", "received_unix_s",
                         "capture_age_at_send_s", "lux", "valid", "revision"))
        for record in sorted(self.records.values(), key=self.identity):
            data = record.data
            writer.writerow((*self.identity(record), data["uptime_ms"], data["received_seconds"],
                             data["capture_age_at_send_seconds"], data["lux"], record.valid, record.revision))
        return stream.getvalue()


class DockHandler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(2)

    def respond(self, status, body, content_type="application/json"):
        if isinstance(body, dict):
            body = json.dumps(body)
        payload = body.encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", content_type + "; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(payload)

    def do_POST(self):
        if self.path != "/api/v1/samples":
            self.respond(404, {"error": "Unknown endpoint."})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 2048 or self.headers.get_content_type() != "application/json":
                raise ValueError("Expected a JSON packet of 1–2048 bytes.")
            packet = json.loads(self.rfile.read(size))
            stored = self.server.sample_log.accept(packet, time.time())
        except SampleConflict as error:
            self.respond(409, {"error": str(error)})
        except (ValueError, RecursionError, OverflowError) as error:
            self.respond(400, {"error": str(error)})
        except OSError:
            self.respond(503, {"error": "The receiver could not store the packet."})
        else:
            self.respond(201 if stored else 200, {"status": "stored" if stored else "duplicate"})

    def do_GET(self):
        routes = {
            "/": ("dock.html", "text/html"),
            "/dock.js": ("dock.js", "text/javascript"),
        }
        if self.path == "/api/status":
            self.respond(200, self.server.sample_log.summary(time.time()))
        elif self.path == "/samples.csv":
            self.respond(200, self.server.sample_log.csv_text(), "text/csv")
        elif self.path in routes:
            name, kind = routes[self.path]
            self.respond(200, Path(__file__).with_name(name).read_text(encoding="utf-8"), kind)
        else:
            self.respond(404, {"error": "Unknown endpoint."})


class DockServer(HTTPServer):
    def __init__(self, address, sample_log):
        self.sample_log = sample_log
        super().__init__(address, DockHandler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8090)
    args = parser.parse_args()
    try:
        args.log.parent.mkdir(parents=True, exist_ok=True)
        log = SampleLog(args.log, args.run_id, args.revision)
        with DockServer((args.bind, args.port), log) as server:
            print(f"Dock receiver listening at http://{args.bind}:{server.server_port}/", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
