import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from roboat.simulation.esp32 import sample
from roboat.telemetry.dock import DockServer, SampleConflict, SampleLog


class DockTest(unittest.TestCase):
    def test_restart_dedup_gaps_reboot_invalid_and_delayed(self):
        with TemporaryDirectory() as temporary:
            path = Path(temporary) / "dock.jsonl"
            log = SampleLog(path, "practice", "test")
            log.accept(sample(0), 100)
            delayed = dict(sample(2), transmit_uptime_ms=10_000)
            log.accept(delayed, 101)
            rebooted = dict(sample(0, "next-boot"), lux=None, valid=False)
            log.accept(rebooted, 102)
            log = SampleLog(path, "practice", "test")
            self.assertFalse(log.accept(dict(delayed, transmit_uptime_ms=11_000), 104))
            with self.assertRaises(SampleConflict):
                log.accept(dict(delayed, lux=10), 103)
            first, second = log.summary(102)["streams"]
            self.assertEqual((first["missing"], first["state"], first["age_seconds"]), (1, "stale", 9))
            self.assertEqual((second["received"], second["lux"]), (1, None))
            self.assertEqual(len(log.csv_text().splitlines()), 4)

    def test_http_receiver_acknowledges_only_valid_packets_and_exports(self):
        with TemporaryDirectory() as temporary:
            log = SampleLog(Path(temporary) / "dock.jsonl", "practice", "test")
            with DockServer(("127.0.0.1", 0), log) as server:
                worker = Thread(target=server.serve_forever)
                worker.start()
                base = f"http://127.0.0.1:{server.server_port}"
                try:
                    packet = json.dumps(sample(0)).encode()
                    request = Request(base + "/api/v1/samples", data=packet,
                                      headers={"Content-Type": "application/json"})
                    with urlopen(request, timeout=2) as response:
                        self.assertEqual(response.status, 201)
                    with urlopen(request, timeout=2) as response:
                        self.assertEqual(json.load(response)["status"], "duplicate")
                    bad = Request(base + "/api/v1/samples", data=b'{}',
                                  headers={"Content-Type": "application/json"})
                    with self.assertRaises(HTTPError) as error:
                        urlopen(bad, timeout=2)
                    self.assertEqual(error.exception.code, 400)
                    error.exception.close()
                    with urlopen(base + "/samples.csv", timeout=2) as response:
                        self.assertIn(b"550.0", response.read())
                finally:
                    server.shutdown()
                    worker.join()
