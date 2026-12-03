"""Offline tests for read-only OAK PoE discovery with an injected fake DepthAI."""

import contextlib
from enum import Enum
import io
import json
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from roboat.sensors import oak_discovery
from roboat.sensors.oak_discovery import (
    DiscoveryFailed, DiscoveryUnavailable, discover, enumerate_devices, main, normalize,
)
from roboat.sensors.oak_preview import parse_camera_ip


class State(Enum):
    X_LINK_UNBOOTED = 0
    X_LINK_BOOTED = 1
    X_LINK_BOOTLOADER = 3


class Protocol(Enum):
    X_LINK_USB_VSC = 0
    X_LINK_TCP_IP = 3


class Platform(Enum):
    X_LINK_MYRIAD_X = 2
    X_LINK_RVC4 = 4


def info(name, device_id, state=State.X_LINK_UNBOOTED, protocol=Protocol.X_LINK_TCP_IP,
         platform=Platform.X_LINK_MYRIAD_X):
    return SimpleNamespace(name=name, deviceId=device_id, state=state,
                           protocol=protocol, platform=platform)


class FakeDevice:
    """Only the static enumeration exists; any open or configure call fails the test."""

    def __init__(self, *_args, **_kwargs):
        raise AssertionError("discovery must not open a device")


def fake_dai(devices=(), error=None, block=None):
    calls = []

    def get_all():
        calls.append("getAllAvailableDevices")
        if block is not None:
            block.wait(5)
        if error is not None:
            raise error
        return list(devices)

    FakeDevice.getAllAvailableDevices = staticmethod(get_all)
    dai = SimpleNamespace(Device=FakeDevice, node=SimpleNamespace(Camera=object))
    dai.Pipeline = FakeDevice  # Starting a pipeline would also fail the test.
    return dai, calls


def run_main(argv, dai):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        code = main(argv, dai=dai)
    return code, out.getvalue(), err.getvalue()


class NormalizeTests(unittest.TestCase):
    def test_lists_poe_rows_with_ip_id_and_state(self):
        rows, skipped = normalize([info("192.168.1.44", "18443010C1A2B3C4D5",
                                        State.X_LINK_BOOTED)])
        self.assertEqual(rows, [{"ip": "192.168.1.44", "device_id": "18443010C1A2B3C4D5",
                                 "state": "BOOTED", "protocol": "TCP_IP",
                                 "platform": "MYRIAD_X"}])
        self.assertEqual(skipped, [])

    def test_deduplicates_and_keeps_multiple_distinct_devices_sorted(self):
        rows, _ = normalize([
            info("192.168.1.50", "B"), info("192.168.1.9", "A"), info("192.168.1.50", "B"),
            info(" 192.168.1.9 ", "A"), info("169.254.1.222", "C"),
        ])
        self.assertEqual([(row["ip"], row["device_id"]) for row in rows],
                         [("169.254.1.222", "C"), ("192.168.1.9", "A"), ("192.168.1.50", "B")])

    def test_same_ip_with_different_ids_is_not_merged(self):
        rows, _ = normalize([info("10.0.0.5", "A"), info("10.0.0.5", "B")])
        self.assertEqual(len(rows), 2)

    def test_skips_usb_and_unusable_addresses_with_reasons(self):
        rows, skipped = normalize([
            info("1.1-ma2480", "USB1", protocol=Protocol.X_LINK_USB_VSC),
            info("0.0.0.0", "Z"), info("255.255.255.255", "Y"), info("224.0.0.1", "M"),
            info("127.0.0.1", "L"), info(None, "N"), info("not-an-ip", "Q"),
        ])
        self.assertEqual(rows, [])
        reasons = [entry["reason"] for entry in skipped]
        self.assertEqual(reasons[0], "not a TCP/IP (PoE) device")
        self.assertTrue(all(reason == "no usable unicast IPv4 address" for reason in reasons[1:]))
        self.assertEqual(len(skipped), 7)

    def test_address_rule_matches_preview_provider(self):
        for address in ("192.168.1.44", "169.254.1.222", "0.0.0.0", "127.0.0.1",
                        "224.0.0.1", "255.255.255.255", "240.0.0.1", "10.0.0.256"):
            try:
                expected = parse_camera_ip(address)
            except ValueError:
                expected = None
            self.assertEqual(oak_discovery._usable_ip(address), expected, address)

    def test_accepts_string_enums_and_getter_ids(self):
        getter_info = SimpleNamespace(name="10.1.2.3", protocol="XLinkProtocol.X_LINK_TCP_IP",
                                      state="XLinkDeviceState.X_LINK_BOOTLOADER",
                                      getDeviceId=lambda: "GETTER-ID")
        rows, _ = normalize([getter_info])
        self.assertEqual(rows[0]["device_id"], "GETTER-ID")
        self.assertEqual(rows[0]["state"], "BOOTLOADER")
        self.assertIsNone(rows[0]["platform"])

    def test_unknown_protocol_is_kept_only_with_an_ipv4_name(self):
        rows, skipped = normalize([SimpleNamespace(name="10.1.2.3", deviceId="X"),
                                   SimpleNamespace(name="usb-path", deviceId="Y")])
        self.assertEqual([(row["ip"], row["protocol"]) for row in rows], [("10.1.2.3", "unknown")])
        self.assertEqual(len(skipped), 1)


class EnumerateTests(unittest.TestCase):
    def test_calls_enumeration_once_and_never_opens(self):
        dai, calls = fake_dai([info("192.168.1.44", "A")])
        report = discover(dai, timeout=1)
        self.assertEqual(calls, ["getAllAvailableDevices"])
        self.assertEqual(report["status"], "found")
        self.assertEqual(report["devices"][0]["ip"], "192.168.1.44")

    def test_none_found_is_explicit(self):
        dai, _ = fake_dai([info("1.1-ma2480", "USB1", protocol=Protocol.X_LINK_USB_VSC)])
        report = discover(dai, timeout=1)
        self.assertEqual(report["status"], "none")
        self.assertEqual(report["devices"], [])
        self.assertEqual(len(report["skipped"]), 1)

    def test_sdk_error_is_reported_as_failure(self):
        dai, _ = fake_dai(error=RuntimeError("xlink broke"))
        report = discover(dai, timeout=1)
        self.assertEqual(report["status"], "failed")
        self.assertIn("xlink broke", report["error"])

    def test_enumeration_is_bounded_by_timeout(self):
        release = threading.Event()
        dai, _ = fake_dai(block=release)
        try:
            with self.assertRaisesRegex(DiscoveryFailed, "did not return"):
                enumerate_devices(dai, timeout=0.05)
        finally:
            release.set()

    def test_rejects_unbounded_timeouts(self):
        dai, calls = fake_dai()
        for timeout in (0, -1, oak_discovery.MAX_TIMEOUT + 1):
            with self.assertRaises(ValueError):
                enumerate_devices(dai, timeout=timeout)
        self.assertEqual(calls, [])

    def test_missing_depthai_is_reported(self):
        with patch.dict(sys.modules, {"depthai": None}):
            with self.assertRaises(DiscoveryUnavailable):
                oak_discovery._load_depthai()
            report = discover(None, timeout=1)
        self.assertEqual(report["status"], "sdk_unavailable")
        self.assertIn("not installed", report["error"])

    def test_depthai_without_v3_enumeration_is_unavailable(self):
        old = SimpleNamespace(Device=SimpleNamespace())
        with patch.dict(sys.modules, {"depthai": old}):
            with self.assertRaisesRegex(DiscoveryUnavailable, "v3"):
                oak_discovery._load_depthai()


class CliTests(unittest.TestCase):
    def test_found_text_lists_all_and_does_not_choose(self):
        dai, _ = fake_dai([info("192.168.1.44", "A", State.X_LINK_BOOTED),
                           info("169.254.1.222", "B")])
        code, out, err = run_main([], dai)
        self.assertEqual(code, 0)
        self.assertEqual(err, "")
        self.assertIn("192.168.1.44", out)
        self.assertIn("169.254.1.222", out)
        self.assertIn("does not choose", out)
        self.assertIn("BOOTED means", out)
        self.assertIn("no DHCP server", out)
        self.assertIn("--ip <IP> --device-id <DEVICE ID>", out)

    def test_json_report(self):
        dai, _ = fake_dai([info("192.168.1.44", "A")])
        code, out, _ = run_main(["--json"], dai)
        self.assertEqual(code, 0)
        report = json.loads(out)
        self.assertEqual(report["status"], "found")
        self.assertEqual(report["devices"][0]["device_id"], "A")

    def test_none_exit_code_and_message(self):
        dai, _ = fake_dai([])
        code, out, _ = run_main([], dai)
        self.assertEqual(code, oak_discovery.EXIT_NONE)
        self.assertIn("no OAK PoE devices", out)

    def test_missing_sdk_exit_code(self):
        with patch.dict(sys.modules, {"depthai": None}):
            code, out, err = run_main([], None)
        self.assertEqual(code, oak_discovery.EXIT_UNAVAILABLE)
        self.assertEqual(out, "")
        self.assertIn("DepthAI v3 unavailable", err)

    def test_failure_exit_code(self):
        dai, _ = fake_dai(error=RuntimeError("boom"))
        code, _, err = run_main([], dai)
        self.assertEqual(code, oak_discovery.EXIT_FAILED)
        self.assertIn("boom", err)

    def test_bad_timeout_exit_code_without_enumerating(self):
        dai, calls = fake_dai()
        code, _, err = run_main(["--timeout", "120"], dai)
        self.assertEqual(code, oak_discovery.EXIT_UNAVAILABLE)
        self.assertIn("timeout", err)
        self.assertEqual(calls, [])

    def test_module_has_no_package_imports(self):
        source = Path(oak_discovery.__file__).read_text(encoding="utf-8")
        self.assertNotIn("from roboat", source)
        self.assertNotIn("import roboat", source)


if __name__ == "__main__":
    unittest.main()
