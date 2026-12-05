"""ZED HID acquisition with synthetic input reports and device paths."""

from concurrent.futures import Future
import json
from pathlib import Path
import struct
import tempfile
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from roboat.core.sensor_settings import SensorSettingsStore, SensorSettingsWatcher
from roboat.sensors import zed_hid_imu as zed


def raw_report(ticks=64, *, old=0, mag=2, env=2, temp=3125):
    raw = bytearray(62)
    raw[:2] = bytes((1, old))
    struct.pack_into("<Q", raw, 2, ticks)
    struct.pack_into("<hhh", raw, 10, -32768, 16384, 1024)
    struct.pack_into("<hhh", raw, 16, 0, 0, 4096)
    struct.pack_into("<BBIhB", raw, 22, 1, 3, 0xFEDCBA98, temp, mag)
    struct.pack_into("<hhh", raw, 31, 16, -32, 48)
    struct.pack_into("<BIBIB", raw, 37, 1, 987, 0, 432, env)
    struct.pack_into("<hIIhh", raw, 48, 2300, 10132532, 5234, 3498, -27315)
    return bytes(raw)


class ZedHidImuTest(unittest.TestCase):
    def test_parse_62_and_64_byte_reports(self):
        raw = raw_report()
        data = zed.parse_report(raw)
        self.assertEqual(data, zed.parse_report(raw + b"\xf0\xff"))
        for invalid in (b"", raw[:-1], b"\x02" + raw[1:], raw + bytes(3)):
            self.assertIsNone(zed.parse_report(invalid))
        self.assertTrue(data["valid"])
        self.assertEqual(data["device_timestamp_ticks"], 64)
        self.assertEqual(data["device_timestamp_ns"], 2_500_000)
        self.assertEqual(zed.parse_report(raw_report(2**62 + 1))["device_timestamp_ns"],
                         (2**62 + 1) * 78125 // 2 + 1)
        self.assertEqual(data["angular_velocity_dps"], [-1000.0, 500.0, 31.25])
        self.assertEqual(data["acceleration_mps2"], [0, 0, 9.8189])
        self.assertEqual(data["imu_temperature_c"], 31.25)
        self.assertEqual(data["magnetometer_ut"], [1, -2, 3])
        self.assertEqual(data["temperature_c"], 23.0)
        self.assertEqual((data["pressure_raw"], data["humidity_raw"]), (10132532, 5234))
        self.assertIn("unverified", data["environment_scale_note"])
        self.assertAlmostEqual(data["camera_left_temperature_c"], 34.98)
        self.assertIsNone(data["camera_right_temperature_c"])
        self.assertEqual((data["frame_sync"], data["sync_capabilities"], data["frame_sync_count"]),
                         (1, 3, 0xFEDCBA98))
        self.assertEqual((data["camera_moving_count"], data["camera_falling_count"]), (987, 432))

    def test_invalid_imu_and_missing_or_old_optional_data(self):
        for flag in (0, 1):
            with self.subTest(flag=flag):
                data = zed.parse_report(raw_report(old=1, mag=flag, env=flag))
                self.assertFalse(data["valid"])
                self.assertEqual((data["mag_valid"], data["env_valid"]), (flag, flag))
                for field in ("acceleration_mps2", "angular_velocity_dps", "imu_temperature_c"):
                    self.assertIsNone(data[field])
                for field in ("magnetometer_ut", "temperature_c", "pressure_raw", "humidity_raw"):
                    self.assertNotIn(field, data)
        raw = bytearray(raw_report(temp=-27315, mag=3, env=3))
        struct.pack_into("<h", raw, 48, -27315)
        data = zed.parse_report(raw)
        self.assertTrue(data["valid"])
        self.assertIsNone(data["imu_temperature_c"])
        self.assertIsNone(data["temperature_c"])
        self.assertIn("magnetometer_ut", data)

    def test_ioctl_requests_use_read_write_direction_and_buffer_size(self):
        self.assertEqual(zed.feature_ioctl(2), 0xC0024806)
        self.assertEqual(zed.feature_ioctl(2, get=True), 0xC0024807)
        self.assertEqual(zed.feature_ioctl(65, get=True), 0xC0414807)

    def test_environment_uses_the_firmware_release_to_select_scales(self):
        for release, pressure, humidity in ((0x0308, 101325.32, 5234 / 1024), (0x0309, 1013.2532, 52.34)):
            with self.subTest(release=release):
                data = zed.parse_report(raw_report(), firmware_release=release)
                self.assertAlmostEqual(data["pressure_hpa"], pressure)
                self.assertAlmostEqual(data["humidity_percent"], humidity)
                self.assertNotIn("pressure_raw", data)

    def test_discover_usb_ports_and_serial_from_sysfs(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            sysfs = root / "class" / "hidraw"
            links = {}
            for index, address, hid_id, serial in (
                (8, "1-2.2", zed.HID_ID, "40123"),
                (1, "1-4.1.2", zed.HID_ID, None),
                (4, "1-3.2", zed.HID_ID, "40789"),
                (0, "1-6.1", "0003:00002B03:0000F880", "999"),
            ):
                usb = root / "devices" / "3610000.usb" / "usb1" / address
                interface = f"{address}:1.2".replace(":", "_")
                hid = usb / interface / f"{hid_id}.{index:04}".replace(":", "_")
                hid.mkdir(parents=True)
                (hid / "uevent").write_text(f"HID_ID={hid_id}\n", encoding="utf-8")
                if serial:
                    (usb / "serial").write_text(f"{serial}\n", encoding="utf-8")
                    (usb / "bcdDevice").write_text("030a\n", encoding="ascii")
                entry = sysfs / f"hidraw{index}"
                entry.mkdir(parents=True)
                # Model the sysfs device symlink on Windows without requiring symlink privileges.
                links[entry / "device"] = hid
            (sysfs / "hidraw2").mkdir()  # Device vanished before its link was read.
            resolve = Path.resolve

            def resolve_link(path, *, strict):
                return resolve(links.get(path, path), strict=strict)

            with patch.object(Path, "resolve", resolve_link):
                devices = zed.discover_devices(sysfs, root / "dev")
            self.assertEqual(set(devices), {"zed1", "zed2", "zed-usb-1-3.2"})
            self.assertEqual(devices["zed1"].node.name, "hidraw8")
            self.assertEqual((devices["zed1"].port, devices["zed1"].serial), ("2.2", "40123"))
            self.assertEqual(devices["zed1"].firmware_release, 0x030A)
            self.assertEqual((devices["zed2"].node.name, devices["zed2"].port), ("hidraw1", "4.1.2"))
            self.assertIsNone(devices["zed2"].serial)
            self.assertIsNone(devices["zed2"].firmware_release)

    def test_window_uses_unique_fresh_samples_and_keeps_new_optional_readings(self):
        window = zed.ImuWindow(0)
        ticks = range(64, 1281, 64)
        for n, tick in enumerate(ticks):
            sample = zed.parse_report(raw_report(tick, mag=2 if n == 0 else 1, env=3 if n == 0 else 1))
            self.assertTrue(window.add(sample, 100 + n / 400))
        self.assertFalse(window.add(sample, 101))
        self.assertFalse(window.add(zed.parse_report(raw_report(2000, old=1)), 101))
        self.assertIsNone(window.take(0.049))
        result = window.take(0.05)
        self.assertEqual(result["capture_seconds"], 100 + 19 / 400)
        self.assertEqual(result["time_source"], "host_receive")
        self.assertEqual(result["sample_count"], 20)
        self.assertEqual(result["measured_rate_hz"], 400)
        self.assertEqual(result["device_timestamp_ns"], 50_000_000)
        self.assertEqual(result["acceleration_magnitude_mps2"], 9.8189)
        self.assertEqual(result["yaw_rate_dps"], 31.25)
        self.assertEqual(result["pressure_raw"], 10132532)
        self.assertEqual(result["magnetometer_ut"], [1, -2, 3])
        self.assertFalse(window.add(sample, 102))
        self.assertTrue(window.add(zed.parse_report(raw_report(2048, mag=1, env=1)), 102))
        new_window = window.take(0.10)
        self.assertEqual(new_window["sample_count"], 1)
        self.assertNotIn("magnetometer_ut", new_window)
        self.assertNotIn("pressure_raw", new_window)

    def test_reader_drains_400_hz_and_pings_at_one_second(self):
        clock = SimpleNamespace(now=0.0, samples=0)
        shutdown = Event()
        poll = Mock()
        ioctl = Mock()
        windows = []
        yaw_batches = []

        def poll_reports(timeout_ms):
            next_sample = (clock.samples + 1) / 400
            if next_sample > clock.now + timeout_ms / 1000:
                clock.now += timeout_ms / 1000
                return []
            clock.now = next_sample
            clock.samples += 1
            if clock.samples == 440:
                shutdown.set()
            return [(5, 1)]

        poll.poll.side_effect = poll_reports
        zed.collect_windows(5, shutdown, windows.append, ioctl, monotonic=lambda: clock.now,
                            clock=lambda: 1000 + clock.now, poll_factory=lambda: poll,
                            publish_yaw=lambda rows, mag: yaw_batches.append(rows),
                            read=lambda fd, size: raw_report(clock.samples * 64))
        self.assertEqual(clock.samples, 440)
        self.assertTrue(20 <= len(windows) <= 22)
        first = windows[0]
        self.assertAlmostEqual(first["capture_seconds"], 1000.05)
        self.assertEqual(first["measured_rate_hz"], 400)
        self.assertAlmostEqual(sum(w["sample_count"] for w in windows) / sum(w["window_seconds"] for w in windows),
                               400, delta=1)
        self.assertGreater(len(yaw_batches), 18)
        sequences = {row[0] for batch in yaw_batches for row in batch}
        self.assertEqual(sequences, set(range(1, max(sequences) + 1)))
        self.assertAlmostEqual(yaw_batches[0][0][-1], 31.25)
        ioctl.assert_called_once_with(5, 0xC0024806, b"\x21\xf2")

    def test_window_rate_changes_without_changing_hid_stream(self):
        clock = SimpleNamespace(now=0.0, samples=0)
        shutdown = Event()
        poll = Mock()
        ioctl = Mock()
        windows = []

        def reports(_timeout_ms):
            clock.samples += 1
            clock.now = clock.samples / 400
            if clock.samples >= 240:
                shutdown.set()
            return [(5, 1)]

        poll.poll.side_effect = reports
        zed.collect_windows(
            5, shutdown, windows.append, ioctl, monotonic=lambda: clock.now,
            clock=lambda: 1000 + clock.now, poll_factory=lambda: poll,
            publish_rate=lambda: 20 if clock.now < 0.2 else 5,
            read=lambda fd, size: raw_report(clock.samples * 64),
        )
        self.assertEqual({sample["publish_hz"] for sample in windows}, {20, 5})
        self.assertAlmostEqual(windows[-1]["window_seconds"], 0.2, delta=0.003)
        self.assertAlmostEqual(windows[-1]["measured_rate_hz"], 400, delta=6)
        ioctl.assert_not_called()

    def test_service_updates_running_readers_after_file_change(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            store = SensorSettingsStore(root / "sensor-settings.json")
            store.save(store.load())
            now = 0
            watcher = SensorSettingsWatcher(store.path, monotonic=lambda: now)
            done = Event()
            reader_ready, updated = Event(), Event()
            rates = []
            device = zed.Device("zed1", root / "hid", root, root, "1-2.1", "2.1", None)
            discovers = 0
            original_wait = done.wait

            def discover():
                nonlocal discovers
                discovers += 1
                if discovers == 2:
                    updated.set()
                    original_wait(2)
                return {"zed1": device}

            def reader(_device, _shutdown, _publish, *, publish_rate):
                rates.append(publish_rate())
                reader_ready.set()
                updated.wait(2)
                rates.append(publish_rate())
                done.set()

            def wait(_seconds):
                nonlocal now
                if now == 0:
                    self.assertTrue(reader_ready.wait(2))
                    config = store.load()
                    config["settings"]["zed_imu"]["publish_hz"] = 5
                    store.save(config)
                    now = 1
                return done.is_set()

            with patch.object(zed, "SensorSettingsWatcher", return_value=watcher), patch.object(done, "wait", wait):
                zed.run(root, done, revision="test", discover=discover, reader=reader,
                        sensor_settings=store.path)
            self.assertEqual(rates, [20, 5])

    def test_stalled_reader_checks_feature_status_and_fails_for_retry(self):
        poll = Mock()
        clock = SimpleNamespace(now=0.0)

        def idle(timeout_ms):
            clock.now += timeout_ms / 1000
            return []

        def ioctl(fd, request, payload):
            if request == 0xC0414807:
                self.assertEqual(payload[0], 0x32)
                payload[1] = 1
            return 2

        poll.poll.side_effect = idle
        publish = Mock()
        with self.assertRaisesRegex(OSError, r"No fresh IMU reports \(stream status 1\)"):
            zed.collect_windows(5, Event(), publish, ioctl, monotonic=lambda: clock.now, poll_factory=lambda: poll)
        publish.assert_not_called()

    def test_reader_enables_and_disables_hid_stream_on_disconnect(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "hidraw1"
            path.touch()
            device = zed.Device("zed1", path, path, path.resolve(), "1-2.1", "2.1", None)
            ioctl = Mock()
            with patch.object(zed.os, "O_NONBLOCK", 0, create=True), \
                    patch.dict("sys.modules", {"fcntl": SimpleNamespace(ioctl=ioctl)}), \
                    patch.object(zed, "collect_windows", side_effect=OSError("unplugged")):
                with self.assertRaisesRegex(OSError, "unplugged"):
                    zed.read_device(device, Event(), Mock())
            self.assertEqual([(call.args[1], call.args[2]) for call in ioctl.call_args_list],
                             [(0xC0024806, b"\x32\x01"), (0xC0024806, b"\x32\x00")])

    def test_reconnect_keeps_port_name_and_advances_sequence(self):
        class InlinePool:
            def submit(self, work, *args):
                result = Future()
                result.set_result(work(*args))
                return result

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            first = zed.Device("zed1", Path("/dev/hidraw1"), root, root, "1-2.1", "2.1", "101")
            second = zed.Device("zed1", Path("/dev/hidraw9"), root, root, "1-2.1", "2.1", "101")
            other = zed.Device("zed2", Path("/dev/hidraw2"), root, root, "1-4.1.1", "4.1.1", "202")
            done = Event()
            devices = Mock(side_effect=[{"zed1": first, "zed2": other}, {}, {"zed1": second}])
            waits = iter((False, False, True))

            def wait(seconds):
                if next(waits):
                    done.set()

            def reader(device, shutdown, publish):
                publish({"capture_seconds": 100, "valid": True})
                if device == first:
                    raise OSError("device unplugged")

            done.wait = wait
            with patch.object(zed, "ThreadPoolExecutor") as pool, self.assertLogs(zed.LOG) as logs:
                pool.return_value.__enter__.return_value = InlinePool()
                zed.run(root, done, revision="test-rev", discover=devices, reader=reader)
            self.assertEqual(sum("zed1 IMU streaming" in entry for entry in logs.output), 2)
            self.assertEqual(sum("zed1 IMU unavailable" in entry for entry in logs.output), 1)
            self.assertEqual({item.name for item in root.iterdir()}, {"zed1-imu.json", "zed2-imu.json"})
            result = json.loads((root / "zed1-imu.json").read_text(encoding="utf-8"))
            self.assertEqual((result["sequence"], result["device"], result["port"], result["revision"]),
                             (2, str(second.node), "2.1", "test-rev"))
