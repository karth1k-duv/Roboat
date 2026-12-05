from datetime import datetime, timezone
import json
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
from threading import Event
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

from roboat.core.sensor_settings import SensorSettingsStore, SensorSettingsWatcher
from roboat.sensors import gps, oak_imu, zed_imu


def sentence(payload):
    checksum = 0
    for char in payload:
        checksum ^= ord(char)
    return f"${payload}*{checksum:02X}\r\n".encode("ascii")


FIX = "GNRMC,154345.25,A,3907.0000,N,08630.0000,W,2.0,110.0,021226,,,A"
NO_FIX = "GNRMC,,V,,,,,,,,,,N"
GNSS_CAPTURE_TIME = datetime(2026, 12, 2, 15, 43, 45, 250000, timezone.utc).timestamp()


class GpsTest(unittest.TestCase):
    def test_ubx_rate_frame_bytes_and_checksum(self):
        self.assertEqual(gps.ubx_cfg_rate(5), bytes.fromhex("b5 62 06 08 06 00 c8 00 01 00 01 00 de 6a"))
        self.assertEqual(gps.ubx_cfg_rate(10), bytes.fromhex("b5 62 06 08 06 00 64 00 01 00 01 00 7a 12"))
        for rate in (0, 11, 5.0, True):
            with self.subTest(rate=rate), self.assertRaises(ValueError):
                gps.ubx_cfg_rate(rate)

    def test_ubx_gst_frame_writes_usb_key_and_rate_to_ram(self):
        self.assertEqual(gps.ubx_enable_gst_usb(), bytes.fromhex(
            "b5 62 06 8a 09 00 00 01 00 00 d6 00 91 20 01 22 53"
        ))

    def test_rate_command_is_sent_once_and_ubx_payload_is_skipped(self):
        serial = SimpleNamespace(SerialException=OSError, Serial=MagicMock())
        port = serial.Serial.return_value.__enter__.return_value
        port.write.side_effect = len
        ack = bytes.fromhex("b5 62 05 01 02 00 06 08 16 3f")
        embedded = sentence(FIX)
        body = struct.pack("<BBH", 0x01, 0x07, len(embedded)) + embedded
        binary = b"\xb5\x62" + body + bytes((sum(body) % 256, sum(
            (len(body) - index) * value for index, value in enumerate(body)
        ) % 256))
        port.read_until.side_effect = [ack[:1], ack[1:] + binary[:-2],
                                       binary[-2:] + sentence(NO_FIX)]
        with patch.dict(sys.modules, {"serial": serial}):
            samples = gps.iter_gps("gps", rate_hz=5)
            try:
                _, valid, data = next(samples)
                self.assertFalse(valid)
                self.assertEqual(data["status"], "no_fix")
            finally:
                samples.close()
        self.assertEqual([call.args[0] for call in port.write.call_args_list],
                         [gps.ubx_enable_gst_usb(), gps.ubx_cfg_rate(5)])
        self.assertEqual(port.read_until.call_count, 3)

    def test_valset_ack_and_nak_do_not_change_rate_ack_state(self):
        for response, status in (("8a 98 c1", "ack"), ("8a 97 bc", "nak"), (None, "timeout")):
            with self.subTest(status=status):
                serial = SimpleNamespace(SerialException=OSError, Serial=MagicMock())
                port = serial.Serial.return_value.__enter__.return_value
                port.write.side_effect = len
                rate_ack = bytes.fromhex("b5 62 05 01 02 00 06 08 16 3f")
                valset = b"" if response is None else bytes.fromhex(
                    ("b5 62 05 01 02 00 06 " if status == "ack" else "b5 62 05 00 02 00 06 ") + response
                )
                port.read_until.return_value = valset + rate_ack + sentence(NO_FIX)
                with patch.dict(sys.modules, {"serial": serial}), patch.object(
                    gps.time, "monotonic", side_effect=[0, 0, 3 if status == "timeout" else 1],
                ):
                    samples = gps.iter_gps("gps", rate_hz=10)
                    try:
                        data = next(samples)[2]
                    finally:
                        samples.close()
                self.assertEqual(data["gst_config_status"], status)
                self.assertEqual(data["configured_rate_hz"], 10)

    def test_active_port_reapplies_file_setting_and_reports_receiver_fallback(self):
        with TemporaryDirectory() as directory:
            store = SensorSettingsStore(Path(directory) / "sensor-settings.json")
            store.save(store.load())
            now = 20
            watcher = SensorSettingsWatcher(store.path, monotonic=lambda: now)
            serial = SimpleNamespace(SerialException=OSError, Serial=MagicMock())
            port = serial.Serial.return_value.__enter__.return_value
            port.write.side_effect = len
            ack = bytes.fromhex("b5 62 05 01 02 00 06 08 16 3f")
            nak = bytes.fromhex("b5 62 05 00 02 00 06 08 15 3a")
            port.read_until.side_effect = [ack + sentence(NO_FIX), nak, ack + sentence(NO_FIX)]
            with patch.dict(sys.modules, {"serial": serial}), patch.object(
                gps, "SensorSettingsWatcher", return_value=watcher,
            ):
                samples = gps.iter_gps("test-gps", rate_hz=10, sensor_settings=store.path)
                try:
                    self.assertEqual(next(samples)[2]["configured_rate_hz"], 10)
                    config = store.load()
                    config["settings"]["gps"]["rate_hz"] = 5
                    store.save(config)
                    now += 1
                    _, valid, data = next(samples)
                    self.assertFalse(valid)
                    self.assertEqual(data["configured_rate_hz"], 2)
                    self.assertEqual(data["rate_fallback_reason"], "Receiver rejected 5 Hz")
                finally:
                    samples.close()
            self.assertEqual([call.args[0] for call in port.write.call_args_list],
                             [gps.ubx_enable_gst_usb(), *(gps.ubx_cfg_rate(rate) for rate in (10, 5, 2))])
            serial.Serial.assert_called_once()

    def test_valid_fix_uses_receiver_ground_speed_and_utc(self):
        capture, valid, data = gps.decode_rmc(sentence(FIX), GNSS_CAPTURE_TIME + 0.2)
        self.assertTrue(valid)
        self.assertTrue(data["fix"])
        self.assertEqual(capture, GNSS_CAPTURE_TIME + 0.2)
        self.assertEqual(data["gnss_utc_seconds"], GNSS_CAPTURE_TIME)
        self.assertEqual(data["time_source"], "host_receive")
        self.assertAlmostEqual(data["latitude_deg"], 39 + 7 / 60)
        self.assertEqual(data["longitude_deg"], -86.5)
        self.assertAlmostEqual(data["ground_speed_mps"], 2 * 1852 / 3600)
        self.assertEqual(data["course_over_ground_deg"], 110.0)

    def test_disagreeing_clock_uses_host_receive_and_keeps_receiver_time(self):
        capture, valid, data = gps.decode_rmc(sentence(FIX), GNSS_CAPTURE_TIME + 60)
        self.assertTrue(valid)
        self.assertEqual(capture, GNSS_CAPTURE_TIME + 60)
        self.assertEqual(data["gnss_utc_seconds"], GNSS_CAPTURE_TIME)
        self.assertEqual(data["time_source"], "host_receive")

    def test_fix_loss_and_dead_reckoning_keep_measurements_null(self):
        for payload in (NO_FIX, FIX[:-1] + "E"):
            with self.subTest(payload=payload):
                _, valid, data = gps.decode_rmc(sentence(payload), GNSS_CAPTURE_TIME)
                self.assertFalse(valid)
                self.assertFalse(data["fix"])
                self.assertEqual(data["status"], "no_fix")
                self.assertIsNone(data["ground_speed_mps"])
                self.assertIsNone(data["latitude_deg"])

    def test_bad_checksum_and_other_sentence_types_are_ignored(self):
        damaged = sentence(FIX).replace(b",2.0,", b",1.0,")
        for item in (damaged, b"$GNRMC,01", sentence(FIX.replace("GNRMC", "GNGGA"))):
            with self.subTest(item=item):
                self.assertIsNone(gps.decode_rmc(item, GNSS_CAPTURE_TIME))

    def test_checksum_verified_malformed_rmc_is_invalid(self):
        for payload in ("GNRMC", FIX.replace("3907", "3960"), FIX.replace(",2.0,", ",nan,"),
                        FIX.replace(",154345.25,", ",251711.25,"), FIX[:-1] + "?"):
            with self.subTest(payload=payload):
                _, valid, data = gps.decode_rmc(sentence(payload), GNSS_CAPTURE_TIME)
                self.assertFalse(valid)
                self.assertEqual(data["status"], "malformed_rmc")
                self.assertIsNone(data["ground_speed_mps"])

    def test_split_sentence_survives_timeout_and_recovers_after_overlong_frame(self):
        serial = SimpleNamespace(SerialException=OSError, Serial=MagicMock())
        port = serial.Serial.return_value.__enter__.return_value
        valid_sentence = sentence(FIX)
        port.read_until.side_effect = [
            b"$" + b"x" * (gps.MAX_NMEA_BYTES - 1), b"ignored\n",
            valid_sentence[:20], b"", valid_sentence[20:-1], valid_sentence[-1:],
        ]
        with patch.dict(sys.modules, {"serial": serial}):
            samples = gps.iter_gps("gps")
            self.assertTrue(next(samples)[1])
            samples.close()
        self.assertEqual(port.read_until.call_count, 6)
        port.read_until.assert_called_with(size=gps.MAX_NMEA_BYTES)

    def test_gga_and_gst_enrich_valid_fix_without_guessing_accuracy(self):
        serial = SimpleNamespace(SerialException=OSError, Serial=MagicMock())
        port = serial.Serial.return_value.__enter__.return_value
        port.read_until.side_effect = [
            sentence("GNGGA,154345.25,3907.0000,N,08630.0000,W,1,08,0.92,5.0,M,0.0,M,,"),
            sentence(FIX),
            sentence("GNGST,154345.25,0.4,1.2,0.8,45,0.3,0.4,1.6"),
            sentence(FIX),
        ]
        on_gst = Mock()
        with patch.dict(sys.modules, {"serial": serial}):
            samples = gps.iter_gps("gps", on_gst=on_gst)
            _, valid, without_gst = next(samples)
            self.assertTrue(valid)
            self.assertEqual(without_gst["fix_quality"], 1)
            self.assertEqual(without_gst["satellites"], 8)
            self.assertEqual(without_gst["hdop"], 0.92)
            self.assertNotIn("horizontal_accuracy_m", without_gst)
            _, _, with_gst = next(samples)
            self.assertEqual(with_gst["horizontal_accuracy_m"], 0.5)
            on_gst.assert_called_once_with(with_gst["gst_received_seconds"])
            samples.close()

    def test_refuses_known_motor_controller_ports_before_opening(self):
        serial = ModuleType("serial")
        serial.Serial = Mock()
        serial.SerialException = OSError
        tools = serial.tools = ModuleType("serial.tools")
        tools.list_ports = SimpleNamespace(comports=lambda: [
            SimpleNamespace(device="pilot-alias", vid=0x2341, manufacturer=None, product=None),
        ])
        with patch.dict(sys.modules, {"serial": serial, "serial.tools": tools}):
            for device in ("pilot-alias", "/dev/serial/by-id/usb-Arduino_Uno-if00"):
                with self.subTest(device=device):
                    _, valid, data = next(gps.iter_gps(device))
                    self.assertFalse(valid)
                    self.assertEqual(data["status"], "controller_serial_rejected")
        serial.Serial.assert_not_called()

    def test_port_failure_reconnects_without_writing_to_receiver(self):
        done = Mock(wraps=Event())
        done.wait.return_value = False
        serial = SimpleNamespace(SerialException=OSError, Serial=Mock())
        connection = MagicMock()
        port = connection.__enter__.return_value
        port.read_until.return_value = sentence(FIX)
        serial.Serial.side_effect = [OSError("disconnected"), connection]
        with patch.dict(sys.modules, {"serial": serial}):
            samples = gps.iter_gps("gps", shutdown=done)
            self.assertEqual(next(samples)[2]["status"], "serial_unavailable")
            self.assertTrue(next(samples)[1])
            samples.close()
        done.wait.assert_called_once_with(1)
        self.assertEqual(serial.Serial.call_count, 2)
        port.write.assert_not_called()

    def test_missing_rmc_marks_stale_and_recovers_on_next_fix(self):
        serial = SimpleNamespace(SerialException=OSError, Serial=MagicMock())
        port = serial.Serial.return_value.__enter__.return_value
        port.read_until.side_effect = [b"", sentence(FIX)]
        with patch.dict(sys.modules, {"serial": serial}), patch.object(
            gps.time, "monotonic", side_effect=[10, 13, 14]
        ):
            samples = gps.iter_gps("gps")
            self.assertEqual(next(samples)[2]["status"], "stale")
            self.assertTrue(next(samples)[1])
            samples.close()


class OakImuTest(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "oak-imu.json"
        self.done = Event()
        self.now = 100.0

    def write_sample(self, capture=100.0, **fields):
        self.path.write_text(json.dumps({
            "schema_version": 1, "capture_seconds": capture, "acceleration_mps2": [0, 0, -10],
            "angular_velocity_dps": [1, 2, -3], "yaw_rate_dps": 3, "yaw_reference": "gravity_aligned_up",
            "frame": "oak_imu_sensor", "mount_rotation_deg": 180, "acceleration_includes_gravity": True,
            "sample_count": {"accelerometer": 2, "gyroscope": 3}, "device_id": "test", "time_source": "host_receive",
            **fields,
        }), encoding="utf-8")

    def read(self):
        return oak_imu.iter_oak_imu(self.path, self.done, clock=lambda: self.now, poll_seconds=0.125)

    def test_reads_new_windows_without_repeating_a_capture_and_stops_on_shutdown(self):
        def wait(delay):
            self.now += delay
            if self.now == 100.25:
                self.write_sample(self.now)
            elif self.now == 100.375:
                self.write_sample(100.0)
            elif self.now == 100.5:
                self.done.set()

        self.done.wait = Mock(side_effect=wait)
        self.write_sample()
        samples = list(self.read())
        self.assertEqual([(capture, valid) for capture, valid, _ in samples], [(100.0, True), (100.25, True)])
        self.assertEqual(samples[0][2], {
            "status": "sampling", "acceleration_mps2": [0, 0, -10], "angular_velocity_dps": [1, 2, -3],
            "yaw_rate_dps": 3, "yaw_reference": "gravity_aligned_up", "frame": "oak_imu_sensor",
            "mount_rotation_deg": 180, "acceleration_includes_gravity": True,
            "sample_count": {"accelerometer": 2, "gyroscope": 3}, "device_id": "test", "time_source": "host_receive",
        })
        self.assertEqual(self.done.wait.call_count, 4)
        self.assertEqual(list(self.read()), [])

    def test_stale_and_missing_files_publish_invalid_heartbeats(self):
        self.done.wait = lambda delay: setattr(self, "now", self.now + delay)
        samples = self.read()
        self.addCleanup(samples.close)
        for expected in (100.0, 100.5):
            self.assertEqual(next(samples), (expected, False, {
                "status": "file_missing",
                "reason": f"No OAK IMU file at {self.path}; start oak_preview with --imu-output.",
            }))
        self.write_sample(99.0)
        self.assertEqual(next(samples), (100.625, False, {
            "status": "stale", "reason": "OAK IMU file is 1.62 s old.",
        }))
        self.assertEqual(next(samples)[0], 101.125)
        self.write_sample(self.now)
        self.assertTrue(next(samples)[1])
        self.done.set()
        with self.assertRaises(StopIteration):
            next(samples)

    def test_malformed_samples_give_a_reason(self):
        malformed = (
            "[]", '{"schema_version":true}', '{"schema_version":2}', '{"schema_version":1, "capture_seconds":NaN}',
            '{"schema_version":1, "capture_seconds":100, "yaw_rate_dps":1e999}',
            '{"schema_version":1, "capture_seconds":100, "acceleration_mps2":[1,2]}',
            '{"schema_version":1, "capture_seconds":100, "angular_velocity_dps":[1,2,true]}',
            "x" * (oak_imu.MAX_BYTES + 1), "{",
        )
        for payload in malformed:
            with self.subTest(payload=payload[:100]):
                self.path.write_text(payload, encoding="utf-8")
                samples = self.read()
                capture, valid, data = next(samples)
                samples.close()
                self.assertEqual(capture, self.now)
                self.assertFalse(valid)
                self.assertEqual(data["status"], "malformed")
                self.assertIn("Malformed OAK IMU file:", data["reason"])


class ZedImuTest(unittest.TestCase):
    def test_missing_optional_sdk_is_an_unavailable_sample(self):
        with patch.dict(sys.modules, {"pyzed": None, "pyzed.sl": None}):
            samples = list(zed_imu.iter_zed_imu())
        self.assertEqual(len(samples), 1)
        _, valid, data = samples[0]
        self.assertFalse(valid)
        self.assertEqual(data["status"], "zed_sdk_unavailable")
        self.assertEqual(data["reason"],
                         "ZED SDK (pyzed) is not installed; the ZED 2i cameras run as V4L2 previews on this boat.")
        self.assertIsNone(data["yaw_rate_dps"])

    def test_zed_diagnostics_have_specific_reasons(self):
        cases = {
            "camera_unavailable": "ZED camera could not be opened.",
            "imu_unavailable": "This ZED reports no IMU.",
            "stale": "ZED IMU stopped delivering samples.",
        }
        for state, reason in cases.items():
            with self.subTest(state=state):
                _, valid, data = zed_imu._unavailable(state, 42)
                self.assertFalse(valid)
                self.assertEqual(data["reason"], reason)

    def test_reads_calibrated_vectors_and_closes_camera(self):
        pyzed = ModuleType("pyzed")
        sl = pyzed.sl = ModuleType("pyzed.sl")
        sl.Camera = Mock()
        camera = sl.Camera.return_value
        sl.InitParameters = Mock()
        sl.DEPTH_MODE = SimpleNamespace(NONE="none")
        sl.COORDINATE_SYSTEM = SimpleNamespace(RIGHT_HANDED_Z_UP_X_FWD="camera_z_up")
        sl.ERROR_CODE = SimpleNamespace(SUCCESS=0)
        sl.TIME_REFERENCE = SimpleNamespace(CURRENT="current")
        sl.SensorsData = Mock()

        camera.open.return_value = -1
        camera.is_opened.return_value = True
        camera.get_camera_information.return_value = SimpleNamespace(
            serial_number=42, sensors_configuration=SimpleNamespace(
                gyroscope_parameters=SimpleNamespace(is_available=True)))
        camera.get_sensors_data.side_effect = [-1, 0]
        imu = sl.SensorsData.return_value.get_imu_data.return_value
        imu.timestamp.get_microseconds.return_value = int(GNSS_CAPTURE_TIME * 1_000_000)
        imu.get_linear_acceleration.return_value = [0, 1, 9.8]
        imu.get_angular_velocity.return_value = [2, 3, 4]

        with patch.dict(sys.modules, {"pyzed": pyzed, "pyzed.sl": sl}):
            samples = zed_imu.iter_zed_imu(serial_number=42)
            capture, valid, data = next(samples)
            samples.close()
        sl.InitParameters.return_value.set_from_serial_number.assert_called_once_with(42)
        self.assertEqual(capture, GNSS_CAPTURE_TIME)
        self.assertTrue(valid)
        self.assertEqual(data["acceleration_mps2"], [0, 1, 9.8])
        self.assertEqual(data["angular_velocity_dps"], [2, 3, 4])
        self.assertEqual(data["yaw_rate_dps"], 4)
        self.assertEqual(data["yaw_reference"], "imu_positive_z")
        self.assertTrue(data["acceleration_includes_gravity"])
        camera.is_opened.assert_called_once()
        self.assertEqual(camera.get_sensors_data.call_count, 2)
        sl.SensorsData.return_value.get_imu_data.assert_called_once()
        camera.close.assert_called_once()
