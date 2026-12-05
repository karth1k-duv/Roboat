import contextlib
import io
import itertools
import json
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

from roboat.sensors import gps


def sentence(payload):
    checksum = 0
    for char in payload:
        checksum ^= ord(char)
    return f"${payload}*{checksum:02X}\r\n".encode("ascii")


FIX = "GNRMC,154345.25,A,3907.0000,N,08630.0000,W,2.0,110.0,021226,,,A"
NO_FIX_RMC = "GNRMC,154345.25,V,,,,,,,021226,,,N"
NO_FIX_GGA = "GNGGA,154345.25,,,,,0,03,99.99,,,,,,"
EMPTY_GGA = "GNGGA,,,,,,0,,,,,,,,"
NO_FIX_GST = "GNGST,154345.25,0.4,1.2,0.8,45,0.3,0.4,1.6"
# NMEA 4.10 signal IDs: GPS L1 and L2 list the same satellites, and GN repeats them.
GSV = (
    "GPGSV,2,1,07,01,40,083,30,02,17,308,,03,07,344,,04,22,228,,1",
    "GPGSV,2,2,07,05,10,100,,06,20,200,,07,30,300,,1",
    "GPGSV,1,1,05,01,40,083,25,02,17,308,,03,07,344,,04,22,228,,7",
    "GLGSV,1,1,04,65,30,010,,66,40,020,,67,50,030,,68,60,040,,1",
    "GNGSV,1,1,11,01,40,083,30,02,17,308,,03,07,344,,04,22,228,,1",
)
LOCATION_KEYS = ("latitude_deg", "longitude_deg", "course_over_ground_deg", "gnss_utc_seconds")


def read(sentences, clock):
    """Yield every sample from a fake read-only receiver with a scripted monotonic clock."""
    serial = SimpleNamespace(SerialException=OSError, Serial=MagicMock())
    port = serial.Serial.return_value.__enter__.return_value
    port.read_until.side_effect = [sentence(item) for item in sentences]
    with patch.dict(sys.modules, {"serial": serial}), \
            patch.object(gps.time, "monotonic", side_effect=clock):
        samples = gps.iter_gps("gps")
        try:
            for _ in range(sum(item.startswith("GNRMC") for item in sentences)):
                yield next(samples)
        finally:
            samples.close()
    port.write.assert_not_called()


class NoFixDiagnosticsTest(unittest.TestCase):
    def test_current_gga_explains_no_fix_without_measurements(self):
        _, valid, data = list(read([NO_FIX_GST, NO_FIX_GGA, NO_FIX_RMC], itertools.repeat(0.0)))[0]
        self.assertFalse(valid)
        self.assertEqual(data["status"], "no_fix")
        self.assertFalse(data["fix"])
        self.assertEqual(data["fix_quality"], 0)
        self.assertEqual(data["satellites"], 3)
        for key in LOCATION_KEYS + ("ground_speed_mps",):
            self.assertIsNone(data[key])
        for key in ("hdop", "horizontal_accuracy_m", "accuracy_source"):
            self.assertNotIn(key, data)

    def test_stale_gga_is_not_attached_to_no_fix(self):
        clock = iter([0, 0, 2.5])
        _, valid, data = list(read([NO_FIX_GGA, NO_FIX_RMC], clock))[0]
        self.assertFalse(valid)
        self.assertEqual(data["status"], "no_fix")
        self.assertNotIn("fix_quality", data)
        self.assertNotIn("satellites", data)

    def test_empty_satellite_count_is_left_unreported(self):
        _, _, data = list(read([EMPTY_GGA, NO_FIX_RMC], itertools.repeat(0.0)))[0]
        self.assertEqual(data["fix_quality"], 0)
        self.assertNotIn("satellites", data)

    def test_no_fix_gga_does_not_enrich_a_valid_fix(self):
        _, valid, data = list(read([NO_FIX_GGA, FIX], itertools.repeat(0.0)))[0]
        self.assertTrue(valid)
        self.assertNotIn("fix_quality", data)
        self.assertNotIn("satellites", data)

    def test_gst_accuracy_expires_after_one_navigation_epoch(self):
        gga = "GNGGA,154345.25,3907.0000,N,08630.0000,W,1,08,1.2,,,,,,"
        sentences = [gga, NO_FIX_GST, FIX, FIX.replace("45.25", "45.35"), FIX.replace("45.25", "45.45")]
        exact, adjacent, unmatched = [sample[2] for sample in read(sentences, itertools.repeat(0))]
        for data in (exact, adjacent):
            self.assertAlmostEqual(data["horizontal_accuracy_m"], 0.5)
            self.assertEqual(data["accuracy_source"], "nmea_gst_horizontal_rms")
        self.assertNotIn("horizontal_accuracy_m", unmatched)
        self.assertEqual(unmatched["accuracy_source"], "estimated")
        self.assertEqual(unmatched["gst_received_seconds"], exact["gst_received_seconds"])

    def test_gst_can_match_across_midnight_and_invalid_utc_is_not_used(self):
        for gst, expected in (("235959.95", 0.5), ("256000", None)):
            rows = [FIX.replace("154345.25", "235959.95").replace("021226", "011226"),
                    NO_FIX_GST.replace("154345.25", gst),
                    FIX.replace("154345.25", "000000.05")]
            with self.subTest(gst=gst):
                data = list(read(rows, itertools.repeat(0)))[-1][2]
                self.assertEqual(data.get("horizontal_accuracy_m"), expected)
                self.assertIn("gst_received_seconds", data)

    def test_satellites_in_view_counts_each_constellation_once(self):
        _, _, data = list(read([*GSV, NO_FIX_GGA, NO_FIX_RMC], itertools.repeat(0.0)))[0]
        self.assertEqual(data["satellites"], 3)
        self.assertEqual(data["satellites_in_view"], 11)
        self.assertEqual(data["satellites_in_view_by_talker"], {"GL": 4, "GP": 7})

    def test_combined_gsv_is_used_only_without_constellation_reports(self):
        _, _, data = list(read([GSV[-1], NO_FIX_RMC], itertools.repeat(0.0)))[0]
        self.assertEqual(data["satellites_in_view"], 11)
        self.assertNotIn("satellites", data)

    def test_stale_and_malformed_gsv_are_ignored(self):
        malformed = "GPGSV,1,2,09,01,40,083,30"
        _, _, data = list(read([GSV[3], malformed, NO_FIX_RMC], iter([0, 0, 1, 2.5])))[0]
        self.assertNotIn("satellites_in_view", data)


class ProbeSummaryTest(unittest.TestCase):
    def probe(self, samples):
        output = io.StringIO()
        with patch.object(gps, "iter_gps", return_value=iter(samples)), \
                patch.object(sys, "argv", ["gps", "gps-device", "--seconds", "0.01"]), \
                contextlib.redirect_stdout(output):
            code = gps.main()
        return code, output.getvalue()

    def test_summary_reports_receiver_health_without_location(self):
        fix = gps.decode_rmc(sentence(FIX), 100.0)
        fix[2].update({"fix_quality": 1, "satellites": 8, "hdop": 0.92,
                       "horizontal_accuracy_m": 0.5, "satellites_in_view": 14})
        no_fix = gps.decode_rmc(sentence(NO_FIX_RMC), 101.0)
        no_fix[2].update({"fix_quality": 0, "satellites": 3, "satellites_in_view": 11,
                          "satellites_in_view_by_talker": {"GL": 4, "GP": 7}})
        stale = gps._unavailable("stale", 102.0)
        code, text = self.probe([fix, no_fix, stale])

        self.assertEqual(code, 0)
        for leaked in ("39.1", "86.5", "-86", "3907", "08630", "latitude", "longitude",
                       "course", "accuracy", "gnss_utc"):
            self.assertNotIn(leaked, text)
        summary = json.loads(text)
        self.assertEqual(summary["samples"], {"fix": 1, "no_fix": 1, "stale": 1})
        self.assertIsNone(summary["last_ground_speed_mps"])
        self.assertEqual(summary["diagnostics"], {
            "last_rmc_status": "no_fix", "fix_quality": 0, "satellites_used": 3,
            "max_satellites_used": 8, "hdop": None, "satellites_in_view": 11,
            "satellites_in_view_by_talker": {"GL": 4, "GP": 7},
        })

    def test_summary_without_rmc_keeps_diagnostics_null(self):
        code, text = self.probe([gps._unavailable("serial_unavailable", 1.0)])
        self.assertEqual(code, 1)
        summary = json.loads(text)
        self.assertEqual(summary["samples"], {"serial_unavailable": 1})
        self.assertTrue(all(value is None for value in summary["diagnostics"].values()))


if __name__ == "__main__":
    unittest.main()
