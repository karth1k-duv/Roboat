import ast
import os
import re
import shlex
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from roboat.propulsion import receiver_trace
from roboat.propulsion.receiver_trace import analyze_file, parse_trace, synthesize

ROOT = Path(__file__).resolve().parents[1]
# Arbitrary synthetic timing for parser checks only; not receiver, ESC, or neutral values.
WIDTH_US, PERIOD_US = 1234.0, 15000.0


class ReceiverTraceTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)

    def write(self, name, text):
        path = Path(self.folder.name) / name
        path.write_text(text, encoding="utf-8")
        return path

    def test_synthetic_trace_reports_width_period_polarity_and_is_flagged(self):
        path = self.write("synthetic.csv", synthesize(WIDTH_US, PERIOD_US, 0.5))
        [record] = analyze_file(path, "unit", "test")
        data = record.data
        self.assertEqual((record.kind, record.source, record.sequence), ("receiver_signal_trace", "logic-analyzer:Channel 0", 0))
        self.assertEqual(data["evidence"], "synthetic")
        self.assertFalse(data["hardware_evidence"])
        self.assertEqual(data["side_identity"], "unverified")
        self.assertEqual(data["polarity"], "active_high")
        self.assertAlmostEqual(data["pulse_width_us"]["min"], WIDTH_US, places=2)
        self.assertAlmostEqual(data["pulse_width_us"]["max"], WIDTH_US, places=2)
        self.assertAlmostEqual(data["period_us"]["median"], PERIOD_US, places=2)
        self.assertAlmostEqual(data["frequency_hz"], 1e6 / PERIOD_US, places=2)
        self.assertEqual(data["expected_width_check"], "not_evaluated")
        self.assertIsNone(data["thresholds"]["source"])
        self.assertEqual(json.loads(record.to_json())["schema_version"], 1)

    def test_transmitter_off_with_pulses_stopping(self):
        path = self.write("stop.csv", synthesize(WIDTH_US, PERIOD_US, 1.0, stop_at_s=0.4))
        [record] = analyze_file(path, "unit", "test", tx_off_at=0.4)
        loss = record.data["transmitter_off"]
        self.assertEqual(loss["observation"], "no_pulses_after_marker")
        self.assertEqual(loss["marker_source"], "operator")
        self.assertIsNone(loss["after"]["pulse_width_us"])
        self.assertLessEqual(loss["last_pulse_end_after_marker_seconds"], 0)
        self.assertEqual(loss["final_level"], 0)
        self.assertAlmostEqual(loss["observed_after_seconds"], 0.6)

    def test_transmitter_off_with_pulses_continuing_at_new_width(self):
        rows = ["Time [s],Channel 0", "0,0"]
        for index in range(10):
            begin = 0.01 + index * 0.02
            width = 0.0012 if begin < 0.1 else 0.0009
            rows += [f"{begin:.6f},1", f"{begin + width:.6f},0"]
        rows.append("0.25,0")
        path = self.write("hold.csv", "\n".join(rows) + "\n")
        [record] = analyze_file(path, "unit", "test", tx_off_at=0.1)
        loss = record.data["transmitter_off"]
        self.assertEqual(loss["observation"], "pulses_continued")
        self.assertAlmostEqual(loss["before"]["pulse_width_us"]["median"], 1200, places=1)
        self.assertAlmostEqual(loss["after"]["pulse_width_us"]["median"], 900, places=1)
        self.assertAlmostEqual(loss["median_width_change_us"], -300, places=1)
        self.assertEqual(record.data["evidence"], "supplied_trace")

    def test_flat_line_is_a_valid_no_pulse_observation(self):
        path = self.write("flat.csv", "Time [s],Channel 0\n0,0\n2.5,0\n")
        [record] = analyze_file(path, "unit", "test")
        self.assertTrue(record.valid)
        self.assertEqual(record.data["observation"], "constant_low")
        self.assertEqual(record.data["polarity"], "unknown")
        self.assertIsNone(record.data["pulse_width_us"])

    def test_active_low_is_inferred_from_idle_level(self):
        rows = ["Time [s],Channel 0", "0,1"]
        for index in range(5):
            begin = 0.01 + index * 0.02
            rows += [f"{begin:.6f},0", f"{begin + 0.002:.6f},1"]
        rows.append("0.12,1")
        [record] = analyze_file(self.write("low.csv", "\n".join(rows) + "\n"), "unit", "test")
        self.assertEqual(record.data["polarity"], "active_low")
        self.assertAlmostEqual(record.data["pulse_width_us"]["median"], 2000, places=1)

    def test_sampled_multichannel_export_with_units_labels_and_selection(self):
        text = "; sigrok-style comment\nTime,D0,D1\n" + "".join(
            f"{t},{1 if t % 10 < 2 else 0},0\n" for t in range(0, 50))
        path = self.write("sampled.csv", text)
        records = analyze_file(path, "unit", "test", time_unit="ms",
                               labels={"D0": "operator-reported D10 lead"})
        self.assertEqual([r.data["channel"] for r in records], ["D0", "D1"])
        self.assertEqual(records[0].data["label"], "operator-reported D10 lead")
        self.assertAlmostEqual(records[0].data["pulse_width_us"]["median"], 2000, places=1)
        self.assertAlmostEqual(records[0].data["period_us"]["median"], 10000, places=1)
        self.assertEqual(records[0].data["smallest_row_interval_us"], 1000)
        self.assertEqual(records[1].data["observation"], "constant_low")
        [only] = analyze_file(path, "unit", "test", time_unit="ms", channels=["D1"])
        self.assertEqual(only.data["channel"], "D1")
        with self.assertRaises(ValueError):
            analyze_file(path, "unit", "test", labels={"D7": "x"})

    def test_operator_expectations_are_labeled_and_compared(self):
        path = self.write("synthetic.csv", synthesize(WIDTH_US, PERIOD_US, 0.3))
        [inside] = analyze_file(path, "unit", "test", expect_width_us=(WIDTH_US - 5, WIDTH_US + 5))
        self.assertEqual(inside.data["expected_width_check"], "within")
        self.assertEqual(inside.data["thresholds"]["source"], "operator")
        self.assertEqual(inside.data["expected_period_check"], "not_evaluated")
        [outside] = analyze_file(path, "unit", "test", expect_period_us=(1, 2))
        self.assertEqual(outside.data["expected_period_check"], "outside")
        with self.assertRaises(ValueError):
            analyze_file(path, "unit", "test", expect_width_us=(5, 1))

    def test_rejects_malformed_traces(self):
        bad = {
            "level.csv": "t,a\n0,0\n1,2\n2,0\n",
            "backwards.csv": "t,a\n0,0\n2,1\n1,0\n",
            "short.csv": "t,a\n0,0\n",
            "columns.csv": "t,a\n0,0\n1\n2,0\n",
        }
        for name, text in bad.items():
            with self.subTest(name=name), self.assertRaises(ValueError):
                parse_trace(text)
        path = self.write("synthetic.csv", synthesize(WIDTH_US, PERIOD_US, 0.3))
        with self.assertRaises(ValueError):
            analyze_file(path, "unit", "test", tx_off_at=5)
        with self.assertRaises(ValueError):
            synthesize(PERIOD_US, WIDTH_US, 0.3)

    def test_cli_round_trip_writes_records_and_requires_explicit_timing(self):
        trace = Path(self.folder.name) / "cli.csv"
        report = Path(self.folder.name) / "cli.jsonl"
        run = [sys.executable, "-m", "roboat.propulsion.receiver_trace"]
        subprocess.run(run + ["synthesize", str(trace), "--width-us", "1234", "--period-us", "15000",
                              "--duration-s", "0.2"], check=True, cwd=ROOT)
        subprocess.run(run + ["analyze", str(trace), "--run-id", "cli", "--revision", "test",
                              "--output", str(report)], check=True, cwd=ROOT)
        [line] = report.read_text(encoding="utf-8").splitlines()
        self.assertEqual(json.loads(line)["data"]["evidence"], "synthetic")
        missing = subprocess.run(run + ["synthesize", str(trace), "--duration-s", "1"],
                                 capture_output=True, text=True, cwd=ROOT)
        self.assertNotEqual(missing.returncode, 0)
        self.assertIn("--width-us", missing.stderr)
        help_text = subprocess.run(run + ["--help"], check=True, capture_output=True, text=True, cwd=ROOT).stdout
        self.assertIn("never opens a serial", help_text)

    def test_module_imports_no_hardware_interfaces(self):
        tree = ast.parse(Path(receiver_trace.__file__).read_text(encoding="utf-8"))
        names = {alias.name.split(".")[0] for node in ast.walk(tree) if isinstance(node, ast.Import) for alias in node.names}
        names |= {node.module.split(".")[0] for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)}
        self.assertLessEqual(names, {"argparse", "csv", "hashlib", "io", "json", "math", "pathlib",
                                     "statistics", "sys", "roboat"})

    def test_usage_guide_commands_and_flags_match_the_cli(self):
        guide = (ROOT / "docs" / "u92-signal-check.md").read_text(encoding="utf-8")
        run = [sys.executable, "-m", "roboat.propulsion.receiver_trace"]
        helps = "".join(subprocess.run(run + [command, "--help"], check=True, capture_output=True,
                                       text=True, cwd=ROOT).stdout for command in ("analyze", "synthesize"))
        cli_text = "\n".join(line for line in guide.splitlines() if "git rev-parse" not in line)
        for flag in set(re.findall(r"(?<![\w-])--[a-z][a-z-]+", cli_text)):
            with self.subTest(flag=flag):
                self.assertIn(flag, helps)
        rehearsal = guide.split("## Rehearse with a synthetic trace", 1)[1]
        commands = [line for line in rehearsal.splitlines() if line.startswith("python -m roboat.propulsion")]
        self.assertEqual(len(commands), 2)
        environment = {**os.environ, "PYTHONPATH": str(ROOT)}
        for command in commands:
            subprocess.run([sys.executable] + shlex.split(command)[1:], check=True, cwd=self.folder.name,
                           env=environment)
        [line] = (Path(self.folder.name) / "u92-synthetic.jsonl").read_text(encoding="utf-8").splitlines()
        data = json.loads(line)["data"]
        self.assertEqual((data["evidence"], data["hardware_evidence"]), ("synthetic", False))
        self.assertEqual(data["transmitter_off"]["observation"], "no_pulses_after_marker")

    def test_u92_live_mapping_stays_disabled(self):
        config = json.loads((ROOT / "config" / "propulsion-tests.json").read_text(encoding="utf-8"))
        pair = next(item for item in config["configurations"] if item["id"] == "u92_pair")
        self.assertEqual(pair["pilot_pwm_mapping"], {})


if __name__ == "__main__":
    unittest.main()
