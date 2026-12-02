"""Archive supervised trial observations without owning a motor command path."""

from dataclasses import dataclass
import csv
import io
import json
import math
import os
from pathlib import Path
from threading import RLock
import time
from typing import TextIO
from uuid import uuid4

from roboat.core import run_manifest
from roboat.core.records import Record, read_records, write_record


CATALOG = Path(__file__).resolve().parents[2] / "config" / "propulsion-tests.json"
RULESET = "propulsion-supervised-v1"
TEST_TYPES = (
    {"id": "straight", "label": "Straight-line speed"},
    {"id": "turn", "label": "Turning"},
    {"id": "stop", "label": "Stopping"},
    {"id": "individual", "label": "Individual motor diagnostic"},
)
MEASUREMENT_FIELDS = ("voltage_v", "current_a", "rpm", "temperature_c")
MAX_SAMPLES = 50_000
STALE_AFTER_SECONDS = {"gps": 3.0, "imu": 1.0, "motor": 1.0, "measurements": 3.0}


class TrialConflict(ValueError):
    """The requested operation conflicts with the active trial."""


@dataclass
class Trial:
    directory: Path
    summary: dict
    stream: TextIO
    count: int = 0


def summarize(manifest):
    metadata = manifest["metadata"]
    return {
        "run_id": manifest["run_id"],
        "configuration": metadata["configuration"],
        "test_type": metadata["test_type"],
        "motor_id": metadata["motor_id"],
        "notes": metadata["notes"],
        "started_utc": manifest["started_utc"],
        "revision": manifest["revision"],
        "simulated": manifest["run_type"] == "simulation",
    }


def as_api_record(record, now):
    if record is None:
        return None
    value = json.loads(record.to_json())
    age = max(0.0, now - record.capture_seconds)
    value["age_seconds"] = round(age, 3)
    if age > STALE_AFTER_SECONDS[record.kind]:
        value["valid"] = False
        value["data"] = {**record.data, "provenance": "unavailable", "reason": "Stale observation"}
    return value


class TrialRecorder:
    def __init__(self, root, revision, *, simulated=False):
        self.root = Path(root).resolve()
        self.revision = revision
        self.simulated = simulated
        self.catalog = json.loads(CATALOG.read_text(encoding="utf-8"))
        self.configurations = {row["id"]: row for row in self.catalog["configurations"]}
        motor_types = {row["id"]: row["type"] for row in self.catalog["motors"]}
        self.asset_ids = motor_types.keys() | {row["id"] for row in self.catalog["batteries"]}
        for configuration in self.configurations.values():
            families = {motor_types[motor] for motor in configuration["motors"]}
            configuration["diagnostic_motors"] = [
                motor for motor, family in motor_types.items() if family in families
            ]
        self.lock = RLock()
        self.active = None
        self.error = None
        self.latest = dict.fromkeys(STALE_AFTER_SECONDS)
        self.sequences = {}

    def snapshot(self):
        with self.lock:
            now = time.time()
            return {
                "configurations": list(self.configurations.values()),
                "motors": self.catalog["motors"],
                "test_types": list(TEST_TYPES),
                "active": self.active.summary if self.active else None,
                "latest": {kind: as_api_record(record, now) for kind, record in self.latest.items()},
                "simulated": self.simulated,
                "error": self.error,
            }

    def start(self, request):
        configuration_id = request.get("configuration")
        test_type = request.get("test_type")
        motor_id = request.get("motor_id")
        notes = request.get("notes", "")
        if not isinstance(configuration_id, str) or configuration_id not in self.configurations:
            raise ValueError("Choose a known propulsion configuration.")
        configuration = self.configurations[configuration_id]
        if test_type not in [row["id"] for row in TEST_TYPES]:
            raise ValueError("Choose a known test type.")
        if test_type == "individual":
            if motor_id not in configuration["diagnostic_motors"]:
                raise ValueError("Choose an individual motor for the selected configuration.")
        elif motor_id is not None:
            raise ValueError("A motor ID applies to individual diagnostics only.")
        if not isinstance(notes, str) or len(notes) > 1000:
            raise ValueError("Notes must be text of at most 1000 characters.")
        metadata = {
            "configuration": configuration_id,
            "test_type": test_type,
            "motor_id": motor_id,
            "notes": notes.strip(),
            "catalog_version": self.catalog["schema_version"],
            "configuration_snapshot": configuration,
            "motor_inventory": self.catalog["motors"],
            "battery_inventory": self.catalog["batteries"],
            "hull": self.catalog["hull"],
            "pwm_attribution": (
                "Unverified individual motor installation" if motor_id else "Configured channels only"
            ),
        }
        with self.lock:
            if self.active:
                raise TrialConflict("Stop the current recording first.")
            run_id = f"propulsion-{time.strftime('%Y%m%d-%H%M%S', time.gmtime())}-{uuid4().hex[:8]}"
            directory = run_manifest.initialize(
                self.root, run_id, "boat", self.revision,
                "simulation" if self.simulated else "bench", RULESET, metadata,
            )
            summary = summarize(run_manifest.load_manifest(directory))
            stream = (directory / "records.jsonl").open("x", encoding="utf-8", buffering=1)
            trial = Trial(directory, summary, stream)
            try:
                self._event(trial, "recording_started")
            except OSError:
                stream.close()
                raise
            self.active = trial
            self.error = None
            return self.snapshot()

    def _record(self, source, kind, capture_seconds, valid, data, run_id):
        sequence = self.sequences.get(source, 0)
        record = Record(run_id, source, sequence, capture_seconds, self.revision, kind, valid, data)
        self.sequences[source] = sequence + 1
        return record

    def _event(self, trial, event, **data):
        record = self._record(
            "propulsion-lab", "lab_event", time.time(), True, {"event": event, **data},
            trial.summary["run_id"],
        )
        write_record(trial.stream, record)

    def _finish(self, reason):
        trial, self.active = self.active, None
        try:
            with trial.stream as stream:
                self._event(trial, "recording_stopped", reason=reason, observation_count=trial.count)
                stream.flush()
                os.fsync(stream.fileno())
            run_manifest.seal(trial.directory)
        except OSError:
            self.error = "Recording could not be finalized. The incomplete archive remains on disk."
            raise

    def stop(self, *, reason="operator"):
        with self.lock:
            if self.active:
                self._finish(reason)
            return self.snapshot()

    def ingest(self, kind, source, capture_seconds, valid, data, *, expected_run=None):
        if kind not in self.latest:
            raise ValueError("Unknown propulsion observation kind.")
        with self.lock:
            trial = self.active
            if expected_run is not None and (not trial or trial.summary["run_id"] != expected_run):
                return
            if trial and kind == "motor":
                configuration = self.configurations[trial.summary["configuration"]]
                # A manually installed diagnostic motor must be attributed from bench evidence.
                mapping = {} if trial.summary["motor_id"] else configuration["pilot_pwm_mapping"]
                data = {**data, "channel_motor_ids": mapping}
            record = self._record(
                source, kind, capture_seconds, valid, dict(data),
                trial.summary["run_id"] if trial else "propulsion-live",
            )
            self.latest[kind] = record
            if not trial:
                return
            try:
                write_record(trial.stream, record)
                trial.count += 1
                if trial.count >= MAX_SAMPLES:
                    self._finish("sample_limit")
                    self.error = "The recording reached its sample limit and was finalized."
            except OSError:
                self.active = None
                if not trial.stream.closed:
                    trial.stream.close()
                self.error = "Recording stopped after a storage error. The incomplete archive remains on disk."

    def ingest_measurement(self, source, asset_id, capture_seconds, data, *, provenance):
        """Accept a future calibrated adapter's SI values or an explicit estimate."""
        if asset_id not in self.asset_ids or provenance not in ("measured", "estimated"):
            raise ValueError("A known asset and explicit measurement provenance are required.")
        if not data or not set(data) <= set(MEASUREMENT_FIELDS) or any(
            type(value) not in (int, float) or not math.isfinite(value) for value in data.values()
        ):
            raise ValueError("Provide finite voltage, current, RPM, or temperature measurements.")
        if self.simulated and provenance != "estimated":
            raise ValueError("The simulator cannot publish hardware measurements.")
        self.ingest(
            "measurements", source, capture_seconds, True,
            {**data, "asset_id": asset_id, "provenance": "simulated" if self.simulated else provenance},
        )

    def _directory(self, run_id):
        directory = run_manifest.host_directory(self.root, run_id, "boat")
        if directory.parent.is_symlink() or directory.is_symlink():
            raise FileNotFoundError("Unknown propulsion run.")
        return directory

    @staticmethod
    def _completed_manifest(directory):
        if (directory / run_manifest.MANIFEST).is_symlink():
            raise FileNotFoundError("Unknown propulsion run.")
        manifest = run_manifest.load_manifest(directory)
        if manifest["ruleset"] != RULESET or manifest["files"] is None:
            raise FileNotFoundError("Unknown or incomplete propulsion run.")
        return manifest

    def history(self):
        runs = []
        if not self.root.is_dir():
            return runs
        for item in sorted(self.root.glob("propulsion-*"), reverse=True):
            try:
                directory = self._directory(item.name)
                runs.append(summarize(self._completed_manifest(directory)))
            except (OSError, ValueError, KeyError):
                continue
            if len(runs) == 100:
                break
        return runs

    def load(self, run_id):
        directory = self._directory(run_id)
        manifest = self._completed_manifest(directory)
        run_manifest.verify(directory)
        with (directory / "records.jsonl").open(encoding="utf-8") as stream:
            return summarize(manifest), list(read_records(stream))


def records_csv(records):
    """Export a flat table with optional sensor fields and the full source payload."""
    fields = (
        "run_id", "source", "sequence", "capture_seconds", "revision", "kind", "valid",
        "provenance", "asset_id", "event", "ground_speed_mps", "yaw_rate_dps",
        "requested_left_pwm", "requested_right_pwm", "applied_left_pwm", "applied_right_pwm",
        *MEASUREMENT_FIELDS, "data_json",
    )
    stream = io.StringIO(newline="")
    writer = csv.writer(stream)
    writer.writerow(fields)
    for record in records:
        writer.writerow((
            record.run_id, record.source, record.sequence, record.capture_seconds, record.revision,
            record.kind, record.valid, *(record.data.get(field) for field in fields[7:-1]),
            json.dumps(record.data, allow_nan=False),
        ))
    return stream.getvalue()
