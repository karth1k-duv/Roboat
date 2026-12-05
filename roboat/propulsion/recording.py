"""Archive supervised experiment observations without owning a motor command path.

The recorder started as the Propulsion Lab's trial archive. It now records any
Ground Control Station experiment category from ``config/gcs-experiments.json``.
It never opens a serial port, frames controller packets, or drives a motor.
"""

from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
import csv
import io
import json
import math
import os
from pathlib import Path
import re
from threading import RLock
import time
from typing import TextIO
from uuid import uuid4

from roboat.core import run_manifest
from roboat.core.records import Record, read_records, write_record


CATALOG = Path(__file__).resolve().parents[2] / "config" / "propulsion-tests.json"
EXPERIMENTS = Path(__file__).resolve().parents[2] / "config" / "gcs-experiments.json"
RULESET = "propulsion-supervised-v1"
GENERIC_RULESET = "gcs-experiment-v1"
RULESETS = (RULESET, GENERIC_RULESET)
DEFAULT_CATEGORY = "propulsion"
TEST_TYPES = (
    {"id": "straight", "label": "Straight-line speed"},
    {"id": "turn", "label": "Turning"},
    {"id": "stop", "label": "Stopping"},
    {"id": "individual", "label": "Individual motor diagnostic"},
)
MEASUREMENT_FIELDS = ("voltage_v", "current_a", "rpm", "temperature_c")
MAX_SAMPLES = 50_000
MAX_EVENTS = 1000
MAX_SAMPLE_BYTES = 4096
MAX_NOTES_CHARS = 1000
MAX_LABEL_CHARS = 200
MAX_METADATA_KEYS = 20
REPLAY_LIMIT = 500
RECENT_EVENTS = 50
PROVENANCES = ("measured", "estimated", "controller_feedback", "simulated", "unavailable")
START_FIELDS = {"category", "configuration", "test_type", "motor_id", "notes", "sources", "metadata"}
METADATA_KEY = re.compile(r"[A-Za-z][A-Za-z0-9_]{0,39}")
RUN_NAME = re.compile(r"([a-z]+)-(?:(\d{8}-\d{6})-[0-9a-f]{8}|(\d{4}-\d{2}-\d{2}-\d{6})-[0-9a-f]{4})")


def load_experiments(path=EXPERIMENTS):
    """Load the versioned category catalog and fill propulsion from its test types."""
    catalog = json.loads(Path(path).read_text(encoding="utf-8"))
    sources = {row["id"]: row for row in catalog["sources"]}
    categories = {}
    for row in catalog["categories"]:
        experiments = list(TEST_TYPES) if row["id"] == DEFAULT_CATEGORY else row["experiments"]
        if not experiments or not set(row["sources"]) <= sources.keys() or row["id"] in categories:
            raise ValueError(f"Invalid experiment category: {row['id']}")
        categories[row["id"]] = {
            "id": row["id"], "label": row["label"],
            "experiments": [{"id": item["id"], "label": item["label"]} for item in experiments],
            "sources": list(row["sources"]),
        }
    if DEFAULT_CATEGORY not in categories:
        raise ValueError("The experiment catalog must include propulsion.")
    return catalog["schema_version"], sources, categories


EXPERIMENT_VERSION, SOURCES, CATEGORIES = load_experiments()
STALE_AFTER_SECONDS = {source: row["stale_after_s"] for source, row in SOURCES.items()}


class TrialConflict(ValueError):
    """The requested operation conflicts with the active trial."""


@dataclass
class Trial:
    directory: Path
    summary: dict
    stream: TextIO
    sources: frozenset
    count: int = 0
    events: list = field(default_factory=list)


def _duration_s(manifest):
    try:
        started = datetime.fromisoformat(manifest["started_utc"])
        sealed = datetime.fromisoformat(manifest.get("sealed_utc"))
        duration = (sealed - started).total_seconds()
    except (TypeError, ValueError):
        return None
    # A clock step during a run can make wall-clock duration negative; show none then.
    return round(duration, 1) if duration >= 0 else None


def summarize(manifest):
    metadata = manifest["metadata"]
    # Archives written before categories existed are propulsion trials.
    category = metadata.get("category", DEFAULT_CATEGORY)
    catalog = CATEGORIES.get(category, {})
    test_type = metadata["test_type"]
    test_type_label = next((item["label"] for item in catalog.get("experiments", [])
                            if item["id"] == test_type), test_type)
    sources = metadata.get("sources")
    if sources is None:
        sources = catalog.get("sources", [])
    return {
        "run_id": manifest["run_id"],
        "category": category,
        "category_label": catalog.get("label", category),
        "configuration": metadata.get("configuration"),
        "test_type": test_type,
        "test_type_label": test_type_label,
        "motor_id": metadata.get("motor_id"),
        "notes": metadata["notes"],
        "sources": list(sources),
        "started_utc": manifest["started_utc"],
        "duration_s": _duration_s(manifest),
        "revision": manifest["revision"],
        "simulated": manifest["run_type"] == "simulation",
    }


def _text(value, name, limit):
    if not isinstance(value, str) or len(value) > limit:
        raise ValueError(f"{name} must be text of at most {limit} characters.")
    return value.strip()


def _finite_json(value, depth=0):
    if depth > 6:
        return False
    if isinstance(value, dict):
        return all(isinstance(key, str) and _finite_json(item, depth + 1) for key, item in value.items())
    if isinstance(value, list):
        return all(_finite_json(item, depth + 1) for item in value)
    if type(value) is float:
        return math.isfinite(value)
    return value is None or type(value) in (bool, int, str)


def _operator_metadata(value):
    if value is None:
        return {}
    if not isinstance(value, dict) or len(value) > MAX_METADATA_KEYS:
        raise ValueError(f"Metadata must be an object with at most {MAX_METADATA_KEYS} fields.")
    result = {}
    for key, item in value.items():
        if not isinstance(key, str) or not METADATA_KEY.fullmatch(key):
            raise ValueError("Metadata names must be letters, digits, or underscores.")
        if isinstance(item, str):
            item = _text(item, "A metadata value", MAX_LABEL_CHARS)
        elif not (item is None or type(item) in (bool, int) or (type(item) is float and math.isfinite(item))):
            raise ValueError("Metadata values must be text, finite numbers, booleans, or null.")
        result[key] = item
    return result


def _sources(value, category):
    allowed = CATEGORIES[category]["sources"]
    if value is None:
        return list(allowed)
    if (not isinstance(value, list) or not value or len(value) > len(allowed)
            or any(not isinstance(item, str) for item in value) or len(set(value)) != len(value)):
        raise ValueError("Choose one or more distinct sources.")
    if not set(value) <= set(allowed):
        raise ValueError(f"Choose sources available to {CATEGORIES[category]['label']}.")
    return [item for item in allowed if item in value]


STATUS_TEXT = {
    "no_fix": "Receiver connected; no satellite fix",
    "stale": "Source stopped delivering samples",
    "serial_unavailable": "Receiver serial port is unavailable",
    "pyserial_missing": "pyserial is not installed",
    "controller_serial_rejected": "Refused a motor controller serial port",
    "malformed_rmc": "Receiver connected; unreadable position report",
}


def _status_text(status):
    if not isinstance(status, str) or not status:
        return "Invalid observation"
    return STATUS_TEXT.get(status, status.replace("_", " ").capitalize())


def as_api_record(record, now, arrivals=()):
    if record is None:
        return None
    value = json.loads(record.to_json())
    age = max(0.0, now - record.capture_seconds)
    value["age_seconds"] = round(age, 3)
    if age > STALE_AFTER_SECONDS[record.kind]:
        value["valid"] = False
        value["data"] = {**record.data, "provenance": "unavailable", "reason": "Stale observation"}
    if value["valid"] and len(arrivals) > 1 and arrivals[-1] > arrivals[0]:
        value["rate_hz"] = round((len(arrivals) - 1) / (arrivals[-1] - arrivals[0]), 2)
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
        self.gst_received_seconds = None
        self.idle_reasons = {}
        self.arrivals = {kind: deque(maxlen=8) for kind in self.latest}
        self.sequences = {}

    def snapshot(self):
        with self.lock:
            now = time.time()
            latest = {kind: as_api_record(record, now, self.arrivals[kind])
                      for kind, record in self.latest.items()}
            return {
                "configurations": list(self.configurations.values()),
                "motors": self.catalog["motors"],
                "test_types": list(TEST_TYPES),
                "categories": [
                    {**row, "experiments": [dict(item) for item in row["experiments"]],
                     "sources": list(row["sources"])}
                    for row in CATEGORIES.values()
                ],
                "source_catalog": [
                    {key: row[key] for key in ("id", "label", "unavailable_reason") if key in row}
                    for row in SOURCES.values()
                ],
                "active": self.active.summary if self.active else None,
                "events": list(self.active.events[-RECENT_EVENTS:]) if self.active else [],
                "latest": latest,
                "source_status": {kind: self._source_status(kind, record, now)
                                  for kind, record in latest.items()},
                "simulated": self.simulated,
                "error": self.error,
            }

    def observe_gst(self, received_seconds):
        with self.lock:
            self.gst_received_seconds = received_seconds

    def navigation(self):
        with self.lock:
            return {"simulated": self.simulated, "gps": as_api_record(self.latest["gps"], time.time()),
                    "gst_received_seconds": self.gst_received_seconds}

    def _source_status(self, kind, record, now):
        if record is not None:
            if now - record["capture_seconds"] > STALE_AFTER_SECONDS[kind]:
                state, reason = "stale", f'No update for {record["age_seconds"]:g} s'
            elif record["valid"]:
                state, reason = "live", None
            else:
                data = record["data"]
                state, reason = "invalid", data.get("reason") or _status_text(data.get("status"))
        elif reason := SOURCES[kind].get("unavailable_reason"):
            state = "not_fitted"
        elif reason := self.idle_reasons.get(kind):
            state = "not_configured"
        else:
            state, reason = "waiting", "No observation received yet"
        return {"state": state, "reason": reason}

    def start(self, request):
        if not isinstance(request, dict):
            raise ValueError("The request must be a JSON object.")
        if "category" not in request:
            # Legacy Propulsion Lab requests omit the category.
            return self._start_propulsion(request)
        if not set(request) <= START_FIELDS:
            raise ValueError("Remove unknown recording fields: " + ", ".join(sorted(set(request) - START_FIELDS)))
        category = request["category"]
        if not isinstance(category, str) or category not in CATEGORIES:
            raise ValueError("Choose a known experiment category.")
        if category == DEFAULT_CATEGORY:
            return self._start_propulsion(request)
        test_type = request.get("test_type")
        if test_type not in [row["id"] for row in CATEGORIES[category]["experiments"]]:
            raise ValueError("Choose a known experiment for the selected category.")
        if request.get("configuration") is not None or request.get("motor_id") is not None:
            raise ValueError("Configuration and motor ID apply to propulsion trials only.")
        metadata = {
            "category": category,
            "test_type": test_type,
            "notes": _text(request.get("notes", ""), "Notes", MAX_NOTES_CHARS),
            "sources": _sources(request.get("sources"), category),
            "operator_metadata": _operator_metadata(request.get("metadata")),
            "experiment_catalog_version": EXPERIMENT_VERSION,
        }
        return self._open(category, GENERIC_RULESET, metadata)

    def _start_propulsion(self, request):
        configuration_id = request.get("configuration")
        test_type = request.get("test_type")
        motor_id = request.get("motor_id")
        notes = request.get("notes", "")
        if not isinstance(configuration_id, str) or configuration_id not in self.configurations:
            raise ValueError("Choose a known propulsion configuration.")
        configuration = self.configurations[configuration_id]
        if test_type not in [row["id"] for row in TEST_TYPES]:
            raise ValueError("Choose a known test type.")
        if motor_id is not None:
            if test_type != "individual":
                raise ValueError("A motor ID applies to individual diagnostics only.")
            if motor_id not in configuration["diagnostic_motors"]:
                raise ValueError("Choose an individual motor for the selected configuration.")
        if not isinstance(notes, str) or len(notes) > MAX_NOTES_CHARS:
            raise ValueError("Notes must be text of at most 1000 characters.")
        sources = _sources(request.get("sources"), DEFAULT_CATEGORY)
        operator_metadata = _operator_metadata(request.get("metadata"))
        metadata = {
            "category": DEFAULT_CATEGORY,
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
                "Unverified individual motor installation" if test_type == "individual" else "Configured channels only"
            ),
            "sources": sources,
        }
        if operator_metadata:
            metadata["operator_metadata"] = operator_metadata
        return self._open(DEFAULT_CATEGORY, RULESET, metadata)

    def _open(self, category, ruleset, metadata):
        with self.lock:
            if self.active:
                raise TrialConflict("Stop the current recording first.")
            while True:
                run_id = f"{category}-{time.strftime('%Y-%m-%d-%H%M%S', time.gmtime())}-{uuid4().hex[:4]}"
                try:
                    directory = run_manifest.initialize(
                        self.root, run_id, "boat", self.revision,
                        "simulation" if self.simulated else "bench", ruleset, metadata,
                    )
                    break
                except FileExistsError:
                    # A four-digit suffix can collide when runs start in the same second.
                    if not (self.root / run_id / "boat").is_dir():
                        raise
            summary = summarize(run_manifest.load_manifest(directory))
            stream = (directory / "records.jsonl").open("x", encoding="utf-8", buffering=1)
            trial = Trial(directory, summary, stream, frozenset(metadata["sources"]))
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
        source = "propulsion-lab" if trial.summary["category"] == DEFAULT_CATEGORY else "gcs-recorder"
        record = self._record(source, "lab_event", time.time(), True, {"event": event, **data},
                              trial.summary["run_id"])
        write_record(trial.stream, record)
        return record

    def annotate(self, event, text):
        """Append a timestamped operator marker or note to the active recording."""
        if event not in ("marker", "note"):
            raise ValueError("Unknown annotation.")
        limit = MAX_LABEL_CHARS if event == "marker" else MAX_NOTES_CHARS
        key = "label" if event == "marker" else "text"
        text = _text(text, "A marker label" if event == "marker" else "A note", limit)
        if not text:
            raise ValueError("Annotations must not be empty.")
        with self.lock:
            trial = self.active
            if not trial:
                raise TrialConflict("Start a recording before adding markers or notes.")
            if len(trial.events) >= MAX_EVENTS:
                raise TrialConflict(f"This recording already has {MAX_EVENTS} markers and notes.")
            try:
                record = self._event(trial, event, **{key: text})
            except OSError:
                self.active = None
                if not trial.stream.closed:
                    trial.stream.close()
                self.error = "Recording stopped after a storage error. The incomplete archive remains on disk."
                raise
            trial.events.append({
                "event": event, key: text, "capture_seconds": record.capture_seconds,
                "sequence": record.sequence,
            })
            return self.snapshot()

    def marker(self, label):
        return self.annotate("marker", label)

    def note(self, text):
        return self.annotate("note", text)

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
            if trial and kind not in trial.sources:
                # The dashboard still shows the source, but this recording did not select it.
                trial = None
            if trial and kind == "motor" and trial.summary["configuration"]:
                configuration = self.configurations[trial.summary["configuration"]]
                # A manually installed diagnostic motor must be attributed from bench evidence.
                mapping = {} if trial.summary["test_type"] == "individual" else configuration["pilot_pwm_mapping"]
                data = {**data, "channel_motor_ids": mapping}
            record = self._record(
                source, kind, capture_seconds, valid, dict(data),
                trial.summary["run_id"] if trial else "propulsion-live",
            )
            previous = self.latest[kind]
            arrivals = self.arrivals[kind]
            if (previous is None or previous.source != source or not valid or
                    capture_seconds - previous.capture_seconds > STALE_AFTER_SECONDS[kind]):
                arrivals.clear()
            if valid and (not arrivals or capture_seconds > arrivals[-1]):
                arrivals.append(capture_seconds)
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

    def ingest_sample(self, source_id, source, capture_seconds, valid, data):
        """Accept one bounded observation from an independent adapter for any catalog source."""
        if source_id not in SOURCES:
            raise ValueError("Unknown observation source.")
        if not isinstance(source, str) or not 0 < len(source.strip()) <= 80:
            raise ValueError("Name the adapter in at most 80 characters.")
        if type(capture_seconds) not in (int, float) or not math.isfinite(capture_seconds) or capture_seconds < 0:
            raise ValueError("Capture time must be finite and nonnegative.")
        if type(valid) is not bool or not isinstance(data, dict) or not _finite_json(data):
            raise ValueError("Provide a validity flag and a finite JSON object payload.")
        if len(json.dumps(data, allow_nan=False)) > MAX_SAMPLE_BYTES:
            raise ValueError(f"Observation payloads are limited to {MAX_SAMPLE_BYTES} bytes.")
        provenance = data.get("provenance")
        if provenance not in PROVENANCES or (valid and provenance == "unavailable"):
            raise ValueError("Valid observations need explicit measured, estimated, or simulated provenance.")
        if self.simulated and provenance not in ("simulated", "unavailable"):
            raise ValueError("The simulator cannot publish hardware observations.")
        if not self.simulated and provenance == "simulated":
            raise ValueError("Real-time recordings cannot accept simulated observations.")
        if source_id == "measurements" and valid:
            asset = data.get("asset_id")
            fields = {key: value for key, value in data.items() if key in MEASUREMENT_FIELDS}
            if asset not in self.asset_ids or not fields or any(
                type(value) not in (int, float) for value in fields.values()
            ):
                raise ValueError("Measurements need a known asset and numerical SI values.")
        self.ingest(source_id, source.strip(), capture_seconds, valid, data)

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
        if manifest["ruleset"] not in RULESETS or manifest["files"] is None:
            raise FileNotFoundError("Unknown or incomplete propulsion run.")
        if not isinstance(manifest["files"], dict):
            raise ValueError("Malformed propulsion run manifest.")
        return manifest

    def history(self):
        runs = []
        if not self.root.is_dir():
            return runs
        names = []
        for item in self.root.iterdir():
            match = RUN_NAME.fullmatch(item.name)
            if match and match.group(1) in CATEGORIES:
                stamp = (match.group(2) or match.group(3)).replace("-", "")
                names.append((stamp, item.name, item))
            elif item.name.startswith("propulsion-"):
                names.append(("", item.name, item))
        last_stamp = None
        for stamp, _name, item in sorted(names, reverse=True):
            # Run names have one-second resolution; finish that second before truncating.
            if len(runs) >= 100 and stamp != last_stamp:
                break
            try:
                directory = self._directory(item.name)
                runs.append(summarize(self._completed_manifest(directory)))
            except (OSError, ValueError, KeyError, TypeError, AttributeError, RecursionError):
                continue
            last_stamp = stamp
        runs.sort(key=lambda run: run["started_utc"], reverse=True)
        return runs[:100]

    def delete(self, run_id):
        """Move a finished run into .trash beside the archive; it can be restored by moving it back."""
        if not isinstance(run_id, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,79}", run_id):
            raise ValueError("Unknown run id.")
        with self.lock:
            if self.active and self.active.summary["run_id"] == run_id:
                raise TrialConflict("Stop this recording before deleting it.")
            run = self.root / run_id
            if run.is_symlink() or not run.is_dir():
                raise FileNotFoundError("Unknown propulsion run.")
            try:
                summarize(self._completed_manifest(self._directory(run_id)))
            except (KeyError, TypeError, AttributeError, ValueError, RecursionError) as error:
                raise ValueError("Malformed propulsion run manifest.") from error
            trash = self.root / ".trash"
            trash.mkdir(exist_ok=True)
            if trash.is_symlink() or trash.resolve().parent != self.root:
                raise OSError("The archive's .trash folder is not a plain folder inside the archive.")
            target = trash / f"{run_id}-deleted-{time.strftime('%Y%m%d-%H%M%S', time.gmtime())}"
            os.replace(run, target)
            return {"deleted": run_id, "trash": f".trash/{target.name}"}

    def load(self, run_id):
        directory = self._directory(run_id)
        manifest = self._completed_manifest(directory)
        run_manifest.verify(directory)
        with (directory / "records.jsonl").open(encoding="utf-8") as stream:
            return summarize(manifest), list(read_records(stream))

    def replay(self, run_id, offset=0, limit=200):
        """Return one bounded page of a sealed, verified recording in capture order."""
        if type(offset) is not int or offset < 0:
            raise ValueError("Offset must be a nonnegative integer.")
        if type(limit) is not int or not 1 <= limit <= REPLAY_LIMIT:
            raise ValueError(f"Limit must be between 1 and {REPLAY_LIMIT}.")
        directory = self._directory(run_id)
        run = summarize(self._completed_manifest(directory))
        run_manifest.verify(directory)
        lines, total = [], 0
        with (directory / "records.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                if not line.strip():
                    continue
                if offset <= total < offset + limit:
                    lines.append(line)
                total += 1
        page = list(read_records(lines))
        end = offset + len(page)
        return {
            "run": run,
            "records": [json.loads(record.to_json()) for record in page],
            "offset": offset,
            "total": total,
            "next_offset": end if end < total else None,
        }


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
