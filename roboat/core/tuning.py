"""Ground Control's versioned tuning schemas, overrides, and consumer snapshots."""

from copy import deepcopy
from decimal import Decimal, localcontext
import json
import logging
import math
import os
from pathlib import Path
import re
from tempfile import NamedTemporaryFile
from threading import Lock
import time


CONFIG = Path(__file__).resolve().parents[2] / "config"
MAX_REQUEST_BYTES = 65536
MAX_FILE_BYTES = 1048576
FILENAME = "tuning.json"
LOG = logging.getLogger(__name__)
SECTION_ID = re.compile(r"[a-z][a-z0-9-]{0,47}")
FIELD_KEY = re.compile(r"(?:/[a-zA-Z0-9_.-]+)+")


def default_path():
    if override := os.environ.get("ROBOAT_TUNING"):
        return Path(override)
    if state := os.environ.get("STATE_DIRECTORY"):
        return Path(state) / FILENAME
    return Path.home() / "roboat-gcs" / "config" / FILENAME


def decode(payload):
    def unique(pairs):
        result = dict(pairs)
        if len(result) != len(pairs):
            raise ValueError("Tuning JSON contains a duplicate key.")
        return result

    def invalid_number(value):
        raise ValueError(f"{value} is not a JSON number.")

    try:
        value = json.loads(payload, object_pairs_hook=unique, parse_constant=invalid_number)
    except (RecursionError, UnicodeError) as error:
        raise ValueError("Send valid UTF-8 tuning JSON.") from error
    if not isinstance(value, dict):
        raise ValueError("Tuning JSON must be an object.")
    return value


def _read(path):
    with path.open("rb") as stream:
        data = stream.read(MAX_FILE_BYTES + 1)
    if len(data) > MAX_FILE_BYTES:
        raise ValueError(f"{path.name} exceeds the tuning file size limit.")
    return decode(data)


def _finite(value):
    # Convert only bounded ints so very large JSON integers cannot overflow float.
    return (type(value) is int and value.bit_length() <= 53
            or type(value) is float and math.isfinite(value))


def _get(document, key):
    for part in key[1:].split("/"):
        document = document[_array_index(part)] if isinstance(document, list) else document[part]
    return document


def _array_index(part):
    if not re.fullmatch(r"0|[1-9][0-9]*", part):
        raise ValueError("Array fields need a canonical nonnegative index.")
    return int(part)


def _set(document, key, value):
    parts = key[1:].split("/")
    for part in parts[:-1]:
        document = document[_array_index(part)] if isinstance(document, list) else document.setdefault(part, {})
    if isinstance(document, list):
        document[_array_index(parts[-1])] = value
    else:
        document[parts[-1]] = value


def _text(value):
    return isinstance(value, str) and bool(value.strip())


def _validate_value(field, value):
    label = field["label"]
    if value is None and field.get("nullable", False):
        return
    kind = field["type"]
    if kind in ("number", "integer"):
        if not _finite(value) or kind == "integer" and type(value) is not int:
            raise ValueError(f"{label} must be a finite {kind}.")
        minimum, maximum, step = (field[key] for key in ("min", "max", "step"))
        if not minimum <= value <= maximum:
            raise ValueError(f"{label} must be between {minimum} and {maximum}.")
        if step != "any":
            # Decimal compares the same base-10 values the editor displays.
            with localcontext() as context:
                context.prec = 700
                steps = (Decimal(str(value)) - Decimal(str(minimum))) / Decimal(str(step))
                if steps != steps.to_integral_value():
                    raise ValueError(f"{label} must use increments of {step} from {minimum}.")
    elif kind == "enum":
        if not isinstance(value, str) or value not in field["enum"]:
            raise ValueError(f"{label} must be one of {', '.join(field['enum'])}.")
    elif kind == "boolean":
        if type(value) is not bool:
            raise ValueError(f"{label} must be true or false.")
    elif not _text(value) or len(value) > field["max_length"]:
        raise ValueError(f"{label} needs 1 to {field['max_length']} characters.")


def _check_autonomy(document):
    from roboat.missions.mission_config import CONFIG as MISSION_CONFIG, load_hull, validate_raw

    length, beam, _ = load_hull(MISSION_CONFIG / "roboat-hull-reported.json")
    validate_raw(document, length, beam)


def _check_guidance(document):
    from roboat.autonomy.goto import GuidanceGains

    GuidanceGains.from_mapping(document)


def _check_ekf(document):
    from dataclasses import fields

    from roboat.localization.ekf import EkfConfig

    names = {field.name for field in fields(EkfConfig)}
    # Only the repository's EKF document maps onto the filter; other ekf sections are generic.
    if names <= document.keys():
        EkfConfig(**{name: document[name] for name in names})


CONSUMER_CHECKS = {"autonomy": _check_autonomy, "guidance": _check_guidance, "ekf": _check_ekf}


def _field(raw, base):
    required = {"key", "label", "unit", "type", "help", "live"}
    options = {
        "number": {"min", "max", "step"}, "integer": {"min", "max", "step"},
        "enum": {"enum"}, "boolean": set(), "string": {"max_length"},
    }
    if not isinstance(raw, dict) or not required <= raw.keys():
        raise ValueError("Each tuning field needs key, label, unit, type, help and live.")
    field = dict(raw)
    kind = field["type"]
    if not isinstance(kind, str) or kind not in options or not options[kind] <= field.keys():
        raise ValueError(f"Invalid field type or options for {field['key']}.")
    if (field.keys() - required - options[kind] - {"default", "nullable", "group"}
            or not isinstance(field["key"], str) or not FIELD_KEY.fullmatch(field["key"])
            or not _text(field["label"]) or not _text(field["help"]) or not isinstance(field["unit"], str)
            or type(field["live"]) is not bool or type(field.get("nullable", False)) is not bool
            or not _text(field.get("group", "General"))):
        raise ValueError(f"Invalid metadata for tuning field {field['key']}.")
    if kind in ("number", "integer"):
        minimum, maximum, step = (field[key] for key in ("min", "max", "step"))
        if (not _finite(minimum) or not _finite(maximum) or minimum > maximum
                or step != "any" and (not _finite(step) or step <= 0)
                or kind == "integer" and any(type(item) is not int for item in (minimum, maximum, step))):
            raise ValueError(f"Invalid bounds or step for {field['key']}.")
    if kind == "enum":
        choices = field["enum"]
        if (not isinstance(choices, list) or not choices or not all(map(_text, choices))
                or len(set(choices)) != len(choices)):
            raise ValueError(f"Invalid choices for {field['key']}.")
    if kind == "string" and (type(field["max_length"]) is not int or not 1 <= field["max_length"] <= 1024):
        raise ValueError(f"Invalid text length for {field['key']}.")
    if "default" not in field:
        try:
            field["default"] = _get(base, field["key"])
        except (TypeError, IndexError, KeyError, ValueError) as error:
            raise ValueError(f"Missing repository default for {field['key']}.") from error
    _validate_value(field, field["default"])
    return field


class Section:
    def __init__(self, schema, base):
        required = {"id", "label", "version", "fields"}
        if (not required <= schema.keys() or schema.keys() - required - {"defaults_file", "optional", "ordered"}
                or not isinstance(schema["id"], str) or not SECTION_ID.fullmatch(schema["id"])
                or not _text(schema["label"]) or type(schema["version"]) is not int or schema["version"] < 1
                or not isinstance(schema["fields"], list) or not schema["fields"]
                or type(schema.get("optional", False)) is not bool):
            raise ValueError("Invalid tuning section metadata.")
        self.id = schema["id"]
        self.label = schema["label"]
        self.version = schema["version"]
        self.base = base
        fields = [_field(raw, base) for raw in schema["fields"]]
        self.fields = {field["key"]: field for field in fields}
        if len(self.fields) != len(fields) or any(
            key[:index] in self.fields for key in self.fields for index, char in enumerate(key[1:], 1) if char == "/"
        ):
            raise ValueError(f"{self.id} has duplicate or overlapping tuning fields.")
        self.ordered = schema.get("ordered", [])
        if not isinstance(self.ordered, list) or any(
            not isinstance(pair, list) or len(pair) != 2 or any(
                not isinstance(key, str) or key not in self.fields
                or self.fields[key]["type"] not in ("integer", "number") or self.fields[key].get("nullable")
                for key in pair)
            for pair in self.ordered
        ):
            raise ValueError(f"{self.id} ordered pairs need two non-null numeric field keys.")
        self.defaults = {key: field["default"] for key, field in self.fields.items()}
        self.validate(self.defaults)

    def configuration(self, values):
        result = deepcopy(self.base)
        try:
            for key, value in values.items():
                _set(result, key, value)
        except (TypeError, IndexError, AttributeError, ValueError) as error:
            raise ValueError(f"{self.id} field keys do not fit the repository configuration.") from error
        return result

    def validate(self, values):
        if not isinstance(values, dict):
            raise ValueError(f"{self.label} values must be an object.")
        missing = self.fields.keys() - values.keys()
        unknown = values.keys() - self.fields.keys()
        if missing or unknown:
            details = [f"missing {', '.join(sorted(missing))}"] if missing else []
            if unknown:
                details.append(f"unknown {', '.join(sorted(unknown))}")
            raise ValueError(f"{self.label} values have {' and '.join(details)}.")
        for key, value in values.items():
            _validate_value(self.fields[key], value)
        for lower, upper in self.ordered:
            if values[lower] > values[upper]:
                raise ValueError(f"{self.fields[lower]['label']} must not exceed {self.fields[upper]['label']}.")
        document = self.configuration(values)
        if self.id == "perception":
            from roboat.perception.detector import parse_config

            if not isinstance(document.pop("runtime", None), dict):
                raise ValueError("Perception needs a runtime configuration.")
            parse_config(document)
        elif self.id in CONSUMER_CHECKS:
            # The consumer's own validation, so a save cannot break the next mission.
            try:
                CONSUMER_CHECKS[self.id](document)
            except (TypeError, KeyError) as error:
                raise ValueError(f"{self.label} values do not form a valid configuration.") from error

    def describe(self):
        return {"id": self.id, "label": self.label, "schema_version": self.version,
                "fields": list(self.fields.values())}


def load_sections(config_dir=CONFIG):
    """Discover sidecars, plus an optional tuning_schema object in ekf.json."""
    config_dir = Path(config_dir)
    sections = {}

    def add(schema, base, path):
        if not isinstance(schema, dict):
            raise ValueError(f"{path.name} needs a tuning section object.")
        section = Section(schema, base)
        if section.id in sections:
            raise ValueError(f"{path.name} repeats tuning section {section.id}.")
        sections[section.id] = section

    for path in sorted((config_dir / "tuning").glob("*.schema.json")):
        schema = _read(path)
        filename = schema.get("defaults_file")
        base = {}
        if "defaults_file" in schema:
            if not isinstance(filename, str) or not re.fullmatch(r"[a-zA-Z0-9_-]+\.json", filename):
                raise ValueError(f"{path.name} defaults_file must name JSON directly under config/.")
            try:
                base = _read(config_dir / filename)
            except FileNotFoundError:
                if schema.get("optional") is True:
                    continue
                raise
            if filename == "ekf.json":
                if "tuning_schema" in base:
                    embedded = base.pop("tuning_schema")
                    if schema.get("id") == "ekf":
                        if not isinstance(embedded, dict) or embedded.get("id") != "ekf":
                            raise ValueError("ekf.json tuning_schema must describe the ekf section.")
                        schema = embedded
        add(schema, base, path)
    if "ekf" not in sections:
        path = config_dir / "ekf.json"
        try:
            base = _read(path)
        except FileNotFoundError:
            pass
        else:
            if "tuning_schema" in base:
                schema = base.pop("tuning_schema")
                if not isinstance(schema, dict) or schema.get("id") != "ekf":
                    raise ValueError("ekf.json tuning_schema must describe the ekf section.")
                add(schema, base, path)
    return sections


class TuningConflict(Exception):
    """Another save or schema revision superseded the editor's snapshot."""


class UnknownSection(Exception):
    """The requested tuning section is unavailable."""


def _saved_state(path, *, missing_ok=True):
    try:
        data = _read(path)
    except FileNotFoundError:
        if not missing_ok:
            raise
        return {}
    if data.keys() != {"format_version", "sections"} or type(data["format_version"]) is not int \
            or data["format_version"] != 1 or not isinstance(data["sections"], dict):
        raise ValueError("Invalid saved tuning file format.")
    return data["sections"]


def _version(entry):
    if (not isinstance(entry, dict) or entry.keys() != {"version", "overrides"}
            or type(entry["version"]) is not int or entry["version"] < 0
            or not isinstance(entry["overrides"], dict)):
        raise ValueError("Invalid saved tuning section.")
    return entry["version"]


def _snapshot(section, saved):
    version = _version(saved)
    values = {**section.defaults, **saved["overrides"]}
    section.validate(values)
    return {"version": version, "schema_version": section.version, "values": values}


def _entry(saved, section_id):
    return saved.get(section_id, {"version": 0, "overrides": {}})


class TuningStore:
    """Single server writer, with atomic replacement and per-section optimistic locking."""

    def __init__(self, path, *, config_dir=CONFIG):
        self.path = Path(path)
        self.config_dir = Path(config_dir)
        self._lock = Lock()

    def sections(self):
        return [section.describe() for section in load_sections(self.config_dir).values()]

    def section(self, section_id):
        try:
            return load_sections(self.config_dir)[section_id]
        except KeyError:
            raise UnknownSection(section_id) from None

    def load(self, section_id):
        section = self.section(section_id)
        with self._lock:
            return _snapshot(section, _entry(_saved_state(self.path), section_id))

    def defaults(self, section_id):
        section = self.section(section_id)
        return {"schema_version": section.version, "values": section.defaults}

    def save(self, section_id, request, *, reset=False):
        expected = {"version", "schema_version"} if reset else {"version", "schema_version", "values"}
        if (not isinstance(request, dict) or request.keys() != expected
                or any(type(request[key]) is not int or request[key] < 0 for key in ("version", "schema_version"))):
            raise ValueError(f"Send {', '.join(sorted(expected))}; versions must be nonnegative integers.")
        section = self.section(section_id)
        with self._lock:
            saved = _saved_state(self.path)
            version = _version(_entry(saved, section_id))
            if request["version"] != version or request["schema_version"] != section.version:
                raise TuningConflict("Tuning changed elsewhere. Reload the section before saving.")
            values = section.defaults if reset else request["values"]
            section.validate(values)
            saved[section_id] = {"version": version + 1, "overrides": {
                key: value for key, value in values.items() if value != section.defaults[key]
            }}
            self._write(saved)
            return {"version": version + 1, "schema_version": section.version, "values": values}

    def _write(self, saved):
        payload = json.dumps({"format_version": 1, "sections": saved}, indent=2, allow_nan=False) + "\n"
        if len(payload.encode("utf-8")) > MAX_FILE_BYTES:
            raise ValueError("Saved tuning exceeds the file size limit.")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with NamedTemporaryFile(mode="w", encoding="utf-8", dir=self.path.parent, delete=False) as stream:
                temporary = Path(stream.name)
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)


class TuningWatcher:
    """Poll one section and retain the last valid snapshot after a read error."""

    def __init__(self, store, section_id, *, monotonic=time.monotonic):
        self.path = store.path
        self.section = store.section(section_id)
        self._monotonic = monotonic
        self._next_poll = -math.inf
        self._signature = None
        self._error = None
        self._current = _snapshot(self.section, _entry({}, section_id))

    def _refresh(self):
        now = self._monotonic()
        if now < self._next_poll:
            return
        self._next_poll = now + 1
        try:
            info = self.path.stat()
            signature = (info.st_ino, info.st_mtime_ns, info.st_size)
            if signature != self._signature:
                entry = _entry(_saved_state(self.path, missing_ok=False), self.section.id)
                self._current = _snapshot(self.section, entry)
                self._signature = signature
                self._error = None
        except (OSError, ValueError) as error:
            self._signature = None
            if (self._error != str(error)
                    and (not isinstance(error, FileNotFoundError) or self._current["version"])):
                LOG.warning("Keeping current %s tuning (%s)", self.section.id, error)
            self._error = str(error)

    def mission_start(self):
        """Capture a fresh snapshot before creating a mission or estimator."""
        self._next_poll = -math.inf
        return self.poll()

    def poll(self, *, mission_start=None):
        """Return a detached snapshot. Pass the mission-start snapshot during a mission."""
        self._refresh()
        snapshot = deepcopy(self._current)
        if mission_start is not None:
            for key, field in self.section.fields.items():
                if not field["live"]:
                    snapshot["values"][key] = mission_start["values"][key]
            # A valid stored update can become invalid when mixed with latched fields.
            try:
                self.section.validate(snapshot["values"])
            except ValueError:
                return deepcopy(mission_start)
        return snapshot

    def configuration(self, snapshot):
        return self.section.configuration(snapshot["values"])
