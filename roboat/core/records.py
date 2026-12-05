"""Versioned JSON Lines records for offline observations and judge events."""

from dataclasses import asdict, dataclass
import json
import math


@dataclass(frozen=True)
class Record:
    run_id: str
    source: str
    sequence: int
    capture_seconds: float
    revision: str
    kind: str
    valid: bool
    data: dict

    def __post_init__(self):
        labels = (self.run_id, self.source, self.revision, self.kind)
        if any(not isinstance(value, str) or not value.strip() for value in labels):
            raise ValueError("Run ID, source, revision, and kind must be nonempty strings.")
        if type(self.sequence) is not int or self.sequence < 0:
            raise ValueError("Sequence must be a nonnegative integer.")
        if (
            type(self.capture_seconds) not in (int, float)
            or (type(self.capture_seconds) is float and not math.isfinite(self.capture_seconds))
            or self.capture_seconds < 0
        ):
            raise ValueError("Capture time must be finite and nonnegative.")
        if type(self.valid) is not bool or not isinstance(self.data, dict):
            raise ValueError("Record must have a validity flag and an object payload.")

    def to_json(self):
        return json.dumps({"schema_version": 1, **asdict(self)}, allow_nan=False)


def write_record(stream, record):
    stream.write(record.to_json() + "\n")


def record_reference(record):
    """Provenance fields for another record that contributed to a result."""
    return {"run_id": record.run_id, "source": record.source, "sequence": record.sequence,
            "capture_seconds": record.capture_seconds, "revision": record.revision,
            "kind": record.kind, "valid": record.valid}


def read_records(stream):
    for number, line in enumerate(stream, 1):
        if not line.strip():
            continue
        try:
            data = json.loads(line)
            if not isinstance(data, dict) or type(data.get("schema_version")) is not int:
                raise ValueError("Record has no integer schema version.")
            if data.pop("schema_version") != 1:
                raise ValueError("Unsupported record schema.")
            record = Record(**data)
            # Reject non-standard JSON numbers even inside the payload.
            json.dumps(record.data, allow_nan=False)
        except (TypeError, ValueError) as error:
            raise ValueError(f"Invalid record on line {number}: {error}") from error
        yield record
