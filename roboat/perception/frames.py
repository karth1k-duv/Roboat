"""Share one camera frame between processes as a small self-describing file.

Layout: MAGIC, a big-endian uint32 header length, a UTF-8 JSON header object,
then the JPEG bytes. Writers replace the file atomically so readers never see
a partial frame. Header fields beyond the documented ones are passed through.
"""

import json
import math
import os
from pathlib import Path
import struct
import tempfile


MAGIC = b"RBF1"
MAX_FRAME_BYTES = 8 * 1024 * 1024
LAYOUTS = frozenset({"side_by_side", "mono"})
_PREFIX = struct.Struct(">I")


def _check_header(header):
    if not isinstance(header, dict):
        raise ValueError("Frame header must be a JSON object.")
    camera = header.get("camera")
    if not isinstance(camera, str) or not camera.strip():
        raise ValueError("Frame header needs a nonempty camera.")
    sequence = header.get("sequence")
    if type(sequence) is not int or sequence < 0:
        raise ValueError("Frame sequence must be a nonnegative integer.")
    capture = header.get("capture_seconds")
    if type(capture) not in (int, float) or not math.isfinite(capture) or capture < 0:
        raise ValueError("Frame capture time must be finite and nonnegative.")
    for key in ("width", "height"):
        value = header.get(key)
        if type(value) is not int or value <= 0:
            raise ValueError(f"Frame {key} must be a positive integer.")
    if header.get("layout") not in LAYOUTS:
        raise ValueError("Frame layout must be side_by_side or mono.")
    for key in ("mode", "source"):
        if key in header and not isinstance(header[key], str):
            raise ValueError(f"Frame {key} must be a string.")


def _check_jpeg(jpeg):
    if len(jpeg) < 4 or jpeg[:2] != b"\xff\xd8" or jpeg[-2:] != b"\xff\xd9":
        raise ValueError("Frame payload is not a complete JPEG.")


def encode_frame(header, jpeg):
    _check_header(header)
    jpeg = bytes(jpeg)
    _check_jpeg(jpeg)
    encoded = json.dumps(header, separators=(",", ":"), allow_nan=False).encode("utf-8")
    data = MAGIC + _PREFIX.pack(len(encoded)) + encoded + jpeg
    if len(data) > MAX_FRAME_BYTES:
        raise ValueError("Frame is larger than the frame size limit.")
    return data


def decode_frame(data):
    data = bytes(data)
    if len(data) > MAX_FRAME_BYTES:
        raise ValueError("Frame is larger than the frame size limit.")
    start = len(MAGIC) + _PREFIX.size
    if len(data) < start or data[:len(MAGIC)] != MAGIC:
        raise ValueError("Data is not a Roboat frame.")
    (length,) = _PREFIX.unpack_from(data, len(MAGIC))
    if start + length > len(data):
        raise ValueError("Frame header runs past the end of the data.")
    try:
        header = json.loads(data[start:start + length].decode("utf-8"))
    except (UnicodeDecodeError, ValueError, RecursionError) as error:
        raise ValueError("Frame header is not valid JSON.") from error
    _check_header(header)
    jpeg = data[start + length:]
    _check_jpeg(jpeg)
    return header, jpeg


def write_atomic(path, data):
    """Replace path with data through a temporary file in the same directory."""
    path = Path(path)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(delete=False, dir=path.parent,
                                         prefix=f".{path.name}.", suffix=".tmp") as handle:
            temporary = Path(handle.name)
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)
        temporary = None
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def write_frame(path, header, jpeg):
    write_atomic(path, encode_frame(header, jpeg))


def read_frame(path):
    with Path(path).open("rb") as handle:
        data = handle.read(MAX_FRAME_BYTES + 1)
    return decode_frame(data)
