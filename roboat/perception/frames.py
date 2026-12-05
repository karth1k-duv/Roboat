"""Share one camera frame between processes as a small self-describing file.

Layout: MAGIC, a big-endian uint32 header length, a UTF-8 JSON header object,
then the payload. The header's "encoding" says what the payload is: "jpeg"
(the default when absent, for files written before raw frames existed) or
"bgr24" (raw interleaved BGR rows, exactly width * height * 3 bytes, so a
reader wraps it with numpy and skips the decode). Writers replace the file
atomically so readers never see a partial frame. Header fields beyond the
documented ones are passed through. Stdlib only.
"""

import json
import math
import os
from pathlib import Path
import struct
import tempfile


MAGIC = b"RBF1"
# Raw HD720 side by side is 2560 x 720 x 3 = 5.5 MB; this also fits HD1080 (12.4 MB) and 2K (16.5 MB).
MAX_FRAME_BYTES = 32 * 1024 * 1024
LAYOUTS = frozenset({"side_by_side", "mono"})
ENCODINGS = frozenset({"jpeg", "bgr24"})
_PREFIX = struct.Struct(">I")


def encoding(header):
    """The header's payload encoding; "jpeg" when the field is absent."""
    return header.get("encoding", "jpeg")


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
    if encoding(header) not in ENCODINGS:
        raise ValueError("Frame encoding must be jpeg or bgr24.")


def _check_payload(header, payload):
    if encoding(header) == "bgr24":
        expected = header["width"] * header["height"] * 3
        if len(payload) != expected:
            raise ValueError(f"Raw bgr24 frame has {len(payload)} bytes, expected width*height*3 = {expected}.")
    elif len(payload) < 4 or payload[:2] != b"\xff\xd8" or payload[-2:] != b"\xff\xd9":
        raise ValueError("Frame payload is not a complete JPEG.")


def _byte_view(payload):
    """A flat byte view of any C-contiguous buffer (bytes, bytearray, numpy array) without copying."""
    view = memoryview(payload)
    if view.ndim == 1 and view.format == "B":
        return view
    if not view.c_contiguous:
        raise ValueError("Frame payload must be C-contiguous.")
    return view.cast("B")


def _header_bytes(header, payload):
    _check_header(header)
    _check_payload(header, payload)
    encoded = json.dumps(header, separators=(",", ":"), allow_nan=False).encode("utf-8")
    prefix = MAGIC + _PREFIX.pack(len(encoded)) + encoded
    if len(prefix) + len(payload) > MAX_FRAME_BYTES:
        raise ValueError("Frame is larger than the frame size limit.")
    return prefix


def encode_frame(header, payload):
    """The whole frame file as bytes (tests and small frames; writers use write_frame)."""
    payload = _byte_view(payload)
    return _header_bytes(header, payload) + payload.tobytes()


def decode_frame(data):
    """(header, payload) from a frame's bytes; payload is a zero-copy memoryview into data."""
    view = _byte_view(data)
    if len(view) > MAX_FRAME_BYTES:
        raise ValueError("Frame is larger than the frame size limit.")
    start = len(MAGIC) + _PREFIX.size
    if len(view) < start or view[:len(MAGIC)] != MAGIC:
        raise ValueError("Data is not a Roboat frame.")
    (length,) = _PREFIX.unpack_from(view, len(MAGIC))
    if start + length > len(view):
        raise ValueError("Frame header runs past the end of the data.")
    try:
        header = json.loads(bytes(view[start:start + length]).decode("utf-8"))
    except (UnicodeDecodeError, ValueError, RecursionError) as error:
        raise ValueError("Frame header is not valid JSON.") from error
    _check_header(header)
    payload = view[start + length:]
    _check_payload(header, payload)
    return header, payload


def _write_temporary(path, parts, fsync):
    path = Path(path)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(delete=False, dir=path.parent,
                                         prefix=f".{path.name}.", suffix=".tmp") as handle:
            temporary = Path(handle.name)
            for part in parts:
                handle.write(part)
            handle.flush()
            if fsync:
                os.fsync(handle.fileno())
        os.replace(temporary, path)
        temporary = None
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def write_atomic(path, data, *, fsync=True):
    """Replace path with data through a temporary file in the same directory."""
    _write_temporary(path, (data,), fsync)


def write_frame(path, header, payload):
    """Atomically replace path with one frame, writing the payload buffer without copying it.

    Live frames are replaced many times a second in tmpfs and are worthless
    after a crash, so they are not fsynced; os.replace alone keeps readers from
    ever seeing a partial frame.
    """
    payload = _byte_view(payload)
    _write_temporary(path, (_header_bytes(header, payload), payload), fsync=False)


def read_bytes(path):
    """(memoryview of the file's bytes, os.stat_result of the file read), in one allocation."""
    with open(path, "rb", buffering=0) as handle:
        status = os.fstat(handle.fileno())
        if status.st_size > MAX_FRAME_BYTES:
            raise ValueError("Frame is larger than the frame size limit.")
        buffer = bytearray(status.st_size)
        view = memoryview(buffer)
        filled = 0
        while filled < len(buffer):
            count = handle.readinto(view[filled:])
            if not count:
                break
            filled += count
        if filled == len(buffer) and handle.read(1):
            raise ValueError("Frame file grew while it was read.")
    return view[:filled], status


def read_frame(path):
    """(header, payload) from a frame file; payload is a memoryview numpy can wrap without a copy."""
    data, _ = read_bytes(path)
    return decode_frame(data)
