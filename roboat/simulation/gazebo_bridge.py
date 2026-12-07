"""ROS 2 edge for Gazebo. Converters accept ROS-shaped objects without ROS."""
from __future__ import annotations

from collections import deque
from contextlib import contextmanager
from dataclasses import asdict, dataclass
from functools import partial
import ipaddress
import json
import logging
import math
import os
from pathlib import Path
import re
import tempfile
import time
from uuid import uuid4

from roboat.core.records import Record
from roboat.perception.frames import MAX_FRAME_BYTES, write_atomic, write_frame

PREFIX = "/roboat/sim"
DEFAULT_OUTPUT = Path(os.environ.get("ROBOAT_GAZEBO_OUTPUT") or Path(tempfile.gettempdir()) / "roboat-gazebo")
COMMAND_TOPIC = f"{PREFIX}/drive_pwm"
HEARTBEAT_TOPIC = f"{PREFIX}/host_heartbeat"
POSE_TOPIC = f"{PREFIX}/odometry"
GPS_TOPIC = f"{PREFIX}/gps"
CONTACT_TOPIC = f"{PREFIX}/contacts"
CLOCK_TOPIC = "/clock"
ZEDS = {"zed_front": "zed1", "zed_rear": "zed2"}  # simulated aliases for legacy readers
MONO_CAMERAS = ("oak", "gazebo_view")
# Ground Control shows these JPEGs in its existing camera cards (--preview-jpeg).
PREVIEW_CAMERAS = (*ZEDS, *MONO_CAMERAS)
THRUSTERS = ("minn_left", "minn_right", "u92_left", "u92_right")
NEUTRAL = (0.0, 0.0, 0.0, 0.0)
LOG = logging.getLogger(__name__)


def image_topic(camera, eye=None):
    return f"{PREFIX}/{camera}/{eye}/image" if eye else f"{PREFIX}/{camera}/image"


def imu_topic(camera):
    return f"{PREFIX}/{camera}/imu"


def thrust_topic(name):
    return f"/model/roboat/joint/{name}_joint/cmd_thrust"


def stamp_ns(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError("Invalid ROS timestamp")
    return stamp.sec * 1_000_000_000 + stamp.nanosec


@dataclass(frozen=True)
class BgrImage:
    width: int
    height: int
    pixels: bytes


def image_to_bgr(message) -> BgrImage:
    width, height, step = message.width, message.height, message.step
    channels = {"bgr8": 3, "rgb8": 3, "mono8": 1, "bgra8": 4, "rgba8": 4}.get(message.encoding)
    if (channels is None or width <= 0 or height <= 0 or step < width * channels
            or len(message.data) != step * height
            or max(step, width * 3) * height >= MAX_FRAME_BYTES):
        raise ValueError("Unsupported image encoding, shape or stride")
    data = bytes(message.data)
    if message.encoding == "bgr8" and step == width * 3:
        return BgrImage(width, height, data)
    out = bytearray(width * height * 3)
    for row in range(height):
        src = data[row * step:row * step + width * channels]
        start, end = row * width * 3, (row + 1) * width * 3
        if message.encoding == "bgr8":
            out[start:end] = src
        else:
            indices = (0, 0, 0) if channels == 1 else (
                (2, 1, 0) if message.encoding.startswith("rgb") else (0, 1, 2))
            for channel, index in enumerate(indices):
                out[start + channel:end:3] = src[index::channels]
    return BgrImage(width, height, bytes(out))


class StereoPair:
    """Keep at most one unpaired image per eye and require identical sim stamps."""

    def __init__(self):
        self.pending = {}
        self.last_stamp = -1

    def offer(self, eye, stamp, message):
        if eye not in ("left", "right"):
            raise ValueError("Unknown stereo eye")
        if stamp <= self.last_stamp or stamp <= self.pending.get(eye, (-1, None))[0]:
            return None
        other = "right" if eye == "left" else "left"
        peer = self.pending.get(other)
        if peer is None or stamp > peer[0]:
            self.pending[eye] = stamp, message
            return None
        if stamp < peer[0]:
            return None
        self.pending.clear()
        self.last_stamp = stamp
        left, right = (message, peer[1]) if eye == "left" else (peer[1], message)
        return side_by_side(image_to_bgr(left), image_to_bgr(right))


def side_by_side(left: BgrImage, right: BgrImage) -> BgrImage:
    if (left.width, left.height) != (right.width, right.height):
        raise ValueError("Stereo eyes must have identical dimensions")
    if len(left.pixels) + len(right.pixels) >= MAX_FRAME_BYTES:
        raise ValueError("Stereo frame exceeds the RBF size limit")
    stride = left.width * 3
    rows = (left.pixels[i:i + stride] + right.pixels[i:i + stride]
            for i in range(0, len(left.pixels), stride))
    return BgrImage(left.width * 2, left.height, b"".join(rows))


@dataclass(frozen=True)
class Sample:
    run_id: str
    revision: str
    sequence: int
    received: float  # Unix seconds for legacy readers
    sim_stamp_ns: int

    def record(self, source, kind, data, *, valid=True):
        return Record(self.run_id, f"gazebo/{source}", self.sequence, self.received,
                      self.revision, kind, valid, {"sim_stamp_ns": self.sim_stamp_ns,
                                                 "provenance": "simulated", **data})


def frame_header(sample: Sample, camera, image: BgrImage, *, stereo=False):
    return {"camera": camera, "width": image.width, "height": image.height, "encoding": "bgr24",
            "layout": "side_by_side" if stereo else "mono", "mode": "simulation",
            "time_source": "host_receive", "source": f"gazebo/{camera}", "valid": True,
            "run_id": sample.run_id, "revision": sample.revision, "sequence": sample.sequence,
            "capture_seconds": sample.received, "sim_stamp_ns": sample.sim_stamp_ns}


def xyz(vector):
    return vector.x, vector.y, vector.z


def compass_degrees(degrees):
    # Tiny negative angles can round to 360.0 on the first modulo.
    return (degrees % 360) % 360


def peer_environment(host, environ=None):
    """Add a remote Gazebo host to ROS 2 static discovery peers."""
    env = dict(os.environ if environ is None else environ)
    if host == "local":
        return env
    try:
        ipaddress.ip_address(host)
    except ValueError:
        if not re.fullmatch(r"(?=.{1,253}$)[a-zA-Z0-9](?:[a-zA-Z0-9.-]*[a-zA-Z0-9])?", host):
            raise ValueError("--gazebo-host expects local, an IP address or a DNS hostname") from None
    if env.get("ROS_AUTOMATIC_DISCOVERY_RANGE") in ("OFF", "SYSTEM_DEFAULT"):
        raise ValueError("Static ROS peers require LOCALHOST or SUBNET discovery")
    env.pop("ROS_LOCALHOST_ONLY", None)
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    peers = env.get("ROS_STATIC_PEERS", "").split(";")
    env["ROS_STATIC_PEERS"] = ";".join(dict.fromkeys([*filter(None, peers), host]))
    return env


class RateMeter:
    """Smoothed receive rate for the Sensors page, in Hz."""

    def __init__(self):
        self.last = None
        self.rate = 0.0

    def tick(self, now):
        if self.last is not None and now > self.last:
            instant = 1 / (now - self.last)
            self.rate = instant if not self.rate else 0.9 * self.rate + 0.1 * instant
        self.last = now
        return round(self.rate, 2)


def imu_snapshot(message, sample: Sample, camera, rate_hz=0.0):
    accel = xyz(message.linear_acceleration)
    radians = xyz(message.angular_velocity)
    # Jazzy gives covariances as NumPy arrays; keep plain floats and bools so snapshots stay JSON.
    valid = (all(map(math.isfinite, (*accel, *radians)))
             and float(message.linear_acceleration_covariance[0]) != -1
             and float(message.angular_velocity_covariance[0]) != -1)
    gyro = tuple(map(math.degrees, radians)) if valid else None
    magnitude = math.hypot(*accel) if valid else None
    yaw = sum(a * g for a, g in zip(accel, gyro)) / magnitude if valid and 7 <= magnitude <= 12.5 else None
    return {"schema_version": 1, "source": f"gazebo/{camera}", "run_id": sample.run_id,
            "sequence": sample.sequence, "capture_seconds": sample.received, "revision": sample.revision,
            "sim_stamp_ns": sample.sim_stamp_ns, "time_source": "host_receive", "valid": valid,
            "frame": "gazebo_imu_sensor", "acceleration_includes_gravity": True,
            "acceleration_mps2": accel if valid else None, "acceleration_magnitude_mps2": magnitude,
            "angular_velocity_dps": gyro, "sample_count": 1, "yaw_rate_dps": yaw,
            "yaw_reference": "gravity_aligned_up", "measured_rate_hz": rate_hz}


class YawWindow:
    """Rolling yaw-rate rows in the real ZED ``<alias>-yaw.json`` format, so missions read Gazebo like the boat."""

    def __init__(self, source, stream_id, revision, seconds=0.65):
        self.source, self.stream_id, self.revision, self.seconds = source, stream_id, revision, seconds
        self.sequence = 0
        self.rows = deque(maxlen=768)

    def add(self, snapshot):
        self.sequence += 1
        received = snapshot["capture_seconds"]
        self.rows.append([self.sequence, received, snapshot["sim_stamp_ns"], snapshot["yaw_rate_dps"]])
        while self.rows[0][1] < received - self.seconds:
            self.rows.popleft()
        return {"schema_version": 1, "stream_id": self.stream_id, "source": self.source,
                "revision": self.revision, "serial_number": None, "samples": list(self.rows),
                "magnetometer": None}


@dataclass(frozen=True)
class Pose:
    position_m: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]
    heading_deg: float  # compass, clockwise from north
    yaw_rad: float  # ENU, counterclockwise from east
    forward_speed_mps: float
    ground_speed_mps: float
    course_over_ground_deg: float | None


def odometry_to_pose(message) -> Pose:
    position = xyz(message.pose.pose.position)
    q = message.pose.pose.orientation
    quaternion = (*xyz(q), q.w)
    vx, vy, vz = xyz(message.twist.twist.linear)
    norm = math.hypot(*quaternion)
    if not all(map(math.isfinite, (*position, *quaternion, vx, vy, vz, norm))) or norm == 0:
        raise ValueError("Invalid gazebo pose")
    x, y, z, w = quaternion = tuple(value / norm for value in quaternion)
    yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    # Odometry twist is expressed in the child frame. Rotate all three axes to ENU.
    east = (1 - 2*(y*y + z*z))*vx + 2*(x*y - z*w)*vy + 2*(x*z + y*w)*vz
    north = 2*(x*y + z*w)*vx + (1 - 2*(x*x + z*z))*vy + 2*(y*z - x*w)*vz
    speed = math.hypot(east, north)
    course = compass_degrees(math.degrees(math.atan2(east, north))) if speed else None
    return Pose(position, quaternion, compass_degrees(90 - math.degrees(yaw)), yaw, vx, speed, course)


def pose_record(pose: Pose, sample: Sample):
    return sample.record("odometry", "pose", {**asdict(pose), "frame": "gazebo_world_enu"})


def gps_record(message, sample: Sample, pose: Pose | None = None):
    lat, lon, altitude = message.latitude, message.longitude, message.altitude
    valid = (message.status.status >= 0 and -90 <= lat <= 90 and -180 <= lon <= 180
             and math.isfinite(altitude))
    east_variance, north_variance = message.position_covariance[0], message.position_covariance[4]
    accuracy = None
    if (valid and message.position_covariance_type != 0
            and all(math.isfinite(v) and v >= 0 for v in (east_variance, north_variance))):
        accuracy = math.hypot(math.sqrt(east_variance), math.sqrt(north_variance))
    return sample.record("gps", "gps", {
        "fix": valid, "status": "fix" if valid else "no_fix",
        "latitude_deg": lat if valid else None, "longitude_deg": lon if valid else None,
        "altitude_m": altitude if valid else None, "horizontal_accuracy_m": accuracy,
        "accuracy_source": "simulated_covariance" if accuracy is not None else None,
        "ground_speed_mps": pose.ground_speed_mps if pose and valid else None,
        "course_over_ground_deg": pose.course_over_ground_deg if pose and valid else None,
    }, valid=valid)


def contact_pairs(message):
    pairs = set()
    for contact in message.contacts:
        pair = tuple(f"{entity.name} ({entity.id})" for entity in (contact.collision1, contact.collision2))
        pairs.add(tuple(sorted(pair)))
    return pairs


@dataclass(frozen=True)
class DrivePwm:
    """Signed mixer outputs in vessel direction, before hardware inversion."""

    minn_left: float = 0
    minn_right: float = 0
    u92_left: float = 0
    u92_right: float = 0

    def __post_init__(self):
        if any(type(v) not in (int, float) or not -255 <= v <= 255 for v in self.axes):
            raise ValueError("Expected four finite signed PWM values in [-255, 255]")

    @property
    def axes(self):
        return self.minn_left, self.minn_right, self.u92_left, self.u92_right

    @classmethod
    def from_pairs(cls, minn_kota=(0, 0), u92=(0, 0)):
        ml, mr = minn_kota
        ul, ur = u92
        return cls(ml, mr, ul, ur)

    def forces(self, limits):
        return tuple(value / 255 * limit for value, limit in zip(self.axes, limits, strict=True))


class HostWatchdog:
    def __init__(self, command_timeout, sensor_timeout, max_command_age, future_tolerance):
        self.command_timeout = command_timeout
        self.sensor_timeout = sensor_timeout
        self.max_command_age = max_command_age
        self.future_tolerance = future_tolerance
        self.last_odom = -math.inf
        self.last_sim_stamp = -1
        self.last_command = -math.inf
        self.last_command_stamp = -1
        self.command = DrivePwm()
        self.needs_neutral = True

    def odometry(self, sim_stamp, now):
        if sim_stamp <= self.last_sim_stamp:
            return
        if not self.online(now):
            self.needs_neutral = True
        self.last_sim_stamp, self.last_odom = sim_stamp, now

    def online(self, now):
        return now - self.last_odom < self.sensor_timeout

    def accept(self, drive, sent_ns, wall_ns, now):
        age = (wall_ns - sent_ns) / 1e9
        if (not self.online(now) or sent_ns <= self.last_command_stamp
                or not -self.future_tolerance <= age < self.max_command_age):
            return
        if now - self.last_command >= self.command_timeout:
            self.needs_neutral = True
        self.last_command_stamp = sent_ns
        if self.needs_neutral and any(drive.axes):
            return
        self.needs_neutral = False
        self.last_command, self.command = now, drive

    def output(self, now, limits):
        if not self.online(now) or now - self.last_command >= self.command_timeout:
            self.needs_neutral = True
        return NEUTRAL if self.needs_neutral else self.command.forces(limits)


def ros_context():
    try:
        import rclpy
        from rclpy.context import Context
    except ImportError as exc:
        raise RuntimeError("Source ROS 2 Jazzy before starting the Gazebo bridge") from exc
    context = Context()
    rclpy.init(args=[], context=context)
    return rclpy, context


def sensor_qos(depth=1):
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.VOLATILE)


def steady_timer(node, rate, callback):
    from rclpy.clock import Clock, ClockType
    return node.create_timer(1 / rate, callback, clock=Clock(clock_type=ClockType.STEADY_TIME))


def spin_node(rclpy, node, context):
    from rclpy.executors import SingleThreadedExecutor
    executor = SingleThreadedExecutor(context=context)
    try:
        rclpy.spin(node, executor=executor)
    finally:
        executor.shutdown()


def publish_drive(publisher, drive: DrivePwm, link: LinkStatus):
    """Publish one Pilot-approved update. The caller must supply its own lease."""
    if (not link.online or not link.session
            or not -LINK_FUTURE_TOLERANCE_S <= time.time() - link.capture_seconds < link.timeout_s):
        return False
    from sensor_msgs.msg import Joy
    message = Joy(axes=list(map(float, drive.axes)))
    message.header.frame_id = f"{link.session}:{link.host_stamp_ns}"
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(time.time_ns(), 1_000_000_000)
    publisher.publish(message)
    return True


def drive_publisher(node):
    from sensor_msgs.msg import Joy
    return node.create_publisher(Joy, COMMAND_TOPIC, 1)


def echo_is_fresh(frame_id, session, wall_ns, timeout_s):
    source, _, echo = frame_id.partition(":")
    return (source == session and echo.isascii() and echo.isdecimal() and len(echo) <= 20
            and 0 <= wall_ns - int(echo) < timeout_s * 1e9)


def run_host(config):
    """Run beside ros_gz and Gazebo so the drive lease expires even across a partition."""
    rclpy, context = ros_context()
    node = rclpy.create_node("roboat_gazebo_host", context=context)
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Joy
    from std_msgs.msg import Float64, String

    watchdog = HostWatchdog(config.command_timeout_s, config.link_timeout_s,
                            config.max_command_age_s, config.clock_tolerance_s)
    publishers = [node.create_publisher(Float64, thrust_topic(name), 1) for name in THRUSTERS]
    heartbeat = node.create_publisher(String, HEARTBEAT_TOPIC, sensor_qos())
    session = uuid4().hex

    def receive_pose(message):
        try:
            odometry_to_pose(message)
            watchdog.odometry(stamp_ns(message.header.stamp), time.monotonic())
        except ValueError:
            return

    def receive_drive(message):
        try:
            drive = DrivePwm(*message.axes) if len(message.axes) == 4 else None
            wall_ns = time.time_ns()
            if drive is not None and echo_is_fresh(message.header.frame_id, session, wall_ns,
                                                   config.link_timeout_s):
                watchdog.accept(drive, stamp_ns(message.header.stamp), wall_ns, time.monotonic())
        except ValueError:
            return

    def emit(forces):
        for publisher, force in zip(publishers, forces, strict=True):
            publisher.publish(Float64(data=float(force)))

    def tick():
        now = time.monotonic()
        emit(watchdog.output(now, config.force_limits_n))
        heartbeat.publish(String(data=json.dumps({"online": watchdog.online(now), "session": session,
                                                  "sent_ns": time.time_ns(),
                                                  "needs_neutral": watchdog.needs_neutral})))

    node.create_subscription(Odometry, POSE_TOPIC, receive_pose, sensor_qos())
    node.create_subscription(Joy, COMMAND_TOPIC, receive_drive, 1)
    steady_timer(node, config.watchdog_hz, tick)
    try:
        spin_node(rclpy, node, context)
    finally:
        if context.ok():
            emit(NEUTRAL)
        node.destroy_node()
        context.try_shutdown()


@dataclass(frozen=True)
class LinkStatus:
    online: bool
    session: str
    host_stamp_ns: int
    capture_seconds: float
    timeout_s: float
    needs_neutral: bool
    detail: str


# The bridge rewrites status.json at the watchdog rate. A reader that takes its clock just before
# reading can find a status stamped a little later than that clock; that status is fresh, not stale.
LINK_FUTURE_TOLERANCE_S = 0.05


def read_link(output_dir, now=None):
    """Read ground-side heartbeat; expiry is enforced even if the bridge is killed."""
    now = time.time() if now is None else now
    try:
        status = LinkStatus(**json.loads((Path(output_dir) / "status.json").read_bytes()))
        if status.online is True and -LINK_FUTURE_TOLERANCE_S <= now - status.capture_seconds < status.timeout_s:
            return status
        if status.online is False:
            return status
    except (OSError, ValueError, TypeError):
        pass
    return LinkStatus(False, "", 0, now, 0, True, "No simulator connected")


class SensorFiles:
    """Write only to the dedicated Simulation tree. Live readers can coexist."""

    def __init__(self, output_dir, revision, *, oak_jpeg=False, preview_jpeg=False):
        self.root = Path(output_dir)
        self.frames = self.root / "frames"
        self.imu = self.root / "imu"
        self.frames.mkdir(parents=True, exist_ok=True)
        self.imu.mkdir(parents=True, exist_ok=True)
        self.revision = revision
        self.run_id = uuid4().hex
        self.sequence = 0
        self.jpeg_cameras = set(PREVIEW_CAMERAS if preview_jpeg else ()) | ({"oak"} if oak_jpeg else set())
        self.encoder = None
        if self.jpeg_cameras:
            try:
                import cv2
                import numpy as np
            except ImportError as exc:
                raise RuntimeError("JPEG output requires optional OpenCV and NumPy") from exc

            def encode(camera, image):
                bgr = np.frombuffer(image.pixels, dtype=np.uint8).reshape(image.height, image.width, 3)
                ok, jpeg = cv2.imencode(".jpg", bgr)
                if ok:
                    write_atomic(self.frames / f"{camera}.jpg", jpeg, fsync=False)

            self.encoder = encode

    def sample(self, stamp):
        self.sequence += 1
        return Sample(self.run_id, self.revision, self.sequence, time.time(), stamp)

    def reset(self):
        for name in ("pose.jsonl", "gps.jsonl", "contacts.jsonl", "status.json"):
            (self.root / name).unlink(missing_ok=True)
        for camera in (*ZEDS, *MONO_CAMERAS):
            (self.frames / f"{camera}.rbf").unlink(missing_ok=True)
            (self.frames / f"{camera}.jpg").unlink(missing_ok=True)
        for alias in ZEDS.values():
            (self.imu / f"{alias}-imu.json").unlink(missing_ok=True)
            (self.imu / f"{alias}-yaw.json").unlink(missing_ok=True)
        self.run_id = uuid4().hex
        self.sequence = 0

    def write_json(self, name, payload):
        write_atomic(self.root / name, json.dumps(payload, allow_nan=False).encode(), fsync=False)

    def write_record(self, name, record):
        write_atomic(self.root / name, (record.to_json() + "\n").encode(), fsync=False)

    def camera(self, camera, image, stamp, *, stereo=False):
        write_frame(self.frames / f"{camera}.rbf",
                    frame_header(self.sample(stamp), camera, image, stereo=stereo), image.pixels)
        if camera in self.jpeg_cameras:
            self.encoder(camera, image)


@contextmanager
def output_lock(output_dir):
    # The ROS/Gazebo launcher targets Linux. flock releases its lock on process exit.
    import fcntl

    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    with (output_dir / ".bridge.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f"Simulator output is already in use: {output_dir}") from exc
        yield


def run_client(config, output_dir, revision, *, oak_jpeg=False, preview_jpeg=False):
    """Translate ROS sensor messages into the legacy Roboat files."""
    with output_lock(output_dir):
        files = SensorFiles(output_dir, revision, oak_jpeg=oak_jpeg, preview_jpeg=preview_jpeg)
        files.reset()
        _spin_client(config, files)


def _spin_client(config, files):
    rclpy, context = ros_context()
    from nav_msgs.msg import Odometry
    from ros_gz_interfaces.msg import Contacts
    from sensor_msgs.msg import Image, Imu, NavSatFix
    from std_msgs.msg import String

    node = rclpy.create_node("roboat_gazebo_sensors", context=context)
    last_stamps = {}
    stereo = {camera: StereoPair() for camera in ZEDS}
    pose = None
    pose_stamp = -1
    pose_received = -math.inf
    host_stamp = -1
    session = ""
    heartbeat_at = -math.inf
    host_online = False
    needs_neutral = True
    reported = None
    collisions = set()
    imu_rates = {}
    yaw_windows = {}

    def receive_heartbeat(message):
        nonlocal session, host_stamp, heartbeat_at, host_online, needs_neutral, pose, pose_stamp, pose_received
        data = json.loads(message.data)
        stamp, candidate = data["sent_ns"], data["session"]
        if (type(stamp) is not int or stamp <= host_stamp or not isinstance(candidate, str)
                or not -config.clock_tolerance_s <= (time.time_ns() - stamp) / 1e9 < config.link_timeout_s):
            return
        if candidate != session:
            files.reset()
            yaw_windows.clear()
            last_stamps.clear()
            collisions.clear()
            files.write_record("contacts.jsonl", files.sample(0).record(
                "contacts", "contacts", {"collision_pairs": [], "session": candidate}))
            pose, pose_stamp, pose_received = None, -1, -math.inf
            stereo.update({camera: StereoPair() for camera in ZEDS})
            session = candidate
        host_stamp, heartbeat_at = stamp, time.monotonic()
        host_online = data["online"] is True
        needs_neutral = data["needs_neutral"] is not False

    def tagged(topic, handler):
        def receive(message):
            if not host_online or time.monotonic() - heartbeat_at >= config.link_timeout_s:
                return
            stamp = stamp_ns(message.header.stamp)
            if stamp > last_stamps.get(topic, -1):
                handler(message, stamp)
                last_stamps[topic] = stamp
        return receive

    def receive_pose(message, stamp):
        nonlocal pose, pose_stamp, pose_received
        current = odometry_to_pose(message)
        files.write_record("pose.jsonl", pose_record(current, files.sample(stamp)))
        pose, pose_stamp, pose_received = current, stamp, time.monotonic()

    def receive_gps(message, stamp):
        current = pose if abs(stamp - pose_stamp) / 1e9 < config.link_timeout_s else None
        files.write_record("gps.jsonl", gps_record(message, files.sample(stamp), current))

    def receive_contacts(message, stamp):
        if not session:
            return
        previous_count = len(collisions)
        collisions.update(contact_pairs(message))
        if len(collisions) != previous_count:
            files.write_record("contacts.jsonl", files.sample(stamp).record(
                "contacts", "contacts", {"collision_pairs": sorted(collisions), "session": session}))

    def receive_image(message, stamp, camera, eye=None):
        image = stereo[camera].offer(eye, stamp, message) if eye else image_to_bgr(message)
        if image is not None:
            files.camera(camera, image, stamp, stereo=eye is not None)

    def receive_imu(message, stamp, camera, alias):
        rate = imu_rates.setdefault(alias, RateMeter()).tick(time.monotonic())
        snapshot = imu_snapshot(message, files.sample(stamp), camera, rate)
        files.write_json(f"imu/{alias}-imu.json", snapshot)
        window = yaw_windows.setdefault(alias, YawWindow(alias, files.run_id, files.revision))
        files.write_json(f"imu/{alias}-yaw.json", window.add(snapshot))

    def subscribe(msg_type, topic, handler, *, reliable=False):
        def dispatch(message):
            try:
                handler(message)
            except (OSError, ValueError, TypeError, KeyError):
                node.get_logger().warning(f"Discarded {topic} sample or could not write its snapshot",
                                          throttle_duration_sec=5.0)
        node.create_subscription(msg_type, topic, dispatch, 32 if reliable else sensor_qos())

    def report(*, closing=False):
        nonlocal reported
        now = time.monotonic()
        online = (not closing and host_online and now - heartbeat_at < config.link_timeout_s
                  and now - pose_received < config.link_timeout_s)
        status = LinkStatus(online, session, host_stamp, time.time(), config.link_timeout_s,
                            needs_neutral or not online, "Gazebo connected" if online else "No simulator connected")
        try:
            files.write_json("status.json", asdict(status))
        except OSError:
            node.get_logger().warning("Could not write simulator status", throttle_duration_sec=5.0)
        if online != reported:
            LOG.info("%s", status.detail)
            reported = online

    subscribe(String, HEARTBEAT_TOPIC, receive_heartbeat)
    subscribe(Odometry, POSE_TOPIC, tagged(POSE_TOPIC, receive_pose))
    subscribe(NavSatFix, GPS_TOPIC, tagged(GPS_TOPIC, receive_gps))
    # Gazebo only emits nonempty batches. Preserve unique pairs for this entire host session.
    subscribe(Contacts, CONTACT_TOPIC, lambda msg: receive_contacts(msg, stamp_ns(msg.header.stamp)), reliable=True)
    for camera, alias in ZEDS.items():
        topic = imu_topic(camera)
        subscribe(Imu, topic, tagged(topic, partial(receive_imu, camera=camera, alias=alias)))
        for eye in ("left", "right"):
            topic = image_topic(camera, eye)
            subscribe(Image, topic, tagged(topic, partial(receive_image, camera=camera, eye=eye)))
    for camera in MONO_CAMERAS:
        topic = image_topic(camera)
        subscribe(Image, topic, tagged(topic, partial(receive_image, camera=camera)))
    steady_timer(node, config.watchdog_hz, report)
    try:
        report()
        spin_node(rclpy, node, context)
    finally:
        report(closing=True)
        node.destroy_node()
        context.try_shutdown()
