"""Pilot's optional ROS 2 edge: /roboat/cmd_vel in as an autonomy drive source, /roboat/pilot_state out.

rclpy and roboat_msgs are imported only inside ``PilotRosBridge.run``. Without
ROS, Pilot never starts this bridge and behaves exactly as before. A received
VelocityCommand is only a request: Pilot applies it only during an operator-started
ROS drive run, under the same armed lease, browser heartbeat, STOP, link-lapse,
idle-disarm and manual-override rules as Go to point and missions.
"""
from __future__ import annotations

from dataclasses import dataclass
import logging
import math
import threading
import time

CMD_TOPIC = "/roboat/cmd_vel"
STATE_TOPIC = "/roboat/pilot_state"
MAX_COMMAND_AGE_S = 0.3
FUTURE_TOLERANCE_S = 0.25
STATE_PERIOD_S = 0.2
# PilotState.drive_source while Pilot applies /roboat/cmd_vel. ROS consumers compare against this.
ROS_DRIVE_SOURCE = "ros"
LOG = logging.getLogger(__name__)


@dataclass(frozen=True)
class VelocityRequest:
    run_id: str
    source: str
    sequence: int
    capture_seconds: float
    valid: bool
    revision: str
    surge_mps: float
    yaw_rate_rps: float


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def request_from_message(message):
    """Convert a roboat_msgs/VelocityCommand (or a look-alike) without importing ROS."""
    stamp = message.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError("Invalid command timestamp.")
    return VelocityRequest(str(message.run_id), str(message.source), int(message.sequence),
                           stamp.sec + stamp.nanosec / 1e9, message.valid is True, str(message.revision),
                           float(message.surge_mps), float(message.yaw_rate_rps))


def wall_stamp(time_ns=time.time_ns):
    """(sec, nanosec) of Unix wall time. VelocityCommand stamps use it because Pilot checks age
    against time.time(), even when the sender runs on simulation time."""
    return divmod(time_ns(), 1_000_000_000)


def admission_problem(request, now, last=None):
    """Why a request cannot count as this run's next command, or None.

    ``last`` is the run's previously admitted request. The first admitted request locks the run
    to its (run_id, source); any other publisher is ignored until a new run starts.
    """
    if not all(s.strip() for s in (request.run_id, request.source, request.revision)):
        return "The ROS command needs a run ID, source and revision."
    if not finite(request.capture_seconds):
        return "The ROS command timestamp is not finite."
    age = now - request.capture_seconds
    if not -FUTURE_TOLERANCE_S <= age < MAX_COMMAND_AGE_S:
        return "The ROS command is stale or from the future."
    if last is not None and (last.run_id, last.source) != (request.run_id, request.source):
        return "The ROS command is from a different run or source than this drive run."
    if last is not None and request.sequence <= last.sequence:
        return "The ROS command repeats an older sequence."
    return None


def request_problem(request, now, last=None):
    """Return why Pilot must not drive with a request, or None. ``last`` is the previous admitted request."""
    if not request.valid:
        return "The ROS command is marked invalid."
    if problem := admission_problem(request, now, last):
        return problem
    if not finite(request.surge_mps) or not finite(request.yaw_rate_rps):
        return "The ROS command is not finite."
    return None


def drive_axes(request, model=None):
    """Map surge and CCW-positive yaw rate to Pilot's forward and starboard-positive turn axes.

    Uses the same allocation model (thrust-to-speed table and yaw rate per unit turn) that
    the mission planner used to express its output as a velocity, so a ROS-driven run gets
    the thrust the in-Pilot mission would apply. ``model`` defaults to the repository model.
    """
    from roboat.autonomy.allocation import BodyVelocity, default_model

    return (model or default_model()).fractions(BodyVelocity(request.surge_mps, request.yaw_rate_rps))


def pilot_state_fields(state):
    """Fields for roboat_msgs/PilotState from Control.ros_pilot_state()."""
    return {
        "mode": state["mode"], "armed": bool(state["armed"]), "lease_active": bool(state["lease_active"]),
        "heartbeat_ok": bool(state["heartbeat_ok"]), "stop_latched": bool(state["stop_latched"]),
        "drive_source": state["drive_source"], "reason": state["reason"] or "",
        "applied_pwm": [int(value) for value in state["applied_pwm"]],
        "applied_capture_seconds": float(state["applied_capture_seconds"]),
    }


class PilotRosBridge:
    """Spin a private rclpy context in one thread until ``done`` is set."""

    def __init__(self, control, *, revision="working-tree", run_id="pilot"):
        self.control = control
        self.revision = revision
        self.run_id = run_id
        self.sequence = 0

    def run(self, done):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from roboat_msgs.msg import PilotState, VelocityCommand

        context = Context()
        rclpy.init(args=[], context=context)
        node = rclpy.create_node("roboat_pilot", context=context)
        latest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        state_qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                               reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        publisher = node.create_publisher(PilotState, STATE_TOPIC, state_qos)

        def receive(message):
            try:
                request = request_from_message(message)
            except (AttributeError, TypeError, ValueError, OverflowError):
                return
            self.control.ros_command(request)

        def publish_state():
            fields = pilot_state_fields(self.control.ros_pilot_state())
            self.sequence += 1
            message = PilotState(run_id=self.run_id, source="pilot", sequence=self.sequence, valid=True,
                                 revision=self.revision, **fields)
            message.header.stamp.sec, message.header.stamp.nanosec = wall_stamp()
            message.header.frame_id = "base_link"
            publisher.publish(message)

        node.create_subscription(VelocityCommand, CMD_TOPIC, receive, latest)
        node.create_timer(STATE_PERIOD_S, publish_state)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        self.control.ros_bridge_ready = True
        try:
            while not done.is_set() and context.ok():
                executor.spin_once(timeout_sec=0.1)
        finally:
            self.control.ros_bridge_ready = False
            executor.shutdown()
            node.destroy_node()
            context.try_shutdown()


def start(control, done, setting, *, revision="working-tree"):
    """Start the bridge thread for ``auto`` when ROS 2 and roboat_msgs import; return it or None."""
    if setting == "off":
        return None
    try:
        import rclpy  # noqa: F401
        import roboat_msgs.msg  # noqa: F401
    except ImportError as error:
        if setting == "on":
            raise RuntimeError("Source ROS 2 Jazzy and the roboat_msgs overlay for --ros-bridge on") from error
        LOG.info("ROS 2 command bridge is off: %s", error)
        return None
    bridge = PilotRosBridge(control, revision=revision)

    def worker():
        try:
            bridge.run(done)
        except Exception as error:  # A ROS failure must never take down the Pilot server.
            control.ros_bridge_ready = False
            LOG.warning("ROS 2 command bridge stopped: %s", error)

    thread = threading.Thread(target=worker, daemon=True, name="Pilot ROS 2 bridge")
    thread.start()
    return thread
