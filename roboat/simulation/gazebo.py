"""Start Roboat in VRX or connect its file bridge to a remote Gazebo host."""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import ipaddress
import json
import logging
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time
from uuid import uuid4

from roboat.core.mounts import REPO_DEFAULT
from roboat.simulation import gazebo_bridge as bridge
from sim.gazebo.course import (
    DEFAULT_COURSE, DEFAULT_VEHICLE, WORLD_NAME, layout, load_course, load_vehicle,
    make_world, write_calibration, write_sdf,
)

DEFAULT_OUTPUT = Path(tempfile.gettempdir()) / "roboat-gazebo"
MODULE = "roboat.simulation.gazebo"


def ros_bridge_config():
    def channel(topic, ros_type, gz_type, *, direction="GZ_TO_ROS", gz_topic=None, queue=1, qos=None):
        entry = {"ros_topic_name": topic, "gz_topic_name": gz_topic or topic,
                 "ros_type_name": ros_type, "gz_type_name": f"gz.msgs.{gz_type}",
                 "direction": direction, "subscriber_queue": queue, "publisher_queue": queue}
        if qos:
            entry["qos_profile"] = qos
        return entry

    channels = [
        channel(bridge.CLOCK_TOPIC, "rosgraph_msgs/msg/Clock", "Clock",
                gz_topic=f"/world/{WORLD_NAME}/clock", qos="CLOCK"),
        channel(bridge.POSE_TOPIC, "nav_msgs/msg/Odometry", "Odometry", qos="SENSOR_DATA"),
        channel(bridge.GPS_TOPIC, "sensor_msgs/msg/NavSatFix", "NavSat", qos="SENSOR_DATA"),
        channel(bridge.CONTACT_TOPIC, "ros_gz_interfaces/msg/Contacts", "Contacts", queue=32),
    ]
    for camera in bridge.ZEDS:
        channels.append(channel(bridge.imu_topic(camera), "sensor_msgs/msg/Imu", "IMU", qos="SENSOR_DATA"))
        for eye in ("left", "right"):
            channels.append(channel(bridge.image_topic(camera, eye), "sensor_msgs/msg/Image", "Image",
                                    qos="SENSOR_DATA"))
    for camera in bridge.MONO_CAMERAS:
        channels.append(channel(bridge.image_topic(camera), "sensor_msgs/msg/Image", "Image", qos="SENSOR_DATA"))
    for name in bridge.THRUSTERS:
        channels.append(channel(bridge.thrust_topic(name), "std_msgs/msg/Float64", "Double",
                                direction="ROS_TO_GZ"))
    return channels


def peer_environment(host, environ=None):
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


def start_process(command, env):
    # Gazebo and ros2 run can spawn their actual worker in a child process.
    return subprocess.Popen(command, env=env, start_new_session=(os.name == "posix"))


def stop_process(process):
    try:
        if os.name == "posix":
            os.killpg(process.pid, signal.SIGTERM)
        elif process.poll() is None:
            process.terminate()
        process.wait(timeout=3)
    except ProcessLookupError:
        pass
    except subprocess.TimeoutExpired:
        if os.name == "posix":
            os.killpg(process.pid, signal.SIGKILL)
        else:
            process.kill()
        process.wait()


def bridge_command(action, args):
    return [sys.executable, "-m", MODULE, action, "--vehicle", str(args.vehicle),
            "--output-dir", str(args.output_dir), "--revision", args.revision]


@contextmanager
def launch(args, course, vehicle, env):
    args.output_dir.mkdir(parents=True, exist_ok=True)
    children = []
    with tempfile.TemporaryDirectory(prefix="roboat-vrx-") as directory:
        work = Path(directory)
        try:
            if args.gazebo_host == "local":
                world = work / "practice.sdf"
                write_sdf(world, make_world(course, vehicle, seed=args.seed, mounts_path=args.mounts))
                mapping = work / "bridge.yaml"
                mapping.write_text(json.dumps(ros_bridge_config()), encoding="utf-8")
                local = {**env, "GZ_PARTITION": env.get("GZ_PARTITION") or f"roboat_{uuid4().hex}"}
                command = ["gz", "sim", "--force-version", "8", "-r"]
                if args.headless:
                    command.extend(["-s", "--headless-rendering"])
                if args.seed is not None:
                    command.extend(["--seed", str(args.seed)])
                children.append(start_process([*command, str(world)], local))
                children.append(start_process(["ros2", "run", "ros_gz_bridge", "parameter_bridge",
                                               "--ros-args", "-p", f"config_file:={mapping}"], local))
                children.append(start_process(bridge_command("_host", args), local))
            if not args.host_only:
                client_command = bridge_command("_client", args)
                if args.oak_jpeg or args.perception:
                    client_command.append("--oak-jpeg")
                children.append(start_process(client_command, env))
            if args.perception:
                calibration = args.output_dir / "sim-zed.conf"
                write_calibration(calibration, vehicle)
                # Let the owner select the exact same copied mounts on both hosts.
                command = [sys.executable, "-m", "roboat.perception.live",
                           "--frames", str(args.output_dir / "frames"),
                           "--oak-preview", str(args.output_dir / "frames" / "oak.jpg"),
                           "--oak-hfov-deg", str(vehicle.oak_horizontal_fov_deg),
                           "--deck-above-water-m", str(vehicle.deck_height_m),
                           "--mounts", str(args.mounts),
                           "--revision", args.revision,
                           "--output", str(args.output_dir / "boat-map.jsonl")]
                for camera in bridge.ZEDS:
                    command.extend(["--zed-calibration", f"{camera}={calibration}"])
                children.append(start_process(command, env))
            yield children
        finally:
            for process in reversed(children):
                stop_process(process)


def check_children(children):
    for child in children:
        code = child.poll()
        if code is not None:
            raise RuntimeError(f"{child.args[0]} process exited with status {code}")


def parse_args(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0].startswith("-"):
        argv.insert(0, "run")
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--vehicle", type=Path, default=DEFAULT_VEHICLE)
    common.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
    common.add_argument("--revision", default=os.environ.get("ROBOAT_RELEASE") or "working-tree")
    world = argparse.ArgumentParser(add_help=False, parents=[common])
    world.add_argument("--course", type=Path, default=DEFAULT_COURSE)
    world.add_argument("--mounts", type=Path, default=REPO_DEFAULT)
    world.add_argument("--seed", type=int)
    world.add_argument("--perception", action="store_true")
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    run = modes.add_parser("run", parents=[world])
    run.add_argument("--headless", action="store_true")
    run.add_argument("--gazebo-host", default=os.environ.get("ROBOAT_GAZEBO_HOST", "local"))
    run.add_argument("--host-only", action="store_true", help="start world and command watchdog for a remote client")
    run.add_argument("--oak-jpeg", action="store_true")
    accept = modes.add_parser("accept", parents=[world])
    accept.add_argument("--runs", type=int, default=1)
    accept.add_argument("--driver", required=True, metavar="MODULE:FACTORY")
    modes.add_parser("_host", parents=[common])
    modes.add_parser("_client", parents=[common]).add_argument("--oak-jpeg", action="store_true")
    args = parser.parse_args(argv)
    if not args.revision.strip():
        parser.error("--revision must be nonempty")
    if args.mode == "run":
        if args.host_only and (args.gazebo_host != "local" or args.perception or args.oak_jpeg):
            parser.error("--host-only requires a local world and no local camera/perception consumers")
        if args.gazebo_host != "local" and (args.headless or args.seed is not None):
            parser.error("Select --headless and --seed on the Gazebo host")
    return args


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main(argv=None):
    args = parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    signal.signal(signal.SIGTERM, _interrupt)
    try:
        vehicle = load_vehicle(args.vehicle)
        if args.mode == "_host":
            bridge.run_host(vehicle)
        elif args.mode == "_client":
            bridge.run_client(vehicle, args.output_dir, args.revision, oak_jpeg=args.oak_jpeg)
        elif args.mode == "accept":
            from sim.gazebo.acceptance import run_acceptance
            return run_acceptance(args, vehicle)
        else:
            env = peer_environment(args.gazebo_host)
            course = layout(load_course(args.course), args.seed) if args.gazebo_host == "local" else None
            if args.gazebo_host != "local":
                logging.info("Waiting for Gazebo at ROS peer %s", args.gazebo_host)
            with launch(args, course, vehicle, env) as children:
                while True:
                    check_children(children)
                    time.sleep(0.2)
    except KeyboardInterrupt:
        return 130
    except (ImportError, OSError, ValueError, RuntimeError) as exc:
        logging.error("%s", exc)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
