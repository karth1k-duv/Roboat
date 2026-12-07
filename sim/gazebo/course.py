"""Generate a self-contained Roboat model and practice world for Gazebo Harmonic."""
from __future__ import annotations

import argparse
from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
import random
import re
import xml.etree.ElementTree as ET

from roboat.core.mounts import REPO_DEFAULT, load_config as load_mounts
from roboat.simulation.gazebo_bridge import CONTACT_TOPIC, GPS_TOPIC, POSE_TOPIC, THRUSTERS, ZEDS, image_topic, imu_topic

ASSETS = Path(__file__).resolve().parent
CONFIG = ASSETS.parents[1] / "config"
HULL_COLLISION = "body_collision"
DEFAULT_COURSE = CONFIG / "course-gazebo-practice.json"
DEFAULT_VEHICLE = CONFIG / "course-gazebo-vehicle.json"
WAVE_TOPIC = "/vrx/wavefield/parameters"
WORLD_NAME = "roboat_practice"
COLORS = {"red": "1 0.04 0.03 1", "green": "0.02 0.8 0.1 1", "yellow": "1 0.82 0.02 1",
          "orange": "1 0.32 0.03 1", "blue": "0.03 0.18 0.9 1", "purple": "0.55 0.05 0.8 1"}


def number(value, label, low, high):
    if type(value) not in (int, float) or not low <= value <= high:
        raise ValueError(f"{label} must be between {low} and {high}")
    return value


def vector(values, label, bounds):
    if not isinstance(values, list) or len(values) != len(bounds):
        raise ValueError(f"{label} must have {len(bounds)} components")
    return tuple(number(value, label, *limits) for value, limits in zip(values, bounds))


def load_json(path):
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict) or type(data.get("schema_version")) is not int or data["schema_version"] != 1:
        raise ValueError(f"{path} needs schema_version 1")
    return data


@dataclass(frozen=True)
class Buoy:
    id: str
    color: str
    east_m: float
    north_m: float
    pass_side: str | None = None


@dataclass(frozen=True)
class Course:
    course_id: str
    origin_wgs84: tuple[float, float, float]
    spawn_enu: tuple[float, float, float]  # east, north, yaw in degrees
    buoy_radius_m: float
    buoy_height_m: float
    buoy_jitter_m: float
    wave_gain: float
    wave_period_s: float
    wave_direction_rad: float
    wind_mean_mps: float
    wind_direction_deg: float
    minimum_clearance_m: float
    startup_timeout_s: float
    run_timeout_s: float
    max_pose_gap_s: float
    gate: tuple[Buoy, Buoy]
    slalom: tuple[Buoy, ...]

    @property
    def buoys(self):
        return self.gate + self.slalom


def load_course(path=DEFAULT_COURSE):
    data = load_json(path)

    def buoy(item, slalom=False):
        if not isinstance(item, dict):
            raise ValueError("Each buoy must be an object")
        name, color, side = item.get("id"), item.get("color"), item.get("pass_side")
        if not isinstance(name, str) or not re.fullmatch(r"[a-z][a-z0-9_]{0,31}", name):
            raise ValueError("Buoy IDs must be safe SDF entity names")
        if not isinstance(color, str) or color not in COLORS:
            raise ValueError("Unsupported buoy color")
        if (slalom and side not in ("port", "starboard")) or (not slalom and side is not None):
            raise ValueError("Slalom buoys require a vessel pass_side of port or starboard")
        return Buoy(name, color, number(item.get("east_m"), "east_m", -500, 500),
                    number(item.get("north_m"), "north_m", -500, 500), side)

    gate, slalom = data.get("gate"), data.get("slalom")
    if not isinstance(gate, dict) or set(gate) != {"port", "starboard"}:
        raise ValueError("Gate needs port and starboard markers")
    if not isinstance(slalom, list) or not 1 <= len(slalom) <= 100:
        raise ValueError("Expected 1 to 100 ordered slalom markers")
    gate = buoy(gate["port"]), buoy(gate["starboard"])
    slalom = tuple(buoy(item, slalom=True) for item in slalom)
    ids = {item.id for item in gate + slalom}
    if len(ids) != len(gate + slalom) or ids & {"water_surface", "roboat"}:
        raise ValueError("Buoy IDs must be unique and distinct from world models")
    course_id = data.get("course_id")
    if not isinstance(course_id, str) or not re.fullmatch(r"[a-z0-9][a-z0-9_-]{0,63}", course_id):
        raise ValueError("Expected a safe course_id")
    ranges = {"buoy_radius_m": (0.01, 5), "buoy_height_m": (0.05, 10), "buoy_jitter_m": (0, 10),
              "wave_gain": (0, 1), "wave_period_s": (0.1, 60), "wave_direction_rad": (-math.tau, math.tau),
              "wind_mean_mps": (0, 25), "wind_direction_deg": (0, 360), "minimum_clearance_m": (0, 10),
              "startup_timeout_s": (1, 600), "run_timeout_s": (1, 3600), "max_pose_gap_s": (0.01, 2)}
    course = Course(course_id, vector(data.get("origin_wgs84"), "origin_wgs84", ((-85, 85), (-180, 180), (-100, 3000))),
                    vector(data.get("spawn_enu"), "spawn_enu", ((-500, 500), (-500, 500), (-180, 180))),
                    gate=gate, slalom=slalom, **{key: number(data.get(key), key, *bounds)
                                                 for key, bounds in ranges.items()})
    for index, a in enumerate(course.buoys):
        for b in course.buoys[index + 1:]:
            if math.hypot(a.east_m - b.east_m, a.north_m - b.north_m) <= (
                    2 * course.buoy_radius_m + 2 * math.sqrt(2) * course.buoy_jitter_m):
                raise ValueError(f"Buoys {a.id} and {b.id} may overlap")
    return course


def layout(course: Course, seed=None) -> Course:
    if seed is None:
        return course
    if type(seed) is not int or not 0 <= seed < 2**31 - 1:
        raise ValueError("Seed must be a nonnegative 31-bit integer below 2147483647")
    rng = random.Random(seed)

    def move(buoy):
        offset = course.buoy_jitter_m
        return replace(buoy, east_m=buoy.east_m + rng.uniform(-offset, offset),
                       north_m=buoy.north_m + rng.uniform(-offset, offset))

    return replace(course, gate=tuple(map(move, course.gate)), slalom=tuple(map(move, course.slalom)))


@dataclass(frozen=True)
class Vehicle:
    length_m: float
    beam_m: float
    hull_mass_kg: float
    hull_depth_m: float
    fluid_density_kg_m3: float
    linear_drag: float
    angular_drag: float
    force_limits_n: tuple[float, ...]
    thruster_offsets_m: tuple[tuple[float, float, float], ...]
    stereo_baseline_m: float
    camera_size_px: tuple[int, int]
    camera_rate_hz: float
    zed_horizontal_fov_deg: float
    oak_horizontal_fov_deg: float
    view_horizontal_fov_deg: float
    view_pose: tuple[float, ...]
    camera_clip_m: tuple[float, float]
    imu_rate_hz: float
    gyro_noise_dps: float
    gyro_bias_sigma_dps: float
    pose_rate_hz: float
    gps_rate_hz: float
    physics_step_s: float
    command_timeout_s: float
    link_timeout_s: float
    max_command_age_s: float
    clock_tolerance_s: float
    watchdog_hz: float

    @property
    def deck_height_m(self):
        return self.hull_depth_m - self.hull_mass_kg / (self.fluid_density_kg_m3 * self.length_m * self.beam_m)

    @property
    def partial_mass_kg(self):
        """The mass VRX's PolyhedraBuoyancyDrag scales its drag by: hull mass times the submerged fraction."""
        volume = self.length_m * self.beam_m * self.hull_depth_m
        return self.hull_mass_kg * (self.hull_mass_kg / self.fluid_density_kg_m3) / volume

    @property
    def surge_time_constant_s(self):
        """How fast the hull settles to a new speed: mass over the linear drag coefficient."""
        return self.hull_mass_kg / (self.linear_drag * self.partial_mass_kg)

    @property
    def yaw_time_constant_s(self):
        """How fast the hull settles to a new turn rate: yaw inertia over the angular drag coefficient."""
        izz = self.hull_mass_kg * (self.length_m ** 2 + self.beam_m ** 2) / 12
        mean_side = (self.length_m + self.beam_m + self.hull_depth_m) / 3
        return izz / (self.partial_mass_kg * self.angular_drag * mean_side ** 2)


def load_vehicle(path=DEFAULT_VEHICLE):
    data = load_json(path)
    hull = json.loads((CONFIG / "roboat-hull-reported.json").read_text(encoding="utf-8-sig"))
    sizes = vector(data.get("camera_size_px"), "camera_size_px", ((16, 1920), (16, 1080)))
    if not all(type(size) is int for size in sizes):
        raise ValueError("Camera dimensions must be integers")
    clips = vector(data.get("camera_clip_m"), "camera_clip_m", ((0.001, 5), (5, 1000)))
    limits, offsets = data.get("thruster_max_n"), data.get("thruster_offsets_m")
    if any(not isinstance(group, dict) or set(group) != set(THRUSTERS) for group in (limits, offsets)):
        raise ValueError("Expected all four named thruster force limits and offsets")
    ranges = {"hull_mass_kg": (1, 500), "hull_depth_m": (0.1, 1), "fluid_density_kg_m3": (900, 1200),
              "linear_drag": (0, 1000), "angular_drag": (0, 1000), "stereo_baseline_m": (0.01, 0.5),
              "camera_rate_hz": (1, 60), "zed_horizontal_fov_deg": (10, 155), "oak_horizontal_fov_deg": (10, 155),
              "view_horizontal_fov_deg": (10, 155), "imu_rate_hz": (1, 1000), "gyro_noise_dps": (0, 5), "gyro_bias_sigma_dps": (0, 2),
              "pose_rate_hz": (1, 250),
              "gps_rate_hz": (1, 100), "physics_step_s": (0.001, 0.02), "command_timeout_s": (0.05, 0.35),
              "link_timeout_s": (0.1, 2), "max_command_age_s": (0.01, 0.35), "clock_tolerance_s": (0, 0.1),
              "watchdog_hz": (10, 100)}
    vehicle = Vehicle(number(hull.get("length_m"), "hull length", 0.5, 5),
                      number(hull.get("beam_m"), "hull beam", 0.2, 3),
                      force_limits_n=tuple(number(limits[name], name, 1, 1000) for name in THRUSTERS),
                      thruster_offsets_m=tuple(vector(offsets[name], name, ((-3, 3), (-2, 2), (-2, 0)))
                                               for name in THRUSTERS),
                      camera_size_px=sizes, camera_clip_m=clips,
                      view_pose=vector(data.get("view_pose"), "view_pose", ((-20, 20),) * 3 + ((-math.pi, math.pi),) * 3),
                      **{key: number(data.get(key), key, *bounds) for key, bounds in ranges.items()})
    if (clips[0] >= clips[1] or vehicle.deck_height_m <= 0
            or vehicle.max_command_age_s > vehicle.command_timeout_s
            or 1 / vehicle.watchdog_hz >= vehicle.command_timeout_s
            or max(vehicle.imu_rate_hz, vehicle.pose_rate_hz, vehicle.camera_rate_hz, vehicle.gps_rate_hz)
            * vehicle.physics_step_s > 1):
        raise ValueError("Vehicle clipping, flotation, watchdog or sensor rate is inconsistent")
    return vehicle


def tag(parent, element_name, value=None, **attributes):
    element = ET.SubElement(parent, element_name, attributes)
    if value is not None:
        element.text = str(value)
    return element


def values(numbers):
    return " ".join(f"{value:.12g}" for value in numbers)


def sensor(link, name, kind, pose, topic, rate, *, relative_to=None):
    element = tag(link, "sensor", name=name, type=kind)
    tag(element, "pose", values(pose), **({"relative_to": relative_to} if relative_to else {}))
    tag(element, "topic", topic)
    tag(element, "always_on", "true")
    tag(element, "update_rate", rate)
    return element


def camera(link, name, topic, vehicle, fov, pose, *, relative_to=None):
    element = sensor(link, name, "camera", pose, topic, vehicle.camera_rate_hz, relative_to=relative_to)
    optics = tag(element, "camera")
    tag(optics, "horizontal_fov", math.radians(fov))
    image = tag(optics, "image")
    tag(image, "width", vehicle.camera_size_px[0])
    tag(image, "height", vehicle.camera_size_px[1])
    tag(image, "format", "R8G8B8")
    clip = tag(optics, "clip")
    tag(clip, "near", vehicle.camera_clip_m[0])
    tag(clip, "far", vehicle.camera_clip_m[1])


def body(link, kind, dimensions, rgba=None, pose=None):
    # SDF requires unique names among a link's children, across collisions, visuals and sensors.
    element = tag(link, "visual", name="body_visual") if rgba else tag(link, "collision", name=HULL_COLLISION)
    if pose:
        tag(element, "pose", values(pose))
    shape = tag(tag(element, "geometry"), kind)
    for key, value in dimensions.items():
        tag(shape, key, value)
    if rgba:
        material = tag(element, "material")
        tag(material, "ambient", rgba)
        tag(material, "diffuse", rgba)


def propeller(model, name, offset, limit):
    link = tag(model, "link", name=f"{name}_propeller")
    tag(link, "pose", values((*offset, 0, 0, 0)))
    inertia = tag(link, "inertial")
    tag(inertia, "mass", 0.1)
    moments = tag(inertia, "inertia")
    for axis in ("ixx", "iyy", "izz"):
        tag(moments, axis, 0.001)
    joint = tag(model, "joint", name=f"{name}_joint", type="revolute")
    tag(joint, "parent", "base_link")
    tag(joint, "child", f"{name}_propeller")
    tag(tag(joint, "axis"), "xyz", "1 0 0")
    plugin = tag(model, "plugin", name="gz::sim::systems::Thruster", filename="gz-sim-thruster-system")
    tag(plugin, "joint_name", f"{name}_joint")
    tag(plugin, "min_thrust_cmd", -limit)
    tag(plugin, "max_thrust_cmd", limit)


def make_model(vehicle: Vehicle, mounts_path=REPO_DEFAULT):
    mounts = load_mounts(mounts_path).mounts
    root = ET.Element("sdf", version="1.9")
    model = tag(root, "model", name="roboat")
    link = tag(model, "link", name="base_link")
    l, b, h = vehicle.length_m, vehicle.beam_m, vehicle.hull_depth_m
    mass = vehicle.hull_mass_kg
    center = (0, 0, -h / 2, 0, 0, 0)
    inertial = tag(link, "inertial")
    tag(inertial, "pose", values(center))
    tag(inertial, "mass", mass)
    moments = tag(inertial, "inertia")
    for key, squares in (("ixx", b*b + h*h), ("iyy", l*l + h*h), ("izz", l*l + b*b)):
        tag(moments, key, mass * squares / 12)
    dimensions = {"size": values((l, b, h))}
    body(link, "box", dimensions, pose=center)
    body(link, "box", dimensions, "0.26 0.27 0.28 1", center)
    for name in (*ZEDS, "oak", "gps"):
        frame = tag(model, "frame", name=f"{name}_mount", attached_to="base_link")
        mount = mounts[name]
        tag(frame, "pose", values((*mount.position_m, *mount.rpy_rad)))
    frame = tag(model, "frame", name="lidar_placeholder", attached_to="base_link")
    tag(frame, "pose", "0 0 0 0 0 0")
    zero = (0,) * 6
    for name in ZEDS:
        frame_name = f"{name}_mount"
        camera(link, f"{name}_left", image_topic(name, "left"), vehicle, vehicle.zed_horizontal_fov_deg, zero,
               relative_to=frame_name)
        camera(link, f"{name}_right", image_topic(name, "right"), vehicle, vehicle.zed_horizontal_fov_deg,
               (0, -vehicle.stereo_baseline_m, 0, 0, 0, 0), relative_to=frame_name)
        imu = sensor(link, f"{name}_imu", "imu", zero, imu_topic(name), vehicle.imu_rate_hz,
                     relative_to=frame_name)
        # Yaw-rate noise and a constant bias drawn at start, so the estimator meets a real gyro's errors.
        noise = tag(tag(tag(tag(imu, "imu"), "angular_velocity"), "z"), "noise", type="gaussian")
        tag(noise, "mean", 0)
        tag(noise, "stddev", math.radians(vehicle.gyro_noise_dps))
        tag(noise, "bias_mean", 0)
        tag(noise, "bias_stddev", math.radians(vehicle.gyro_bias_sigma_dps))
    camera(link, "oak", image_topic("oak"), vehicle, vehicle.oak_horizontal_fov_deg, zero,
           relative_to="oak_mount")
    camera(link, "gazebo_view", image_topic("gazebo_view"), vehicle, vehicle.view_horizontal_fov_deg, vehicle.view_pose)
    nav = sensor(link, "gps", "navsat", zero, GPS_TOPIC, vehicle.gps_rate_hz, relative_to="gps_mount")
    tag(nav, "navsat")
    contacts = tag(link, "sensor", name="hull_contact", type="contact")
    tag(contacts, "topic", CONTACT_TOPIC)
    contact = tag(contacts, "contact")
    tag(contact, "collision", HULL_COLLISION)
    tag(contact, "topic", CONTACT_TOPIC)
    for name, offset, limit in zip(THRUSTERS, vehicle.thruster_offsets_m, vehicle.force_limits_n, strict=True):
        propeller(model, name, offset, limit)
    plugin = tag(model, "plugin", name="gz::sim::systems::OdometryPublisher", filename="gz-sim-odometry-publisher-system")
    tag(plugin, "odom_topic", POSE_TOPIC)
    tag(plugin, "odom_publish_frequency", vehicle.pose_rate_hz)
    tag(plugin, "dimensions", 3)
    plugin = tag(model, "plugin", name="vrx::PolyhedraBuoyancyDrag", filename="libPolyhedraBuoyancyDrag.so")
    tag(plugin, "fluid_density", vehicle.fluid_density_kg_m3)
    tag(plugin, "fluid_level", 0)
    tag(plugin, "linear_drag", vehicle.linear_drag)
    tag(plugin, "angular_drag", vehicle.angular_drag)
    buoyancy = tag(plugin, "buoyancy", name="hull_displacement")
    tag(buoyancy, "link_name", "base_link")
    tag(buoyancy, "pose", values(center))
    tag(tag(tag(buoyancy, "geometry"), "box"), "size", dimensions["size"])
    tag(tag(plugin, "wavefield"), "topic", WAVE_TOPIC)
    return root


def make_world(course: Course, vehicle: Vehicle, *, seed=None, mounts_path=REPO_DEFAULT):
    root = ET.parse(ASSETS / "worlds" / "practice.sdf").getroot()
    world = root.find("world")
    world.find("physics/max_step_size").text = str(vehicle.physics_step_s)
    spherical = tag(world, "spherical_coordinates")
    tag(spherical, "surface_model", "EARTH_WGS84")
    tag(spherical, "world_frame_orientation", "ENU")
    for field, value in zip(("latitude_deg", "longitude_deg", "elevation"), course.origin_wgs84):
        tag(spherical, field, value)
    tag(spherical, "heading_deg", 0)
    wind = world.find("plugin[@name='vrx::USVWind']")
    wind.find("wind_mean_velocity").text = str(course.wind_mean_mps)
    wind.find("wind_direction").text = str(course.wind_direction_deg)
    wind.find("random_seed").text = str(1 if seed is None else seed + 1)
    publisher = world.find("plugin[@name='vrx::PublisherPlugin']")
    wave = tag(publisher, "message", type="gz.msgs.Param", topic=WAVE_TOPIC, every="2.0")
    params = {"direction": course.wave_direction_rad, "gain": course.wave_gain,
              "period": course.wave_period_s, "steepness": 0}
    wave.text = "\n" + "\n".join(f'params {{ key: "{key}" value {{ type: DOUBLE double_value: {value} }} }}'
                                   for key, value in params.items()) + "\n"
    model = make_model(vehicle, mounts_path).find("model")
    x, y, yaw = course.spawn_enu
    tag(model, "pose", values((x, y, vehicle.deck_height_m, 0, 0, math.radians(yaw))))
    world.append(model)
    for buoy in course.buoys:
        marker = tag(world, "model", name=buoy.id)
        tag(marker, "static", "true")
        # Keep enough of the collision cylinder below water to meet the hull.
        tag(marker, "pose", values((buoy.east_m, buoy.north_m,
                                    (course.buoy_height_m - vehicle.hull_depth_m) / 2, 0, 0, 0)))
        link = tag(marker, "link", name="marker")
        size = {"radius": course.buoy_radius_m, "length": course.buoy_height_m + vehicle.hull_depth_m}
        body(link, "cylinder", size)
        body(link, "cylinder", size, COLORS[buoy.color])
    return root


def write_sdf(path, root):
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def write_calibration(path, vehicle):
    # The legacy reader scales a ZED VGA section from 672x376 to the image size.
    w, h = vehicle.camera_size_px
    f = w / (2 * math.tan(math.radians(vehicle.zed_horizontal_fov_deg) / 2))
    keys = f"fx={f * 672 / w}\nfy={f * 376 / h}\ncx=336\ncy=188\n"
    path.write_text(f"[STEREO]\nBaseline={1000 * vehicle.stereo_baseline_m}\n"
                    f"[LEFT_CAM_VGA]\n{keys}[RIGHT_CAM_VGA]\n{keys}", encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--course", type=Path, default=DEFAULT_COURSE)
    parser.add_argument("--vehicle", type=Path, default=DEFAULT_VEHICLE)
    parser.add_argument("--mounts", type=Path, default=REPO_DEFAULT)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--model-only", action="store_true")
    args = parser.parse_args(argv)
    try:
        vehicle = load_vehicle(args.vehicle)
        if args.model_only:
            root = make_model(vehicle, args.mounts)
        else:
            root = make_world(layout(load_course(args.course), args.seed), vehicle,
                              seed=args.seed, mounts_path=args.mounts)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        write_sdf(args.output, root)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
