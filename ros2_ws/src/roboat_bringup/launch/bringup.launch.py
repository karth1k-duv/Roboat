"""Start the Roboat ROS graph in simulation or real sensor mode."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _include(package, filename, arguments):
    path = Path(get_package_share_directory(package)) / "launch" / filename
    include = IncludeLaunchDescription(AnyLaunchDescriptionSource(str(path)),
                                       launch_arguments=arguments.items())
    return GroupAction([include])


def _actions(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    use_sim = value("use_sim") == "true"
    drivers = ("zed_front", "zed_rear", "oak", "ouster", "boson")
    enabled = {driver for driver in drivers if value(f"enable_{driver}") == "true"}
    if use_sim and enabled:
        raise RuntimeError("Real sensor drivers require use_sim:=false.")
    values = {"run_id": value("run_id"), "revision": value("revision"),
              "config_dir": value("config_dir"), "state_dir": value("state_dir")}
    common = {"use_sim_time": use_sim,
              **{key: ParameterValue(param, value_type=str) for key, param in values.items() if param}}
    perception_params = common.copy()
    if value("perception_config"):
        perception_params["ros_config"] = ParameterValue(value("perception_config"), value_type=str)
    actions = [Node(package="roboat_perception", executable="perception",
                    parameters=[perception_params], output="screen")]

    # Optional executable contracts for the localization and autonomy packages.
    for component in ("localization", "autonomy"):
        if value(f"enable_{component}") == "true":
            actions.append(Node(package=f"roboat_{component}", executable=component,
                                parameters=[common], output="screen"))

    if {"zed_front", "zed_rear"} <= enabled and value("zed_front_serial") == value("zed_rear_serial"):
        raise RuntimeError("The two ZED cameras require distinct serial numbers.")
    for camera in ("zed_front", "zed_rear"):
        if camera in enabled:
            serial = value(f"{camera}_serial")
            if not serial.isascii() or not serial.isdecimal() or int(serial) <= 0:
                raise RuntimeError(f"Set {camera}_serial to the connected camera's serial.")
            actions.append(_include("zed_wrapper", "zed_camera.launch.py", {
                "camera_model": value("zed_model"), "camera_name": camera, "serial_number": serial,
                "publish_urdf": "false", "publish_tf": "false", "publish_map_tf": "false",
                "publish_imu_tf": "false", "enable_gnss": "false",
            }))
    if "oak" in enabled:
        actions.append(_include("depthai_ros_driver_v3", "driver.launch.py", {}))
    if "ouster" in enabled:
        hostname = value("ouster_hostname")
        if not hostname.strip():
            raise RuntimeError("Set ouster_hostname before enabling the Ouster driver.")
        actions.append(_include("ouster_ros", "sensor.launch.xml", {"sensor_hostname": hostname}))
    if "boson" in enabled:
        params = value("boson_params")
        if not params or not Path(params).is_file():
            raise RuntimeError("Set boson_params to a usb_cam parameter YAML for the Boson device.")
        actions.append(Node(package="usb_cam", executable="usb_cam_node_exe", name="boson",
                            namespace="roboat", parameters=[params], output="screen"))
    return actions


def generate_launch_description():
    toggles = ("localization", "autonomy", "zed_front", "zed_rear", "oak", "ouster", "boson")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim", default_value="true", choices=["true", "false"]),
        *(DeclareLaunchArgument(f"enable_{name}", default_value="false", choices=["true", "false"])
          for name in toggles),
        DeclareLaunchArgument("config_dir", default_value=""),
        DeclareLaunchArgument("state_dir", default_value=os.environ.get("STATE_DIRECTORY", "/var/lib/roboat-gcs")),
        DeclareLaunchArgument("perception_config", default_value=""),
        DeclareLaunchArgument("run_id", default_value="live"),
        DeclareLaunchArgument("revision", default_value=os.environ.get("ROBOAT_RELEASE") or "working-tree"),
        DeclareLaunchArgument("zed_model", default_value="zed2i", choices=["zed2", "zed2i"]),
        DeclareLaunchArgument("zed_front_serial", default_value=""),
        DeclareLaunchArgument("zed_rear_serial", default_value=""),
        DeclareLaunchArgument("ouster_hostname", default_value=""),
        DeclareLaunchArgument("boson_params", default_value=""),
        OpaqueFunction(function=_actions),
    ])
