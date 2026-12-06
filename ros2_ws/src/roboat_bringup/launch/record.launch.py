"""Record named Roboat evidence and, optionally, sensor topics."""

from pathlib import Path
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from roboat.ros.bag_records import EVIDENCE_TOPICS
from roboat.ros.perception import TOPIC, load_perception_config


def _actions(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    use_sim = value("use_sim") == "true"
    topics = list(EVIDENCE_TOPICS)
    if use_sim:
        topics.append("/clock")
    if value("record_images") == "true":
        share = Path(get_package_share_directory("roboat_perception"))
        path = Path(value("perception_config") or share / "config/perception-ros.json")
        topics.extend(cam.topic for cam in load_perception_config(path, use_sim=use_sim).cameras)
    extra = shlex.split(value("extra_topics"))
    if any(TOPIC.fullmatch(topic) is None for topic in extra):
        raise RuntimeError("extra_topics must be a space-separated list of absolute ROS topic names.")
    topics.extend(extra)
    command = ["ros2", "bag", "record", "--output", value("output"), "--storage", value("storage_id"),
               "--disable-keyboard-controls"]
    if use_sim:
        command.append("--use-sim-time")
    command.extend(("--topics", *dict.fromkeys(topics)))
    return [ExecuteProcess(cmd=command, output="screen")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("output", description="New rosbag2 output directory."),
        DeclareLaunchArgument("storage_id", default_value="mcap", choices=["mcap", "sqlite3"]),
        DeclareLaunchArgument("use_sim", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("record_images", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("perception_config", default_value=""),
        DeclareLaunchArgument("extra_topics", default_value=""),
        OpaqueFunction(function=_actions),
    ])
