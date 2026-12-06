"""ROS type support and CDR serialization for the offline bag converter."""

from rclpy.serialization import deserialize_message as deserialize, serialize_message as serialize
from rosidl_runtime_py.utilities import get_message as message_class
