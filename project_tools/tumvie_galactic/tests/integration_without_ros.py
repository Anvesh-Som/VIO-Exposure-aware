"""Exercise conversion using an independent Galactic CDR serializer when ROS is unavailable.

Test adapter only. Production conversion always uses native rosbag2_py in Docker.
Requires rosbags==0.9.23. This does not test ROS middleware or the native writer.
Usage: python3 tests/integration_without_ros.py --input DATA --output NEW --sequence mocap-6dof
"""
import importlib.util
import sys
import types
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
store = get_typestore(Stores.ROS2_GALACTIC)
T = store.types


class Image:
    __msgtype__ = "sensor_msgs/msg/Image"
    def __init__(self):
        self.header = NS(stamp=NS(sec=0, nanosec=0), frame_id="")


class Imu:
    __msgtype__ = "sensor_msgs/msg/Imu"
    def __init__(self):
        self.header = NS(stamp=NS(sec=0, nanosec=0), frame_id="")
        self.orientation = NS(x=0., y=0., z=0., w=0.)
        self.orientation_covariance = [0.] * 9
        self.angular_velocity = NS(x=0., y=0., z=0.)
        self.linear_acceleration = NS(x=0., y=0., z=0.)


def serialize_message(m):
    stamp = T["builtin_interfaces/msg/Time"](m.header.stamp.sec, m.header.stamp.nanosec)
    h = T["std_msgs/msg/Header"](stamp, m.header.frame_id)
    if m.__msgtype__ == "sensor_msgs/msg/Image":
        actual = T[m.__msgtype__](h, m.height, m.width, m.encoding, m.is_bigendian, m.step,
                                  np.frombuffer(m.data, dtype=np.uint8))
    else:
        q = m.orientation
        w = m.angular_velocity
        a = m.linear_acceleration
        actual = T[m.__msgtype__](h, T["geometry_msgs/msg/Quaternion"](q.x, q.y, q.z, q.w),
                                  np.array(m.orientation_covariance),
                                  T["geometry_msgs/msg/Vector3"](w.x, w.y, w.z), np.zeros(9),
                                  T["geometry_msgs/msg/Vector3"](a.x, a.y, a.z), np.zeros(9))
    return bytes(store.serialize_cdr(actual, m.__msgtype__))


class SequentialWriter:
    def open(self, storage, converter):
        assert storage.storage_id == "sqlite3"
        self.writer = Writer(storage.uri)
        self.writer.open()
        self.connections = {}
    def create_topic(self, meta):
        self.connections[meta.name] = self.writer.add_connection(meta.name, meta.type, typestore=store)
    def write(self, topic, data, t):
        self.writer.write(self.connections[topic], t, data)
    def __del__(self):
        if hasattr(self, "writer"):
            self.writer.close()


sys.modules["rosbag2_py"] = NS(SequentialWriter=SequentialWriter, StorageOptions=NS, ConverterOptions=lambda *a: a,
                              TopicMetadata=NS)
sys.modules["rclpy"] = types.ModuleType("rclpy")
sys.modules["rclpy.serialization"] = NS(serialize_message=serialize_message,
    deserialize_message=lambda data, kind: store.deserialize_cdr(data, kind.__msgtype__))
sys.modules["sensor_msgs"] = types.ModuleType("sensor_msgs")
sys.modules["sensor_msgs.msg"] = NS(Image=Image, Imu=Imu)

import convert_tumvie
if convert_tumvie.main() != 0:
    raise SystemExit(1)
output = Path(sys.argv[sys.argv.index("--output") + 1])
import verify_conversion
sys.argv = ["verify_conversion.py", str(output)]
verify_conversion.main()
