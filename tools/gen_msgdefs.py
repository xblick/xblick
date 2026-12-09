"""Generates ``src/xblick/msgdefs.py``: the ROS 2 message definitions (``ros2msg``, as rosbag2 writes them into
MCAP schemas) of the ROS types Durchblick carries, so that its recordings open in ``ros2 bag``, Foxglove and other MCAP
readers. Run again when a ROS type is added to the protocol table (cpp/include/xblick/protocol.hpp).

The definitions come from rosbags' type store of ROS 2 Jazzy; vision_msgs (not in it) from a checkout of
ros-perception/vision_msgs (branch ros2, version 4.x); moveit_msgs/RobotState with the types it needs
(AttachedCollisionObject, CollisionObject) from a checkout of moveit/moveit_msgs (branch ros2) and
object_recognition_msgs/ObjectType from one of wg-perception/object_recognition_msgs (branch ros2). Each type is
checked against Durchblick's own CDR: an example message serialized by ``xblick.msg`` must deserialize with the
definition.

    uv venv /tmp/gen && uv pip install -p /tmp/gen rosbags && uv pip install -p /tmp/gen -e .
    /tmp/gen/bin/python tools/gen_msgdefs.py <vision_msgs> <moveit_msgs> <object_recognition_msgs> \
        > src/xblick/msgdefs.py
"""

import sys
from pathlib import Path

import numpy as np

from rosbags.typesys import Stores, get_types_from_msg, get_typestore

from xblick import msg
from xblick._core import protocol

STORE = Stores.ROS2_JAZZY

# xblick_msgs: our own types (docs/project/one-wire-format-spec.md, sections 7.1 and 8), the source of their MCAP
# schemas and of their type hashes (ros.TYPE_HASHES); a new field goes only at the end of the outermost message
XBLICK_MSGS = {
    "xblick_msgs/msg/ShmImage": (
        "std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\nuint8 is_bigendian\nuint32 step\n"
        "string host\nstring segment\nuint32 slot\nuint64 seq\n"),
    "xblick_msgs/msg/CudaImage": (
        "std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\nuint8 is_bigendian\nuint32 step\n"
        "string host\nstring endpoint\nstring device_uuid\nuint32 slot\nuint64 seq\n"),
    "xblick_msgs/msg/ShmPointCloud2": (
        "std_msgs/Header header\nuint32 height\nuint32 width\nsensor_msgs/PointField[] fields\nbool is_bigendian\n"
        "uint32 point_step\nuint32 row_step\nbool is_dense\nstring host\nstring segment\nuint32 slot\nuint64 seq\n"),
    "xblick_msgs/msg/CudaPointCloud2": (
        "std_msgs/Header header\nuint32 height\nuint32 width\nsensor_msgs/PointField[] fields\nbool is_bigendian\n"
        "uint32 point_step\nuint32 row_step\nbool is_dense\nstring host\nstring endpoint\nstring device_uuid\n"
        "uint32 slot\nuint64 seq\n"),
    "xblick_msgs/msg/CompressedPointCloud2": (
        "std_msgs/Header header\nuint32 height\nuint32 width\nsensor_msgs/PointField[] fields\nuint32 point_step\n"
        "bool is_dense\nstring rays\nfloat64 range_step\nstring range_format\nuint8[] range\nstring color_format\n"
        "uint8[] color\n"),
    "xblick_msgs/msg/Rays": "string id\nuint32 height\nuint32 width\nuint8[] directions\n",
}
# service_msgs/msg/ServiceEventInfo (ROS 2 Lyrical, comments left out): every service type's hash uses it
SERVICE_EVENT_INFO = 'uint8 REQUEST_SENT = 0\nuint8 REQUEST_RECEIVED = 1\nuint8 RESPONSE_SENT = 2\nuint8 RESPONSE_RECEIVED = 3\nuint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number\n'
# controller_manager_msgs (ros-controls, as xblick.msg reads and writes them; not in rosbags' store): the types its
# services use, and (request, response) of each service; the source of their type hashes
CONTROLLER_MANAGER_MSGS = {'controller_manager_msgs/msg/ChainConnection': 'string name\nstring[] reference_interfaces\n', 'controller_manager_msgs/msg/ControllerState': 'string name\nstring state\nstring type\nbool is_async\nuint16 update_rate\nstring[] claimed_interfaces\nstring[] required_command_interfaces\nstring[] required_state_interfaces\nbool is_chainable\nbool is_chained\nstring[] exported_state_interfaces\nstring[] reference_interfaces\nChainConnection[] chain_connections\n', 'builtin_interfaces/msg/Duration': 'int32 sec\nuint32 nanosec\n'}
CONTROLLER_MANAGER_SRVS = {'controller_manager_msgs/srv/ListControllers': ('', 'ControllerState[] controller\n'), 'controller_manager_msgs/srv/SwitchController': ('int32 BEST_EFFORT=1\nint32 STRICT=2\nint32 AUTO=3\nint32 FORCE_AUTO=4\nstring[] activate_controllers\nstring[] deactivate_controllers\nint32 strictness\nbool activate_asap\nbuiltin_interfaces/Duration timeout\n', 'bool ok\nstring message\n'), 'controller_manager_msgs/srv/UnloadController': ('string name\n', 'bool ok\n')}
# (request, response) of each service of ours
XBLICK_SRVS = {
    "xblick_msgs/srv/TorqueStep": ("string joint\nfloat64 torque\nfloat64 duration\n", "bool ok\nstring message\n"),
    "xblick_msgs/srv/CreateController": ("string name\nstring type\nstring config\n", "bool ok\nstring message\n"),
    "xblick_msgs/srv/GetControllerConfig": ("string name\n", "bool ok\nstring message\nstring config\n"),
    "xblick_msgs/srv/GetConfigFile": ("string type\nstring name\n", "bool ok\nstring message\nstring config\n"),
}


# from the other checkouts only what RobotState needs (the rest of moveit_msgs needs packages Jazzy's store lacks)
MOVEIT_MSGS = ("RobotState", "AttachedCollisionObject", "CollisionObject")
OBJECT_RECOGNITION_MSGS = ("ObjectType",)


def typestore(vision_msgs: Path, moveit_msgs: Path, object_recognition_msgs: Path):
    store = get_typestore(STORE)
    types = {}
    for name, text in XBLICK_MSGS.items():
        types.update(get_types_from_msg(text, name))
    for path in sorted((vision_msgs / "vision_msgs" / "msg").glob("*.msg")):
        types.update(get_types_from_msg(path.read_text(), f"vision_msgs/msg/{path.stem}"))
    for package, checkout, names in (("moveit_msgs", moveit_msgs, MOVEIT_MSGS),
                                     ("object_recognition_msgs", object_recognition_msgs, OBJECT_RECOGNITION_MSGS)):
        for name in names:
            types.update(get_types_from_msg((checkout / "msg" / f"{name}.msg").read_text(),
                                            f"{package}/msg/{name}"))
    store.register(types)
    return store


def examples():
    """One filled message per ROS type of the protocol table, from xblick.msg."""
    h = msg.Header(msg.Time(12, 345), "cam")
    pose = msg.Pose(msg.Point(0.1, 0.2, 0.3), msg.Quaternion(0.0, 0.0, 0.0, 1.0))
    hyp = msg.ObjectHypothesisWithPose(msg.ObjectHypothesis("mug", 0.5))
    tf = msg.TransformStamped(h, "child", msg.Transform(msg.Vector3(1.0, 2.0, 3.0), msg.Quaternion(0.0, 0.0, 0.0, 1.0)))
    return {
        "sensor_msgs/msg/CompressedImage": msg.CompressedImage(h, "jpeg", b"\x01\x02"),
        "sensor_msgs/msg/CameraInfo": msg.CameraInfo.pinhole(64, 48, 50.0, 50.0, 31.5, 23.5, frame_id="cam"),
        "sensor_msgs/msg/Image": msg.Image(h, 1, 2, "mono8", 0, 2, b"\x01\x02"),
        "sensor_msgs/msg/Imu": msg.Imu(h),
        "sensor_msgs/msg/JointState": msg.JointState(h, ["a"], [1.0], [], []),
        "sensor_msgs/msg/PointCloud2": msg.PointCloud2(h, 1, 1, [msg.PointField("x", 0, msg.PointField.FLOAT32, 1)],
                                                        False, 4, 4, b"\x00\x00\x80\x3f", True),
        "tf2_msgs/msg/TFMessage": msg.TFMessage([tf]),
        "nav_msgs/msg/Odometry": msg.Odometry(h, "base"),
        "geometry_msgs/msg/WrenchStamped": msg.WrenchStamped(h),
        "diagnostic_msgs/msg/DiagnosticArray": msg.DiagnosticArray(h, [msg.DiagnosticStatus(
            msg.DiagnosticStatus.OK, "cam", "ok", "", [msg.KeyValue("fps", "30")])]),
        "vision_msgs/msg/Detection2DArray": msg.Detection2DArray(h, [msg.Detection2D(
            h, [hyp], msg.BoundingBox2D(msg.Pose2D(msg.Point2D(1.0, 2.0), 0.5), 3.0, 4.0), "7")]),
        "vision_msgs/msg/Detection3DArray": msg.Detection3DArray(h, [msg.Detection3D(
            h, [hyp], msg.BoundingBox3D(pose, msg.Vector3(0.1, 0.2, 0.3)), "7")]),
        "vision_msgs/msg/Classification": msg.Classification(h, [msg.ObjectHypothesis("opening something", 0.5)]),
        "rosgraph_msgs/msg/Clock": msg.Clock(msg.Time(12, 345)),
        "std_msgs/msg/String": msg.String("pick up the cup"),
        "std_msgs/msg/Float64MultiArray": msg.Float64MultiArray(
            msg.MultiArrayLayout([msg.MultiArrayDimension("record", 1, 2), msg.MultiArrayDimension("value", 2, 2)]),
            np.array([0.5, -1.0])),
        "moveit_msgs/msg/RobotState": msg.RobotState(
            msg.JointState(h, ["a", "b"], np.array([0.25, -0.5])),
            msg.MultiDOFJointState(msg.Header(msg.Time(12, 345), "root"), ["left_tcp"],
                                   [msg.Transform(msg.Vector3(0.1, 0.2, 0.3), msg.Quaternion(0.0, 0.0, 0.6, 0.8))])),
    }


def xblick_examples():
    """One filled message per type of XBLICK_MSGS, from xblick.msg."""
    h = msg.Header(msg.Time(12, 345), "cam")
    fields = [msg.PointField("x", 0, msg.PointField.FLOAT32, 1)]
    return {
        "xblick_msgs/msg/ShmImage": msg.ShmImage(h, 2, 3, "rgb8", 0, 9, "host", 4, 5, segment="/xblick-1"),
        "xblick_msgs/msg/CudaImage": msg.CudaImage(h, 2, 3, "rgb8", 0, 9, "host", 4, 5, endpoint="xblick-1",
                                                   device_uuid="0" * 32),
        "xblick_msgs/msg/ShmPointCloud2": msg.ShmPointCloud2(h, 1, 2, fields, False, 4, 8, True, "host", 1, 2,
                                                             segment="/xblick-1"),
        "xblick_msgs/msg/CudaPointCloud2": msg.CudaPointCloud2(h, 1, 2, fields, False, 4, 8, True, "host", 1, 2,
                                                               endpoint="xblick-1", device_uuid="0" * 32),
        "xblick_msgs/msg/CompressedPointCloud2": msg.CompressedPointCloud2(h, 1, 2, fields, 4, True, "r1", 0.001,
                                                                           "u16", b"ab", "rgb8", b"cdef"),
        "xblick_msgs/msg/Rays": msg.Rays("r1", 1, 2, b"\x00\x01"),
    }


def main():
    store = typestore(Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]))
    # rcl_interfaces: a node's parameter services and events, not recorded streams; xblick_msgs' messages from
    # XBLICK_MSGS (their services are no MCAP schemas)
    ros_types = sorted({t for t in protocol.TYPES if not t.startswith(("xblick_msgs/", "rcl_interfaces/"))}
                       | set(XBLICK_MSGS))
    filled = examples() | xblick_examples()
    missing = set(ros_types) - set(filled)
    if missing:
        raise SystemExit(f"no example message for {sorted(missing)}: add one to examples()")
    lines = ["# ruff: noqa: E501 - generated", '"""ROS 2 message definitions (ros2msg) of the ROS types Durchblick carries, for the schemas of its MCAP',
             "recordings. GENERATED by tools/gen_msgdefs.py (rosbags' ROS 2 Jazzy store; xblick_msgs from its texts; vision_msgs 4.x; moveit_msgs and object_recognition_msgs, branch ros2): do not edit.",
             '"""', "", f"XBLICK_MSGS = {XBLICK_MSGS!r}", f"XBLICK_SRVS = {XBLICK_SRVS!r}", f"SERVICE_EVENT_INFO = {SERVICE_EVENT_INFO!r}", f"CONTROLLER_MANAGER_MSGS = {CONTROLLER_MANAGER_MSGS!r}", f"CONTROLLER_MANAGER_SRVS = {CONTROLLER_MANAGER_SRVS!r}", "", "MSGDEFS = {"]
    for name in ros_types:
        text, _ = store.generate_msgdef(name, ros_version=2)
        # the check: Durchblick's CDR of the type deserializes with this definition, to the same field values
        data = bytes(filled[name].serialize())
        decoded = store.deserialize_cdr(data, name)
        again = bytes(store.serialize_cdr(decoded, name))
        if again != data:
            raise SystemExit(f"{name}: Durchblick's CDR does not round-trip through the definition")
        lines.append(f"    {name!r}: {text!r},")
    lines += ["}", ""]
    sys.stdout.write("\n".join(lines))


if __name__ == "__main__":
    main()
