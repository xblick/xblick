"""The Python half of the interop tests of docs/project/one-wire-format-spec.md, section 16.4, as files: each test
computes what Python writes for one case and compares it with the spec; with ``XBLICK_WIRE_CAPTURE_DIR`` it also
writes it there as JSON (one file per case), and with ``XBLICK_WIRE_CAPTURED_DIR`` it reads the file of the same
name that the C++ side wrote and checks that both sides agree. A file holds a list of records ``{"case", "key",
"payload", "attachment", "tokens", "fields"}`` (bytes as hex).

Cases here: 1 (attachments, rule 5.3), 2 (tokens and gids, a PC id with ``:`` and ``/``), 3 (keys and addresses of
section 9), 4 (type hashes of section 8), 10 (QoS parts of section 13.2). Cases 5 to 9, 11 and 12 need live
programs of both languages and are in tests/test_cpp_interop.py and tests/test_ros_lyrical.py."""

import json
import os
from pathlib import Path

import pytest

from xblick import ros, topics
from xblick.camera import blocking_qos
from xblick.points import RAYS_QOS

ZID = "1b98790c445491809533e78cc3304fd5"
PC_ID = "4c5d:6e/7f-0001"  # with ":" and "/" to check the escaping (spec 16.4.2)
GID = bytes(range(16))


def _out(name: str, records: list[dict]):
    """Writes the records to the capture directory and compares them with the C++ side's file, when given."""
    capture = os.environ.get("XBLICK_WIRE_CAPTURE_DIR")
    if capture:
        Path(capture).mkdir(parents=True, exist_ok=True)
        (Path(capture) / f"{name}.json").write_text(json.dumps(records, indent=1, sort_keys=True))
    captured = os.environ.get("XBLICK_WIRE_CAPTURED_DIR")
    if captured:
        theirs = json.loads((Path(captured) / f"{name}.json").read_text())
        assert theirs == records, f"{name}: the C++ side's file differs"


def attachment_records() -> list[dict]:
    tails = [None, {"v": 1, "seq": 9, "publish_ns": 1000, "source": "test", "publish_called_ns": 990},
             {"v": 1, "seq": 9, "publish_ns": 1000, "source": ""},
             {"v": 1, "seq": 9, "publish_ns": 1000, "source": "", "zid": ZID},
             {"xblick_command": 1, "node": ZID, "deadline_ns": 2000},
             {"xblick_command": 1, "zid": ZID, "clock_ns": 1500, "checked": ["node", "deadline"]}]
    records = []
    for tail in tails:
        data = ros.encode_attachment(5, 1000, GID, tail)
        decoded = ros.decode_attachment(data)
        records.append({"case": 1, "attachment": data.hex(), "fields": {
            "seq": decoded.seq, "source_ns": decoded.source_ns, "gid": decoded.gid.hex(),
            "meta": ros.frame_meta(decoded), "command": decoded.tail_object()}})
    head = ros.encode_attachment(5, 1000, GID)
    for broken, rule in ((head[:32], "5.3.2 drop"), (head[:16] + b"\x0f" + head[17:], "5.3.2 drop"),
                         (head + b"{broken", "5.3.5 keep, no fields")):
        try:
            decoded = ros.decode_attachment(broken)
            got = {"kept": True, "meta": ros.frame_meta(decoded)}
        except ros.RosError:
            got = {"kept": False}
        records.append({"case": 1, "attachment": broken.hex(), "fields": {"rule": rule, **got}})
    return records


def token_records() -> list[dict]:
    node = ros.Token(0, ZID, "0", "0", ros.NODE, "/", "/test/camera", "xblick_test_camera")
    image = "sensor_msgs/msg/Image"
    entities = [
        (ros.PUBLISHER, "/test/camera/color/image_raw", image, ros.STREAM_QOS),
        (ros.SUBSCRIPTION, "/test/camera/color/image_raw", image, ros.STREAM_QOS),
        (ros.PUBLISHER, "/test/camera/color/camera_info", "sensor_msgs/msg/CameraInfo", ros.STREAM_QOS),
        (ros.PUBLISHER, "/tf_static", "tf2_msgs/msg/TFMessage", ros.TF_STATIC_QOS),
        (ros.SERVICE, "/test/camera/xblick_test_camera/get_parameters", "rcl_interfaces/srv/GetParameters",
         ros.PARAMETERS_QOS),
    ]
    records = [{"case": 2, "tokens": [node.key()], "fields": {"gid": ros.gid(node.key()).hex()}}]
    for i, (kind, topic, type_name, qos) in enumerate(entities, 1):
        token = ros.Token(0, ZID, "0", str(i), kind, "/", "/test/camera", "xblick_test_camera", topic, type_name,
                          ros.hash_of(type_name), qos, ros.backends_of(kind, type_name, qos, PC_ID))
        assert ros.parse_token(token.key()) == token
        records.append({"case": 2, "tokens": [token.key()], "fields": {"gid": ros.gid(token.key()).hex(),
                                                                         "pc": token.pc}})
    return records


def key_records() -> list[dict]:
    base, camera, robot, ctl = "test/camera/color", "test/camera", "robot", "robot/controller/arms"
    rows = [(topics.image_raw(base), "sensor_msgs/msg/Image"),
            (topics.compressed(base), "sensor_msgs/msg/CompressedImage"),
            (topics.compressed_depth(base), "sensor_msgs/msg/CompressedImage"),
            (topics.camera_info(base), "sensor_msgs/msg/CameraInfo"),
            (topics.cloud(base), "sensor_msgs/msg/PointCloud2"),
            (topics.cloud_compressed(base), "xblick_msgs/msg/CompressedPointCloud2"),
            (topics.cloud_rays(base), "xblick_msgs/msg/Rays"),
            (topics.tf_static(camera), "tf2_msgs/msg/TFMessage"), (topics.tf(camera), "tf2_msgs/msg/TFMessage"),
            (topics.imu(camera), "sensor_msgs/msg/Imu"), (topics.diagnostics(camera), "diagnostic_msgs/msg/DiagnosticArray"),
            (topics.detections(camera, "boxer", "boxes_3d"), "vision_msgs/msg/Detection3DArray"),
            (topics.joint_states(robot), "sensor_msgs/msg/JointState"), (topics.odom(robot), "nav_msgs/msg/Odometry"),
            (topics.wrench(robot, "left"), "geometry_msgs/msg/WrenchStamped"),
            (topics.clock("sim"), "rosgraph_msgs/msg/Clock"),
            (topics.commanded(robot, "joints"), "sensor_msgs/msg/JointState"),
            (topics.commanded(robot, "tf"), "tf2_msgs/msg/TFMessage"),
            (topics.controller_command(robot, "arms"), "moveit_msgs/msg/RobotState"),
            (topics.topic(f"{ctl}/status"), "diagnostic_msgs/msg/DiagnosticArray"),
            (topics.topic(f"{ctl}/record"), "std_msgs/msg/Float64MultiArray"),
            (topics.topic(f"{ctl}/torque_step"), "xblick_msgs/srv/TorqueStep"),
            ("/parameter_events", "rcl_interfaces/msg/ParameterEvent")]
    records = []
    for topic, type_name in rows:
        key = ros.data_key(0, topic, type_name, ros.hash_of(type_name))
        addresses = [ros.address(key, g, PC_ID) for g in ros.ADDRESSES] if "/msg/" in type_name and ros.is_buffer(
            type_name, ros.STREAM_QOS) and topic != topics.cloud_rays(base) else [key]
        records.append({"case": 3, "key": key, "fields": {"topic": topic, "pattern": ros.data_pattern(
            0, topic, type_name), "addresses": addresses}})
    for own in (topics.info(0, base), topics.alive(0, base, PC_ID, "00ff"), topics.want(0, base, PC_ID, "00ff"),
                topics.sent(0, "robot/joint_states"), topics.events(0, "sim")):
        records.append({"case": 3, "key": own, "fields": {}})
    return records


def hash_records() -> list[dict]:
    return [{"case": 4, "fields": {"type": t, "hash": h}} for t, h in sorted(ros.TYPE_HASHES.items())]


def qos_records() -> list[dict]:
    return [{"case": 10, "fields": {"endpoint": name, "qos": qos.key()}} for name, qos in (
        ("stream", ros.STREAM_QOS), ("tf", ros.TF_QOS), ("tf_static publisher", ros.TF_STATIC_QOS),
        ("tf_static reader", ros.TF_STATIC_READ_QOS), ("rays", RAYS_QOS), ("parameters", ros.PARAMETERS_QOS),
        ("blocking", blocking_qos()))]


CASES = {"attachments": attachment_records, "tokens": token_records, "keys": key_records, "hashes": hash_records,
         "qos": qos_records}


@pytest.mark.parametrize("name", sorted(CASES))
def test_case(name):
    records = CASES[name]()
    assert records
    _out(name, records)


def test_values_of_the_spec():
    """The records hold the values that the spec states (the C++ side must give the same)."""
    qos = {r["fields"]["endpoint"]: r["fields"]["qos"] for r in qos_records()}
    assert qos == {"stream": "::,1:,:,:,,", "tf": "::,100:,:,:,,", "tf_static publisher": ":1:,1:,:,:,,",
                   "tf_static reader": ":1:,100:,:,:,,", "rays": ":1:,1:,:,:,,", "parameters": "::,1000:,:,:,,",
                   "blocking": "::2,1:,:,:,,"}
    publisher = token_records()[1]["tokens"][0]
    assert publisher.endswith("/::,1:,:,:,,/backends:cpu:;xblick:4c5d%3A6e%2F7f-0001")
    assert token_records()[2]["tokens"][0].endswith("/::,1:,:,:,,/backends:cpu:")
    first = attachment_records()
    assert first[0]["attachment"] == "0500000000000000e80300000000000010" + GID.hex()
    assert [r["fields"]["kept"] for r in first[-3:]] == [False, False, True]
