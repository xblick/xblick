"""C++ and Python on the one wire format of 0.6 (docs/project/one-wire-format-spec.md, section 16.4):

* byte for byte, no session (``xblick-cpp-probe --ros-wire``): names, keys, addresses, type hashes, attachments with
  our object, tokens with the PC id in their backends part, gids, QoS parts (interop cases 1 to 4 and 10);
* captures (``xblick-cpp-probe --capture`` and ``--read-capture``, and a Python capture in the same format): what a
  plain Zenoh subscriber on ``**`` sees of one side, read by both sides to the same fields (cases 1, 2, 5, 6, 9 live);
  a run-time graph of 100 topics (case 11);
* the C++ programs as ROS nodes: their tokens and attachments, their parameter services for our client and a stock
  client, their readers of stock publishers (RosCamera of tests/test_ros_readers.py), the GPU link;
* against ROS 2 Jazzy's programs: marked ``jazzy`` (not a target of 0.6, skipped).

Needs the C++ build: XBLICK_CPP_BUILD (as tests/test_cpp_interop.py; skipped without)."""

import json
import mmap
import os
import re
import shutil
import socket
import subprocess
import threading
import time

import numpy as np
import pytest
import zenoh

from xblick import _core, ros, topics
from xblick.camera import (CameraPublisher, ImageSubscriber, StaticTransformPublisher, StaticTransformSubscriber,
                           TransformSubscriber)
from xblick.encodings import image_to_numpy, numpy_to_image
from xblick.msg import (CameraInfo, CompressedImage, Header, Image, ListParametersRequest, Parameter,
                        ParameterValue, PointCloud2, SetParametersRequest, SetParametersResponse, ShmImage,
                        CudaImage, ShmPointCloud2, TFMessage, Time, Transform, TransformStamped, Vector3)
from xblick.parameters import READ_ONLY_ACCESS, ROS_SETS_OFF, ROS_SERVICES, ParameterClient
from xblick.points import XYZRGB, PointCloudPublisher
from xblick.session import READ_OBJECT, open_session, replies

from test_cpp_interop import BUILD, H, W, checksum, cloud_pattern, first_frame, free_port, pattern, tool
from test_ros_readers import DOMAIN as READERS_DOMAIN, RosCamera

pytestmark = pytest.mark.skipif(not BUILD, reason="XBLICK_CPP_BUILD (the C++ build directory) is not set")

# rmw_zenoh_cpp 0.2.13's own bytes (tests/test_ros.py): the talker's /chatter publisher and one of its samples
TALKER_CHATTER = ("@ros2_lv/87/78cf7f7f723020cd89f943acf3eb2710/0/11/MP/%/%/talker/%chatter/std_msgs::msg::dds_::"
                  "String_/RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18/::,7:,:,:,,")
CHATTER_ATTACHMENT = "0300000000000000dca5f02d39ace8181031b1bb10e2fda68e3b7018e216540748"
ZID = "78cf7f7f723020cd89f943acf3eb2710"
PC_ID = "4c5d:6e/7f-0001%;x"  # with ":", "/", "%" and ";" to check the escaping (spec 4.8, 16.4.2)
GID = "000102030405060708090a0b0c0d0e0f"

# ------------------------------------------------------------------------------------- byte for byte, no session


def cpp_wire(cases: list[list[str]], env: dict | None = None) -> list[str]:
    """What the C++ side makes of each case (xblick-cpp-probe --ros-wire), one line each."""
    text = "".join("\t".join(map(str, case)) + "\n" for case in cases)
    out = subprocess.run([tool("xblick-cpp-probe"), "--ros-wire"], input=text, capture_output=True, text=True,
                         timeout=60, check=True, env=env).stdout
    lines = out.split("\n")
    assert lines[-1] == "" and len(lines) == len(cases) + 1, out
    return lines[:-1]


def tail_is_ours(tail: bytes) -> bool:
    """A tail that a reader keeps (spec 5.2, 5.3.4): one JSON object with ``v`` 1 (a sample's) or the command field
    (a request's or a reply's), nothing after it. C++: ros::tail_is_ours."""
    value = ros.Attachment(0, 0, bytes(16), tail).tail_object()
    return value is not None and (value.get("v") == ros.TAIL_VERSION or "xblick_command" in value)


def _part(value: str):
    """A ros_part argument of a case: ``i:<n>`` an integer, else a string."""
    return int(value[2:]) if value.startswith("i:") else value


def _entity(f: list[str], pc: str | None):
    domain, zid, node_id, entity_id, kind, ns, node, name, type_name, r, d, h, depth = f[:13]
    qos = ros.Qos(reliability=int(r), durability=int(d), history=int(h), depth=int(depth))
    if qos.reliability == ros.BEST_EFFORT:
        raise ros.RosError("the C++ API offers no best-effort entity (zenoh-c sets reliability unstably only)")
    return ros.Token(int(domain), zid, node_id, entity_id, kind, "/", ns, node, ros.check_ros_name(name), type_name,
                     ros.hash_of(type_name), qos, ros.backends_of(kind, type_name, qos, pc)), qos


def python_wire(case: list[str]) -> str:
    """What Python's xblick.ros makes of the same case (the ops of xblick-cpp-probe --ros-wire)."""
    op, *f = [str(x) for x in case]
    try:
        if op == "topic_of":
            return ros.topic_of(f[0])
        if op == "node_name_of":
            return ros.node_name_of(f[0])
        if op == "check_node_name":
            return ros.check_node_name(f[0])
        if op == "split_node":
            return "\t".join(ros.split_node(f[0]))
        if op == "dds_type":
            return ros.dds_type(f[0])
        if op == "data_key":
            return ros.data_key(int(f[0]), f[1], f[2], ros.hash_of(f[2]))
        if op == "hashes":  # the types C++ has (MISSING_IN_CPP: see test_cpp_ros_wire_is_pythons)
            return ";".join(f"{t}={h}" for t, h in sorted(ros.TYPE_HASHES.items()) if t not in MISSING_IN_CPP)
        if op == "buffer_fields":
            return ";".join(f"{t}={int(b)}" for t, b in sorted(ros.BUFFER_FIELDS.items()))
        if op == "attachment":
            return ros.encode_attachment(int(f[0]), int(f[1]), bytes.fromhex(f[2])).hex()
        if op == "attachment_tail":
            return ros.encode_attachment(int(f[0]), int(f[1]), bytes.fromhex(f[2]), f[3].encode()).hex()
        if op == "decode_attachment":
            seq, stamp, gid = ros.decode_attachment(bytes.fromhex(f[0]))
            return f"{seq}\t{stamp}\t{gid.hex()}"
        if op == "decode_tail":
            a = ros.decode_attachment(bytes.fromhex(f[0]))
            return f"{a.seq}\t{a.source_ns}\t{a.gid.hex()}\t{a.tail.decode() if tail_is_ours(a.tail) else ''}"
        if op == "frame_meta":
            meta = ros.frame_meta(ros.Attachment(0, 0, bytes(16), f[0].encode() if f else b"")) or {}
            seq, publish = meta.get("seq"), meta.get("publish_ns")
            return f"{'-' if seq is None else seq}\t{'-' if publish is None else publish}\t{meta.get('source', '')}"
        if op == "gid":
            return ros.gid(f[0]).hex()
        if op == "token":
            return ros.parse_token(f[0]).key()
        if op == "node_token":
            return ros.Token(int(f[0]), f[1], f[2], f[2], ros.NODE, "/", f[3], ros.check_node_name(f[4])).key()
        if op == "entity":  # C++: the PC id of ros::Options, this PC's
            token, _ = _entity(f, _core.host_id())
            return f"{token.key()}\t{ros.data_key(int(f[0]), f[7], f[8], token.type_hash)}"
        if op == "entity_pc":
            token, _ = _entity(f, f[13])
            return f"{token.key()}\t{ros.data_key(int(f[0]), f[7], f[8], token.type_hash)}\t{ros.gid(token.key()).hex()}"
        if op == "qos":
            return ros.Qos.parse(f[0]).key()
        if op == "qos_defaults":
            from xblick.camera import blocking_qos
            from xblick.points import RAYS_QOS
            return ";".join(f"{n}={q.key()}" for n, q in (
                ("stream", ros.STREAM_QOS), ("tf", ros.TF_QOS), ("tf_static", ros.TF_STATIC_QOS),
                ("tf_static_read", ros.TF_STATIC_READ_QOS), ("rays", RAYS_QOS), ("parameters", ros.PARAMETERS_QOS),
                ("blocking", blocking_qos())))
        if op == "data_pattern":
            return ros.data_pattern(int(f[0]), f[1], f[2])
        if op == "hash_in_key":
            return ros.hash_of_key(f[0]) or ""
        if op == "addresses":  # domain topic type gid PC id
            key = ros.data_key(int(f[0]), f[1], f[2], ros.hash_of(f[2]))
            gid = bytes.fromhex(f[3])
            return "\t".join([key, ros.cpu_group_key(key), ros.shm_group_key(key, f[4]),
                              ros.cuda_group_key(key, f[4]), ros.buffer_key(key, gid),
                              "1" if ros.is_buffer(f[2], ros.STREAM_QOS) else "0"])
        if op == "pc_chunk":
            return ros.pc_chunk(f[0])
        if op == "escape":
            return ros.escape_backend_field(f[0])
        if op == "unescape":
            return ros.unescape_backend_field(f[0])
        if op == "publisher_backends":
            return ros.publisher_backends(f[0])
        if op == "backends":
            return ";".join(f"{n}={m}" for n, m in sorted((ros.parse_token(f[0]).backend_map or {}).items()))
        if op == "own_key":
            return topics.own(int(f[0]), f[1])
        if op == "ros_part":
            return topics.ros_part(_part(f[0]))
        if op == "ros_topic":
            return topics.ros_topic(*map(_part, f))
        if op == "commanding":
            return "1" if ros.commanding(f[0]) else "0"
        if op == "refuses_without_tail":
            return "1" if ros.commanding(f[0]) and not ros.accepts_plain_command() else "0"
        if op == "domain":
            return str(ros.domain_from(int(f[0]) if f[0] else None))
    except ros.RosError:
        return "ERROR"
    raise AssertionError(f"no case {op}")


TYPES = sorted(ros.TYPE_HASHES)
# types whose hash C++ does not have: none since the merge of 0.6-one-gpu (controller_manager_msgs added)
MISSING_IN_CPP: set[str] = set()
TAILS = ['{"v":1,"seq":9,"publish_ns":1000,"source":"test","publish_called_ns":990}', '{"v":1,"seq":9}',
         '{"v":1,"seq":9,"publish_ns":1000,"source":"","zid":"' + ZID + '"}',
         '{"xblick_command":1,"node":"' + ZID + '","deadline_ns":2000}', '{"xblick_command":1}',
         '{"xblick_command":1,"zid":"' + ZID + '","clock_ns":1500,"checked":["node","deadline"]}',
         '{"v":2,"seq":9}', '{broken', '{"v":1} x', '[1]', '']
HEAD = "0500000000000000e803000000000000" + "10" + GID  # seq 5, source 1000, the gid
ENTITIES = (  # e, kind, ns, node, name, type, reliability, durability, history, depth
    (1, "MP", "/", "xblick_cpp_camera", "/t/cpp/color/image_raw", "sensor_msgs/msg/Image", 1, 2, 1, 1),
    (2, "MP", "/", "xblick_cpp_camera", "/tf_static", "tf2_msgs/msg/TFMessage", 1, 1, 1, 1),
    (3, "MP", "/", "xblick_cpp_camera", "/tf", "tf2_msgs/msg/TFMessage", 1, 2, 1, 100),
    (4, "SS", "/t/cpp", "cpp_camera", "/t/cpp/cpp_camera/get_parameters", "rcl_interfaces/srv/GetParameters", 1, 2, 1,
     1000),
    (5, "MS", "/", "probe", "/roscam/image_raw", "sensor_msgs/msg/Image", 1, 2, 1, 1),
    (6, "MP", "/", "probe", "/x", "sensor_msgs/msg/Image", 2, 2, 1, 5),
    (7, "MP", "/", "probe", "/x", "xblick_msgs/msg/CompressedPointCloud2", 1, 2, 1, 1),
    (8, "MP", "/", "probe", "x-y", "sensor_msgs/msg/Image", 1, 2, 1, 1),
    (9, "MS", "/", "probe", "/roscam/points", "sensor_msgs/msg/PointCloud2", 1, 2, 1, 1),
    (10, "MS", "/", "probe", "/roscam/image_raw", "sensor_msgs/msg/Image", 1, 1, 1, 1),
    (11, "MS", "/", "probe", "/roscam/camera_info", "sensor_msgs/msg/CameraInfo", 1, 2, 1, 1),
    (12, "MS", "/", "probe", "/roscam/compressed", "sensor_msgs/msg/CompressedImage", 1, 2, 1, 1),
    (13, "MP", "/", "probe", "/c/cloud/rays", "xblick_msgs/msg/Rays", 1, 1, 1, 1),
    (14, "MP", "/", "probe", "/c/cloud", "sensor_msgs/msg/PointCloud2", 1, 2, 2, 1))
ROW_TOPICS = [  # spec 9: a topic of each row, its type (interop case 3)
    (topics.image_raw("b/c/s"), "sensor_msgs/msg/Image"), (topics.compressed("b/c/s"), "sensor_msgs/msg/CompressedImage"),
    (topics.compressed_depth("b/c/s"), "sensor_msgs/msg/CompressedImage"),
    (topics.camera_info("b/c/s"), "sensor_msgs/msg/CameraInfo"), (topics.cloud("b/c/s"), "sensor_msgs/msg/PointCloud2"),
    (topics.cloud_compressed("b/c/s"), "xblick_msgs/msg/CompressedPointCloud2"),
    (topics.cloud_rays("b/c/s"), "xblick_msgs/msg/Rays"), ("/tf_static", "tf2_msgs/msg/TFMessage"),
    ("/tf", "tf2_msgs/msg/TFMessage"), (topics.imu("b/c"), "sensor_msgs/msg/Imu"),
    ("/diagnostics", "diagnostic_msgs/msg/DiagnosticArray"),
    (topics.detections("b/c", "boxer", "boxes_3d"), "vision_msgs/msg/Detection3DArray"),
    (topics.joint_states("r"), "sensor_msgs/msg/JointState"), (topics.odom("r"), "nav_msgs/msg/Odometry"),
    (topics.wrench("r", "left"), "geometry_msgs/msg/WrenchStamped"), (topics.clock("sim"), "rosgraph_msgs/msg/Clock"),
    (topics.commanded("r", "joints"), "sensor_msgs/msg/JointState"),
    (topics.commanded("r", "tf"), "tf2_msgs/msg/TFMessage"),
    (topics.controller_command("r", "arms"), "moveit_msgs/msg/RobotState"),
    (topics.controller("r", "arms", "torque_step"), "xblick_msgs/srv/TorqueStep"),
    ("/parameter_events", "rcl_interfaces/msg/ParameterEvent"),
    ("/b/c/boxer/get_parameters", "rcl_interfaces/srv/GetParameters")]
CASES = (
    [["topic_of", k] for k in ("test/camera/color/image_raw", "/a/b/", "rc-visard/color", "test/3d/points", "a//b",
                               "x", "_x/y_1/z")]
    + [["node_name_of", p] for p in ("xblick test-camera", "3d", "xblick-cpp-camera", "", "ünï", "a.b c")]
    + [["check_node_name", n] for n in ("ok_name", "1x", "a-b", "", "_x")]
    + [["split_node", n] for n in ("/test/camera/boxer", "/talker", "talker", "/", "/a//b")]
    + [["dds_type", t] for t in TYPES + ["sensor_msgs/Image", "pkg/act/X", "a/msg/b/c"]]
    + [["data_key", 87, name, t] for name in ("/chatter", "/a/b/c", "chatter", "/a-b", "/" + "a" * 247, "/" + "a" * 246)
       for t in ("std_msgs/msg/String", "rcl_interfaces/srv/GetParameters", "xblick_msgs/msg/ShmImage")]
    + [["hashes"], ["buffer_fields"], ["qos_defaults"]]
    + [["attachment", seq, ns, gid] for seq, ns, gid in ((1, 0, "00" * 16), (3, 1_763_000_000_123_456_789, "ab" * 16),
                                                          (-1, -5, "0f" * 16), (2**63 - 1, 2**62, "11" * 16))]
    # case 1: each object of spec 5.2 after the 33 bytes, and tails that are none (rule 5.3.5)
    + [["attachment_tail", 5, 1000, GID, t] for t in TAILS if t]
    + [["decode_tail", HEAD + t.encode().hex()] for t in TAILS]
    + [["decode_tail", a] for a in (HEAD[:-2], "", HEAD[:32] + "0f" + HEAD[34:])]  # 32 bytes, none, byte 16 wrong
    + [["frame_meta", t] for t in TAILS if t]
    + [["decode_attachment", a] for a in (CHATTER_ATTACHMENT, CHATTER_ATTACHMENT[:-2], "",
                                          CHATTER_ATTACHMENT[:32] + "0f" + CHATTER_ATTACHMENT[34:])]
    # case 2: tokens, gids, the backends part with a PC id that needs escaping
    + [["gid", TALKER_CHATTER]]
    + [["token", t] for t in (TALKER_CHATTER, TALKER_CHATTER.replace("/MP/", "/XX/"), TALKER_CHATTER + "/x",
                              TALKER_CHATTER + "/backends:cpu:", TALKER_CHATTER + "/backends:cpu:/x",
                              TALKER_CHATTER + "/backends:cpu:;xblick:" + ros.escape_backend_field(PC_ID),
                              f"@ros2_lv/87/{ZID}/0/0/NN/%/%/talker", f"@ros2_lv/x/{ZID}/0/0/NN/%/%/talker")]
    + [["backends", TALKER_CHATTER + b] for b in ("/backends:cpu:", "/backends:cpu:;xblick:"
                                                  + ros.escape_backend_field(PC_ID), "/backends:cuda:")]
    + [["escape", t] for t in (PC_ID, "", "plain", "%25")] + [["unescape", t] for t in ("a%3Ab%2Fc%25%3B", "x", "%")]
    + [["publisher_backends", p] for p in (PC_ID, _core.host_id())]
    + [["node_token", 87, ZID, 0, ns, n] for ns, n in (("/", "xblick_cpp_camera"), ("/test/camera", "boxer"),
                                                       ("/", "bad-name"))]
    + [["entity", 93, ZID, 0, *e] for e in ENTITIES]
    + [["entity_pc", 93, ZID, 0, *e, PC_ID] for e in ENTITIES]
    # case 3: the key and the addresses of every row of section 9, own keys
    + [["data_pattern", 0, t, typ] for t, typ in ROW_TOPICS]
    # a service has no addresses; the ring addresses name the PC id (spec 6.6)
    + [["addresses", 0, t, typ, GID, pc] for t, typ in ROW_TOPICS if "/srv/" not in typ for pc in (PC_ID, "")]
    + [["pc_chunk", p] for p in (PC_ID, _core.host_id(), "a*b$c#d?e", "")]
    + [["hash_in_key", k] for k in (ros.data_key(0, "/a/b", "sensor_msgs/msg/Image", ros.hash_of("sensor_msgs/msg/Image"))
                                    + "/_buf_cpu", "xblick/0/a/info", "0/a/x::y_/RIHS01_1", "0/a/x::y_")]
    + [["own_key", d, k] for d, k in ((0, "test/camera/color/info"), (7, "sessions/" + ZID + "/program"))]
    + [["qos", q] for q in ("::,7:,:,:,,", ":1:,1000:,:10,0:,,", ":1:,1:,:,:,,", "::,:,:,:,,", ":7:,:,:,,", "x::,1:,:,:,,",
                            "::,1:,:,:,,,", "", "::2,1:,:,:,,")]
    + [["ros_part", p] for p in ("i:16282", "i:0", "track", "3d", "", "a-b.c", "_x", "ünï")]
    + [["ros_topic", *p] for p in (("track", "i:16282", "mask"), ("a",), ("1", "b"), ("a" * 250,))]
    + [["commanding", k] for k in ("/robot/controller/arm/command", "/robot/command/joints", "/robot/command/",
                                   "/robot/commanded/joints", "/robot/commanded/tf",
                                   "/robot/commands/x", "/test/camera/color/image_raw", "/command")]
    + [["refuses_without_tail", k] for k in ("/robot/controller/arm/command", "/robot/joint_states",
                                             "/robot/commanded/joints")]
    + [["domain", d] for d in ("", "0", "7", "-1")]
)


def test_cpp_ros_wire_is_pythons(monkeypatch):
    """Every case gives the same bytes in C++ and Python (a refusal: ERROR on both sides): interop cases 1 to 4 and
    10 of spec 16.4 without a session; both sides without ROS_DOMAIN_ID (the default domain)."""
    monkeypatch.delenv("ROS_DOMAIN_ID", raising=False)
    env = dict(os.environ)
    got = cpp_wire(CASES, env)
    cpp_types = {entry.split("=")[0] for entry in got[CASES.index(["hashes"])].split(";")}
    assert set(ros.TYPE_HASHES) - cpp_types == MISSING_IN_CPP
    mismatches = [(case, mine, python_wire(case)) for case, mine in zip(CASES, got) if mine != python_wire(case)]
    assert not mismatches, mismatches


def test_the_wire_cases_hold_the_values_of_the_spec():
    """Some of the cases above against the spec's own values (so that both sides cannot agree on a wrong one)."""
    assert python_wire(["qos_defaults"]) == ("stream=::,1:,:,:,,;tf=::,100:,:,:,,;tf_static=:1:,1:,:,:,,;"
                                             "tf_static_read=:1:,100:,:,:,,;rays=:1:,1:,:,:,,;"
                                             "parameters=::,1000:,:,:,,;blocking=::2,1:,:,:,,")
    assert python_wire(["ros_topic", "track", "i:16282", "mask"]) == "/track/t_3f9a/mask"
    assert python_wire(["publisher_backends", PC_ID]) == "backends:cpu:;xblick:4c5d%3A6e%2F7f-0001%25%3Bx"
    key, cpu, shm, cuda, private, buffered = python_wire(["addresses", 0, "/a/image_raw", Image.TYPE, GID,
                                                          PC_ID]).split("\t")
    chunk = "4c5d%3A6e%2F7f-0001%25%3Bx"  # the PC id as the token's metadata writes it (spec 6.5)
    assert (cpu, shm, cuda, private, buffered) == (key + "/_buf_cpu", key + "/_buf_xblick_shm/" + chunk,
                                                   key + "/_buf_xblick_cuda/" + chunk, key + "/_buf/" + GID, "1")
    assert python_wire(["addresses", 0, "/a/image_raw", Image.TYPE, GID, ""]) == "ERROR"  # a ring names a PC
    assert python_wire(["pc_chunk", "a*b$c#d?e"]) == "a%2Ab%24c%23d%3Fe"
    host = _core.host_id()
    assert python_wire(["pc_chunk", host]) == host  # a boot id is a key chunk as it is
    assert python_wire(["decode_tail", HEAD + b"{broken".hex()]).endswith("\t")  # kept, without our fields


@pytest.mark.parametrize("value", ["42", " 5 ", "abc", "-3", ""])
def test_cpp_domain_from_the_environment_is_pythons(value, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", value)
    (got,) = cpp_wire([["domain", ""]], dict(os.environ))
    assert got == python_wire(["domain", ""])


def test_cpp_gid_is_rmw_zenohs():
    """The C++ gid (XXH3-128 of the token, ros_gid.hpp) is the one rmw_zenoh put into the talker's samples, and
    _core.ros_gid and Python's ros.gid are the same function."""
    gid = bytes.fromhex(CHATTER_ATTACHMENT)[17:].hex()
    (got,) = cpp_wire([["gid", TALKER_CHATTER]])
    assert got == gid == _core.ros_gid(TALKER_CHATTER).hex() == ros.gid(TALKER_CHATTER).hex()


# ------------------------------------------------------------------- captures: one side's bytes, read by both sides


def hexed(data) -> str | None:
    return None if data is None else bytes(data).hex()


class Capture:
    """A plain Zenoh session on ``**`` (samples) and ``@ros2_lv/**`` and ``xblick/**`` tokens with their history, as
    ``xblick-cpp-probe --capture`` writes them: JSON lines ``{"kind": "sample", "key", "payload", "attachment"}``,
    ``{"kind": "token" | "token_gone", "key"}``. It declares no program, no node and no token of its own."""

    def __init__(self, port: int):
        config = zenoh.Config()
        config.insert_json5("mode", '"peer"')
        config.insert_json5("scouting/multicast/enabled", "false")
        config.insert_json5("connect/endpoints", json.dumps([f"tcp/127.0.0.1:{port}"]))
        self.session = zenoh.open(config)
        self.lines: list[dict] = []
        self._lock = threading.Lock()
        # "**" matches no chunk that starts with "@" (Zenoh's verbatim chunks): ROS's tokens need their own
        self._subs = [self.session.declare_subscriber("**", self._sample)] + [
            self.session.liveliness().declare_subscriber(k, self._token, history=True)
            for k in ("**", ros.ADMIN_SPACE + "/**")]

    def _sample(self, s):
        line = {"kind": "sample", "key": str(s.key_expr), "payload": s.payload.to_bytes().hex(),
                "attachment": hexed(s.attachment.to_bytes()) if s.attachment is not None else None}
        with self._lock:
            self.lines.append(line)

    def _token(self, s):
        with self._lock:
            self.lines.append({"kind": "token" if s.kind == zenoh.SampleKind.PUT else "token_gone",
                               "key": str(s.key_expr)})

    def samples(self) -> list[dict]:
        with self._lock:
            return [line for line in self.lines if line["kind"] == "sample"]

    def write(self, path):
        with self._lock:
            path.write_text("".join(json.dumps(line, separators=(",", ":")) + "\n" for line in self.lines))

    def close(self):
        for s in self._subs:
            s.undeclare()
        self.session.close()


def cpp_capture(port: int, path, seconds: float) -> subprocess.Popen:
    """xblick-cpp-probe --capture: started, ready (its subscribers declared)."""
    proc = subprocess.Popen([tool("xblick-cpp-probe"), "--capture", str(path), "--connect", f"127.0.0.1:{port}",
                             "--seconds", f"{seconds:g}"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    assert proc.stdout.readline().strip() == "ready", proc.stderr.read()
    return proc


def cpp_read_capture(path) -> list[dict]:
    out = subprocess.run([tool("xblick-cpp-probe"), "--read-capture", str(path)], capture_output=True, text=True,
                         timeout=120, check=True).stdout
    return [json.loads(line) for line in out.splitlines()]


def _type_in_key(key: str) -> str:
    for chunk in key.split("/"):
        if "::" in chunk:
            try:
                return ros.type_of_dds(chunk)
            except ros.RosError:
                return ""
    return ""


def python_read(line: dict) -> dict:
    """One line of a capture as Python reads it, in the fields of ``xblick-cpp-probe --read-capture`` (its
    read_capture in cpp/tools/probe_tool.cpp): a token's parts; a sample's type and hash from its key, ROS's 33 bytes
    and our object (rules 5.3.1 to 5.3.5), and a summary of its message."""
    key = line["key"]
    if line["kind"] in ("token", "token_gone"):
        out = {"kind": line["kind"], "key": key}
        try:
            t = ros.parse_token(key)
        except ros.RosError:
            out["entity"] = None
            return out
        return {**out, "entity": t.kind, "node": t.fully_qualified_node, "topic": t.topic or "",
                "type": t.type_name or "", "qos": t.qos.key() if t.qos is not None else "", "backends": t.backends or "",
                "xblick_pc": t.pc or "", "gid": ros.gid(key).hex()}
    type_name, hash_ = _type_in_key(key), ros.hash_of_key(key) or ""
    out = {"kind": "sample", "key": key, "type": type_name, "hash": hash_}
    if type_name in ros.TYPE_HASHES:
        out["hash_equal"] = ros.hash_of(type_name) == hash_
    if line["attachment"] is None:
        out["attachment"] = "dropped: none"
    else:
        try:
            a = ros.decode_attachment(bytes.fromhex(line["attachment"]))
            ours = tail_is_ours(a.tail)
            out.update(seq=a.seq, source_ns=a.source_ns, gid=a.gid.hex(), tail_bytes=len(a.tail),
                       tail=a.tail.decode() if ours else None)
            if ours:
                meta = a.tail_object()
                out.update(frame_seq=meta.get("seq"), publish_ns=meta.get("publish_ns"), source=meta.get("source", ""))
        except ros.RosError:
            out["attachment"] = "dropped"
    payload = bytes.fromhex(line["payload"])
    group = (ros.parse_key(key) or ros.KeyParts(0, "", "", "", "")).group
    shm, cuda = group == ros.SHM_GROUP, group == ros.CUDA_GROUP
    try:
        if type_name == Image.TYPE and shm:
            d = ShmImage.deserialize(payload)
            out.update(note="shm", host=d.host, segment=d.segment, slot=d.slot, ring_seq=d.seq, width=d.width,
                       height=d.height)
        elif type_name == Image.TYPE and cuda:
            d = CudaImage.deserialize(payload)
            out.update(note="cuda", host=d.host, endpoint=d.endpoint, device_uuid=d.device_uuid, slot=d.slot,
                       width=d.width, height=d.height)
        elif type_name == PointCloud2.TYPE and (shm or cuda):
            d = (ShmPointCloud2 if shm else __import__("xblick.msg", fromlist=["x"]).CudaPointCloud2).deserialize(payload)
            out.update(note="shm" if shm else "cuda", host=d.host, width=d.width, height=d.height)
        elif type_name == Image.TYPE:
            m = Image.deserialize(payload)
            out.update(width=m.width, height=m.height, encoding=m.encoding, frame_id=m.header.frame_id,
                       checksum=checksum(image_to_numpy(m)))
        elif type_name == CompressedImage.TYPE:
            m = CompressedImage.deserialize(payload)
            out.update(format=m.format, bytes=len(m.data))
        elif type_name == CameraInfo.TYPE:
            m = CameraInfo.deserialize(payload)
            out.update(width=m.width, height=m.height, frame_id=m.header.frame_id)
        elif type_name == PointCloud2.TYPE:
            m = PointCloud2.deserialize(payload)
            out.update(width=m.width, height=m.height, point_step=m.point_step)
        elif type_name == TFMessage.TYPE:
            out["transforms"] = len(TFMessage.deserialize(payload).transforms)
    except Exception:  # noqa: BLE001 - the field says that it did not decode, as C++'s does
        out["decode_error"] = True
    return out


def comparable(read: dict) -> dict:
    """The fields both sides must agree on: an error's wording is each language's own."""
    out = dict(read)
    if isinstance(out.get("attachment"), str) and out["attachment"].startswith("dropped"):
        out["attachment"] = "dropped: none" if out["attachment"] == "dropped: none" else "dropped"
    if "decode_error" in out:
        out["decode_error"] = True
    return out


def both_read(path) -> list[dict]:
    """Each line of a capture as Python and C++ read it; AssertionError naming the first lines that differ."""
    lines = [json.loads(text) for text in path.read_text().splitlines()]
    mine = [comparable(python_read(line)) for line in lines]
    theirs = [comparable(r) for r in cpp_read_capture(path)]
    assert len(theirs) == len(mine)
    differ = [(m, t) for m, t in zip(mine, theirs) if m != t]
    assert not differ, differ[:3]
    return mine


def test_a_cpp_camera_captured_is_read_alike_and_as_the_spec_says(tmp_path):
    """Interop cases 1, 2, 5 and 6, C++ to Python: a C++ camera with images, clouds, /tf and /tf_static, with readers
    of every form of ours in another session, captured by a plain Zenoh session; both languages read every line of
    the capture to the same fields, and these are the spec's: nothing on K for a buffer type, the bytes on
    K/_buf_cpu, the ring notes on their addresses with this PC's id, our object on images, notes and camera_info, the
    33 bytes alone on /tf_static, each gid that of the publisher's token, and its token names this PC."""
    port = free_port()
    camera = subprocess.Popen([tool("xblick-cpp-camera"), "--listen", f"127.0.0.1:{port}", "--base", "t/cpp/color",
                               "--encoding", "rgb8", "--size", str(W), str(H), "--fps", "30", "--seconds", "60"],
                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    capture, points, poses = None, None, None
    try:
        assert camera.stdout.readline().strip() == "ready"
        capture = Capture(port)
        points = subprocess.Popen([tool("xblick-cpp-camera"), "--connect", f"127.0.0.1:{port}", "--base",
                                   "t/cpp/color", "--size", str(W), str(H), "--fps", "30", "--seconds", "60",
                                   "--points"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        assert points.stdout.readline().strip() == "ready"
        # after the capture: its /tf_static is put once at its start (the tool's clouds take no --tf)
        poses = subprocess.Popen([tool("xblick-cpp-camera"), "--connect", f"127.0.0.1:{port}", "--base", "t/cpp/tf",
                                  "--size", str(W), str(H), "--fps", "30", "--seconds", "60", "--tf"],
                                 stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        assert poses.stdout.readline().strip() == "ready"
        from xblick.points import PointCloudSubscriber
        with open_session(connect=[f"127.0.0.1:{port}"]) as reader:
            subs = [ImageSubscriber(reader, "t/cpp/color", t, camera_info=t == "raw") for t in ("raw", "shm",
                                                                                                "compressed")]
            subs += [PointCloudSubscriber(reader, "t/cpp/color", t) for t in ("raw", "shm")]
            for s in subs:
                first_frame(s)
            time.sleep(1.0)
            for s in subs:
                s.close()
        path = tmp_path / "cpp.capture"
        capture.write(path)
    finally:
        if capture is not None:
            capture.close()
        for p in (poses, points, camera):
            if p is not None:
                p.terminate()
                p.wait(10)
    read = both_read(path)
    tokens = {r["key"]: r for r in read if r["kind"] == "token" and r["entity"]}
    publishers = {r["gid"]: r for r in tokens.values() if r["entity"] == ros.PUBLISHER}
    samples = [r for r in read if r["kind"] == "sample" and r["type"]]
    by_topic = {}
    for r in samples:
        by_topic.setdefault((ros.parse_key(r["key"]).topic, ros.parse_key(r["key"]).group), []).append(r)
    image, cloud = topics.image_raw("t/cpp/color"), topics.cloud("t/cpp/color")
    for topic in (image, cloud, topics.compressed("t/cpp/color")):
        assert (topic, "") not in by_topic, f"a sample on K of {topic}"  # rule 6.1.1
        assert by_topic[(topic, ros.CPU_GROUP)]
    for topic in (image, cloud):
        notes = by_topic[(topic, ros.SHM_GROUP)]
        assert {n["note"] for n in notes} == {"shm"} and {n["host"] for n in notes} == {_core.host_id()}
    for r in by_topic[(image, ros.CPU_GROUP)] + by_topic[(image, ros.SHM_GROUP)]:
        assert r["hash_equal"] and r["tail"] is not None and r["frame_seq"] >= 1 and r["source"] == "test"
    for r in by_topic[(image, ros.CPU_GROUP)]:
        assert r["checksum"] == checksum(pattern("rgb8", r["frame_seq"])) and r["frame_id"] == "t_cpp_color"
    assert by_topic[(topics.camera_info("t/cpp/color"), "")][0]["tail"] is not None
    (static,) = by_topic[("/tf_static", "")][:1]
    assert static["tail_bytes"] == 0 and static["transforms"] >= 1  # rule 5.2.3
    for r in samples:
        assert r["gid"] in publishers and publishers[r["gid"]]["topic"] == ros.parse_key(r["key"]).topic, r
    for t in publishers.values():
        buffered = ros.is_buffer(t["type"], ros.Qos.parse(t["qos"]))
        assert t["xblick_pc"] == (_core.host_id() if buffered else ""), t
    readers = [t for t in tokens.values() if t["entity"] == ros.SUBSCRIPTION and t["topic"] in (image, cloud)]
    assert readers and {t["backends"] for t in readers} == {ros.CPU_BACKENDS}  # rule 6.2.5: ring readers too


def test_a_python_camera_captured_is_read_alike_and_as_the_spec_says(tmp_path):
    """Interop cases 1, 2, 5 and 6, Python to C++: a Python camera and cloud publisher with C++ readers of the bytes and
    of the host ring, captured by xblick-cpp-probe --capture; both languages read the capture to the same fields,
    and these are the spec's."""
    port = free_port()
    path = tmp_path / "python.capture"
    session = open_session(listen=[f"127.0.0.1:{port}"])
    info = CameraInfo.pinhole(W, H, 500.0, 500.0, (W - 1) / 2, (H - 1) / 2, frame_id="PyCamera")
    camera = CameraPublisher(session, "t/py/color", encoding="rgb8", frame_id="PyCamera", source="py", codec="png",
                             camera_info=info)
    clouds = PointCloudPublisher(session, "t/py/color", fields=XYZRGB[0], point_step=16, frame_id="PyCamera",
                                 source="py")
    capture = cpp_capture(port, path, 6)  # before /tf_static: a plain subscriber asks no history
    end = time.monotonic() + 10  # and known here before the one put of /tf_static (its ** matches the camera's addresses)
    while not camera.subscribed:
        assert time.monotonic() < end, "the capture's subscriber did not reach the publishers' session"
        time.sleep(0.02)
    static =StaticTransformPublisher(session, "t/py", [TransformStamped(Header(Time(1, 0), "world"), "PyCamera",
                                                                         Transform(Vector3(1.0, 2.0, 3.0)))])
    probes = [subprocess.Popen([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--base", "t/py/color",
                                "--transport", t, "--frames", "5", "--timeout", "20", *extra],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
              for t, extra in (("raw", ()), ("shm", ()), ("compressed", ()), ("raw", ("--points",)),
                               ("shm", ("--points",)))]
    try:
        n = 0
        end = time.monotonic() + 30
        while any(p.poll() is None for p in probes) and time.monotonic() < end:
            n += 1
            camera.publish(pattern("rgb8", n))
            clouds.publish(cloud_pattern(n))
            time.sleep(1 / 30)
        for p in probes:
            out, err = p.communicate(timeout=10)
            assert p.returncode == 0, err
        capture.communicate(timeout=30)
    finally:
        for p in probes + [capture]:
            if p.poll() is None:
                p.kill()
                p.communicate(timeout=10)
        static.close()
        clouds.close()
        camera.close()
        session.close()
    read = both_read(path)
    samples = [r for r in read if r["kind"] == "sample" and r["type"]]
    groups = {(ros.parse_key(r["key"]).topic, ros.parse_key(r["key"]).group) for r in samples}
    image, cloud = topics.image_raw("t/py/color"), topics.cloud("t/py/color")
    assert {(image, ros.CPU_GROUP), (image, ros.SHM_GROUP), (cloud, ros.CPU_GROUP), (cloud, ros.SHM_GROUP),
            (topics.compressed("t/py/color"), ros.CPU_GROUP)} <= groups
    assert not {(t, "") for t in (image, cloud, topics.compressed("t/py/color"))} & groups  # rule 6.1.1
    notes = [r for r in samples if r.get("note")]
    assert {n["host"] for n in notes} == {_core.host_id()} and all(n["source"] == "py" for n in notes)
    for r in samples:
        if ros.parse_key(r["key"]).topic == image and ros.parse_key(r["key"]).group == ros.CPU_GROUP:
            assert r["checksum"] == checksum(pattern("rgb8", r["frame_seq"])) and r["source"] == "py"
    seqs = {}  # rule 5.1.7: one sequence number per message, the same on each address of one publish call
    for r in samples:
        parts = ros.parse_key(r["key"])
        if parts.topic == image:
            seqs.setdefault(r["frame_seq"], set()).add(r["seq"])
    assert seqs and all(len(s) == 1 for s in seqs.values()), seqs
    static_samples = [r for r in samples if ros.parse_key(r["key"]).topic == "/tf_static"]
    assert static_samples and all(r["tail_bytes"] == 0 for r in static_samples)


def changed_hash_samples(session, topic: str, type_name: str, payloads, foreign: str):
    """Puts each (payload, attachment) on ``topic``'s bytes address under the hash ``foreign`` (a publisher of a
    changed type), with a publisher token of that hash, as a session of ours would (interop case 9)."""
    taking_part = ros.of(session)
    token = ros.Token(taking_part.domain, taking_part.zid, "0", "900", ros.PUBLISHER, "/", "/", "changed", topic,
                      type_name, foreign, ros.STREAM_QOS, ros.backends_of(ros.PUBLISHER, type_name, ros.STREAM_QOS,
                                                                           taking_part.pc_id))
    live = session.liveliness().declare_token(token.key())
    key = ros.data_key(taking_part.domain, topic, type_name, foreign)
    out = ros.cpu_group_key(key) if ros.is_buffer(type_name, ros.STREAM_QOS) else key
    return live, out, ros.gid(token.key())


FOREIGN = "RIHS01_" + "ab" * 32


def test_python_reader_of_a_cpp_image_with_a_changed_hash(tmp_path, caplog):
    """Interop case 9, C++ to Python: the C++ camera's own image bytes and attachments, put again under another hash
    (C++ has no publisher of a changed type): our reader warns once, naming both hashes, and decodes the frames; a
    strict reader stops with ProtocolError naming both."""
    port = free_port()
    camera = subprocess.Popen([tool("xblick-cpp-camera"), "--listen", f"127.0.0.1:{port}", "--base", "t/cpp/color",
                               "--encoding", "rgb8", "--size", str(W), str(H), "--fps", "30", "--seconds", "60"],
                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    try:
        assert camera.stdout.readline().strip() == "ready"
        capture = Capture(port)
        with open_session(connect=[f"127.0.0.1:{port}"]) as reader:
            first_frame(ImageSubscriber(reader, "t/cpp/color", "raw"))
        time.sleep(0.5)
        captured = [s for s in capture.samples() if ros.parse_key(s["key"]) is not None and ros.parse_key(
            s["key"]).topic == topics.image_raw("t/cpp/color") and ros.parse_key(s["key"]).group == ros.CPU_GROUP]
        capture.close()
    finally:
        camera.terminate()
        camera.wait(10)
    assert captured
    port = free_port()
    with open_session(listen=[f"127.0.0.1:{port}"]) as writer, open_session(connect=[f"127.0.0.1:{port}"]) as s:
        live, out, _ = changed_hash_samples(writer, "/t/chg/color/image_raw", Image.TYPE, captured, FOREIGN)
        lenient = ImageSubscriber(s, "/t/chg/color/image_raw", "raw")
        strict = ImageSubscriber(s, "/t/chg/color/image_raw", "raw", strict_hash=True)
        time.sleep(1.0)
        for c in captured:
            writer.put(out, bytes.fromhex(c["payload"]), attachment=bytes.fromhex(c["attachment"]))
            time.sleep(0.02)
        frame = first_frame(lenient)
        np.testing.assert_array_equal(frame.image, pattern("rgb8", int(frame.image[0, 0, 0])))
        with pytest.raises(ros.ProtocolError, match=FOREIGN):
            for _ in range(50):
                strict.latest(timeout=0.1)
        lenient.close()
        strict.close()
        live.undeclare()
    warned = [r.getMessage() for r in caplog.records if FOREIGN in r.getMessage()]
    assert warned and ros.hash_of(Image.TYPE) in warned[0]


def test_cpp_reader_of_a_python_image_with_a_changed_hash():
    """Interop case 9, Python to C++: a publisher of ours whose hash of sensor_msgs/msg/Image differs. xblick-cpp-probe
    warns, naming both hashes, and decodes the frames; with --strict-hash it stops."""
    port = free_port()
    with open_session(listen=[f"127.0.0.1:{port}"]) as session:
        live, out, gid = changed_hash_samples(session, "/t/chg/color/image_raw", Image.TYPE, (), FOREIGN)
        results = {}
        for strict in (False, True):
            proc = subprocess.Popen([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--base",
                                     "/t/chg/color/image_raw", "--transport", "raw", "--frames", "3", "--timeout", "8",
                                     *(["--strict-hash"] if strict else [])],
                                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            seq = 0
            while proc.poll() is None:
                seq += 1
                header = Header(Time.from_ns(time.time_ns()), "PyCamera")
                session.put(out, bytes(numpy_to_image(pattern("rgb8", seq), "rgb8", header).serialize()),
                            attachment=ros.encode_attachment(seq, time.time_ns(), gid,
                                                             {"v": 1, "seq": seq, "publish_ns": time.time_ns(),
                                                              "source": "py"}))
                time.sleep(0.05)
            results[strict] = (proc.returncode, *proc.communicate())
        live.undeclare()
    code, out_text, err = results[False]
    assert code == 0 and len(out_text.splitlines()) == 3, err
    assert FOREIGN in err and ros.hash_of(Image.TYPE) in err, err
    code, out_text, err = results[True]
    assert code != 0 and FOREIGN in err, (code, err)


def test_python_topics_at_run_time_in_the_cpp_graph(tmp_path):
    """Interop case 11, Python to C++: 100 publishers declared and removed at run time; the C++ side's capture and
    its reading of it show each one's token, parsed with its topic, and then its removal (the other direction:
    test_cpp_topics_at_run_time_in_the_python_graph)."""
    port = free_port()
    path = tmp_path / "graph.capture"
    with open_session(listen=[f"127.0.0.1:{port}"]) as session:
        capture = cpp_capture(port, path, 8)
        node = ros.of(session).node
        names = [topics.ros_topic("track", i, "mask") for i in range(100)]
        publishers = [node.publisher(name, Image.TYPE) for name in names]
        time.sleep(1.0)
        for p in publishers:
            p.close()
        capture.communicate(timeout=30)
    read = cpp_read_capture(path)
    came = {r["topic"] for r in read if r["kind"] == "token" and r.get("entity") == ros.PUBLISHER}
    went = {r["topic"] for r in read if r["kind"] == "token_gone" and r.get("entity") == ros.PUBLISHER}
    assert set(names) <= came and set(names) <= went


def test_cpp_topics_at_run_time_in_the_python_graph():
    """Interop case 11, C++ to Python: xblick-cpp-probe --declare-topics declares 100 publishers at run time and
    removes them; Python's graph (ros.Graph) shows each one, with its type, and then none."""
    port = free_port()
    names = [topics.ros_topic("track", i, "mask") for i in range(100)]
    with open_session(listen=[f"127.0.0.1:{port}"]) as session:
        graph = ros.of(session).graph
        proc = subprocess.Popen([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--declare-topics", "100",
                                 "--hold", "3"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            assert proc.stdout.readline().strip() == "declared", proc.stderr.read()

            def shown():
                return {t.topic for t in graph.publishers() if t.topic in names and t.type_name == Image.TYPE}

            wait_until(lambda: shown() == set(names))
            assert proc.stdout.readline().strip() == "removed"
            wait_until(lambda: not shown())
            proc.communicate(timeout=30)
            assert proc.returncode == 0
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.communicate(timeout=10)


# ------------------------------------------------------------------------------- C++ programs as ROS nodes

BASE = "rc/cpp/color"
NODE = "rc/cpp/cpp_camera"  # xblick-cpp-camera --params: fps, pattern.shift (refuses 13), pattern.auto_shift, codec


class CppCamera:
    """xblick-cpp-camera listening on a free port (camera tool arguments ``extra``), and an observer (a plain Zenoh
    session) that keeps every ROS token there now."""

    def __init__(self, tmp_path, *extra):
        self.port = free_port()
        self.log = tmp_path / f"camera-{self.port}.log"
        with open(self.log, "w") as log:
            self.proc = subprocess.Popen(
                [tool("xblick-cpp-camera"), "--listen", f"127.0.0.1:{self.port}", "--base", BASE, "--encoding", "rgb8",
                 "--size", str(W), str(H), "--fps", "20", "--seconds", "60", *map(str, extra)],
                stdout=subprocess.PIPE, stderr=log, text=True)
        assert self.proc.stdout.readline().strip() == "ready", self.log.read_text()
        self.observer = Capture(self.port)

    @property
    def tokens(self) -> set[str]:
        alive = set()
        for line in list(self.observer.lines):
            if line["kind"] == "token":
                alive.add(line["key"])
            elif line["kind"] == "token_gone":
                alive.discard(line["key"])
        return {k for k in alive if k.startswith(ros.ADMIN_SPACE + "/")}

    def session(self):
        return open_session(connect=[f"tcp/127.0.0.1:{self.port}"])

    def close(self):
        self.observer.close()
        self.proc.terminate()
        self.proc.wait(10)


def wait_until(condition, timeout=10.0):
    end = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > end:
            raise TimeoutError
        time.sleep(0.05)


def test_cpp_camera_is_one_ros_node(tmp_path):
    """The C++ camera's tokens: one node, its publishers with the QoS parts of spec 13.2, every entity of that node;
    its log names the node and the domain."""
    camera = CppCamera(tmp_path, "--tf", "--diagnostics")
    try:
        with camera.session() as reader:
            first_frame(ImageSubscriber(reader, BASE, "raw"))
            zid = str(reader.info.zid())
        wait_until(lambda: any("/MP/" in t and "%tf_static" in t for t in camera.tokens))
        parsed = [t for t in map(ros.parse_token, camera.tokens) if t.zid != zid]
        (node,) = [t for t in parsed if t.kind == ros.NODE]
        assert (node.namespace, node.node, node.node_id) == ("/", "xblick_cpp_camera", "0")
        publishers = {t.topic: t for t in parsed if t.kind == ros.PUBLISHER}
        assert {f"/{BASE}/image_raw", f"/{BASE}/camera_info", f"/{BASE}/image_raw/compressed", "/tf", "/tf_static",
                "/diagnostics"} <= set(publishers)
        assert publishers[f"/{BASE}/image_raw"].qos == ros.STREAM_QOS
        assert publishers[f"/{BASE}/image_raw"].backends == ros.publisher_backends(_core.host_id())
        assert publishers["/tf"].qos == ros.TF_QOS and publishers["/tf_static"].qos == ros.TF_STATIC_QOS
        assert publishers["/tf_static"].backends is None
        assert all(t.zid == node.zid and t.node_id == node.node_id for t in parsed)
        domain = os.environ.get("ROS_DOMAIN_ID", "0")
        assert f"xblick-cpp-camera: in ROS 2 as node /xblick_cpp_camera on domain {domain}" in camera.log.read_text()
    finally:
        camera.close()


def test_cpp_camera_transforms_read_by_python(tmp_path):
    """Our transform readers on ROS's /tf and /tf_static get the C++ camera's, /tf_static put before the reader
    started (the publisher's cache)."""
    camera = CppCamera(tmp_path, "--tf")
    try:
        with camera.session() as reader:
            time.sleep(1.5)  # /tf_static was put at the start: a late reader gets it from the publisher's cache
            fixed, moving = [], []
            static = StaticTransformSubscriber(reader, "", fixed.append)
            tf = TransformSubscriber(reader, "", moving.append)
            first_frame(ImageSubscriber(reader, BASE, "raw"))  # the camera renders while somebody reads
            wait_until(lambda: fixed and moving)
            poses = [t for m in fixed for t in m.transforms]  # once or twice (ros.hpp: the cache's stand-in)
            pose = poses[0]
            assert 1 <= len(poses) <= 2 and all(p == pose for p in poses)
            assert (pose.header.frame_id, pose.child_frame_id, pose.transform.translation.z) == ("world", "rc_cpp_color",
                                                                                                 3.0)
            assert moving[-1].transforms[0].child_frame_id == "rc_cpp_color_moving"
            static.close()
            tf.close()
    finally:
        camera.close()


def test_cpp_reads_python_tf_static_late():
    """C++'s StaticTransformSubscriber (a transient-local reader) gets /tf_static of a Python publisher that put it
    before the reader started (its cache)."""
    port = free_port()
    with open_session(listen=[f"tcp/127.0.0.1:{port}"]) as session:
        pose = TransformStamped(Header(Time(1, 0), "py_world"), "py_cam_body", Transform(Vector3(4.0, 0.0, 0.0)))
        static = StaticTransformPublisher(session, "rc/py", [pose])
        time.sleep(1.5)
        done = subprocess.run([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--tf-static", "unused",
                               "--timeout", "15"], capture_output=True, text=True, timeout=60)
        static.close()
    lines = [json.loads(line) for line in done.stdout.splitlines()]
    assert done.returncode == 0 and {"parent": "py_world", "child": "py_cam_body", "x": 4} in lines, done.stderr


@pytest.mark.parametrize("argv", [["--no-ros"], ["--ros"], ["--ros-node", "a-b"], ["--ros-domain", "-1"]])
def test_cpp_removed_and_wrong_ros_options_end_the_program(argv):
    """--no-ros and --ros are removed (spec 15): one line and exit 1, as a wrong node name or domain."""
    done = subprocess.run([tool("xblick-cpp-camera"), "--listen", f"127.0.0.1:{free_port()}", "--seconds", "1",
                           *argv], capture_output=True, text=True, timeout=30)
    assert done.returncode == 1 and done.stderr.count("xblick-cpp-camera:") == 1, (argv, done.stderr)


def test_cpp_xblick_ros_in_the_environment_ends_the_program():
    done = subprocess.run([tool("xblick-cpp-camera"), "--listen", f"127.0.0.1:{free_port()}", "--seconds", "1"],
                          capture_output=True, text=True, timeout=30, env={**os.environ, "XBLICK_ROS": "0"})
    assert done.returncode != 0 and "XBLICK_ROS" in done.stderr, done.stderr


def test_cpp_a_clock_key_the_program_never_publishes_is_one_warning():
    """--ros-clock with a key the camera never publishes: one line after a second, the program goes on (as Python)."""
    done = subprocess.run([tool("xblick-cpp-camera"), "--listen", f"127.0.0.1:{free_port()}", "--seconds", "2",
                           "--ros-domain", "92", "--ros-clock", "nowhere/clock"], capture_output=True, text=True,
                          timeout=30)
    assert done.returncode == 0, done.stderr
    assert done.stderr.count("--ros-clock nowhere/clock: this program has published no nowhere/clock") == 1, done.stderr


# ------------------------------------------------------------------- C++ Parameters as a ROS node's (spec 9.5)


def stock_call(session, node: str, service: str, request, timeout: float = 5.0) -> list:
    """A call as a stock ROS client makes it: ROS's 33 bytes, no object of ours (spec 5.3.6)."""
    client = ros.of(session).node.client(f"/{node}/{service}", ROS_SERVICES[service])
    try:
        wait_until(lambda: client.matched, timeout)
        return replies(session, client.key, timeout, **client.request_options(bytes(request.serialize())))
    finally:
        client.close()


def stock_set(session, node: str, name: str, value) -> SetParametersResponse:
    (reply,) = stock_call(session, node, "set_parameters",
                          SetParametersRequest([Parameter(name, ParameterValue.of(value))]))
    assert reply.ok is not None, reply.err.payload.to_string()
    return SetParametersResponse.deserialize(reply.ok.payload.to_bytes())


def test_cpp_parameters_are_a_ros_node(tmp_path):
    """The C++ node's parameters: the program's ROS node, renamed /rc/cpp/cpp_camera after them (its publishers
    made before as well), with the six services (rcl_interfaces, QoS of ROS's parameters). Our client reads them and
    sets (checked); a stock client's set is refused with Python's reason, and its describe marks every parameter
    read-only."""
    from xblick.msg import DescribeParametersRequest, DescribeParametersResponse

    camera = CppCamera(tmp_path, "--params")
    try:
        with camera.session() as reader:
            client = ParameterClient(reader, NODE, timeout=5.0)

            def camera_services():
                return [t for t in map(ros.parse_token, camera.tokens)
                        if t.kind == ros.SERVICE and t.fully_qualified_node == f"/{NODE}"]
            wait_until(lambda: len(camera_services()) == 6)
            services = {t.topic: t for t in camera_services()}
            assert set(services) == {f"/{NODE}/{s}" for s in ("list_parameters", "describe_parameters",
                                                              "get_parameters", "get_parameter_types",
                                                              "set_parameters", "set_parameters_atomically")}
            assert all(t.qos == ros.PARAMETERS_QOS and t.type_name.startswith("rcl_interfaces/srv/")
                       for t in services.values())
            wait_until(lambda: any(ros.parse_token(t).topic == f"/{BASE}/image_raw" and ros.parse_token(t).node ==
                                   "cpp_camera" for t in camera.tokens if "/MP/" in t))  # one node: renamed
            assert sorted(client.list()) == ["codec", "fps", "pattern.auto_shift", "pattern.shift"]
            assert [v.value() for v in client.get(["fps", "codec"])] == [20.0, "jpeg"]
            assert client.describe(["codec"])[0].read_only and not client.describe(["fps"])[0].read_only
            (stock,) = stock_call(reader, NODE, "describe_parameters", DescribeParametersRequest(["fps",
                                                                                                 "pattern.shift"]))
            assert all(d.read_only for d in DescribeParametersResponse.deserialize(stock.ok.payload.to_bytes())
                       .descriptors)  # ROS sets are off: no field editable for a stock tool
            assert [r.reason for r in stock_set(reader, NODE, "fps", 10.0).results] == [ROS_SETS_OFF]
            assert client.get(["fps"])[0].value() == 20.0  # nothing changed
            (result,) = client.set({"fps": 10.0})
            assert result.successful and client.last_checked
            client.close()
    finally:
        camera.close()


def test_cpp_parameters_writable_for_stock_clients(tmp_path):
    """With --ros-params-writable a stock client's sets are executed (unchecked: no node, no deadline), each
    parameter's checks and its writer apply, and the change is an event on ROS's /parameter_events."""
    camera = CppCamera(tmp_path, "--params", "--ros-params-writable")
    try:
        with camera.session() as reader:
            ours = ParameterClient(reader, NODE, timeout=5.0)
            events = []
            ours.on_event(events.append)
            assert stock_set(reader, NODE, "fps", 10.0).results[0].successful
            assert ours.get(["fps"])[0].value() == 10.0
            (refused,) = stock_set(reader, NODE, "pattern.shift", 13).results
            assert not refused.successful and refused.reason == "the camera refused 13"
            (refused,) = stock_set(reader, NODE, "codec", "png").results
            assert not refused.successful and "read-only" in refused.reason
            wait_until(lambda: any(p.name == "fps" for e in events for p in e.changed_parameters))
            ours.close()
    finally:
        camera.close()


def test_cpp_read_only_access_holds_for_stock_clients(tmp_path):
    camera = CppCamera(tmp_path, "--params", "--params-read-only", "--ros-params-writable")
    try:
        with camera.session() as reader:
            wait_until(lambda: any(f"/{NODE}/set_parameters".replace("/", "%") in t for t in camera.tokens))
            (answer,) = stock_set(reader, NODE, "fps", 10.0).results
            assert not answer.successful and answer.reason == READ_ONLY_ACCESS
            assert ParameterClient(reader, NODE).get(["fps"])[0].value() == 20.0
    finally:
        camera.close()


def test_cpp_malformed_requests_are_refused_and_it_goes_on(tmp_path):
    """A call without ROS's attachment, with CDR that does not decode, or with an empty payload: one error reply
    each, nothing changed; the node answers afterwards."""
    camera = CppCamera(tmp_path, "--params", "--ros-params-writable")
    try:
        with camera.session() as reader:
            client = ros.of(reader).node.client(f"/{NODE}/set_parameters", "rcl_interfaces/srv/SetParameters")
            wait_until(lambda: client.matched)
            good = client.request_options(SetParametersRequest([Parameter("fps", ParameterValue.of(10.0))]).serialize())
            no_attachment = {k: v for k, v in good.items() if k != "attachment"}
            bad_cdr = dict(client.request_options(b"\x00\x01\x00\x00\xff"))
            for options in (no_attachment, bad_cdr, {**client.request_options(b""), "payload": b""}):
                answers = replies(reader, client.key, 2.0, **options)
                assert [r.err is not None for r in answers] == [True], answers
            client.close()
            assert ParameterClient(reader, NODE, timeout=5.0).get(["fps"])[0].value() == 20.0
            assert camera.proc.poll() is None
    finally:
        camera.close()


def test_python_parameters_for_the_cpp_client_and_a_stock_read():
    """Interop case 8, Python node, C++ client: our object on a read gives the real read-only flags, a stock read
    (33 bytes alone) marks every parameter read-only while ROS sets are off."""
    from xblick.msg import DescribeParametersRequest, DescribeParametersResponse
    from xblick.parameters import Parameters

    port = free_port()
    with open_session(listen=[f"127.0.0.1:{port}"]) as session:
        params = Parameters(session, "boxer", "t/py")
        params.declare("threshold", 0.3, range=(0.0, 1.0, 0.05))
        try:
            with open_session(connect=[f"127.0.0.1:{port}"]) as other:
                (stock,) = stock_call(other, "t/py/boxer", "describe_parameters",
                                      DescribeParametersRequest(["threshold"]))
                assert DescribeParametersResponse.deserialize(stock.ok.payload.to_bytes()).descriptors[0].read_only
                assert not ParameterClient(other, "t/py/boxer").describe(["threshold"])[0].read_only
            done = subprocess.run([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--params",
                                   "t/py/boxer", "--set", "threshold:=0.45"], capture_output=True, text=True,
                                  timeout=30, check=True)
            assert json.loads(done.stdout.splitlines()[0])["checked"] is True
        finally:
            params.close()


# ------------------------------------------- C++ readers of stock publishers (RosCamera of tests/test_ros_readers.py)


@pytest.fixture
def ros_hub():
    """The port of a session of ours that listens: RosCamera stand-ins and xblick-cpp-probe connect to it."""
    port = free_port()
    hub = open_session(listen=[f"tcp/127.0.0.1:{port}"], ros_options=__import__("xblick.session").session.RosOptions(
        READERS_DOMAIN, "xblick_hub"))
    yield port
    hub.close()


def probe_ros(port: int, base: str, *extra, frames: int = 3, timeout: float = 15) -> tuple[int, list[dict], str]:
    """xblick-cpp-probe on a ROS name or a stream of ours, on the stand-ins' domain: (exit code, lines, stderr)."""
    done = subprocess.run([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--base", base, "--frames",
                           str(frames), "--timeout", str(timeout), "--ros-domain", str(READERS_DOMAIN), *extra],
                          capture_output=True, text=True, timeout=timeout + 60)
    return done.returncode, [json.loads(line) for line in done.stdout.splitlines()], done.stderr


def models(lines: list[dict]) -> set:
    return {line["camera_info"]["model"] for line in lines if line["camera_info"]}


def test_cpp_reads_an_image_topic_of_any_name_and_its_camera_info(ros_hub):
    """ImageSubscriber with a ROS name: a root /image_raw and an Isaac-style /resize/image, each with camera_info
    beside it (ROS's convention), and a camera_info topic named (SubscriberOptions::camera_info_topic)."""
    camera = RosCamera(f"tcp/127.0.0.1:{ros_hub}", root=("/image_raw", Image.TYPE),
                       root_info=("/camera_info", CameraInfo.TYPE), resize=("/resize/image", Image.TYPE),
                       resize_info=("/resize/camera_info", CameraInfo.TYPE),
                       named=("/lab/eye/calibration", CameraInfo.TYPE))
    try:
        for base, extra, model in (("/image_raw", ("--transport", "auto", "--camera-info"), "root_info"),
                                   ("/resize/image", ("--transport", "raw", "--camera-info"), "resize_info"),
                                   ("/resize/image", ("--transport", "raw", "--camera-info-topic",
                                                      "/lab/eye/calibration"), "named")):
            code, lines, err = probe_ros(ros_hub, base, *extra, frames=10)
            assert code == 0, err
            assert {(line["transport"], line["seq"], line["height"], line["width"]) for line in lines} == {
                ("raw", -1, 4, 6)}
            assert models(lines) == {model}, (base, lines[-1])
    finally:
        camera.close()


def test_cpp_reads_image_transports_compressed_topic(ros_hub):
    """compressed of a ROS name reads <topic>/compressed; auto takes it where a publisher offers only that."""
    camera = RosCamera(f"tcp/127.0.0.1:{ros_hub}", compressed=("/bag/cam/image_raw/compressed", ros.COMPRESSED_TYPE))
    try:
        for transport in ("compressed", "auto"):
            code, lines, err = probe_ros(ros_hub, "/bag/cam/image_raw", "--transport", transport)
            assert code == 0, err
            assert {line["transport"] for line in lines} == {"compressed"}
    finally:
        camera.close()


def test_cpp_reads_image_transports_compressed_depth_topic(ros_hub):
    """auto takes <topic>/compressedDepth where a publisher offers only that, and decodes ROS's header and PNG to the
    16UC1 image."""
    camera = RosCamera(f"tcp/127.0.0.1:{ros_hub}", depth=("/cam/depth/image_raw/compressedDepth", ros.COMPRESSED_TYPE))
    try:
        code, lines, err = probe_ros(ros_hub, "/cam/depth/image_raw", "--transport", "auto")
        assert code == 0, err
        assert {(line["transport"], line["encoding"], line["height"], line["width"]) for line in lines} == {
            ("compressed_depth", "16UC1", 4, 6)}
    finally:
        camera.close()


def test_cpp_reads_a_point_cloud_topic_of_any_name(ros_hub):
    camera = RosCamera(f"tcp/127.0.0.1:{ros_hub}", cloud=("/velodyne_points", PointCloud2.TYPE))
    try:
        code, lines, err = probe_ros(ros_hub, "/velodyne_points", "--points")
        assert code == 0 and {line["transport"] for line in lines} == {"raw"}, err
        code, _, err = probe_ros(ros_hub, "/velodyne_points", "--points", "--transport", "compressed")
        assert code == 1 and "compressed" in err, err
    finally:
        camera.close()


def test_cpp_ros_names_without_a_publisher_say_what_is_there(ros_hub):
    """No guessing (after kWaitHint, 5 s): a namespace with image topics below it names them."""
    camera = RosCamera(f"tcp/127.0.0.1:{ros_hub}", color=("/rs/color/image_raw", Image.TYPE),
                       depth=("/rs/depth/image_rect_raw", Image.TYPE))
    try:
        code, lines, err = probe_ros(ros_hub, "/rs", timeout=10)
        assert code == 1 and lines == [], err
        assert "/rs: no ROS topic of this name, and these are below it: /rs/color/image_raw, " \
               "/rs/depth/image_rect_raw; name one of them" in err
    finally:
        camera.close()


def test_cpp_ros_names_refused():
    port = free_port()
    with open_session(listen=[f"tcp/127.0.0.1:{port}"]):
        code, _, err = probe_ros(port, "/image_raw", "--transport", "shm", timeout=2)
        assert code == 1 and "not shm" in err, err
        code, _, err = probe_ros(port, "/cam-1/image_raw", timeout=2)
        assert code == 1 and "no ROS name" in err, err


def next_line(proc, timeout: float = 0.05) -> dict | None:
    """The probe's next line if one is there within ``timeout``."""
    import select
    ready, _, _ = select.select([proc.stdout], [], [], timeout)
    line = proc.stdout.readline() if ready else ""
    return json.loads(line) if line else None


def test_cpp_auto_reads_a_stream_only_a_stock_publisher_offers_and_moves_to_ours(ros_hub):
    """Auto on a stream of ours with only a stock publisher (a ROS camera on /<base>/image_raw): its bytes with its
    camera_info; a publisher of ours that starts later takes over (spec 7.3.6)."""
    camera = RosCamera(f"tcp/127.0.0.1:{ros_hub}", image=("/roscam/color/image_raw", Image.TYPE),
                       info=("/roscam/color/camera_info", CameraInfo.TYPE))
    proc = subprocess.Popen([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{ros_hub}", "--base", "roscam/color",
                             "--camera-info", "--frames", "100000", "--timeout", "40", "--ros-domain",
                             str(READERS_DOMAIN)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                            bufsize=1)
    ours = None
    try:
        lines = []
        end = time.monotonic() + 20
        while len([line for line in lines if line["camera_info"]]) < 3 and time.monotonic() < end:
            line = next_line(proc, 0.5)
            lines += [line] if line else []
        assert lines and {line["transport"] for line in lines} == {"raw"}, proc.stderr.read() if proc.poll() else ""
        assert models(lines) == {"info"}
        from xblick.session import RosOptions
        xblick = open_session(connect=[f"tcp/127.0.0.1:{ros_hub}"], ros_options=RosOptions(READERS_DOMAIN, "ours"))
        ours = (xblick, CameraPublisher(xblick, "roscam/color", encoding="mono8", frame_id="roscam"))
        end = time.monotonic() + 15
        moved = False
        while not moved and time.monotonic() < end:
            ours[1].publish(np.zeros((4, 6), np.uint8))
            line = next_line(proc, 0.03)
            moved = line is not None and line["transport"] == "shm"
        assert moved
    finally:
        proc.terminate()
        proc.communicate(timeout=10)
        if ours is not None:
            ours[1].close()
            ours[0].close()
        camera.close()


# ------------------------------------------------- the C++ CameraPublisher's GPU link (tests/test_ros_cuda.py)


@pytest.mark.skipif(_core.cuda_device_count() == 0, reason="no CUDA device")
def test_cpp_camera_routes_gpu_frames_to_a_cuda_reader(tmp_path):
    """The C++ CameraPublisher with cuda_device, as the Python one (spec 6.1.4): a stand-in for a Lyrical reader that
    accepts CUDA buffers (its token, its registry entry with this test's process as its pid, which maps the registry
    and has this GPU open) gets descriptors on its private address, a Lyrical CPU reader the bytes on _buf_cpu,
    nothing goes on the key; a reader whose token has 13 parts (Jazzy) gets nothing (rule 6.1.7). Its counters at the
    end, its files gone."""
    from test_ros_cuda import write_registry

    port = free_port()
    topic = "/gpulink/cpp/color/image_raw"
    domain = 92
    key = ros.data_key(domain, topic, Image.TYPE, ros.hash_of(Image.TYPE))
    registry = tmp_path / _core.ros_cuda_registry_name()
    write_registry(registry, [])
    env = {**os.environ, "XBLICK_ROS_CUDA_SOCKETS": str(tmp_path), "XBLICK_ROS_CUDA_SHM": str(tmp_path)}
    proc = subprocess.Popen([tool("xblick-cpp-camera"), "--listen", f"127.0.0.1:{port}", "--base", "gpulink/cpp/color",
                             "--encoding", "rgb8", "--size", str(W), str(H), "--fps", "30", "--seconds", "60",
                             "--cuda-device", "0", "--device-frames", "--ros-domain", str(domain)],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env)
    gpu = _core.make_device_buffer(0, 1024)  # this process has the GPU open, as a reader would
    err = ""
    try:
        assert proc.stdout.readline().strip() == "ready"
        from xblick.session import RosOptions
        with open_session(connect=[f"tcp/127.0.0.1:{port}"], ros_options=RosOptions(domain, "py_lyrical")) as s:
            zid = str(s.info.zid())

            def token(entity, node, backends):
                parts = ["@ros2_lv", str(domain), zid, "90", str(entity), "MS", "%", "%", node, ros.mangle(topic),
                         "sensor_msgs::msg::dds_::Image_", ros.hash_of(Image.TYPE), "::,10:,:,:,,"]
                return "/".join(parts + ([backends] if backends else []))

            cuda_token, cpu_token, jazzy_token = (token(91, "gpu", "backends:cuda:"), token(92, "cpu", "backends:cpu:"),
                                                  token(93, "old", None))
            cuda_gid, jazzy_gid = ros.gid(cuda_token), ros.gid(jazzy_token)
            write_registry(registry, [((os.getpid() << 32) | 1, cuda_gid, 1, 0, os.getuid(), True, True, b"image")])
            with open(registry, "rb") as mapped, mmap.mmap(mapped.fileno(), 0, prot=mmap.PROT_READ):
                got = {"desc": [], "cpu": [], "key": [], "jazzy": []}
                subs = [s.declare_subscriber(ros.buffer_key(key, cuda_gid),
                                             lambda x: got["desc"].append(x.payload.to_bytes())),
                        s.declare_subscriber(ros.cpu_group_key(key), lambda x: got["cpu"].append(x.payload.to_bytes())),
                        s.declare_subscriber(key, lambda x: got["key"].append(x.payload.to_bytes())),
                        s.declare_subscriber(ros.buffer_key(key, jazzy_gid),
                                             lambda x: got["jazzy"].append(x.payload.to_bytes()))]
                live_tokens = [s.liveliness().declare_token(t) for t in (cuda_token, cpu_token, jazzy_token)]
                wait_until(lambda: got["desc"], timeout=15)
                time.sleep(0.3)
                for x in got.values():
                    x.clear()
                time.sleep(1.0)
                assert got["desc"] and got["cpu"] and got["key"] == [] and got["jazzy"] == [], {
                    k: len(v) for k, v in got.items()}
                payload = got["desc"][-1]
                # the marker words, the header (its frame named after the stream) and the descriptor, no pixels (the
                # bytes form, below, has them): the note is exactly the message of its own fields, whose size is a
                # fixed part (the message of the same fields with empty names) and its names with their padding
                assert b"\xff\xff\xff\xff2SOR" in payload
                note = _core.ros_cuda_parse_image(payload)
                assert note is not None and note["frame_id"] == "gpulink_cpp_color", note
                fields = [note[k] for k in ("sec", "nanosec", "frame_id", "height", "width", "encoding",
                                            "is_bigendian", "step")]
                assert _core.ros_cuda_image_payload(*fields, note["descriptor"]) == payload
                names = [note["frame_id"], note["encoding"], note["descriptor"]["socket_path"]]
                fixed = len(_core.ros_cuda_image_payload(*[("" if isinstance(f, str) else f) for f in fields],
                                                         dict(note["descriptor"], socket_path="")))
                assert len(payload) <= fixed + sum(len(n) + 3 for n in names), (len(payload), fixed, names)
                assert len(got["cpu"][-1]) > W * H * 3
                for t in live_tokens:
                    t.undeclare()
                for sub in subs:
                    sub.undeclare()
        proc.terminate()
        _, err = proc.communicate(timeout=20)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.communicate(timeout=10)
        del gpu
    assert proc.returncode == 0, err
    stats = json.loads(err.split("xblick-cpp-camera: gpu link ")[1].splitlines()[0])
    assert stats["sent"] > 0 and stats["blocks"] >= 1 and stats["refused"] == 0, stats
    assert "ROS reader /gpu gets the frames as CUDA buffers" in err
    assert sorted(os.listdir(tmp_path)) == [registry.name]  # the pool's files are gone with the camera


# ---------------------------------------------------------------- live: against ROS 2 Jazzy's programs (rmw_zenoh)
# 0.5's tests, kept as they were and skipped (marker jazzy): Jazzy's readers have 13-part tokens and get no images from
# 0.6 (spec 6.1.7). The stock Lyrical programs are in tests/test_ros_lyrical.py.
import test_ros_live as live  # noqa: E402

JAZZY, LIVE_DOMAIN, run = live.JAZZY, live.DOMAIN, live.run
ros_env, rosprobe = live.ros_env, live.rosprobe  # its fixtures: ROS's router on a free port, rosprobe built with g++

needs_jazzy = pytest.mark.skipif(not (JAZZY / "lib/rmw_zenoh_cpp/rmw_zenohd").exists(),
                                 reason="needs ROS 2 Jazzy with rmw_zenoh_cpp in /opt/ros/jazzy")


class CppOnRouter:
    """A C++ program with --ros on ROS's router (rmw_zenohd of ros_env), ended by SIGTERM."""

    def __init__(self, port: int, program: str, *args, ready: bool = True):
        self.proc = subprocess.Popen([tool(program), "--connect", f"127.0.0.1:{port}", "--ros", "--ros-domain",
                                      str(LIVE_DOMAIN), *map(str, args)], stdout=subprocess.PIPE,
                                     stderr=subprocess.DEVNULL, text=True)
        if ready:
            assert self.proc.stdout.readline().strip() == "ready"

    def close(self):
        if self.proc.poll() is None:
            self.proc.terminate()
        self.proc.wait(10)


def camera_args(*extra):
    return ["--base", "live/cpp/color", "--encoding", "rgb8", "--size", W, H, "--fps", "20", "--seconds", "90", *extra]


@pytest.mark.jazzy
def test_rclcpp_reads_the_cpp_camera(ros_env, rosprobe):
    env, port = ros_env
    camera = CppOnRouter(port, "xblick-cpp-camera", *camera_args())
    try:
        # camera_info goes out with the frames, which the camera renders while somebody takes images (subscribed)
        reading = subprocess.Popen([str(rosprobe), "sub", "/live/cpp/color/image_raw", "sensor_msgs/msg/Image", "15"],
                                   env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        info = run(env, [str(rosprobe), "sub", "/live/cpp/color/camera_info", "sensor_msgs/msg/CameraInfo", "2"], 30)
        jpeg = run(env, [str(rosprobe), "sub", "/live/cpp/color/image_raw/compressed",
                         "sensor_msgs/msg/CompressedImage", "2"], 30)
        image, _ = reading.communicate(timeout=60)
    finally:
        if reading.poll() is None:
            reading.terminate()
            reading.wait(10)
        camera.close()
    totals = [int(re.search(r"TOTAL (\d+)", out)[1]) for out in (image, info, jpeg)]
    assert min(totals) > 3, (totals, image[-1000:])
    assert b"live_cpp_color".hex() in image  # the frame id in the bytes rclcpp got


@pytest.mark.jazzy
def test_rclcpp_reads_only_the_camera_info_of_the_cpp_camera(ros_env, rosprobe):
    """A ROS reader of camera_info alone gets it: the C++ camera counts it as a subscriber (subscribed) and sends each
    frame's camera_info without encoding an image."""
    env, port = ros_env
    camera = CppOnRouter(port, "xblick-cpp-camera", *camera_args())
    try:
        info = run(env, [str(rosprobe), "sub", "/live/cpp/color/camera_info", "sensor_msgs/msg/CameraInfo", "3"], 30)
    finally:
        camera.close()
    assert int(re.search(r"TOTAL (\d+)", info)[1]) > 3, info[-2000:]


@pytest.mark.jazzy
def test_cpp_reads_the_tf_static_of_a_ros_node_late(ros_env):
    env, port = ros_env
    process = subprocess.Popen([str(JAZZY / "lib/tf2_ros/static_transform_publisher"), "--x", "5", "--frame-id",
                                "ros_world", "--child-frame-id", "ros_thing"], env=env, stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL)
    try:
        time.sleep(2.0)
        probe = CppOnRouter(port, "xblick-cpp-probe", "--tf-static", "unused", "--via-ros", "--timeout", "15",
                            ready=False)
        out, _ = probe.proc.communicate(timeout=60)
        probe.close()
    finally:
        process.terminate()
        process.wait(10)
    assert {"parent": "ros_world", "child": "ros_thing", "x": 5} in [json.loads(line) for line in out.splitlines()], out


@pytest.mark.jazzy
def test_cpp_tf_static_to_a_late_ros_listener(ros_env):
    """The C++ camera's /tf_static, put once at its start, reaches tf2_echo started later (the cache's stand-in)."""
    env, port = ros_env
    camera = CppOnRouter(port, "xblick-cpp-camera", *camera_args("--tf"))
    try:
        time.sleep(1.0)
        out = run(env, [str(JAZZY / "lib/tf2_ros/tf2_echo"), "world", "live_cpp_color"], 6)
    finally:
        camera.close()
    assert "Translation: [1.000, 2.000, 3.000]" in out, out[-2000:]


@pytest.mark.jazzy
@pytest.mark.parametrize("writable", [False, True])
def test_ros_parameter_client_on_the_cpp_node(ros_env, rosprobe, writable):
    env, port = ros_env
    camera = CppOnRouter(port, "xblick-cpp-camera",
                         *camera_args("--params", *(["--ros-params-writable"] if writable else [])))
    try:
        listed = run(env, [str(rosprobe), "params", "/live/cpp/cpp_camera", "list"], 30)
        got = run(env, [str(rosprobe), "params", "/live/cpp/cpp_camera", "get", "pattern.shift"], 30)
        set_shift = run(env, [str(rosprobe), "params", "/live/cpp/cpp_camera", "set", "pattern.shift", "42"], 30)
        set_13 = run(env, [str(rosprobe), "params", "/live/cpp/cpp_camera", "set", "pattern.shift", "13"], 30)
    finally:
        camera.close()
    assert "NAME fps" in listed and "NAME pattern.shift" in listed, listed[-2000:]
    assert "VALUE pattern.shift 0" in got, got[-2000:]
    if writable:
        assert "SET 1" in set_shift and "SET 0 the camera refused 13" in set_13, set_shift + set_13
    else:
        assert f"SET 0 {ROS_SETS_OFF}" in set_shift and "SET 0" in set_13, set_shift + set_13


@pytest.mark.jazzy
def test_cpp_probe_reads_a_ros_image(ros_env, rosprobe):
    env, port = ros_env
    picture = np.arange(4 * 6 * 3, dtype=np.uint8).reshape(4, 6, 3)
    payload = bytes(numpy_to_image(picture, "rgb8", Header(Time(5, 0), "ros_cam")).serialize())
    publisher = subprocess.Popen([str(rosprobe), "pub", "/live/roscam/image_raw", "sensor_msgs/msg/Image",
                                  payload.hex(), "60"], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    probe = CppOnRouter(port, "xblick-cpp-probe", "--base", "live/roscam", "--transport", "ros", "--frames", "2",
                        "--timeout", "20", ready=False)
    try:
        out, _ = probe.proc.communicate(timeout=60)
    finally:
        probe.close()
        publisher.terminate()
        publisher.wait(10)
    lines = [json.loads(line) for line in out.splitlines()]
    assert probe.proc.returncode == 0 and len(lines) == 2, out
    assert all(line["checksum"] == checksum(picture) and line["width"] == 6 and line["seq"] == -1 for line in lines)


# ------------------------------------------------------------------------------- C++ forms to stock Lyrical readers

@pytest.mark.parametrize("codec, encoding, extra, topic_end, type_name, field, expected", [
    ("jpeg", "rgb8", (), "image_raw", "sensor_msgs/msg/Image", "header.frame_id", "lyr_cppforms_jpeg"),
    ("jpeg", "rgb8", (), "image_raw/compressed", "sensor_msgs/msg/CompressedImage", "format", "jpeg"),
    ("png", "rgb8", (), "image_raw/compressed", "sensor_msgs/msg/CompressedImage", "format", "png"),
    ("rvl", "16UC1", (), "image_raw/compressedDepth", "sensor_msgs/msg/CompressedImage", "format", "rvl"),
    ("jpeg", "rgb8", (), "camera_info", "sensor_msgs/msg/CameraInfo", "header.frame_id", "lyr_cppforms_jpeg"),
    ("jpeg", "rgb8", ("--points",), "cloud", "sensor_msgs/msg/PointCloud2", "header.frame_id", "lyr_cppforms_jpeg")])
def test_stock_lyrical_readers_take_every_form_of_a_cpp_camera(tmp_path_factory, codec, encoding, extra, topic_end,
                                                                type_name, field, expected):
    """Interop case 12, C++ half (spec 16.4): each form of xblick-cpp-camera reaches a stock Lyrical subscriber
    (``ros2 topic echo`` in the container of tests/test_ros_lyrical.py, XBLICK_ROS_LYRICAL_IMAGE), and no stock process
    aborts (the router stays up). The other C++ half, C++ readers of stock publishers, is in test_ros_lyrical.py."""
    lyr = pytest.importorskip("test_ros_lyrical")
    if not lyr.IMAGE or shutil.which("docker") is None:
        pytest.skip("XBLICK_ROS_LYRICAL_IMAGE (a docker image with ROS 2 Lyrical and rmw_zenoh_cpp) is not set")
    tmp = tmp_path_factory.mktemp("lyrical-cpp")
    port = lyr.free_port()
    box = lyr.Lyrical(tmp, port)
    camera = None
    try:
        box.start("ros2 run rmw_zenoh_cpp rmw_zenohd")
        end = time.monotonic() + 20
        while True:
            try:
                socket.create_connection(("127.0.0.1", port), timeout=0.2).close()
                break
            except OSError:
                assert time.monotonic() < end, "the container's router did not start"
                time.sleep(0.1)
        base = f"lyr/cppforms/{codec}"
        camera = subprocess.Popen([tool("xblick-cpp-camera"), "--connect", f"127.0.0.1:{port}", "--zenoh-mode",
                                   "client", "--ros-domain", str(lyr.DOMAIN), "--base", base, "--encoding", encoding,
                                   "--codec", codec, "--size", "64", "48", "--fps", "10", "--seconds", "60", *extra],
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        assert camera.stdout.readline().strip() == "ready", camera.stderr.read()
        out = box.run(f"ros2 topic echo --once --field {field} /{base}/{topic_end} {type_name}", 40)
        assert expected in out, out[-2000:]
        assert lyr._alive(box)
        assert camera.poll() is None, camera.stderr.read()
    finally:
        if camera is not None and camera.poll() is None:
            camera.terminate()
            camera.communicate(timeout=10)
        box.close()
