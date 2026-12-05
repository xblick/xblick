"""xblick.ros: the wire format of 0.6 (docs/project/one-wire-format-spec.md, "spec"): keys, attachment (ROS's 33 bytes
and our object, spec 5), QoS strings and tokens against bytes captured from ROS 2's demo nodes (talker, listener,
tf2_ros static_transform_publisher; the format is the same in Jazzy and Lyrical), the tokens of rmw_zenoh_cpp 0.10.6
(ROS 2 Lyrical) with their backends part (spec 4.8), the addresses of buffer types (spec 6), the hashes of spec 8,
the QoS parts of spec 13.2, the name helper (spec 14.4), and the RIHS01 hash against ROS's own hashes: always against
the table and msgdefs.py, and, where ROS 2 Jazzy is installed in /opt/ros/jazzy, against every message and service
type there (Jazzy, not a target of 0.6: the hashes of the types both have are the same)."""

import json
import re
from pathlib import Path

import pytest

from xblick import ros, topics
from xblick.msgdefs import CONTROLLER_MANAGER_MSGS, CONTROLLER_MANAGER_SRVS, MSGDEFS, SERVICE_EVENT_INFO, XBLICK_MSGS, \
    XBLICK_SRVS

JAZZY = Path("/opt/ros/jazzy/share")
# against a ROS 2 Jazzy install in /opt/ros/jazzy: skipped (conftest.py, "Jazzy, not a target of 0.6"); its hashes of
# ROS's types are Lyrical's, so the tests stay for a check against a Lyrical install
needs_ros = pytest.mark.jazzy
# our types and those of packages a base install lacks: hashes of our definitions (spec 8.7)
OURS = ("xblick_msgs/", "moveit_msgs/", "controller_manager_msgs/")

# captured on domain 87 from rmw_zenoh_cpp 0.2.13
TALKER_CHATTER = ("@ros2_lv/87/78cf7f7f723020cd89f943acf3eb2710/0/11/MP/%/%/talker/%chatter/std_msgs::msg::dds_::"
                  "String_/RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18/::,7:,:,:,,")
LISTENER_CHATTER = ("@ros2_lv/87/f54a4cdf922715d7d8be8d57bc314b9b/0/11/MS/%/%/listener/%chatter/std_msgs::msg::dds_::"
                    "String_/RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18/::,10:,:,:,,")
TALKER_NODE = "@ros2_lv/87/78cf7f7f723020cd89f943acf3eb2710/0/0/NN/%/%/talker"
TALKER_ROSOUT = ("@ros2_lv/87/78cf7f7f723020cd89f943acf3eb2710/0/1/MP/%/%/talker/%rosout/rcl_interfaces::msg::dds_::"
                 "Log_/RIHS01_e28ce254ca8abc06abf92773b74602cdbf116ed34fbaf294fb9f81da9f318eac/:1:,1000:,:10,0:,,")
STATIC_TF = ("@ros2_lv/87/35014fbe89d585c32f08f47d73e62323/0/11/MP/%/%/static_transform_publisher_QjRTOJWJVsBx8onc/"
             "%tf_static/tf2_msgs::msg::dds_::TFMessage_/RIHS01_e369d0f05a23ae52508854b66f6aa0437f3449d652e8cbf22d5abe8"
             "5d020f087/:1:,1:,:,:,,")
TALKER_GET = ("@ros2_lv/87/78cf7f7f723020cd89f943acf3eb2710/0/2/SS/%/%/talker/%talker%get_parameters/rcl_interfaces::"
              "srv::dds_::GetParameters_/RIHS01_bf9803d5c74cf989a5de3e0c2e99444599a627c7ff75f97b8c05b01003675cbc/::,"
              "1000:,:,:,,")
# captured on domain 77 from rmw_zenoh_cpp 0.10.6 (ROS 2 Lyrical): image_tools' cam2image publisher and showimage
# subscription of an Image topic, and the gid in the attachment of a cam2image sample (XXH3-128 of the whole token)
LYRICAL_CAM2IMAGE = ("@ros2_lv/77/1b98790c445491809533e78cc3304fd5/0/10/MP/%/%/cam2image/%lyrg%image_raw/sensor_msgs::"
                     "msg::dds_::Image_/RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47/"
                     "::2,10:,:,:,,/backends:cpu:")
LYRICAL_CAM2IMAGE_GID = "3d71c655915d7801d6885bcb18590281"
LYRICAL_SHOWIMAGE = ("@ros2_lv/77/16a25e588aeb51c11d8c2340714f13f/0/10/MS/%/%/showimage/%lyrg%image_raw/sensor_msgs::"
                     "msg::dds_::Image_/RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47/"
                     "::2,10:,:,:,,/backends:cpu:")
CHATTER_KEY = ("87/chatter/std_msgs::msg::dds_::String_/"
               "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18")
CHATTER_ATTACHMENT = bytes.fromhex("0300000000000000dca5f02d39ace8181031b1bb10e2fda68e3b7018e216540748")
CHATTER_PAYLOAD = bytes.fromhex("000100000f00000048656c6c6f20576f726c643a203300")  # "Hello World: 3"


def test_data_key_of_a_topic_and_a_service():
    assert ros.data_key(87, "/chatter", "std_msgs/msg/String", ros.hash_of("std_msgs/msg/String")) == CHATTER_KEY
    assert ros.data_key(87, "/talker/get_parameters", "rcl_interfaces/srv/GetParameters",
                        ros.hash_of("rcl_interfaces/srv/GetParameters")) == (
        "87/talker/get_parameters/rcl_interfaces::srv::dds_::GetParameters_/" + ros.hash_of(
            "rcl_interfaces/srv/GetParameters"))


def test_type_names():
    assert ros.dds_type("sensor_msgs/msg/Image") == "sensor_msgs::msg::dds_::Image_"
    assert ros.dds_type("rcl_interfaces/srv/SetParameters") == "rcl_interfaces::srv::dds_::SetParameters_"
    assert ros.type_of_dds("tf2_msgs::msg::dds_::TFMessage_") == "tf2_msgs/msg/TFMessage"
    with pytest.raises(ros.RosError):
        ros.dds_type("sensor_msgs/Image")


def test_topic_of_a_key_and_names_ros_refuses():
    assert ros.topic_of("test/camera/color/image_raw") == "/test/camera/color/image_raw"
    for bad in ("rc-visard/color/image_raw", "test/3d/points", "a//b"):
        with pytest.raises(ros.RosError):
            ros.topic_of(bad)
    assert ros.node_name_of("xblick test-camera") == "xblick_test_camera"
    assert ros.node_name_of("3d") == "_3d"
    assert ros.split_node("/test/camera/boxer") == ("/test/camera", "boxer")
    assert ros.split_node("/talker") == ("/", "talker")


def test_attachment_of_a_talker_sample():
    seq, stamp, gid = ros.decode_attachment(CHATTER_ATTACHMENT)
    assert seq == 3 and stamp > 1_700_000_000 * 10**9 and len(gid) == 16
    assert ros.encode_attachment(seq, stamp, gid) == CHATTER_ATTACHMENT
    assert ros.gid(TALKER_CHATTER) == gid  # rmw_zenoh's gid of the publisher's token: XXH3-128
    for bad in (b"", None, CHATTER_ATTACHMENT[:-1], CHATTER_ATTACHMENT[:16] + b"\x0f" + CHATTER_ATTACHMENT[17:],
                b'{"v":1,"seq":1}'):
        with pytest.raises(ros.RosError):  # rules 5.3.1 and 5.3.2: dropped
            ros.decode_attachment(bad)


TAILS = {"frame": {"v": 1, "seq": 7, "publish_ns": 123, "source": "test", "publish_called_ns": 120},
         "detections": {"v": 1, "seq": 7, "publish_ns": 123, "source": ""},
         "diagnostics": {"v": 1, "seq": 7, "publish_ns": 123, "source": "", "zid": "ab12"},
         "request": {"xblick_command": 1, "node": "ab12", "deadline_ns": 999},
         "reply": {"xblick_command": 1, "zid": "ab12", "clock_ns": 5, "checked": ["node", "deadline"]}}


@pytest.mark.parametrize("name", sorted(TAILS))
def test_attachment_with_our_object(name):
    """Spec 5.1, 5.2: ROS's 33 bytes, then our object as compact JSON; decoded back to the same fields."""
    gid = bytes(range(16))
    data = ros.encode_attachment(4, 123, gid, TAILS[name])
    assert data[:33] == ros.encode_attachment(4, 123, gid) and data[16] == 16
    assert data[33:] == json.dumps(TAILS[name], separators=(",", ":")).encode()
    assert ros.encode_attachment(4, 123, gid, data[33:]) == data  # the tail as bytes: the same
    decoded = ros.decode_attachment(data)
    assert (decoded.seq, decoded.source_ns, decoded.gid, decoded.tail_object()) == (4, 123, gid, TAILS[name])
    assert ros.frame_meta(decoded) == (TAILS[name] if TAILS[name].get("v") == 1 else None)


def test_attachment_rules_of_a_reader():
    """Spec 5.3.3 to 5.3.5: 33 bytes are valid without our fields; a tail that is an object of v 1 gives its fields;
    any other tail is no object of ours (None: the sample is kept as 33 bytes)."""
    gid = bytes(16)
    assert ros.frame_meta(ros.decode_attachment(ros.encode_attachment(1, 2, gid))) == {}
    for broken in (b"{", b"[1,2]", b'{"v":2,"seq":1}', b"\xff", b'"text"'):
        assert ros.frame_meta(ros.decode_attachment(ros.encode_attachment(1, 2, gid) + broken)) is None, broken


def test_escaping_of_the_backends_part():
    """Spec 4.8: pairs sorted by name, % ; : / escaped (% first), read back."""
    assert ros.escape_backend_field("a%b;c:d/e") == "a%25b%3Bc%3Ad%2Fe"
    assert ros.unescape_backend_field("a%25b%3Bc%3Ad%2Fe") == "a%b;c:d/e"
    assert ros.unescape_backend_field(ros.escape_backend_field("%3A")) == "%3A"
    assert ros.backends_part({"xblick": "pc", "cpu": ""}) == "backends:cpu:;xblick:pc"
    odd = "1:2/3"
    part = ros.publisher_backends(odd)
    assert part == "backends:cpu:;xblick:1%3A2%2F3" and ros.parse_backends(part) == {"cpu": "", "xblick": odd}
    token = ros.parse_token(LYRICAL_CAM2IMAGE.replace("/backends:cpu:", "/" + part))
    assert token.pc == odd and token.key().endswith("/" + part)
    assert ros.parse_token(LYRICAL_CAM2IMAGE).pc is None
    for bad in ("backends:cpu", "backends::x", "nobackends:cpu:"):
        with pytest.raises(ros.RosError):
            ros.parse_backends(bad)


@pytest.mark.parametrize("key", [TALKER_CHATTER, LISTENER_CHATTER, TALKER_NODE, TALKER_ROSOUT, STATIC_TF, TALKER_GET,
                                 LYRICAL_CAM2IMAGE, LYRICAL_SHOWIMAGE])
def test_tokens_of_ros_nodes_read_and_written_back(key):
    token = ros.parse_token(key)
    assert token.key() == key


def test_token_parts():
    t = ros.parse_token(STATIC_TF)
    assert (t.domain, t.kind, t.namespace, t.topic, t.type_name) == (87, "MP", "/", "/tf_static",
                                                                      "tf2_msgs/msg/TFMessage")
    assert t.qos == ros.TF_STATIC_QOS
    assert ros.parse_token(TALKER_GET).topic == "/talker/get_parameters"
    assert ros.parse_token(TALKER_ROSOUT).qos.lifespan == ("10", "0")
    assert ros.parse_token(TALKER_NODE).fully_qualified_node == "/talker"
    for bad in ("@ros2_lv/87/x", TALKER_CHATTER.replace("/MP/", "/XX/"), TALKER_CHATTER + "/extra",
                TALKER_CHATTER.replace(":,7:", ":7:")):
        with pytest.raises(ros.RosError):
            ros.parse_token(bad)


def test_lyrical_tokens_with_backends():
    """rmw_zenoh 0.10.x's optional 14th part: read and kept (the gid hashes the whole token); any other 14th part, and
    a 15th, refused."""
    t = ros.parse_token(LYRICAL_CAM2IMAGE)
    assert (t.kind, t.type_name, t.backends) == ("MP", "sensor_msgs/msg/Image", "backends:cpu:")
    assert ros.parse_token(LYRICAL_SHOWIMAGE).backends == ros.CPU_BACKENDS
    assert ros.parse_token(TALKER_CHATTER).backends is None
    assert ros.gid(LYRICAL_CAM2IMAGE).hex() == LYRICAL_CAM2IMAGE_GID
    for bad in (LYRICAL_CAM2IMAGE.replace("/backends:", "/b:"), LYRICAL_CAM2IMAGE + "/backends:cpu:",
                TALKER_NODE + "/backends:cpu:"):
        with pytest.raises(ros.RosError):
            ros.parse_token(bad)


def test_buffer_types_say_cpu_backends():
    """Spec 6.1.5, 6.2.5: a volatile reader of a buffer type says exactly backends:cpu:, a publisher
    backends:cpu:;xblick:<PC id>; transient local, services and other types say nothing; a message type of unknown
    buffer status is refused."""
    assert ros.backends_of(ros.SUBSCRIPTION, "sensor_msgs/msg/Image", ros.STREAM_QOS) == "backends:cpu:"
    assert ros.backends_of(ros.SUBSCRIPTION, "xblick_msgs/msg/CompressedPointCloud2", ros.STREAM_QOS) == ros.CPU_BACKENDS
    assert ros.backends_of(ros.PUBLISHER, "sensor_msgs/msg/Image", ros.STREAM_QOS, "pc-1") == "backends:cpu:;xblick:pc-1"
    with pytest.raises(ros.RosError, match="PC id"):
        ros.backends_of(ros.PUBLISHER, "sensor_msgs/msg/Image", ros.STREAM_QOS)
    assert ros.backends_of(ros.SUBSCRIPTION, "sensor_msgs/msg/PointCloud2", ros.Qos(depth=10)) == "backends:cpu:"
    assert ros.backends_of(ros.SUBSCRIPTION, "sensor_msgs/msg/CompressedImage", ros.STREAM_QOS) == "backends:cpu:"
    assert ros.backends_of(ros.SUBSCRIPTION, "sensor_msgs/msg/Image",
                           ros.Qos(durability=ros.TRANSIENT_LOCAL, depth=1)) is None
    assert ros.backends_of(ros.PUBLISHER, "xblick_msgs/msg/Rays", ros.Qos(durability=ros.TRANSIENT_LOCAL),
                           "pc") is None
    assert ros.backends_of(ros.SERVICE, "rcl_interfaces/srv/GetParameters", ros.PARAMETERS_QOS) is None
    for plain in ("sensor_msgs/msg/CameraInfo", "tf2_msgs/msg/TFMessage", "rcl_interfaces/msg/ParameterEvent"):
        assert ros.backends_of(ros.SUBSCRIPTION, plain, ros.STREAM_QOS) is None
    with pytest.raises(ros.RosError, match="BUFFER_FIELDS"):
        ros.backends_of(ros.SUBSCRIPTION, "sensor_msgs/msg/Range", ros.STREAM_QOS)
    key = ros.data_key(77, "/lyrg/image_raw", "sensor_msgs/msg/Image", ros.hash_of("sensor_msgs/msg/Image"))
    assert ros.cpu_group_key(key) == key + "/_buf_cpu"


def test_keys_patterns_and_addresses():
    """Spec 3.5, 3.6, 6, 12.2."""
    image = ros.hash_of("sensor_msgs/msg/Image")
    key = ros.data_key(0, "/test/camera/color/image_raw", "sensor_msgs/msg/Image", image)
    assert key == ("0/test/camera/color/image_raw/sensor_msgs::msg::dds_::Image_/RIHS01_d31d41a9a4c4bc8eae9be757b0beed"
                   "306564f7526c88ea6a4588fb9582527d47")
    pattern = ros.data_pattern(0, "/test/camera/color/image_raw", "sensor_msgs/msg/Image")
    assert pattern == key.rsplit("/", 1)[0] + "/*"
    pc = "2f1c6a0e-8d4b-4f57-9c1a-0b3e5d7f9a11"  # a boot id is a key chunk as it is (spec 6.5)
    assert [ros.address(key, g, pc) for g in ros.ADDRESSES] == [key, key + "/_buf_cpu", key + "/_buf_xblick_shm/" + pc,
                                                                key + "/_buf_xblick_cuda/" + pc]
    assert (ros.shm_group_key(key, pc), ros.cuda_group_key(key, pc)) == (key + "/_buf_xblick_shm/" + pc,
                                                                         key + "/_buf_xblick_cuda/" + pc)
    assert ros.shm_group_key(key, "a:b/c%d;*$#?") == key + "/_buf_xblick_shm/a%3Ab%2Fc%25d%3B%2A%24%23%3F"
    for wrong in (lambda: ros.address(key, ros.SHM_GROUP), lambda: ros.shm_group_key(key, ""),
                  lambda: ros.ring_address(key, ros.CPU_GROUP, pc)):
        with pytest.raises(ros.RosError):
            wrong()  # a ring address names one PC; no other address does
    assert ros.buffer_key(key, bytes(range(16))) == key + "/_buf/000102030405060708090a0b0c0d0e0f"
    for k in (key, key + "/_buf_cpu", key + "/_buf_xblick_shm/" + pc):
        assert ros.hash_of_key(k) == image
        parts = ros.parse_key(k)
        assert (parts.domain, parts.topic, parts.type_name, parts.type_hash) == (
            0, "/test/camera/color/image_raw", "sensor_msgs/msg/Image", image)
    parts = ros.parse_key(ros.cuda_group_key(key, "a:b/c"))
    assert (parts.group, parts.pc_id) == (ros.CUDA_GROUP, "a:b/c")
    assert ros.parse_key(key + "/_buf_cpu").pc_id is None
    assert ros.hash_of_key("xblick/0/test/camera/color/info") is None and ros.parse_key("a/b") is None
    with pytest.raises(ros.RosError, match="at most 247"):
        ros.check_ros_name("/" + "a" * 247)
    ros.check_ros_name("/" + "a" * 246)


def test_rows_of_section_9_name_their_topics():
    """Spec 9: the topics and our keys of 0.6 (``topics``)."""
    base = "test/camera/color"
    assert (topics.image_raw(base), topics.compressed(base), topics.compressed_depth(base), topics.camera_info(base)) == (
        "/test/camera/color/image_raw", "/test/camera/color/image_raw/compressed",
        "/test/camera/color/image_raw/compressedDepth", "/test/camera/color/camera_info")
    assert (topics.cloud(base), topics.cloud_compressed(base), topics.cloud_rays(base)) == (
        "/test/camera/color/cloud", "/test/camera/color/cloud/compressed", "/test/camera/color/cloud/rays")
    assert (topics.tf("test/camera"), topics.tf_static("test/camera"), topics.diagnostics("test/camera")) == (
        "/tf", "/tf_static", "/diagnostics")
    assert topics.imu("test/camera") == "/test/camera/imu"
    assert topics.clock("sim") == "/sim/clock" and topics.events(3, "sim") == "xblick/3/sim/events"
    assert topics.controller_command("robot", "arms") == "/robot/controller/arms/command"
    assert topics.commanded("robot", "joints") == "/robot/commanded/joints"  # decision 29 (a): no command topic
    assert not any(ros.commanding(topics.commanded("robot", n)) for n in ("joints", "tf"))
    assert topics.info(3, base) == "xblick/3/test/camera/color/info"
    assert topics.alive(3, base, "pc", "id") == "xblick/3/test/camera/color/info/pc/id"
    assert topics.want(3, base, "pc", "id") == "xblick/3/test/camera/color/want/pc/id"
    assert topics.wanted_stream(3, topics.want(3, base, "pc", "id")) == base
    assert topics.sent(3, "robot/joint_states") == "xblick/3/robot/joint_states/sent"
    assert topics.base_of_info(3, topics.info(3, base)) == base


def test_name_helper():
    """Spec 14.4."""
    assert topics.ros_part(16282) == "t_3f9a" and topics.ros_part(0) == "t_0"
    assert topics.ros_part("mask") == "mask" and topics.ros_part("3d-box") == "t_3d_box" and topics.ros_part("") == "t_"
    assert topics.ros_part("a.b c") == "a_b_c"
    assert topics.ros_topic("track", 16282, "mask") == "/track/t_3f9a/mask"
    for bad in (-1, True, 1.5, None):
        with pytest.raises(ros.RosError):
            topics.ros_part(bad)
    with pytest.raises(ros.RosError):
        topics.ros_topic(*["abcdefghij"] * 30)
    with pytest.raises(ros.RosError):
        topics.ros_topic()


def test_removed_switch_and_commands(monkeypatch):
    """Spec 15: XBLICK_ROS ends a program with one line; spec 9.9: command topics, and the one place of the rule for
    a command without our object."""
    monkeypatch.setenv("XBLICK_ROS", "0")
    with pytest.raises(ros.RosError, match="removed in xblick 0.6"):
        ros.check_environment()
    monkeypatch.delenv("XBLICK_ROS")
    ros.check_environment()
    assert ros.commanding("/robot/controller/arms/command") and ros.commanding("/robot/command/joints")
    assert not ros.commanding("/robot/controller/arms/status")
    assert ros.accepts_plain_command() is False


def _has_uint8_sequence(type_name: str, lookup) -> bool:
    """Lyrical's rule (rosidl_typesupport_fastrtps_c's has_buffer_fields): an unbounded uint8[] (also char[]) field of
    the type or of a type it uses."""
    full = ros._full(ros._individual(type_name, lookup(type_name)), lookup)
    described = [full["type_description"], *full["referenced_type_descriptions"]]
    return any(f["type"]["type_id"] == 3 + 144 for d in described for f in d["fields"])


def test_buffer_fields_holds_every_message_type():
    """Every message type offered to ROS has its buffer status; for those in msgdefs.py it follows Lyrical's rule."""
    assert set(ros.BUFFER_FIELDS) == {t for t in ros.TYPE_HASHES if "/msg/" in t}
    both = sorted(set(MSGDEFS) & set(ros.BUFFER_FIELDS))
    assert len(both) >= 14
    for t in both:
        assert _has_uint8_sequence(t, ros.msgdefs_lookup(t, MSGDEFS[t])) == ros.BUFFER_FIELDS[t], t


def test_qos_strings():
    """Spec 13.1, 13.2: the QoS part of every endpoint of ours."""
    assert ros.STREAM_QOS.key() == "::,1:,:,:,,"
    assert ros.TF_QOS.key() == "::,100:,:,:,,"
    assert ros.TF_STATIC_READ_QOS.key() == ":1:,100:,:,:,,"
    from xblick import camera, points
    assert points.RAYS_QOS.key() == ":1:,1:,:,:,,"
    assert camera.blocking_qos().key() == "::2,1:,:,:,,"
    assert ros.Qos(depth=7).key() == "::,7:,:,:,,"
    assert ros.TF_STATIC_QOS.key() == ":1:,1:,:,:,,"
    assert ros.PARAMETERS_QOS.key() == "::,1000:,:,:,,"
    assert ros.Qos().key() == "::,:,:,:,,"
    assert ros.Qos(reliability=ros.BEST_EFFORT, depth=5).key() == "2::,5:,:,:,,"
    assert ros.Qos.parse(":1:,1000:,:10,0:,,").key() == ":1:,1000:,:10,0:,,"


def test_domain_id(monkeypatch):
    monkeypatch.delenv("ROS_DOMAIN_ID", raising=False)
    assert ros.domain_from(None) == 0
    monkeypatch.setenv("ROS_DOMAIN_ID", "42")
    assert ros.domain_from(None) == 42
    assert ros.domain_from("7") == 7
    for bad in ("-1", "x"):
        with pytest.raises(ros.RosError):
            ros.domain_from(bad)
    monkeypatch.setenv("ROS_DOMAIN_ID", "abc")
    with pytest.raises(ros.RosError, match="ROS_DOMAIN_ID"):
        ros.domain_from(None)


def test_hash_of_msgdefs_types_is_the_table():
    """The hash implementation over msgdefs.py gives the table's hash of every type both have."""
    both = sorted(set(MSGDEFS) & set(ros.TYPE_HASHES))
    assert len(both) >= 14
    for t in both:
        assert ros.message_hash(t, ros.msgdefs_lookup(t, MSGDEFS[t])) == ros.TYPE_HASHES[t], t


def test_unknown_type_has_no_hash():
    with pytest.raises(ros.RosError, match="no type hash"):
        ros.hash_of("xblick_msgs/msg/Unknown")


# spec 8: the hashes both implementations give
SPEC_HASHES = {
    "xblick_msgs/msg/ShmImage": "RIHS01_1bb0d18e6867c519bba51bbdcb6c37aa98b4b73d8040e2cf95e30fa315796b1e",
    "xblick_msgs/msg/CudaImage": "RIHS01_f3bb3377002180bbe17396199728a4cf519b140ce721067c35b0f8b1c69563f6",
    "xblick_msgs/msg/ShmPointCloud2": "RIHS01_7416bea9a82942ee441c5bd24374104387c2ba9e85ac11cd69d567b934677ba2",
    "xblick_msgs/msg/CudaPointCloud2": "RIHS01_93413df7997edec69a7b4c292ca88af30e38381f9fb30cfb5e887e59c2b78654",
    "xblick_msgs/msg/CompressedPointCloud2": "RIHS01_4bf028eda97b77d5ecfa61321c5552fb02a6eb3bcf1845998d9227c5748007b1",
    "xblick_msgs/msg/Rays": "RIHS01_fb27c0a96089442b3cf85289402b194a7a3bd300800eca6ba0be0c8dcf904ddb",
    "xblick_msgs/srv/TorqueStep": "RIHS01_bec2df1879558c3293f3c801ee3a4b743a51e70f408a9daa9045092616248908",
    "xblick_msgs/srv/CreateController": "RIHS01_a35cb2f8fc1e2892a653c74e83be36d9995ff9cc54adba79c87271f518cfbd27",
    "xblick_msgs/srv/GetControllerConfig": "RIHS01_5e93a401067be8f1b67f6bffaba5189d62a727933f619978e2973ea3e3bbf8f1",
    "xblick_msgs/srv/GetConfigFile": "RIHS01_f72d342dc0d297c924ad249fc0dee0315aab43b39c09ef0fd91cf626e9a8eb7e",
    "moveit_msgs/msg/RobotState": "RIHS01_7c516dc15713e545cb2836c5ca745fbdcfcc10de4855a41c83e6b4bf1afc3f83",
    "sensor_msgs/msg/PointCloud2": "RIHS01_9198cabf7da3796ae6fe19c4cb3bdd3525492988c70522628af5daa124bae2b5",
    "rcl_interfaces/srv/ListParameters": "RIHS01_3e6062bfbb27bfb8730d4cef2558221f51a11646d78e7bb30a1e83afac3aad9d",
}
_TIME = "int32 sec\nuint32 nanosec\n"


def _service_lookup(name: str) -> str:
    return {"service_msgs/msg/ServiceEventInfo": SERVICE_EVENT_INFO, "builtin_interfaces/msg/Time": _TIME,
            **CONTROLLER_MANAGER_MSGS}[name]


def test_hashes_of_section_8():
    """Our texts (msgdefs.XBLICK_MSGS, XBLICK_SRVS) give the hashes of spec 8, and the table holds them; so do
    moveit_msgs' RobotState and the controller manager's services of our definitions (spec 8.7)."""
    for t, (request, response) in XBLICK_SRVS.items():
        assert ros.service_hash(t, request, response, _service_lookup) == SPEC_HASHES[t] == ros.TYPE_HASHES[t], t
    for t in XBLICK_MSGS:
        assert ros.message_hash(t, ros.msgdefs_lookup(t, MSGDEFS[t])) == SPEC_HASHES[t] == ros.TYPE_HASHES[t], t
    for t in ("moveit_msgs/msg/RobotState", "sensor_msgs/msg/PointCloud2"):
        assert ros.message_hash(t, ros.msgdefs_lookup(t, MSGDEFS[t])) == SPEC_HASHES[t] == ros.TYPE_HASHES[t], t
    for t, (request, response) in CONTROLLER_MANAGER_SRVS.items():
        assert ros.service_hash(t, request, response, _service_lookup) == ros.TYPE_HASHES[t], t
    assert ros.TYPE_HASHES["rcl_interfaces/srv/ListParameters"] == SPEC_HASHES["rcl_interfaces/srv/ListParameters"]


def _jazzy_lookup(name: str) -> str:
    pkg, kind, typ = name.split("/")
    return (JAZZY / pkg / kind / f"{typ}.msg").read_text()


def _ros_hash(path: Path) -> str:
    name = "/".join(path.with_suffix("").parts[-3:])
    data = json.loads(path.read_text())
    return next(h["hash_string"] for h in data["type_hashes"] if h["type_name"] == name)


@needs_ros
def test_table_holds_ros_own_hashes():
    """Every hash of the table is ROS's own; vision_msgs (not part of a base Jazzy install, package
    ros-jazzy-vision-msgs) checked when installed."""
    for t, h in ros.TYPE_HASHES.items():
        path = JAZZY / f"{t}.json"
        if t.startswith(OURS) or (t.startswith("vision_msgs/") and not path.exists()):
            continue
        assert _ros_hash(path) == h, t


@needs_ros
@pytest.mark.skipif(not (JAZZY / "vision_msgs").is_dir(), reason="needs ros-jazzy-vision-msgs")
def test_vision_msgs_definitions_are_ros_own():
    """msgdefs.py's vision_msgs definitions hash like the installed package's, nested types included."""
    for path in sorted((JAZZY / "vision_msgs" / "msg").glob("*.json")):
        name = "/".join(path.with_suffix("").parts[-3:])
        for h in json.loads(path.read_text())["type_hashes"]:
            if h["type_name"] in MSGDEFS:
                t = h["type_name"]
                assert ros.message_hash(t, ros.msgdefs_lookup(t, MSGDEFS[t])) == h["hash_string"], (name, t)


@needs_ros
def test_buffer_fields_by_the_definitions_of_ros():
    for t, buffer in ros.BUFFER_FIELDS.items():
        if not t.startswith(("vision_msgs/", *OURS)):
            assert _has_uint8_sequence(t, _jazzy_lookup) == buffer, t


@needs_ros
def test_hash_of_every_installed_message_and_service():
    """rosidl's algorithm, reimplemented, against every .msg and .srv of a ROS 2 Jazzy install with its .json."""
    checked = 0
    for path in sorted(JAZZY.glob("*/msg/*.msg")) + sorted(JAZZY.glob("*/srv/*.srv")):
        if not path.with_suffix(".json").exists():
            continue
        name = "/".join(path.with_suffix("").parts[-3:])
        if path.suffix == ".msg":
            got = ros.message_hash(name, _jazzy_lookup)
        else:
            request, response = re.split(r"^---[ \t]*$", path.read_text(), maxsplit=1, flags=re.M)
            got = ros.service_hash(name, request, response, _jazzy_lookup)
        assert got == _ros_hash(path.with_suffix(".json")), name
        checked += 1
    assert checked > 200  # 252 types in a ROS 2 Jazzy install with demo_nodes_cpp and tf2_ros (2026-11-17)


def test_a_tail_is_ours_only_as_cpp_reads_it():
    """frame_meta takes a tail as C++'s tail_is_frame does: a JSON object from the first byte on with the integer v 1;
    {"v":true}, {"v":1.0} and leading whitespace are no object of ours (a Python reader took them, a C++ one not)."""
    def meta(tail):
        return ros.frame_meta(ros.Attachment(1, 0, bytes(16), tail))

    assert meta(b'{"v":1,"seq":3}') == {"v": 1, "seq": 3} and meta(b"") == {}
    for tail in (b'{"v":true}', b'{"v":1.0}', b' {"v":1}', b'{"v":2}', b"[1]"):
        assert meta(tail) is None, tail


def test_a_domain_id_has_the_upper_bound_of_cpp():
    assert ros.domain_from(2**31 - 1) == 2**31 - 1
    with pytest.raises(ros.RosError, match="from 0 to 2147483647"):
        ros.domain_from(2**31)
