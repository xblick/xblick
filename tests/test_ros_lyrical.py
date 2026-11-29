"""The one wire format of 0.6 against ROS 2 Lyrical's own programs on rmw_zenoh_cpp 0.10.x, in a docker container:
its router (rmw_zenohd) on a free port of the host's network, image_tools' cam2image and showimage (rclcpp), ``ros2
topic echo``, ``ros2 topic pub``, ``ros2 topic list`` and ``ros2 param`` (rclpy). Lyrical's publishers send Image,
CompressedImage and PointCloud2 on buffer addresses (ros.BUFFER_FIELDS), which our readers take; every form of ours
reaches the stock readers, and no stock process aborts (docs/project/one-wire-format-spec.md, section 16.3).

Skipped unless XBLICK_ROS_LYRICAL_IMAGE names a docker image with ROS 2 Lyrical in /opt/ros/lyrical, rmw_zenoh_cpp,
image_tools and ros2cli. tests/ros/lyrical.Dockerfile builds such an image. The C++ case also needs XBLICK_CPP_BUILD (as tests/test_cpp_ros.py)."""

import json
import os
import shutil
import socket
import subprocess
import threading
import time
import uuid

import numpy as np
import pytest

from xblick import ros, session, topics
from xblick.camera import CameraPublisher, ImageSubscriber
from xblick.controller import CommandSubscriber
from xblick.msg import CameraInfo, PointField
from xblick.parameters import Parameters
from xblick.points import PointCloudPublisher, PointCloudSubscriber

IMAGE = os.environ.get("XBLICK_ROS_LYRICAL_IMAGE", "")
pytestmark = pytest.mark.skipif(not IMAGE or shutil.which("docker") is None,
                                reason="XBLICK_ROS_LYRICAL_IMAGE (a docker image with ROS 2 Lyrical and rmw_zenoh_cpp) "
                                       "is not set, or docker is missing")
DOMAIN = 77
LYRICAL = "/opt/ros/lyrical"
CONFIGS = f"{LYRICAL}/share/rmw_zenoh_cpp/config"


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def with_port(text: str, endpoint: str, port: int) -> str:
    """ROS's default config with ``endpoint`` (its one line outside the comments) on ``port`` of 127.0.0.1."""
    lines = text.splitlines()
    hits = [i for i, line in enumerate(lines) if endpoint in line and not line.lstrip().startswith("//")]
    assert len(hits) == 1, hits
    lines[hits[0]] = lines[hits[0]].replace(endpoint, f'"tcp/127.0.0.1:{port}"')
    return "\n".join(lines) + "\n"


class Lyrical:
    """The container: ``start(command)`` runs a ROS program in it (ended with the container), ``run(command,
    timeout)`` one to its end and returns its output."""

    def __init__(self, tmp, port: int):
        self.name = f"xblick-test-lyrical-{uuid.uuid4().hex[:8]}"
        self.tmp = tmp  # the container's /cfg
        subprocess.run(["docker", "run", "-d", "--rm", "--name", self.name, "--network", "host", "-v", f"{tmp}:/cfg",
                        IMAGE, "sleep", "infinity"], check=True, capture_output=True, timeout=120)
        self.env = (f"source {LYRICAL}/setup.bash && export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID={DOMAIN} "
                    "ZENOH_ROUTER_CONFIG_URI=/cfg/router.json5 ZENOH_SESSION_CONFIG_URI=/cfg/session.json5 "
                    "ROS_LOG_DIR=/tmp/roslog && ")
        for name, endpoint in (("ROUTER", '"tcp/[::]:7447"'), ("SESSION", '"tcp/localhost:7447"')):
            text = self.run(f"cat {CONFIGS}/DEFAULT_RMW_ZENOH_{name}_CONFIG.json5", 30, check=True)
            (tmp / f"{name.lower()}.json5").write_text(with_port(text, endpoint, port))

    def run(self, command: str, timeout: float, check: bool = False) -> str:
        done = subprocess.run(["docker", "exec", self.name, "bash", "-c", self.env + f"timeout {timeout} {command}"],
                              capture_output=True, text=True, timeout=timeout + 30)
        if check:
            assert done.returncode == 0, done.stderr
        return done.stdout + done.stderr

    def start(self, command: str):
        subprocess.run(["docker", "exec", "-d", self.name, "bash", "-c", self.env + f"exec {command}"], check=True,
                       timeout=30)

    def close(self):
        subprocess.run(["docker", "rm", "-f", self.name], capture_output=True, timeout=60)


@pytest.fixture(scope="module")
def lyrical(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("lyrical")
    port = free_port()
    box = Lyrical(tmp, port)
    try:
        box.start("ros2 run rmw_zenoh_cpp rmw_zenohd")
        end = time.monotonic() + 20
        while True:
            try:
                socket.create_connection(("127.0.0.1", port), timeout=0.2).close()
                break
            except OSError:
                if time.monotonic() > end:
                    raise
                time.sleep(0.1)
        yield box, port
    finally:
        box.close()


@pytest.fixture
def ours(lyrical):
    _, port = lyrical
    with session.open_session(connect=[f"tcp/127.0.0.1:{port}"],
                              ros_options=session.RosOptions(DOMAIN, "xblick_lyrical")) as s:
        yield s


def test_we_read_cam2image(lyrical, ours):
    """rclcpp's Image publisher: the frames come on <key>/_buf_cpu."""
    box, _ = lyrical
    reader = ImageSubscriber(ours, "lyr/cpp", transport="raw")
    try:
        box.start("ros2 run image_tools cam2image --ros-args -p burger_mode:=true -p show_camera:=false "
                  "-p frequency:=10.0 -r image:=/lyr/cpp/image_raw")
        frame = reader.latest(timeout=20.0)
    finally:
        reader.close()
    assert frame is not None and frame.image.shape == (240, 320, 3)


def test_auto_reads_cam2image_by_its_topic_and_by_our_stream_name(lyrical, ours):
    """cam2image on its own topic name (/lyr/any/image) and on our stream's ROS form (/lyr/only/image_raw): both read
    with auto (a ROS topic of any name; auto's ROS form when only ROS publishes the stream)."""
    box, _ = lyrical
    by_topic = ImageSubscriber(ours, "/lyr/any/image", transport="auto")
    by_stream = ImageSubscriber(ours, "lyr/only", transport="auto")
    try:
        for topic in ("/lyr/any/image", "/lyr/only/image_raw"):
            box.start("ros2 run image_tools cam2image --ros-args -p burger_mode:=true -p show_camera:=false "
                      f"-p frequency:=10.0 -r image:={topic}")
        frames = []
        for reader in (by_topic, by_stream):
            end = time.monotonic() + 20.0
            frame = None
            while frame is None and time.monotonic() < end:
                frame = reader.latest(timeout=0.2)
            frames.append((frame, reader.transport))
    finally:
        by_topic.close()
        by_stream.close()
    for frame, transport in frames:
        assert frame is not None and frame.image.shape == (240, 320, 3) and transport == "raw"


def test_we_read_rclpy_image_and_cloud(lyrical, ours):
    box, _ = lyrical
    images = ImageSubscriber(ours, "lyr/py", transport="raw")
    clouds = PointCloudSubscriber(ours, "lyr/py", transport="raw")
    try:
        box.start("ros2 topic pub -r 10 /lyr/py/image_raw sensor_msgs/msg/Image "
                  "'{height: 2, width: 3, encoding: mono8, step: 3, data: [1, 2, 3, 4, 5, 6]}'")
        box.start("ros2 topic pub -r 10 /lyr/py/cloud sensor_msgs/msg/PointCloud2 '{height: 1, width: 2, fields: "
                  "[{name: x, offset: 0, datatype: 7, count: 1}], point_step: 4, row_step: 8, "
                  "data: [0, 0, 128, 63, 0, 0, 0, 64], is_dense: true}'")
        frame = images.latest(timeout=20.0)
        cloud = clouds.latest(timeout=20.0)
    finally:
        images.close()
        clouds.close()
    assert frame is not None and frame.image.reshape(-1).tolist() == [1, 2, 3, 4, 5, 6]
    assert cloud is not None and cloud.points["x"].reshape(-1).tolist() == [1.0, 2.0]


def test_lyrical_reads_our_camera(lyrical, ours):
    box, _ = lyrical
    camera = CameraPublisher(ours, "lyr/xb/color", encoding="rgb8", frame_id="lyr_xb",
                             camera_info=CameraInfo(height=48, width=64))
    stop = []

    def send():
        while not stop:
            camera.publish(np.full((48, 64, 3), 7, np.uint8))
            time.sleep(0.05)
    sender = threading.Thread(target=send, daemon=True)
    sender.start()
    try:
        out = box.run("ros2 topic echo --once --field header.frame_id /lyr/xb/color/image_raw "
                      "sensor_msgs/msg/Image", 40)
    finally:
        stop.append(True)
        sender.join()
        camera.close()
    assert "lyr_xb" in out, out[-2000:]


def test_cpp_reads_cam2image(lyrical):
    from test_cpp_interop import BUILD, tool
    if not BUILD:
        pytest.skip("XBLICK_CPP_BUILD (the C++ build directory) is not set")
    box, port = lyrical
    box.start("ros2 run image_tools cam2image --ros-args -p burger_mode:=true -p show_camera:=false "
              "-p frequency:=10.0 -r image:=/lyr/cpp2/image_raw")
    # the options of 0.6 (no --ros, transport raw): passes once the C++ side of 0.6 is merged
    probe = subprocess.run([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--ros-domain",
                            str(DOMAIN), "--base", "lyr/cpp2", "--transport", "raw", "--frames", "2",
                            "--timeout", "20"],
                           capture_output=True, text=True, timeout=60)
    lines = [json.loads(line) for line in probe.stdout.splitlines()]
    assert probe.returncode == 0 and len(lines) == 2, probe.stdout + probe.stderr


def test_cpp_auto_reads_cam2image_by_its_topic_and_by_our_stream_name(lyrical):
    """As the Python case: xblick-cpp-probe with auto reads cam2image on its own topic name (/lyr/cppany/image, a ROS
    name) and on our stream's ROS form (/lyr/cpponly/image_raw, auto's ROS form)."""
    from test_cpp_interop import BUILD, tool
    if not BUILD:
        pytest.skip("XBLICK_CPP_BUILD (the C++ build directory) is not set")
    box, port = lyrical
    for topic in ("/lyr/cppany/image", "/lyr/cpponly/image_raw"):
        box.start("ros2 run image_tools cam2image --ros-args -p burger_mode:=true -p show_camera:=false "
                  f"-p frequency:=10.0 -r image:={topic}")
    for base in ("/lyr/cppany/image", "lyr/cpponly"):
        probe = subprocess.run([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--ros-domain",
                                str(DOMAIN), "--base", base, "--transport", "auto", "--frames", "2", "--timeout", "20"],
                               capture_output=True, text=True, timeout=60)
        lines = [json.loads(line) for line in probe.stdout.splitlines()]
        assert probe.returncode == 0 and len(lines) == 2, probe.stdout + probe.stderr
        assert {(line["transport"], line["height"], line["width"]) for line in lines} == {("raw", 240, 320)}, lines


def test_lyrical_publishers_say_backends_for_our_buffer_types(lyrical, ours):
    """A Lyrical publisher's token ends in backends exactly for the types that ros.BUFFER_FIELDS marks."""
    box, _ = lyrical
    types = ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/PointCloud2",
             "sensor_msgs/msg/CameraInfo", "tf2_msgs/msg/TFMessage")
    for i, type_name in enumerate(types):
        box.start(f"ros2 topic pub -r 1 /lyr/tok/t{i} {type_name} '{{}}'")
    tokens = []
    watch = ros._raw(ours).liveliness().declare_subscriber(
        f"@ros2_lv/{DOMAIN}/**/MP/**", lambda s: tokens.append(str(s.key_expr)), history=True)
    try:
        end = time.monotonic() + 20
        while time.monotonic() < end:
            found = {t.topic: t for t in map(ros.parse_token, list(tokens)) if t.topic.startswith("/lyr/tok/")}
            if len(found) == len(types):
                break
            time.sleep(0.2)
    finally:
        watch.undeclare()
    assert len(found) == len(types), sorted(found)
    for i, type_name in enumerate(types):
        token = found[f"/lyr/tok/t{i}"]
        assert token.type_name == type_name
        assert (token.backends == ros.CPU_BACKENDS) == ros.BUFFER_FIELDS[type_name], token.key()


def _sending(publish, period: float = 0.05):
    """A thread that calls ``publish()`` every ``period`` s until the returned stop() is called."""
    stop = threading.Event()

    def run():
        while not stop.is_set():
            publish()
            stop.wait(period)
    thread = threading.Thread(target=run, daemon=True)
    thread.start()

    def end():
        stop.set()
        thread.join()
    return end


def _alive(box) -> bool:
    """The container's router is still alive: no stock process took it down (a wrong attachment aborts readers)."""
    return "rmw_zenohd" in box.run("ps -eo args", 20)


@pytest.mark.parametrize("codec, field, topic_end, type_name", [
    ("jpeg", "format", "image_raw/compressed", "sensor_msgs/msg/CompressedImage"),
    ("png", "format", "image_raw/compressed", "sensor_msgs/msg/CompressedImage"),
    (None, "header.frame_id", "camera_info", "sensor_msgs/msg/CameraInfo"),
    ("rvl", "format", "image_raw/compressedDepth", "sensor_msgs/msg/CompressedImage")])
def test_stock_readers_take_every_form_of_ours(lyrical, ours, codec, field, topic_end, type_name):
    """``ros2 topic echo`` (a stock reader, with our object after ROS's 33 bytes) takes the compressed forms, RVL on
    compressedDepth, and camera_info; the router stays up."""
    box, _ = lyrical
    depth = codec == "rvl"
    camera = CameraPublisher(ours, f"lyr/forms/{codec}", encoding="16UC1" if depth else "rgb8", frame_id="lyr_forms",
                             camera_info=CameraInfo(height=48, width=64), codec=codec or "jpeg")
    image = np.full((48, 64), 700, np.uint16) if depth else np.full((48, 64, 3), 7, np.uint8)
    end = _sending(lambda: camera.publish(image))
    try:
        out = box.run(f"ros2 topic echo --once --field {field} /lyr/forms/{codec}/{topic_end} {type_name}", 40)
    finally:
        end()
        camera.close()
    expected = {"format": "rvl" if depth else codec, "header.frame_id": "lyr_forms"}[field]
    assert expected in out, out[-2000:]
    assert _alive(box)


def test_stock_readers_take_our_cloud_and_showimage_runs(lyrical, ours):
    """A stock PointCloud2 reader takes our cloud; showimage (rclcpp, a buffer-aware reader) shows our frames and
    does not abort."""
    box, _ = lyrical
    clouds = PointCloudPublisher(ours, "lyr/forms/points", fields=[PointField("x", 0, PointField.FLOAT32, 1)],
                                 point_step=4, frame_id="lyr_cloud")
    camera = CameraPublisher(ours, "lyr/forms/show", encoding="rgb8", frame_id="lyr_show")
    ends = [_sending(lambda: clouds.publish(np.zeros((1, 2), np.float32))),
            _sending(lambda: camera.publish(np.full((48, 64, 3), 9, np.uint8)))]
    try:
        out = box.run("ros2 topic echo --once --field header.frame_id /lyr/forms/points/cloud "
                      "sensor_msgs/msg/PointCloud2", 40)
        shown = box.run("ros2 run image_tools showimage --ros-args -p show_image:=false "
                        "-r image:=/lyr/forms/show/image_raw", 8)
    finally:
        for end in ends:
            end()
        clouds.close()
        camera.close()
    assert "lyr_cloud" in out, out[-2000:]
    assert "Received image" in shown or "image" in shown.lower(), shown[-2000:]
    assert "Aborted" not in shown and "terminate called" not in shown, shown[-2000:]
    assert _alive(box)


def test_ros2_param_reads_our_node_and_its_sets_are_refused(lyrical, ours):
    """``ros2 param`` lists and gets our parameters; its set (no command object of ours) is refused, as without
    --ros-params-writable (spec 9.5, 9.9)."""
    box, _ = lyrical
    params = Parameters(ours, "lyr_params", "lyr")
    params.declare("threshold", 0.25, description="a test parameter")
    node = params._ros_name  # the program's node (its name given: RosOptions without follow_parameters)
    try:
        listed = box.run(f"ros2 param list {node}", 40)
        got = box.run(f"ros2 param get {node} threshold", 40)
        refused = box.run(f"ros2 param set {node} threshold 0.5", 40)
        assert params["threshold"] == 0.25
    finally:
        params.close()
    assert "threshold" in listed, listed[-2000:]
    assert "0.25" in got, got[-2000:]
    assert "sets of stock ROS clients are off" in refused, refused[-2000:]


def test_a_stock_command_is_refused(lyrical, ours):
    """``ros2 topic pub`` on a command topic sends no object of ours: our reader refuses it with one line and
    executes nothing (spec 9.9.3, issue #52)."""
    box, _ = lyrical
    taken, refused = [], []
    reader = CommandSubscriber(ours, "lyrrobot", "arms", taken.append, on_refused=refused.append)
    try:
        box.start("ros2 topic pub -r 5 /lyrrobot/controller/arms/command moveit_msgs/msg/RobotState '{}'"
                  if "moveit_msgs" in box.run(f"ls {LYRICAL}/share", 20) else
                  "ros2 topic pub -r 5 /lyrrobot/controller/arms/command sensor_msgs/msg/JointState '{}'")
        end = time.monotonic() + 20
        while not refused and time.monotonic() < end:
            time.sleep(0.1)
    finally:
        reader.close()
    assert not taken
    if "moveit_msgs" in box.run(f"ls {LYRICAL}/share", 20):
        assert refused and "without xblick's part of the attachment" in refused[0], refused


def test_ros2_topic_list_sees_topics_come_and_go(lyrical, ours):
    """Spec 14: 30 topics declared and removed at run time; ``ros2 topic list`` sees each and then none."""
    box, _ = lyrical
    names = [topics.ros_topic("lyrrt", i, "state") for i in range(30)]
    publishers = [ours.ros.node.publisher(n, "sensor_msgs/msg/JointState") for n in names]
    try:
        end = time.monotonic() + 30
        while True:
            listed = box.run("ros2 topic list", 20)
            if all(n in listed for n in names) or time.monotonic() > end:
                break
        assert all(n in listed for n in names), listed[-2000:]
    finally:
        for p in publishers:
            p.close()
    end = time.monotonic() + 30
    while True:
        listed = box.run("ros2 topic list", 20)
        if not any(n in listed for n in names) or time.monotonic() > end:
            break
    assert not any(n in listed for n in names), listed[-2000:]


def test_type_hashes_of_our_definitions_are_lyricals(lyrical):
    """Spec 8.7: the hashes of ROS's types and of moveit_msgs and controller_manager_msgs, where the install has the
    package, are Lyrical's own (share/<pkg>/<msg|srv>/<Name>.json)."""
    box, _ = lyrical
    checked = 0
    for type_name, ours_hash in sorted(ros.TYPE_HASHES.items()):
        if type_name.startswith("xblick_msgs/"):
            continue
        out = box.run(f"cat {LYRICAL}/share/{type_name}.json", 20)
        if "type_hashes" not in out:
            continue  # not in this install (vision_msgs, moveit_msgs, controller_manager_msgs)
        data = json.loads(out[out.index("{"):])
        theirs = next(h["hash_string"] for h in data["type_hashes"] if h["type_name"] == type_name)
        assert theirs == ours_hash, type_name
        checked += 1
    assert checked >= 15


PUBLISH_TYPES = """
import sys, time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rmw_dds_common.msg import NodeEntitiesInfo
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory
from type_description_interfaces.msg import FieldType
from visualization_msgs.msg import MarkerArray
from example_interfaces.msg import WString
TYPES = {"/lyrhash/pose_cov": PoseWithCovarianceStamped, "/lyrhash/grid": OccupancyGrid,
         "/lyrhash/entities": NodeEntitiesInfo, "/lyrhash/solid": SolidPrimitive,
         "/lyrhash/trajectory": JointTrajectory,
         "/lyrhash/field_type": FieldType, "/lyrhash/markers": MarkerArray, "/lyrhash/wstring": WString}
rclpy.init()
node = rclpy.create_node("lyrhash")
pubs = {t: node.create_publisher(c, t, 10) for t, c in TYPES.items()}
end = time.monotonic() + float(sys.argv[1])
while time.monotonic() < end:
    for t, p in pubs.items():
        p.publish(TYPES[t]())
    time.sleep(0.1)
node.destroy_node()
rclpy.shutdown()
"""


def test_schema_hashes_of_a_lyrical_bag_are_lyricals(lyrical, monkeypatch):
    """Spec 15.1.2: xblick play takes a foreign type's hash from the ros2msg schema of the bag
    (recording.schema_definitions, ros.add_message_type). A bag that Lyrical's ros2 bag record wrote of types of
    several shapes, none in TYPE_HASHES: nested types (visualization_msgs/MarkerArray, trajectory_msgs/JointTrajectory),
    fixed arrays (PoseWithCovarianceStamped's covariance), byte arrays (OccupancyGrid's int8[]), bounded strings
    (rmw_dds_common/NodeEntitiesInfo, type_description_interfaces/FieldType), a bounded sequence
    (shape_msgs/SolidPrimitive); each hash equals the install's (share/<type>.json) and the bag's own. A wstring type,
    which rosbag2 writes as ros2idl, is refused with the reason (not played, one line), never given a wrong hash."""
    import mcap.reader

    from xblick import recording
    monkeypatch.setattr(ros, "TYPE_HASHES", dict(ros.TYPE_HASHES))
    monkeypatch.setattr(ros, "BUFFER_FIELDS", dict(ros.BUFFER_FIELDS))
    box, _ = lyrical
    (box.tmp / "lyrhash.py").write_text(PUBLISH_TYPES)
    topics_ = ["/lyrhash/" + t for t in ("pose_cov", "grid", "entities", "solid", "trajectory", "field_type",
                                         "markers", "wstring")]
    box.start(f"timeout -s TERM 14 ros2 bag record -s mcap -o /cfg/lyrhash_bag --topics {' '.join(topics_)}")
    time.sleep(4)
    out = box.run("python3 /cfg/lyrhash.py 4", 60)
    end = time.monotonic() + 40
    while not (box.tmp / "lyrhash_bag" / "metadata.yaml").exists():
        assert time.monotonic() < end, out[-2000:]
        time.sleep(0.5)
    box.run("chmod -R a+rwX /cfg/lyrhash_bag", 20, check=True)
    (path,) = list((box.tmp / "lyrhash_bag").glob("*.mcap"))
    with open(path, "rb") as stream:
        summary = mcap.reader.make_reader(stream).get_summary()
    checked = {}
    for channel in summary.channels.values():
        schema = summary.schemas[channel.schema_id]
        assert schema.name not in ros.TYPE_HASHES, schema.name
        if schema.name == "example_interfaces/msg/WString":
            assert schema.encoding == "ros2idl"
            with pytest.raises(ValueError, match="not in the encoding ros2msg"):
                recording.schema_definitions(schema.name, schema)
            continue
        definitions = recording.schema_definitions(schema.name, schema)
        ros.add_message_type(schema.name, lambda name, d=definitions: recording._definition(name, d))
        text = box.run(f"cat {LYRICAL}/share/{schema.name}.json", 20)
        data = json.loads(text[text.index("{"):])
        theirs = next(h["hash_string"] for h in data["type_hashes"] if h["type_name"] == schema.name)
        assert ros.hash_of(schema.name) == theirs == channel.metadata["topic_type_hash"], schema.name
        checked[schema.name] = ros.BUFFER_FIELDS[schema.name]
    assert len(checked) == 7, checked
    # a buffer type by a uint8[] of a type it uses (a Marker's texture, sensor_msgs/CompressedImage); int8[] is none
    assert {n for n, buffer in checked.items() if buffer} == {"visualization_msgs/msg/MarkerArray"}, checked


SERVICE_AND_ACTION = """
import sys, threading, time
import rclpy
from rclpy.action import ActionClient, ActionServer
from rclpy.qos import qos_profile_system_default
from rclpy.service_introspection import ServiceIntrospectionState
from example_interfaces.action import Fibonacci
from example_interfaces.srv import AddTwoInts
rclpy.init()
node = rclpy.create_node("lyrsrv")
server = node.create_service(AddTwoInts, "/lyrsrv/add", lambda req, res: setattr(res, "sum", req.a + req.b) or res)
client = node.create_client(AddTwoInts, "/lyrsrv/add")
for end in (server, client):
    end.configure_introspection(node.get_clock(), qos_profile_system_default, ServiceIntrospectionState.CONTENTS)
def execute(goal):
    goal.publish_feedback(Fibonacci.Feedback(sequence=[0]))
    goal.succeed()
    return Fibonacci.Result(sequence=[0, 1])
action_server = ActionServer(node, Fibonacci, "/lyrsrv/fib", execute)
action_client = ActionClient(node, Fibonacci, "/lyrsrv/fib")
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
client.wait_for_service(5.0)
action_client.wait_for_server(5.0)
end = time.monotonic() + float(sys.argv[1])
while time.monotonic() < end:
    client.call_async(AddTwoInts.Request(a=2, b=3))
    action_client.send_goal_async(Fibonacci.Goal(order=2))
    time.sleep(0.3)
"""


def test_a_service_event_and_an_action_topic_of_a_lyrical_bag_are_refused_with_the_reason(lyrical, ours, tmp_path):
    """Spec 15.1.2: Lyrical's ros2 bag record writes the schema of a service's event topic as the service's definition
    (a part SRV:) and that of each of an action's topics as the action's (a part ACTION:), also for action_msgs'
    GoalStatusArray. No message type's hash follows from such a schema: the playback does not play the channel and
    says why; it never derives a hash of a misnamed type."""
    import mcap.reader

    from xblick import recording
    box, _ = lyrical
    (box.tmp / "lyrsrv.py").write_text(SERVICE_AND_ACTION)
    box.start("timeout -s TERM 14 ros2 bag record -s mcap -o /cfg/lyrsrv_bag --services /lyrsrv/add "
              "--actions /lyrsrv/fib")
    time.sleep(4)
    out = box.run("python3 /cfg/lyrsrv.py 4", 60)
    end = time.monotonic() + 40
    while not (box.tmp / "lyrsrv_bag" / "metadata.yaml").exists():
        assert time.monotonic() < end, out[-2000:]
        time.sleep(0.5)
    box.run("chmod -R a+rwX /cfg/lyrsrv_bag", 20, check=True)
    (path,) = list((box.tmp / "lyrsrv_bag").glob("*.mcap"))
    with open(path, "rb") as stream:
        summary = mcap.reader.make_reader(stream).get_summary()
    kinds = {}
    for channel in summary.channels.values():
        schema = summary.schemas[channel.schema_id]
        assert summary.statistics.channel_message_counts.get(channel.id), channel.topic
        kinds[channel.topic] = schema.name
        with pytest.raises(ValueError, match=r"definition of a service or an action \((SRV|ACTION): "):
            recording.schema_definitions(schema.name, schema)
    assert kinds.get("/lyrsrv/add/_service_event") == "example_interfaces/srv/AddTwoInts_Event", kinds
    assert kinds.get("/lyrsrv/fib/_action/feedback") == "example_interfaces/action/Fibonacci_FeedbackMessage", kinds
    assert kinds.get("/lyrsrv/fib/_action/status") == "action_msgs/msg/GoalStatusArray", kinds
    keys = [topic.lstrip("/") for topic in kinds]
    player = recording.Player(ours, [path], keys=keys)
    try:
        assert set(player._unplayable) == set(keys), player._unplayable
        assert all("definition of a service or an action" in why for why in player._unplayable.values())
        assert not any(player._wanted(k) for k in keys)
    finally:
        player.close()
