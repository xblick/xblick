"""ROS 2 without a ROS install: the options (every session a ROS node; ``--ros``, ``--no-ros``, ``XBLICK_ROS`` removed
in 0.6), that only rmw_zenoh's keys and our own keys go on the wire, and that the streams, transforms and parameters
appear on rmw_zenoh's keys with its attachment and tokens, read back by our own ROS readers and clients; one node per
program, its name, frames and /clock. tests/test_ros_live.py checks the same against ROS 2's own programs (Jazzy,
skipped in 0.6)."""

import argparse
import socket
import time

import numpy as np
import pytest
import zenoh

from xblick import ros, session
from xblick.camera import CameraPublisher, ImageSubscriber, StaticTransformPublisher, TransformPublisher
from xblick.detections import DetectionPublisher, DetectionSubscriber
from xblick.msg import CameraInfo, Detection2DArray, Header, Time, Transform, TransformStamped, Vector3
from xblick.parameters import Parameters
from xblick.poses import TransformBuffer

DOMAIN = 91


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def wait_until(condition, timeout=5.0):
    end = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > end:
            raise TimeoutError
        time.sleep(0.02)


def parse(argv):
    parser = argparse.ArgumentParser()
    session.add_arguments(parser)
    return parser.parse_args(argv)


def test_the_default_node_name_is_the_parsers_program(monkeypatch):
    """Without prog the default ROS node name is the parser's prog (a node started from python -c or a test)."""
    parser = argparse.ArgumentParser(prog="xblick-my-node")
    session.add_arguments(parser)
    assert session.ros_options_from_args(parser.parse_args([])).node == "xblick_my_node"
    assert session.ros_options_from_args(parser.parse_args([]), prog="other").node == "other"


def test_ros_options(monkeypatch):
    """Spec 15: every program is a ROS node; --ros, --no-ros and XBLICK_ROS are removed and end it with one line;
    --strict-hash sets the session's readers strict."""
    monkeypatch.delenv("ROS_DOMAIN_ID", raising=False)
    monkeypatch.delenv("XBLICK_ROS", raising=False)
    default = session.RosOptions(0, "xblick_cam", follow_parameters=True)
    assert session.ros_options_from_args(parse([]), prog="xblick cam") == default
    assert session.ros_options_from_args(parse(["--strict-hash"]), prog="xblick cam").strict_hash
    for removed in ("--ros", "--no-ros"):
        with pytest.raises(ValueError, match=f"{removed}: removed in xblick 0.6"):
            session.ros_options_from_args(parse([removed]), prog="xblick cam")
    for value in ("0", "1"):
        monkeypatch.setenv("XBLICK_ROS", value)
        with pytest.raises(ValueError, match="XBLICK_ROS.*removed in xblick 0.6"):
            session.ros_options_from_args(parse([]), prog="xblick cam")
    monkeypatch.delenv("XBLICK_ROS")
    for given in (False, True):
        with pytest.raises(ValueError, match="ros_options"):
            session.open_session(ros_options=given)


def test_removed_options_end_a_command_with_one_line(capsys):
    """Spec 15, 16.3: a command given --no-ros ends with one line and exit code 1."""
    from xblick import cli
    with pytest.raises(SystemExit) as ended:
        cli.main(["list", "--no-ros", "--seconds", "0.1"])
    assert "--no-ros: removed in xblick 0.6" in str(ended.value)

def test_the_default_node_is_in_the_cameras_namespace(monkeypatch):
    """A program with --camera (a node): its node in the camera's namespace; a name ROS does not take is written as ROS
    takes it, so that it does not stop a program that did not ask for ROS."""
    monkeypatch.delenv("XBLICK_ROS", raising=False)
    parser = argparse.ArgumentParser(prog="xblick-yolox")
    session.add_arguments(parser)
    parser.add_argument("--camera")
    options = session.ros_options_from_args(parser.parse_args(["--camera", "test/cam-2"]))
    assert (options.namespace, options.node, options.follow_parameters) == ("/test/cam_2", "xblick_yolox", True)
    assert session.ros_options_from_args(parse([]), prog="x", camera="lab/1st").namespace == "/lab/_1st"


def test_open_session_takes_part_by_default(monkeypatch):
    """Every session is a ROS node, named after its program (0.5's ros_options=False and XBLICK_ROS end it:
    test_ros_options)."""
    monkeypatch.delenv("XBLICK_ROS", raising=False)
    with session.open_session(local_router=False, program="xblick probe") as s:
        assert s.ros is not None and s.ros.node.fully_qualified == "/xblick_probe" and s.ros.follow_parameters
    monkeypatch.setenv("XBLICK_ROS", "0")
    with pytest.raises(ValueError, match="XBLICK_ROS"):
        session.open_session(local_router=False)


def plain_session(endpoint: str) -> zenoh.Session:
    """A Zenoh session that is no program of ours and no ROS node (z_sub, a storage): it declares nothing."""
    return zenoh.open(session.make_config(connect=[endpoint]))


class Network:
    """Two sessions connected directly (one listens on a free port), both ROS nodes, and an observer, a plain Zenoh
    session, that sees every key and every ROS token."""

    def __init__(self):
        port = free_port()
        self.endpoint = f"tcp/127.0.0.1:{port}"
        self.a = session.open_session(listen=[self.endpoint], ros_options=session.RosOptions(DOMAIN, "xblick_test"))
        self.b = session.open_session(connect=[self.endpoint], ros_options=session.RosOptions(DOMAIN, "xblick_reader"))
        self.observer = plain_session(self.endpoint)
        self.keys: dict[str, bytes | None] = {}
        self.tokens: set[str] = set()
        self._sub = self.observer.declare_subscriber(
            "**", lambda s: self.keys.setdefault(str(s.key_expr), s.attachment.to_bytes() if s.attachment else None))
        self._live = self.observer.liveliness().declare_subscriber(
            "@ros2_lv/**", lambda s: self.tokens.add(str(s.key_expr)), history=True)

    def close(self):
        self._sub.undeclare()
        self._live.undeclare()
        for s in (self.b, self.a, self.observer):
            s.close()


def _publish_everything(net: Network):
    """A camera stream with camera_info, detections, a camera's tf and tf_static, a node's parameters, for 1.5 s."""
    info = CameraInfo(height=48, width=64, distortion_model="plumb_bob", d=[0.0] * 5)
    camera = CameraPublisher(net.a, "rostest/cam/color", encoding="rgb8", frame_id="rostest_cam", camera_info=info)
    boxes = DetectionPublisher(net.a, "rostest/cam/boxer/boxes", Detection2DArray)
    pose = TransformStamped(Header(Time(1, 0), "world"), "rostest_cam_body", Transform(Vector3(1, 2, 3)))
    static = StaticTransformPublisher(net.a, "rostest/cam", [pose])
    moving = TransformPublisher(net.a, "rostest/cam")
    params = Parameters(net.a, "boxer", "rostest/cam")
    params.declare("threshold", 0.5, range=(0.0, 1.0))
    try:
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            stamp = time.time_ns()
            camera.publish(np.zeros((48, 64, 3), np.uint8), stamp)
            boxes.publish(Detection2DArray(Header(Time.from_ns(stamp), "rostest_cam")))
            moving.publish([TransformStamped(Header(Time.from_ns(stamp), "world"), "rostest_cam_moving",
                                             Transform(Vector3(0, 0, 1)))])
            time.sleep(0.05)
    finally:
        for p in (camera, boxes, static, moving, params):
            p.close()


def test_only_rmw_zenohs_keys_and_our_own_go_on_the_wire():
    """Spec 9, 11: every key on the wire is rmw_zenoh's (``<domain>/...``) or one of ours (``xblick/<domain>/...``);
    no key of 0.5 (``rostest/cam/color/image_raw``) is left."""
    net = Network()
    try:
        time.sleep(0.5)
        _publish_everything(net)
        time.sleep(0.3)
        image = ros.data_key(DOMAIN, "/rostest/cam/color/image_raw", "sensor_msgs/msg/Image",
                             ros.hash_of("sensor_msgs/msg/Image"))
        assert ros.cpu_group_key(image) in net.keys  # the observer's ** subscriber counts (spec 6.1.2)
        assert [k for k in net.keys if not (k.startswith(f"{DOMAIN}/") or k.startswith(f"xblick/{DOMAIN}/"))] == []
    finally:
        net.close()


def test_with_ros_our_keys_and_rmw_zenohs_side_by_side():
    """Every topic on rmw_zenoh's key with ROS's attachment; an image only on its address ``K/_buf_cpu``, never on
    ``K`` (spec 6.1.1); one node per program, the six parameter services on it."""
    from xblick.msg import TFMessage

    net = Network()
    readers = [net.b.ros.node.subscriber(topic, kind, lambda *_: None) for topic, kind in (
        ("/rostest/cam/color/image_raw", "sensor_msgs/msg/Image"),
        ("/rostest/cam/color/camera_info", "sensor_msgs/msg/CameraInfo"),
        ("/rostest/cam/boxer/boxes", "vision_msgs/msg/Detection2DArray"), ("/tf", TFMessage.TYPE))]
    try:
        time.sleep(0.5)
        _publish_everything(net)
        time.sleep(0.3)
        image = ros.data_key(DOMAIN, "/rostest/cam/color/image_raw", "sensor_msgs/msg/Image",
                             ros.hash_of("sensor_msgs/msg/Image"))
        assert image not in net.keys  # a publisher of ours never puts on K
        for key in (ros.cpu_group_key(image),
                    ros.data_key(DOMAIN, "/rostest/cam/color/camera_info", "sensor_msgs/msg/CameraInfo",
                                 ros.hash_of("sensor_msgs/msg/CameraInfo")),
                    ros.data_key(DOMAIN, "/rostest/cam/boxer/boxes", "vision_msgs/msg/Detection2DArray",
                                 ros.hash_of("vision_msgs/msg/Detection2DArray")),
                    ros.data_key(DOMAIN, "/tf", "tf2_msgs/msg/TFMessage", ros.hash_of("tf2_msgs/msg/TFMessage"))):
            assert key in net.keys, key
            seq, stamp, gid = ros.decode_attachment(net.keys[key])
            assert seq >= 1 and abs(stamp - time.time_ns()) < 10 * 10**9
        tokens = [ros.parse_token(t) for t in net.tokens]
        nodes = {t.fully_qualified_node for t in tokens if t.kind == ros.NODE}
        assert nodes == {"/xblick_test", "/xblick_reader"}  # one node per program, its parameters' services on it
        publishers = {(t.topic, t.qos.key()) for t in tokens if t.kind == ros.PUBLISHER}
        assert ("/rostest/cam/color/image_raw", "::,1:,:,:,,") in publishers
        assert ("/tf_static", ":1:,1:,:,:,,") in publishers
        services = {t.topic for t in tokens if t.kind == ros.SERVICE}
        assert {f"/xblick_test/{s}" for s in ("get_parameters", "set_parameters", "list_parameters",
                                                    "describe_parameters", "get_parameter_types",
                                                    "set_parameters_atomically")} <= services
    finally:
        for reader in readers:
            reader.close()
        net.close()


def test_a_reader_with_ros_reads_the_ros_topics():
    """Our ROS readers against our ROS publishers: transport raw, detections by ROS type, tf_static of a publisher
    that published before the reader started (transient local, from its cache), /tf."""
    net = Network()
    camera = CameraPublisher(net.a, "rostest/cam/color", encoding="mono8", frame_id="rostest_cam",
                             camera_info=CameraInfo(height=4, width=6))
    pose = TransformStamped(Header(Time(1, 0), "world"), "rostest_cam_body", Transform(Vector3(1, 2, 3)))
    static = StaticTransformPublisher(net.a, "rostest/cam", [pose])
    boxes = DetectionPublisher(net.a, "rostest/cam/boxer/boxes", Detection2DArray)
    moving = TransformPublisher(net.a, "rostest/cam")
    got_boxes = []
    time.sleep(1.0)  # tf_static was published before any reader
    images = ImageSubscriber(net.b, "rostest/cam/color", transport="raw", camera_info=True)
    reader = DetectionSubscriber(net.b, "rostest/cam/boxer/boxes", got_boxes.append, ros_type=Detection2DArray)
    buffer = TransformBuffer(net.b, "rostest/cam")
    try:
        time.sleep(0.5)
        image = (np.arange(24, dtype=np.uint8).reshape(4, 6))
        frame = None
        for _ in range(40):
            stamp = time.time_ns()
            camera.publish(image, stamp)
            boxes.publish(Detection2DArray(Header(Time.from_ns(stamp), "rostest_cam")))
            moving.publish([TransformStamped(Header(Time.from_ns(stamp), "rostest_cam_body"), "rostest_cam_moving",
                                             Transform(Vector3(0, 0, 1)))])
            frame = frame or images.latest(timeout=0.05)
            if frame is not None and got_boxes:
                break
        # our object after ROS's 33 bytes carries the frame number (spec 5.2.3)
        assert frame is not None and (frame.image == image).all() and isinstance(frame.seq, int)
        assert images.camera_info.width == 6
        assert got_boxes and got_boxes[0].header.frame_id == "rostest_cam"
        world_from_moving = buffer.lookup("world", "rostest_cam_moving", stamp, timeout=2.0)
        assert np.allclose(world_from_moving[:3, 3], [1, 2, 4])
        with pytest.raises(ValueError, match="a plain zenoh.open has no ROS node"):
            ImageSubscriber(net.observer, "rostest/cam/color", transport="raw")
    finally:
        for p in (images, reader, buffer, camera, static, boxes, moving):
            p.close()
        net.close()


def test_a_tf_frame_with_two_parents_is_one_error_line(caplog):
    net = Network()
    try:
        a = StaticTransformPublisher(net.a, "rostest/cam1", [TransformStamped(Header(Time(1, 0), "world"), "same")])
        b = StaticTransformPublisher(net.a, "rostest/cam2", [TransformStamped(Header(Time(1, 0), "map"), "same")])
        b2 = StaticTransformPublisher(net.a, "rostest/cam3", [TransformStamped(Header(Time(1, 0), "odom"), "same")])
        errors = [r for r in caplog.records if "frame 'same' has parent" in r.getMessage()]
        node = net.a.ros.node.fully_qualified  # both sent by this program: its node twice
        assert len(errors) == 1 and errors[0].getMessage().startswith(
            f"ROS tf: frame 'same' has parent 'world' from node {node} and parent 'map' from node {node} (this "
            "program)"), errors
        for p in (a, b, b2):
            p.close()
    finally:
        net.close()


def test_command_topics_are_ros_topics_read_strictly():
    """Spec 9.9: a controller's command is a ROS topic as every other (0.5's rule that a command never goes to ROS
    ended); its readers are always strict on the type hash (spec 12.8), whatever the session's --strict-hash. A
    simulated robot's echoes /<robot>/commanded/joints and /<robot>/commanded/tf are no command topics (rule
    9.10.11, decision 29 (a)): their readers are strict only as the session says."""
    from xblick import topics
    from xblick.camera import CountedPublisher
    from xblick.msg import JointState, RobotState, TFMessage

    net = Network()
    keys = [(topics.controller_command("robot", "arms"), RobotState, True),
            (topics.commanded("robot", "joints"), JointState, False),
            (topics.commanded("robot", "tf"), TFMessage, False)]
    try:
        for key, kind, command in keys:
            assert ros.commanding(key) == command
            publisher = CountedPublisher(net.a, key, kind)
            reader = net.b.ros.node.subscriber(key, kind.TYPE, lambda *_: None, strict_hash=False)
            try:
                assert publisher.topic == key and reader.strict == command and not net.b.ros.strict_hash
                wait_until(lambda: publisher.matched)
                wait_until(lambda: any(ros.parse_token(t).topic == key and ros.parse_token(t).kind == ros.PUBLISHER
                                       for t in set(net.tokens)))
            finally:
                reader.close()
                publisher.close()
        assert not ros.commanding("robot/joint_states") and not ros.commanding("rostest/cam/tf")
    finally:
        net.close()


def test_matched_is_a_reader_of_the_topic():
    """CountedPublisher.matched: a reader of the topic is known (spec 6.1.2), another session's, one that comes later,
    one of the publishing session itself; none once it is closed. 0.5's ros_matched is gone: one publisher per
    topic."""
    from xblick.camera import CountedPublisher
    from xblick.msg import JointState

    endpoint = f"tcp/127.0.0.1:{free_port()}"
    a = session.open_session(listen=[endpoint], ros_options=session.RosOptions(DOMAIN, "xblick_a"))
    b = session.open_session(connect=[endpoint], ros_options=session.RosOptions(DOMAIN, "xblick_b"))
    publisher = CountedPublisher(a, "rostest/robot/joint_states", JointState)
    try:
        time.sleep(0.3)
        assert not publisher.matched
        late = b.ros.node.subscriber("/rostest/robot/joint_states", JointState.TYPE, lambda *_: None)
        wait_until(lambda: publisher.matched)
        late.close()
        wait_until(lambda: not publisher.matched)
        own = a.ros.node.subscriber("/rostest/robot/joint_states", JointState.TYPE, lambda *_: None)
        wait_until(lambda: publisher.matched)
        own.close()
        wait_until(lambda: not publisher.matched)
    finally:
        publisher.close()
        b.close()
        a.close()


def test_a_subscriber_on_everything_matches_too():
    """Spec 6.1.2 (choice of the spec): any Zenoh subscriber counts, also one on ``**`` (a storage, z_sub, a traffic
    meter), as on our keys of 0.5; it gets the bytes of a buffer type on ``K/_buf_cpu``."""
    from xblick.camera import CountedPublisher
    from xblick.msg import JointState

    endpoint = f"tcp/127.0.0.1:{free_port()}"
    a = session.open_session(listen=[endpoint], ros_options=session.RosOptions(DOMAIN, "xblick_a"))
    observer = plain_session(endpoint)
    publisher = CountedPublisher(a, "rostest/everything/joint_states", JointState)
    try:
        time.sleep(0.3)
        assert not publisher.matched
        everything = observer.declare_subscriber("**", lambda s: None)
        wait_until(lambda: publisher.matched)
        everything.undeclare()
        wait_until(lambda: not publisher.matched)
    finally:
        publisher.close()
        a.close()
        observer.close()


def test_a_part_that_cannot_be_closed_keeps_no_other_open():
    """session._close_parts closes the declaration when the part in ROS raises; Ros.close closes every part when one
    raises (the services without parameters stop their thread, the node its token) and raises the first error."""

    class Part:
        def __init__(self, fails):
            self.fails, self.closed = fails, False

        def close(self):
            self.closed = True
            if self.fails:
                raise zenoh.ZError("closed")

    taking_part, declared = Part(True), Part(False)
    session._close_parts(declared, taking_part)
    assert taking_part.closed and declared.closed

    a = session.open_session(local_router=False, ros_options=session.RosOptions(DOMAIN, "xblick_parts"))
    try:
        graph, none = a.ros.graph, a.ros._no_parameters
        closes = graph.close

        def failing():
            closes()
            raise zenoh.ZError("the graph's close failed")

        graph.close = failing
        server, node = none._server, a.ros.node
        with pytest.raises(zenoh.ZError, match="the graph's close failed"):
            a.ros.close()
        server.join(timeout=2.0)
        assert not server.is_alive() and a.ros._duplicates is None and node._token is None and not a.ros._nodes
    finally:
        a.close()


def test_a_rename_that_races_a_close_leaves_no_token():
    """RosNode.rename against an entity's close in another thread: the close waits for the rename's new token and
    undeclares it, and no token of the publisher remains in ROS's graph."""
    import threading

    a = session.open_session(local_router=False, ros_options=session.RosOptions(DOMAIN, "xblick_race"))
    try:
        publisher = a.ros.node.publisher("/rostest/race/image_raw", "sensor_msgs/msg/Image")
        live = publisher._live
        closer = threading.Thread(target=publisher.close)

        class Racing:  # the old token: its undeclare lets the close start in the middle of the rename
            def undeclare(self):
                live.undeclare()
                closer.start()
                closer.join(0.3)  # with the entity's lock the close waits for the rename

        publisher._live = Racing()
        a.ros.node.rename("xblick_raced")
        closer.join(5.0)
        assert not closer.is_alive() and publisher._live is None
        tokens = [ros.parse_token(str(r.ok.key_expr))
                  for r in session.replies(a, "@ros2_lv/**", 1.0, liveliness=True) if r.ok is not None]
        assert not [t for t in tokens if t.topic == "/rostest/race/image_raw"]
        publisher._rename()  # closed: nothing declared again
        assert publisher._live is None
    finally:
        a.close()


def test_closed_parameters_of_their_own_leave_the_sessions_nodes():
    a = session.open_session(local_router=False, ros_options=session.RosOptions(DOMAIN, "xblick_nodes"))
    try:
        first = Parameters(a, "first", "rostest/nodes")
        count = len(a.ros._nodes)
        for _ in range(3):
            more = Parameters(a, "more", "rostest/nodes")
            assert more._ros_own_node and len(a.ros._nodes) == count + 1
            more.close()
            assert len(a.ros._nodes) == count
        first.close()
    finally:
        a.close()


def test_parameters_that_fail_on_ros_give_the_node_back(monkeypatch):
    """A Parameters whose ROS side fails after it took the program's node: the error is raised, the node's services
    without parameters are back, and the next Parameters serve on the program's node."""
    a = session.open_session(local_router=False, ros_options=session.RosOptions(DOMAIN, "xblick_undo"))
    try:
        made = ros.RosNode.publisher

        def failing(node, topic, *args, **kwargs):
            if topic == "/parameter_events":
                raise ros.RosError("no events publisher")
            return made(node, topic, *args, **kwargs)

        monkeypatch.setattr(ros.RosNode, "publisher", failing)
        services = len([e for e in a.ros.node._entities if isinstance(e, ros.RosService)])
        with pytest.raises(ros.RosError, match="no events publisher"):
            Parameters(a, "boxer", "rostest/undo")
        monkeypatch.undo()
        assert not a.ros._parameters_taken and a.ros._no_parameters is not None
        assert len([e for e in a.ros.node._entities if isinstance(e, ros.RosService)]) == services
        params = Parameters(a, "boxer", "rostest/undo")
        assert not params._ros_own_node and params._ros_node is a.ros.node
        params.close()
    finally:
        a.close()


def test_one_node_per_program_named_after_its_parameters(capsys):
    """A default node name gives way to the name of the program's first parameters: one node, which carries the
    publishers made before (their tokens declared anew), the six services and the publishers made after. Further
    parameters are a node of their own."""
    endpoint = f"tcp/127.0.0.1:{free_port()}"
    a = session.open_session(listen=[endpoint], ros_options=session.RosOptions(DOMAIN, "xblick_x",
                                                                              follow_parameters=True))
    observer = plain_session(endpoint)
    tokens: set[str] = set()
    live = observer.liveliness().declare_subscriber(
        "@ros2_lv/**", lambda s: tokens.add(str(s.key_expr)) if s.kind == zenoh.SampleKind.PUT
        else tokens.discard(str(s.key_expr)), history=True)
    a.ros.prog = "xblick-x"
    camera = CameraPublisher(a, "rostest/one/color", encoding="mono8", frame_id="rostest_one")
    params = Parameters(a, "boxer", "rostest/one")
    boxes = DetectionPublisher(a, "rostest/one/boxer/boxes", Detection2DArray)
    more = Parameters(a, "other", "rostest/one")
    try:
        assert a.ros.node.fully_qualified == "/rostest/one/boxer"
        assert "in ROS 2 as node /rostest/one/boxer (the name of its parameters)" in capsys.readouterr().err
        time.sleep(0.5)
        parsed = [ros.parse_token(t) for t in set(tokens)]
        assert {t.fully_qualified_node for t in parsed if t.kind == ros.NODE} == {"/rostest/one/boxer",
                                                                                   "/rostest/one/other"}
        by_node = {(t.topic, t.fully_qualified_node) for t in parsed if t.kind != ros.NODE}
        for topic in ("/rostest/one/color/image_raw", "/rostest/one/boxer/boxes", "/rostest/one/boxer/get_parameters"):
            assert (topic, "/rostest/one/boxer") in by_node, topic
        assert ("/rostest/one/other/get_parameters", "/rostest/one/other") in by_node
        assert not [t for t in parsed if t.node == "xblick_x"]  # the old name's tokens are gone
        assert camera._raw.gid == ros.gid(camera._raw.token.key())
    finally:
        for p in (more, boxes, params, camera):
            p.close()
        live.undeclare()
        observer.close()
        a.close()


def test_a_second_node_of_one_name_is_one_warning_line(caplog):
    endpoint = f"tcp/127.0.0.1:{free_port()}"
    a = session.open_session(listen=[endpoint], ros_options=session.RosOptions(DOMAIN, "xblick_same"))
    b = session.open_session(connect=[endpoint], ros_options=session.RosOptions(DOMAIN, "xblick_same"))
    try:
        wait_until(lambda: len([r for r in caplog.records if "ROS node /xblick_same is in ROS's graph already"
                                in r.getMessage()]) == 2)
        time.sleep(0.3)
        assert len([r for r in caplog.records if "/xblick_same is in ROS's graph" in r.getMessage()]) == 2
    finally:
        b.close()
        a.close()


def test_a_name_ros_does_not_take_is_an_error():
    """Spec 2.1: every topic is a ROS name; a publisher of a name that is none is refused with the name and the part
    (0.5 left such a key out of ROS with a warning: there is no second publisher in 0.6; a recording's channel of such
    a key is left out by xblick play, spec 15.1.1)."""
    from xblick.camera import CountedPublisher
    from xblick.msg import JointState

    with session.open_session(local_router=False, ros_options=session.RosOptions(DOMAIN, "xblick_names")) as a:
        with pytest.raises(ValueError, match=r"rostest/robot-1/joint_states.*'robot-1' is not a valid ROS name"):
            CountedPublisher(a, "rostest/robot-1/joint_states", JointState)


def test_a_static_frame_another_program_sends_otherwise_is_one_error_line(caplog):
    """Two programs (sessions) send one child frame on /tf_static with different parents: each says it once, naming
    both parents and both sending nodes (spec 9.3: a frame has one parent). The same transform from both is no
    clash."""
    net = Network()
    same = TransformStamped(Header(Time(1, 0), "world"), "rostest_shared", Transform(Vector3(1, 2, 3)))
    other = TransformStamped(Header(Time(1, 0), "map"), "rostest_clash", Transform(Vector3(1, 2, 3)))
    mine = TransformStamped(Header(Time(1, 0), "world"), "rostest_clash", Transform(Vector3(1, 2, 3)))
    a = StaticTransformPublisher(net.a, "rostest/cam1", [same, mine])
    time.sleep(0.5)
    b = StaticTransformPublisher(net.b, "rostest/cam2", [same, other])
    try:
        def said(frame):
            return [r.getMessage() for r in caplog.records
                    if f"ROS /tf_static: frame {frame!r} has parent" in r.getMessage()]
        wait_until(lambda: len(said("rostest_clash")) == 2)
        time.sleep(0.5)
        assert len(said("rostest_clash")) == 2 and not said("rostest_shared")
        node_a, node_b = net.a.ros.node.fully_qualified, net.b.ros.node.fully_qualified
        assert sorted(said("rostest_clash")) == sorted([
            f"ROS /tf_static: frame 'rostest_clash' has parent 'world' from node {node_a} and parent 'map' from node "
            f"{node_b}; " + said("rostest_clash")[0].split("; ", 1)[1],
            f"ROS /tf_static: frame 'rostest_clash' has parent 'map' from node {node_b} and parent 'world' from node "
            f"{node_a}; " + said("rostest_clash")[0].split("; ", 1)[1]])
    finally:
        b.close()
        a.close()
        net.close()


def test_the_clock_key_goes_to_ros_clock():
    from xblick.camera import CountedPublisher, cdr_encoding
    from xblick.msg import Clock, JointState

    options = session.RosOptions(DOMAIN, "xblick_sim", clock="rostest/world/clock")
    with session.open_session(local_router=False, ros_options=options) as a:
        clock = CountedPublisher(a, "rostest/world/clock", cdr_encoding(Clock))
        other = CountedPublisher(a, "rostest/other/clock", cdr_encoding(Clock))
        try:
            # spec 9.6: the clock stays on its topic and also goes to ROS's /clock, by a publisher of its own
            assert clock._publisher.topic == "/rostest/world/clock" and clock._publisher.twin.topic == "/clock"
            assert other._publisher.topic == "/rostest/other/clock" and other._publisher.twin is None
            with pytest.raises(ros.RosError, match="not rosgraph_msgs/msg/Clock"):
                CountedPublisher(a, "rostest/world/clock", cdr_encoding(JointState))
        finally:
            clock.close()
            other.close()


def test_a_program_without_parameters_answers_ros2_param_list():
    """A program node without parameters still serves the six services (none, every set refused), so that
    ``ros2 param list`` on it answers instead of waiting."""
    from xblick.parameters import ParameterClient

    net = Network()
    client = ParameterClient(net.b, "xblick_test", timeout=3.0)
    try:
        assert client.list() == []
        (refused,) = client.set({"x": 1})
        assert not refused.successful
    finally:
        client.close()
        net.close()


def test_after_its_parameters_close_the_node_answers_ros2_param_list_again():
    """The program's node, renamed after its parameters, serves the six services without parameters again once they
    are closed (and the program's next Parameters take them over)."""
    from xblick.parameters import ParameterClient

    net = Network()
    a = session.open_session(connect=[net.endpoint], ros_options=session.RosOptions(
        DOMAIN, "xblick_probe", follow_parameters=True))
    params = Parameters(a, "probe", "rostest/cam")
    params.declare("threshold", 0.5)
    client = ParameterClient(net.b, "rostest/cam/probe", timeout=3.0)
    try:
        assert client.list() == ["threshold"]
        params.close()
        end = time.monotonic() + 5.0
        while time.monotonic() < end and not (a.ros._no_parameters is not None and client.list() == []):
            time.sleep(0.1)
        assert client.list() == []
        again = Parameters(a, "probe", "rostest/cam")
        again.declare("threshold", 0.7)
        assert a.ros._no_parameters is None
        wait_until(lambda: client.list() == ["threshold"])
        again.close()
    finally:
        client.close()
        a.close()
        net.close()


def test_a_clock_key_the_program_never_publishes_is_one_warning(monkeypatch, caplog):
    monkeypatch.setattr(ros, "CLOCK_WAIT_S", 0.2)
    from xblick.camera import CountedPublisher, cdr_encoding
    from xblick.msg import Clock

    options = session.RosOptions(DOMAIN, "xblick_sim", clock="rostest/world/clock")
    with session.open_session(local_router=False, ros_options=options):
        time.sleep(0.4)
    assert [r for r in caplog.records if "--ros-clock /rostest/world/clock: this program has made no publisher" in
            r.getMessage()]
    caplog.clear()
    with session.open_session(local_router=False, ros_options=options) as a:
        clock = CountedPublisher(a, "rostest/world/clock", cdr_encoding(Clock))
        time.sleep(0.4)
        clock.close()
    assert not [r for r in caplog.records if "--ros-clock" in r.getMessage()]


def test_a_session_dropped_without_close_is_released():
    """A Session a program drops without close() is released: its tokens (declaration, ROS node) go, and its threads
    (declaration, the ROS node's empty parameter services, duplicate watch, graph) end."""
    import gc
    import threading

    endpoint = f"tcp/127.0.0.1:{free_port()}"
    observer = zenoh.open(session.make_config(listen=[endpoint], local_router=False))
    before = set(threading.enumerate())
    dropped = session.open_session(connect=[endpoint], ros_options=session.RosOptions(DOMAIN, "xblick_dropped"))
    zid = str(dropped.info.zid())
    ImageSubscriber(dropped, "/dropped/image_raw", transport="raw").close()  # makes the graph too

    def tokens():  # its declaration's and its ROS node's (** matches no @ chunk: asked apart)
        return [str(r.ok.key_expr) for selector in ("**", "@ros2_lv/**")
                for r in session.replies(observer, selector, 1.0, liveliness=True)
                if r.ok is not None and zid in str(r.ok.key_expr)]

    try:
        wait_until(lambda: len(tokens()) >= 2)
        del dropped
        gc.collect()
        wait_until(lambda: not tokens(), timeout=8.0)
        wait_until(lambda: not [t for t in threading.enumerate() if t not in before and t.is_alive()], timeout=8.0)
    finally:
        observer.close()


def test_a_sample_queue_hands_out_the_queued_samples_oldest_first():
    """Spec 13.3.1, the queue of a stream reader with a depth above 1 (ros.SampleQueue, C++'s Latest::queue): the
    newest ``depth`` samples not taken yet, oldest first, each once; one pushed out counts as overwritten."""
    queue = ros.SampleQueue(3)
    assert queue.take() is None and queue.newest is None and not queue
    assert [queue.put(n) for n in range(5)] == [0, 0, 0, 1, 1]  # 0 and 1 pushed out by 3 and 4
    assert len(queue) == 3 and queue.newest == 4
    assert [queue.take() for _ in range(4)] == [2, 3, 4, None]
    assert queue.newest == 4  # taken, still the newest one
    assert queue.put(5) == 0 and queue.take() == 5
    for bad in (0, -1, 1.5, True, "2", 2**31):
        with pytest.raises(ros.RosError, match="queue_depth"):
            ros.SampleQueue(bad)


def test_a_readers_token_states_its_queue_depth():
    """Spec 13.3.1: a stream reader's QoS of ros.stream_qos(depth), which its token states; 1 is STREAM_QOS."""
    assert ros.stream_qos() == ros.STREAM_QOS and ros.stream_qos(1).key() == "::,1:,:,:,,"
    assert ros.stream_qos(5).key() == "::,5:,:,:,," and ros.stream_qos(42).key() == "::,:,:,:,,"  # 42: rmw's default
    with pytest.raises(ros.RosError, match="queue_depth 0"):
        ros.stream_qos(0)
    with session.open_session(local_router=False, ros_options=session.RosOptions(DOMAIN, "xblick_queue")) as a:
        reader = a.ros.node.subscriber("/rostest/queue/image_raw", "sensor_msgs/msg/Image", lambda *_: None,
                                       ros.stream_qos(4))
        try:
            assert reader.token.qos.depth == 4 and ros.parse_token(reader.token.key()).qos.key() == "::,4:,:,:,,"
        finally:
            reader.close()


def test_a_ros_service_request_is_sent_only_to_a_complete_service():
    """M4 of the command review: a ROS service's request goes with target ALL_COMPLETE, and ask_once waits for a
    match with that target: a queryable that is not complete on the service's key is no ROS service, and the command
    is not sent (NotReached). It waited with Zenoh's default target before, sent into nothing and gave a NoAnswer
    ("it may have been executed")."""
    port = free_port()
    s = session.open_session(listen=[f"127.0.0.1:{port}"])
    try:
        client = ros.of(s).node.client("/m4/probe/torque_step", "xblick_msgs/srv/TorqueStep")
        asked = []
        queryable = ros._raw(s).declare_queryable(client.key, lambda q: asked.append(q.key_expr))  # not complete
        with pytest.raises(session.NotReached, match="no node serves /m4/probe/torque_step"):
            session.command(s, client.key, 1.0, ros_client=client, payload=b"\x00\x01\x00\x00")
        assert asked == []  # nothing went out
        queryable.undeclare()
    finally:
        s.close()
