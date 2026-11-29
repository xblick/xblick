import dataclasses
import json
import multiprocessing as mp
import threading
import time
from pathlib import Path

import numpy as np
import pytest
from test_camera import pattern, sessions, stop_child, wait_until  # noqa: F401 - sessions is a fixture
from test_points import free_port

from xblick import _core, recording, ros, topics
from xblick.camera import (CameraPublisher, ImageSubscriber, StaticTransformPublisher, StaticTransformSubscriber,
                           TransformPublisher, find_streams)
from xblick.codecs import PNG
from xblick.gpu import CudaImage
from xblick.session import open_session, replies
from xblick.detections import DetectionPublisher, DetectionSubscriber
from xblick.msg import (BoundingBox3D, Image, CameraInfo, CompressedImage, Detection3D, Detection3DArray, Header,
                        ObjectHypothesis, ObjectHypothesisWithPose, Point, Pose, Quaternion, TFMessage, Time, Transform,
                        TransformStamped, Vector3)
from xblick.msgdefs import MSGDEFS
from xblick.parameters import ParameterClient

mcap_reader = pytest.importorskip("mcap.reader")  # the extra xblick[record]

CAMERA = "robot/camera"


def transform(parent, child, x):
    return TransformStamped(Header(Time.from_ns(1), parent), child,
                            Transform(Vector3(x, 0.0, 0.0), Quaternion(0.0, 0.0, 0.0, 1.0)))


def read(path):
    with open(path, "rb") as stream:
        reader = mcap_reader.make_reader(stream)
        summary = reader.get_summary()
        messages = [(recording.key_of(channel), message) for _, channel, message in reader.iter_messages()]
    return summary, messages


class Scene:
    """A camera as a robot has it: colour, 16-bit depth, a float stream without compressed form, fixed transforms,
    its pose, a node's detections and bodies."""

    def __init__(self, session):
        info = CameraInfo.pinhole(64, 48, 50.0, 50.0, 31.5, 23.5, frame_id="cam")
        self.color = CameraPublisher(session, f"{CAMERA}/color", encoding="rgb8", frame_id="cam", camera_info=info)
        self.depth = CameraPublisher(session, f"{CAMERA}/depth", encoding="16UC1", frame_id="cam", camera_info=info,
                                     codec=PNG)
        self.disparity = CameraPublisher(session, f"{CAMERA}/ffs/disparity", encoding="32FC1", frame_id="cam",
                                         codec=None)
        self.static = StaticTransformPublisher(session, CAMERA, [transform("cam", "depth", 0.03)])
        self.tf = TransformPublisher(session, CAMERA)
        self.boxes = DetectionPublisher(session, f"{CAMERA}/nemo/detections_3d", Detection3DArray)
        self.session = session

    def publish(self, k: int):
        stamp = 1_000_000_000 * (k + 1)
        self.color.publish(pattern(k), stamp_ns=stamp)
        self.depth.publish(np.full((48, 64), 1000 + k, np.uint16), stamp_ns=stamp)
        self.disparity.publish(np.full((48, 64), float(k), np.float32), stamp_ns=stamp)
        box = Detection3D(Header(Time.from_ns(stamp), "cam"), [ObjectHypothesisWithPose(ObjectHypothesis("mug", 0.9))],
                          BoundingBox3D(Pose(Point(0.0, 0.0, 1.0 + k), Quaternion(0.0, 0.0, 0.0, 1.0)),
                                        Vector3(0.1, 0.1, 0.1)), str(k))
        self.boxes.publish(Detection3DArray(Header(Time.from_ns(stamp), "cam"), [box]))
        self.tf.publish([transform("world", "cam", float(k))])
        self.session.put(topics.own(ros.of(self.session).domain, f"{CAMERA}/gem_x/bodies"),
                         json.dumps({"v": 1, "stamp_ns": stamp, "bodies": []}), encoding="application/json")

    def close(self):
        for c in (self.color, self.depth, self.disparity, self.static, self.tf, self.boxes):
            c.close()


def record(recorder, scene, frames=5):
    recorder.record()
    # the streams found and subscribed (the pattern subscribers are there at once)
    wait_until(lambda: recorder.status()["topics"] >= 12 + 5, timeout=10.0)
    wait_until(lambda: scene.color.subscribed and scene.depth.subscribed)
    time.sleep(0.3)
    for k in range(frames):
        scene.publish(k)
        time.sleep(0.05)
    time.sleep(0.5)
    recorder.stop()


def test_record_and_play(sessions, tmp_path):  # noqa: F811
    a, b = sessions
    scene = Scene(a)
    recorder = recording.Recorder(b, tmp_path, name="test_rec", split=0, look_every=0.5)
    record(recorder, scene)
    (path,) = recorder.files
    assert recorder.status()["state"] == "idle" and recorder.status()["dropped"] == 0
    summary, messages = read(path)
    keys = [k for k, _ in messages]
    for key in (f"{CAMERA}/color/image_raw/compressed", f"{CAMERA}/color/camera_info",
                f"{CAMERA}/depth/image_raw/compressed", f"{CAMERA}/nemo/detections_3d", "tf",
                f"{CAMERA}/gem_x/bodies"):
        assert keys.count(key) == 5, (key, keys.count(key))
    assert keys.count("tf_static") == 1  # ROS's /tf_static, asked for when the file was opened
    assert not [k for k in keys if "disparity" in k or k.endswith(("/shm", "/cuda", "/image_raw"))]
    # schemas: the ROS definitions; channels: the Zenoh key, encoding, info record
    schemas = {s.name: s for s in summary.schemas.values()}
    assert schemas["sensor_msgs/msg/CompressedImage"].encoding == "ros2msg"
    assert schemas["sensor_msgs/msg/CompressedImage"].data == MSGDEFS["sensor_msgs/msg/CompressedImage"].encode()
    channels = {c.topic: c for c in summary.channels.values()}
    color = channels[f"/{CAMERA}/color/image_raw/compressed"]
    assert color.message_encoding == "cdr" and json.loads(color.metadata["xblick_info"])["encoding"] == "rgb8"
    assert channels[f"/{CAMERA}/gem_x/bodies"].message_encoding == "json"
    assert channels[f"/{CAMERA}/gem_x/bodies"].schema_id == 0
    # ROS's /tf_static, transient local for ros2 bag play (spec 15.1.4); typed channels have no Zenoh key
    static_channel = channels["/tf_static"]
    assert "transient_local" in static_channel.metadata["offered_qos_profiles"]
    assert "zenoh_key" not in color.metadata and color.metadata["topic_type_hash"].startswith("RIHS01_")
    copied = [m for k, m in messages if k == "tf_static"][0]
    assert TFMessage.deserialize(copied.data).transforms[0].child_frame_id == "depth"

    # played back below a prefix: found and read as the camera was (on this host from shared memory, decoded once)
    player = recording.Player(a, [path], prefix="replay", rate=1.0)
    base = f"replay/{CAMERA}/color"
    images = ImageSubscriber(b, base, transport="auto", camera_info=True)
    raw = ImageSubscriber(b, f"replay/{CAMERA}/depth", transport="raw")
    compressed = ImageSubscriber(b, f"replay/{CAMERA}/depth", transport="compressed")
    got_boxes = []
    boxes = DetectionSubscriber(b, f"replay/{CAMERA}/nemo/detections_3d", got_boxes.append)
    time.sleep(0.5)
    thread = threading.Thread(target=player.run)
    thread.start()
    frame = images.latest(timeout=5.0)
    assert frame is not None and frame.header.stamp.to_ns() in [1_000_000_000 * (k + 1) for k in range(5)]
    assert images.describe().startswith("shm") and frame.image.shape == (48, 64, 3)
    wait_until(lambda: images.camera_info is not None)
    assert images.camera_info.k[0] == 50.0  # the recorded camera_info goes with the frames
    depth = raw.latest(timeout=5.0)
    assert depth.encoding == "16UC1" and depth.image[0, 0] in range(1000, 1005)  # PNG: lossless
    passed = compressed.latest(timeout=5.0)
    assert passed.header.frame_id == "cam" and passed.image[0, 0] in range(1000, 1005)
    thread.join()
    found = dict(find_streams(b, "replay", timeout=1.0))
    assert found[base]["transports"] == ["raw", "compressed", "shm"] and found[base]["source"] == "play"  # spec 5.2.3
    assert found[f"replay/{CAMERA}/nemo/detections_3d"]["kind"] == "detections"
    assert got_boxes and got_boxes[-1].detections[0].bbox.center.position.z == 5.0
    statics = []  # ROS's /tf_static (no prefix), from the player's cache to this late reader
    static = StaticTransformSubscriber(b, "", statics.append)
    wait_until(lambda: any(t.child_frame_id == "depth" for m in statics for t in m.transforms))
    assert player.sent == len(messages)
    for c in (static, boxes, raw, compressed, images, player, recorder, scene):
        c.close()


def test_looped_stamps_go_on(sessions, tmp_path):  # noqa: F811
    """Looped, each pass moves the stamps on by the recording's length and a period: frames, transforms and JSON
    samples newer than the pass before; tf_static as it was."""
    a, b = sessions
    scene = Scene(a)
    recorder = recording.Recorder(b, tmp_path, name="loop_rec", split=0, look_every=0.5)
    record(recorder, scene, frames=3)
    (path,) = recorder.files
    player = recording.Player(a, [path], prefix="loop", rate=4.0, loop=True)
    got = {"frames": [], "tf": [], "bodies": []}
    subs = [b.declare_subscriber(ros.address_pattern(b, topics.compressed(f"loop/{CAMERA}/color"),
                                                     CompressedImage.TYPE), lambda s: got["frames"].append(
                CompressedImage.deserialize(s.payload.to_bytes()).header.stamp.to_ns())),
            b.declare_subscriber(ros.address_pattern(b, "/tf", TFMessage.TYPE), lambda s: got["tf"].append(
                TFMessage.deserialize(s.payload.to_bytes()).transforms[0].header.stamp.to_ns())),
            b.declare_subscriber(topics.own(ros.of(b).domain, f"loop/{CAMERA}/gem_x/bodies"),
                                 lambda s: got["bodies"].append(json.loads(s.payload.to_bytes())["stamp_ns"]))]
    time.sleep(0.5)
    thread = threading.Thread(target=player.run)
    thread.start()
    wait_until(lambda: len(got["frames"]) >= 9 and len(got["tf"]) >= 9 and len(got["bodies"]) >= 9, timeout=10.0)
    player.end()
    thread.join()
    assert player.error is None and player.passes >= 2
    length = player._pass_ns
    first = [1_000_000_000 * (k + 1) for k in range(3)]
    assert got["frames"][:9] == first + [t + length for t in first] + [t + 2 * length for t in first]
    assert got["bodies"][:9] == got["frames"][:9]
    assert got["tf"][:9] == [1, 1, 1, 1 + length, 1 + length, 1 + length, 1 + 2 * length, 1 + 2 * length,
                             1 + 2 * length]
    statics = []
    static = StaticTransformSubscriber(b, "", statics.append)
    wait_until(lambda: statics)
    assert statics[0].transforms[0].header.stamp.to_ns() == 1
    for sub in subs:
        sub.undeclare()
    for c in (static, player, recorder, scene):
        c.close()


def test_a_channel_without_known_stamps_is_not_looped(sessions, tmp_path):  # noqa: F811
    """A CDR channel of a type it does not know: refused with loop (its stamps would go back), played without."""
    mcap = recording.import_mcap()
    path = tmp_path / "foreign.mcap"
    with open(path, "wb") as stream:
        writer = mcap.writer.Writer(stream)
        writer.start()
        schema = writer.register_schema("other_msgs/msg/Thing", "ros2msg", b"int32 x")
        channel = writer.register_channel("/thing", "cdr", schema, {"zenoh_key": "thing",
                                                                     "zenoh_encoding": "application/cdr"})
        for k in range(2):
            writer.add_message(channel, log_time=k * 1000, data=b"\0\1\0\0\0\0\0\0", publish_time=k * 1000)
        writer.finish()
    a, _ = sessions  # a type of another program is no camera or sensor data: it plays when asked (commands)
    with pytest.raises(ValueError, match="cannot be looped"):
        recording.Player(a, [path], loop=True, commands=True)
    recording.Player(a, [path], commands=True).close()


def test_compressed_frames_pass_as_recorded(sessions):  # noqa: F811
    """publish_compressed: the bytes of a recorded JPEG go out unchanged; shm readers get it decoded."""
    a, b = sessions
    source = CameraPublisher(a, f"{CAMERA}/src", encoding="rgb8", frame_id="cam")
    tap = ImageSubscriber(b, f"{CAMERA}/src", transport="compressed")
    wait_until(lambda: source.subscribed)
    source.publish(pattern(3), stamp_ns=7)
    got = []
    sub = b.declare_subscriber(ros.address_pattern(b, topics.compressed(f"{CAMERA}/src"), CompressedImage.TYPE),
                               lambda smp: got.append(smp.payload.to_bytes()))
    source.publish(pattern(3), stamp_ns=7)
    wait_until(lambda: got)
    message = CompressedImage.deserialize(got[0])
    again = CameraPublisher(a, f"{CAMERA}/again", encoding="rgb8", frame_id="other")
    out = []
    sub2 = b.declare_subscriber(ros.address_pattern(b, topics.compressed(f"{CAMERA}/again"), CompressedImage.TYPE),
                                lambda smp: out.append(smp.payload.to_bytes()))
    shm = ImageSubscriber(b, f"{CAMERA}/again", transport="shm")
    wait_until(lambda: again.subscribed)
    time.sleep(0.3)
    again.publish_compressed(message)
    wait_until(lambda: out)
    assert out[0] == got[0]  # as recorded, its header (frame cam, stamp 7) too
    frame = shm.latest(timeout=5.0)
    assert frame.header.stamp.to_ns() == 7 and frame.header.frame_id == "cam" and frame.image.shape == (48, 64, 3)
    with pytest.raises(ValueError, match="without codec"):
        CameraPublisher(a, f"{CAMERA}/raw_only", encoding="rgb8", frame_id="cam", codec=None).publish_compressed(message)
    for c in (sub, sub2):
        c.undeclare()
    for c in (shm, again, tap, source):
        c.close()


def test_one_node_records_and_plays_over_zenoh(sessions, tmp_path):  # noqa: F811
    """The node records, then plays its file by name (relative to its directory), pauses, resumes and stops it;
    recording is refused while it plays; a played stream reads from shared memory as a camera's."""
    a, b = sessions
    scene = Scene(a)
    node = recording.Recorder(b, tmp_path, name="both", split=0, look_every=0.5)
    record(node, scene, frames=20)
    scene.close()
    (path,) = node.files
    images = ImageSubscriber(a, f"again/{CAMERA}/color", transport="shm")
    status = recording.send_command(a, "both", "play", files=[path.name], prefix="again", rate=0.5, loop=True)
    assert status["state"] == "playing" and status["play"]["files"] == [str(path)]
    assert images.latest(timeout=5.0) is not None
    with pytest.raises(RuntimeError, match="refused.*it plays"):
        recording.send_command(a, "both", "record")
    paused = recording.send_command(a, "both", "pause")
    assert paused["state"] == "paused"
    time.sleep(0.6)
    assert recording.query_status(a, "both")["play"]["position_s"] == paused["play"]["position_s"]
    images.latest(timeout=0.0)
    assert images.latest(timeout=0.5) is None  # nothing while paused
    assert recording.send_command(a, "both", "resume")["state"] == "playing"
    assert images.latest(timeout=5.0) is not None
    assert recording.send_command(a, "both", "stop")["state"] == "idle"
    with pytest.raises(RuntimeError, match="nothing is playing"):
        recording.send_command(a, "both", "pause")
    with pytest.raises(RuntimeError, match="no such recording"):
        recording.send_command(a, "both", "play", files=["missing.mcap"])
    with pytest.raises(ValueError, match="files required"):
        recording.parse_command(b'{"command": "play"}')
    # played to its end by itself: idle again
    node.play([path], rate=20.0)
    assert node.wait_played(10.0) and node.state == "idle"
    images.close()
    node.close()


def test_control_over_zenoh(sessions, tmp_path):  # noqa: F811
    """A paused recorder started and stopped on its control topic; each start a file of its own."""
    a, b = sessions
    scene = Scene(a)
    recorder = recording.Recorder(b, tmp_path, name="ctl", split=0, look_every=0.5)
    assert recording.query_status(a, "ctl")["state"] == "idle"
    for _ in range(2):
        status = recording.send_command(a, "ctl", "record")
        assert status["state"] == "recording" and status["file"].endswith(".mcap")
        wait_until(lambda: recorder.status()["topics"] >= 12 + 5, timeout=10.0)
        time.sleep(0.3)
        scene.publish(0)
        time.sleep(0.5)
        status = recording.send_command(a, "ctl", "stop")
        assert status["state"] == "idle"
    assert len(recorder.files) == 2 and recorder.files[0] != recorder.files[1]
    for path in recorder.files:
        assert any(k.endswith("/color/image_raw/compressed") for k, _ in read(path)[1])
    with pytest.raises(ValueError, match="one of record"):
        recording.parse_command(b"start")
    assert recording.parse_command(b'{"command": "stop"}') == ("stop", {})
    recorder.close()
    scene.close()


def test_split(sessions, tmp_path):  # noqa: F811
    a, b = sessions
    scene = Scene(a)
    recorder = recording.Recorder(b, tmp_path, name="split", split=0.6, look_every=0.5)
    record(recorder, scene, frames=20)
    assert len(recorder.files) >= 2
    for path in recorder.files:
        summary, _ = read(path)  # every file finished (summary written)
        assert summary is not None
    recorder.close()
    scene.close()


def _play_on_gpu(port, path, ready, stop):
    """Child (a CUDA ring cannot be opened by the process that made it): the node playing ``path`` with a CUDA ring,
    until ``stop``."""
    session = open_session(listen=[f"127.0.0.1:{port}"])
    node = recording.Recorder(session, Path(path).parent, name="gpu")
    node.play([path], prefix="gpu", rate=0.5, loop=True, cuda_device=0)
    ready.set()
    stop.wait(60)
    node.close()
    session.close()


@pytest.mark.skipif(_core.cuda_device_count() == 0, reason="no CUDA device")
def test_played_streams_in_a_cuda_ring(sessions, tmp_path):  # noqa: F811
    """With cuda_device, a played stream offers a CUDA ring: a node asking for it reads the frames on the GPU."""
    a, b = sessions
    scene = Scene(a)
    node = recording.Recorder(b, tmp_path, name="rec", split=0, look_every=0.5)
    record(node, scene, frames=20)
    scene.close()
    node.close()
    ctx = mp.get_context("spawn")
    port = free_port()
    ready, stop = ctx.Event(), ctx.Event()
    child = ctx.Process(target=_play_on_gpu, args=(port, str(node.files[0]), ready, stop), daemon=True)
    child.start()
    try:
        assert ready.wait(60)
        session = open_session(connect=[f"127.0.0.1:{port}"])
        images = ImageSubscriber(session, f"gpu/{CAMERA}/color", transport="auto", local="cuda")
        frame = None
        end = time.monotonic() + 30
        while frame is None and time.monotonic() < end:
            frame = images.latest(timeout=0.5)
        assert images.transport == "cuda" and isinstance(frame.image, CudaImage) and frame.image.shape == (48, 64, 3)
        images.close()
        session.close()
    finally:
        stop_child(child, stop)


def test_playback_controls_as_parameters(sessions, tmp_path):  # noqa: F811
    """The play node's parameters drive a recording's playback: duration and file read, paused holds it, position_s
    seeks (back to 0: the stamps go on growing), loop at run time, events from the playback's own changes (its end),
    and position_s after the end plays it again."""
    a, b = sessions
    scene = Scene(a)
    recorder = recording.Recorder(b, tmp_path, name="ctl_rec", split=0, look_every=0.5)
    record(recorder, scene, frames=10)
    (path,) = recorder.files
    player_node = recording.Recorder(a, tmp_path, name="ctl_play")
    stamps = []
    sub = b.declare_subscriber(ros.address_pattern(b, topics.compressed(f"{CAMERA}/color"), CompressedImage.TYPE), lambda s: stamps.append(
        CompressedImage.deserialize(s.payload.to_bytes()).header.stamp.to_ns()))
    client = ParameterClient(b, "xblick/ctl_play")
    events = []
    client.on_event(lambda e: events.append({p.name: p.value.value() for p in e.changed_parameters}))
    time.sleep(0.5)
    try:
        player_node.play([path], rate=0.5)  # 10 frames, recorded 0.1 s apart: about 2 s
        wait_until(lambda: len(stamps) >= 2, timeout=5.0)
        values = dict(zip(client.list(), [v.value() for v in client.get(client.list())]))
        assert values["file"] == str(path) and 0.85 < values["duration_s"] < 2.0, values
        # paused: nothing goes out; resumed
        assert client.set({"paused": True})[0].successful
        assert client.get(["paused"])[0].value() is True
        time.sleep(0.3)
        held = len(stamps)
        time.sleep(0.5)
        assert len(stamps) == held
        assert client.set({"paused": False})[0].successful
        wait_until(lambda: len(stamps) > held, timeout=5.0)
        # sought back to the start: the frames again, their stamps moved on as a loop moves them (by the log
        # times played; the Scene's stamps are 1 s apart, its log times 0.1 s)
        played = len(stamps)
        assert client.set({"position_s": 0.0})[0].successful
        wait_until(lambda: len(stamps) > played + 1, timeout=5.0)
        again = stamps[played]
        assert again > stamps[0] and (again - stamps[0]) % 1 == 0  # the first frame, later
        assert client.set({"position_s": 99.0})[0].reason.startswith("position 99 s: between 0 and the length")
        # the end: announced, then a position plays it again
        wait_until(lambda: player_node.state == "idle", timeout=10.0)
        wait_until(lambda: any(e.get("file") == "" for e in events), timeout=5.0)
        count = len(stamps)
        assert client.set({"position_s": 0.0})[0].successful
        wait_until(lambda: len(stamps) > count, timeout=5.0)
        assert client.set({"loop": True})[0].successful and player_node.status()["play"]["loop"] is True
    finally:
        sub.undeclare()
        client.close()
        for c in (player_node, recorder, scene):
            c.close()


def write_rosbag(path, frames=5, compressed_too=False, static_twice=False, log_offset_ns=0):
    """An MCAP file as ros2 bag record writes it (profile ros2, ros2msg schemas, channels on ROS topics without our
    metadata): a colour camera's image_raw and camera_info, a depth camera's compressed frames only, /tf_static, a
    point cloud, and an image topic outside image_transport's names. Frames 100 ms apart, stamped 1 s, 2 s, ..."""
    from xblick.codecs import compress
    from xblick.encodings import numpy_to_image
    from xblick.msg import PointCloud2, PointField

    mcap = recording.import_mcap()
    with open(path, "wb") as stream:
        writer = mcap.writer.Writer(stream)
        writer.start(profile="ros2", library="rosbag2")
        schemas = {name: writer.register_schema(name, "ros2msg", MSGDEFS[name].encode())
                   for name in ("sensor_msgs/msg/Image", "sensor_msgs/msg/CameraInfo",
                                "sensor_msgs/msg/CompressedImage", "tf2_msgs/msg/TFMessage",
                                "sensor_msgs/msg/PointCloud2")}
        topics = {"/rb/cam/color/image_raw": "sensor_msgs/msg/Image",
                  "/rb/cam/color/camera_info": "sensor_msgs/msg/CameraInfo",
                  "/rb/cam/depth/image_raw/compressed": "sensor_msgs/msg/CompressedImage",
                  "/tf_static": "tf2_msgs/msg/TFMessage", "/rb/lidar/cloud": "sensor_msgs/msg/PointCloud2",
                  "/other/image": "sensor_msgs/msg/Image"}
        if compressed_too:
            topics["/rb/cam/color/image_raw/compressed"] = "sensor_msgs/msg/CompressedImage"
        channels = {t: writer.register_channel(t, "cdr", schemas[n], {"offered_qos_profiles": ""})
                    for t, n in topics.items()}
        info = CameraInfo.pinhole(6, 4, 5.0, 5.0, 2.5, 1.5, frame_id="rb_cam")
        fields = [PointField(n, 4 * i, PointField.FLOAT32) for i, n in enumerate("xyz")]
        for k in range(frames):
            stamp = 1_000_000_000 * (k + 1)
            header = Header(Time.from_ns(stamp), "rb_cam")
            image = np.full((4, 6, 3), k, np.uint8)
            payloads = {"/rb/cam/color/image_raw": numpy_to_image(image, "rgb8", header),
                        "/rb/cam/color/camera_info": dataclasses.replace(info, header=header),
                        "/rb/cam/depth/image_raw/compressed": compress(np.full((4, 6), 1000 + k, np.uint16),
                                                                         "16UC1", PNG, header=header),
                        "/rb/lidar/cloud": PointCloud2(Header(Time.from_ns(stamp), "rb_lidar"), 1, 2, fields,
                                                       False, 12, 24, np.full(6, k, "<f4").tobytes(), True),
                        "/other/image": numpy_to_image(image, "rgb8", header)}
            if compressed_too:
                payloads["/rb/cam/color/image_raw/compressed"] = compress(image, "rgb8", header=header)
            if k == 0 or (static_twice and k == frames - 1):  # ros2 bag record can hold a /tf_static twice
                payloads["/tf_static"] = TFMessage([transform("rb_base", "rb_cam", 0.1)])
            for topic, message in payloads.items():
                log_ns = 100_000_000 * k + 1 + log_offset_ns
                writer.add_message(channels[topic], log_time=log_ns, data=bytes(message.serialize()),
                                   publish_time=log_ns)
        writer.finish()


def test_a_rosbag2_plays_its_cameras_as_ours(sessions, tmp_path):  # noqa: F811
    """A rosbag2 MCAP file: image_transport's topics become streams of ours (raw frames, compressed-only frames), a
    cloud a stream with its info record, every other topic the key live reading maps it to (/a/b -> a/b)."""
    from xblick.points import PointCloudSubscriber

    a, b = sessions
    path = tmp_path / "bag_0.mcap"
    write_rosbag(path)
    player = recording.Player(a, [path])
    color = ImageSubscriber(b, "rb/cam/color", transport="auto", camera_info=True)
    compressed = ImageSubscriber(b, "rb/cam/color", transport="compressed")
    depth = ImageSubscriber(b, "rb/cam/depth", transport="auto")
    clouds = PointCloudSubscriber(b, "rb/lidar")
    other = []
    plain = b.declare_subscriber(ros.address_pattern(b, "/other/image", Image.TYPE),
                                 lambda s: other.append(ros.parse_key(str(s.key_expr)).type_name))
    time.sleep(0.5)
    thread = threading.Thread(target=player.run)
    thread.start()
    try:
        frame = color.latest(timeout=5.0)
        assert frame is not None and frame.encoding == "rgb8" and frame.header.frame_id == "rb_cam"
        assert color.describe().startswith("shm") and frame.image[0, 0, 0] == frame.stamp_ns // 10**9 - 1
        wait_until(lambda: color.camera_info is not None)
        assert color.camera_info.k[0] == 5.0
        assert compressed.latest(timeout=5.0) is not None  # the playback camera compresses the raw frames
        d = depth.latest(timeout=5.0)
        assert d is not None and d.encoding == "16UC1" and d.image[0, 0] in range(1000, 1005)
        cloud = clouds.latest(timeout=5.0)
        assert cloud is not None and cloud.header.frame_id == "rb_lidar" and cloud.points.shape == (1, 2)
        thread.join()
        assert other and other[0] == Image.TYPE  # the type in the key (spec 3.7)
        statics = []  # the bag's /tf_static, from the player's cache to this late reader
        static = StaticTransformSubscriber(b, "", statics.append)
        wait_until(lambda: statics)
        static.close()
        assert statics[0].transforms[0].child_frame_id == "rb_cam"
        assert player.error is None
    finally:
        plain.undeclare()
        thread.join()
        for c in (color, compressed, depth, clouds, player):
            c.close()


def test_a_rosbag2_with_raw_and_compressed_plays_the_raw_frames(sessions, tmp_path, caplog):  # noqa: F811
    a, _ = sessions
    path = tmp_path / "both.mcap"
    write_rosbag(path, frames=2, compressed_too=True)
    with caplog.at_level("INFO", logger="xblick"):
        player = recording.Player(a, [path])
    try:
        assert "rb/cam/color" in player._raw_streams and "rb/cam/color/image_raw/compressed" not in player._publishers
        assert any("playing image_raw" in r.getMessage() for r in caplog.records)
    finally:
        player.close()


def test_a_rosbag2_with_raw_and_compressed_publishes_each_frame_once(sessions, tmp_path):  # noqa: F811
    """The bag's own image_raw/compressed is not played beside the frames the camera compresses from image_raw."""
    a, b = sessions
    path = tmp_path / "both.mcap"
    write_rosbag(path, frames=3, compressed_too=True)
    player = recording.Player(a, [path])
    stamps = []
    sub = b.declare_subscriber(ros.address_pattern(b, topics.compressed("rb/cam/color"), CompressedImage.TYPE),
                               lambda s: stamps.append(
        CompressedImage.deserialize(s.payload.to_bytes()).header.stamp.to_ns()))
    time.sleep(0.5)
    thread = threading.Thread(target=player.run)
    thread.start()
    try:
        thread.join(timeout=10.0)
        time.sleep(0.3)
        assert player.error is None
        assert stamps == [1_000_000_000, 2_000_000_000, 3_000_000_000]
    finally:
        sub.undeclare()
        player.end()
        thread.join()
        player.close()


def test_the_camera_info_of_an_image_topic_that_is_no_stream_reaches_ros(sessions, tmp_path):  # noqa: F811
    """A bag's /resize/image and /resize/camera_info (no image_transport names, so no stream of ours): both play on
    their ROS topics (0.6: one publication)."""
    from xblick.encodings import numpy_to_image

    a, b = sessions
    path = tmp_path / "resize.mcap"
    mcap = recording.import_mcap()
    with open(path, "wb") as stream:
        writer = mcap.writer.Writer(stream)
        writer.start(profile="ros2", library="rosbag2")
        channels = {}
        for topic, name in (("/resize/image", "sensor_msgs/msg/Image"),
                            ("/resize/camera_info", "sensor_msgs/msg/CameraInfo")):
            schema = writer.register_schema(name, "ros2msg", MSGDEFS[name].encode())
            channels[topic] = writer.register_channel(topic, "cdr", schema, {"offered_qos_profiles": ""})
        for k in range(20):
            header = Header(Time.from_ns(1_000_000_000 * (k + 1)), "resized")
            for topic, message in (("/resize/image", numpy_to_image(np.zeros((4, 6), np.uint8), "mono8", header)),
                                   ("/resize/camera_info", CameraInfo.pinhole(6, 4, 5.0, 5.0, 2.5, 1.5,
                                                                              frame_id="resized"))):
                writer.add_message(channels[topic], log_time=50_000_000 * k + 1, data=bytes(message.serialize()),
                                   publish_time=50_000_000 * k + 1)
        writer.finish()
    infos = []
    subscriber = b.ros.node.subscriber("/resize/camera_info", CameraInfo.TYPE, lambda payload, *_: infos.append(
        CameraInfo.deserialize(payload)), daemon=True)
    player = recording.Player(a, [path])
    try:
        assert {"resize/image", "resize/camera_info"} <= set(player._publishers)
        wait_until(lambda: player._publishers["resize/camera_info"].matched, timeout=5.0)
        thread = threading.Thread(target=player.run)
        thread.start()
        thread.join(timeout=10.0)
        assert player.error is None
        wait_until(lambda: infos, timeout=2.0)
        assert infos and infos[0].header.frame_id == "resized"
    finally:
        subscriber.close()
        player.end()
        player.close()


def test_rosbag2_directories_and_the_sqlite3_storage(tmp_path):
    bag = tmp_path / "bag"
    bag.mkdir()
    (bag / "metadata.yaml").write_text(rosbag_metadata(["bag_0.mcap", "bag_1.mcap"]))
    for name in ("bag_1.mcap", "bag_0.mcap"):
        write_rosbag(bag / name, frames=1)
    assert recording.rosbag_files(bag) == [bag / "bag_0.mcap", bag / "bag_1.mcap"]
    old = tmp_path / "old"
    old.mkdir()
    (old / "metadata.yaml").write_text("rosbag2_bagfile_information:\n  storage_identifier: sqlite3\n")
    (old / "old_0.db3").write_bytes(recording.SQLITE_MAGIC + b"\0" * 84)
    for given in (old, old / "old_0.db3"):
        with pytest.raises(recording.RosbagError, match="sqlite3 storage; xblick play reads rosbag2's MCAP"):
            recording.rosbag_files(given)
    empty = tmp_path / "empty"
    empty.mkdir()
    (empty / "metadata.yaml").write_text(rosbag_metadata([]))
    with pytest.raises(recording.RosbagError, match="without MCAP files"):
        recording.rosbag_files(empty)
    (empty / "metadata.yaml").write_text("")
    with pytest.raises(recording.RosbagError, match="has no relative_file_paths"):
        recording.rosbag_files(empty)
    (empty / "metadata.yaml").write_text(rosbag_metadata(["empty_0.mcap"]))
    with pytest.raises(recording.RosbagError, match="empty_0.mcap .in metadata.yaml. is missing"):
        recording.rosbag_files(empty)


def rosbag_metadata(names, compression=("", "")) -> str:
    """The part of a metadata.yaml that xblick play reads, as rosbag2 (Jazzy) writes it."""
    files = "".join(f"    - {n}\n" for n in names) if names else ""
    return ("rosbag2_bagfile_information:\n  version: 9\n  storage_identifier: mcap\n"
            f"  compression_format: \"{compression[0]}\"\n  compression_mode: \"{compression[1]}\"\n"
            f"  relative_file_paths:{'' if names else ' []'}\n{files}  files:\n"
            + "".join(f"    - path: {n}\n      message_count: 1\n" for n in names) + "  custom_data: ~\n")


def test_a_split_rosbag2_plays_its_files_in_the_order_of_its_metadata(sessions, tmp_path):  # noqa: F811
    """A bag of 11 files: bag_10.mcap comes after bag_9.mcap (metadata.yaml's order), not after bag_1.mcap (by
    name), so log time never goes back."""
    a, _ = sessions
    bag = tmp_path / "bag"
    bag.mkdir()
    names = [f"bag_{k}.mcap" for k in range(11)]
    for k, name in enumerate(names):
        write_rosbag(bag / name, frames=1, log_offset_ns=100_000_000 * k)
    (bag / "metadata.yaml").write_text(rosbag_metadata(names))
    files = recording.rosbag_files(bag)
    assert files == [bag / n for n in names]
    player = recording.Player(a, files)
    try:
        times = [t for t, _, _ in player._messages()]
        assert times == sorted(times) and len(times) > 11
    finally:
        player.close()


def test_a_rosbag2_with_rosbag2s_compression_is_refused(tmp_path):
    for mode, name in (("FILE", "bag_0.mcap.zstd"), ("MESSAGE", "bag_0.mcap")):
        bag = tmp_path / mode
        bag.mkdir()
        (bag / name).write_bytes(b"\0")
        (bag / "metadata.yaml").write_text(rosbag_metadata([name], ("zstd", mode)))
        with pytest.raises(recording.RosbagError, match=f"rosbag2's compression .compression_mode {mode}, "
                                                        "compression_format zstd.; xblick play reads uncompressed"):
            recording.rosbag_files(bag)
    with pytest.raises(recording.RosbagError, match="a file of a rosbag2 with rosbag2's compression"):
        recording.rosbag_files(tmp_path / "FILE" / "bag_0.mcap.zstd")


def test_the_tf_static_channel_holds_every_camera_and_plays_once(sessions, tmp_path):  # noqa: F811
    """Two cameras' static transforms on ROS's /tf_static: one channel, each message with the static transforms of both
    so far (the last one all of them, as tf2's static broadcaster sends them). Playback has one /tf_static publisher
    (0.5 had a camera's key and a ROS copy, spec 9.3)."""
    a, b = sessions
    one = StaticTransformPublisher(a, "robot/cam1", [transform("base", "cam1", 0.1)])
    two = StaticTransformPublisher(a, "robot/cam2", [transform("base", "cam2", 0.2)])
    recorder = recording.Recorder(b, tmp_path, name="static_rec", split=0, look_every=0.5)
    recorder.record(keys=["tf_static"])
    time.sleep(1.0)
    recorder.stop()
    (path,) = recorder.files
    for c in (one, two):
        c.close()
    _, messages = read(path)
    assert {k for k, _ in messages} == {"tf_static"}
    assert {t.child_frame_id for t in TFMessage.deserialize(messages[-1][1].data).transforms} == {"cam1", "cam2"}
    player = recording.Player(a, [path])
    try:
        assert set(player._publishers) == {"tf_static"} and player._publishers["tf_static"].topic == "/tf_static"
    finally:
        player.close()
        recorder.close()


def test_a_rosbag2_loops_without_a_gap_for_its_tf_static(sessions, tmp_path):  # noqa: F811
    """A /tf_static recorded twice has no pace: a pass is the recording's length and one period of the frames (100 ms),
    not twice its length."""
    a, _ = sessions
    path = tmp_path / "loop.mcap"
    write_rosbag(path, frames=5, static_twice=True)
    player = recording.Player(a, [path], loop=True)
    try:
        assert player._pass_ns == 400_000_000 + 100_000_000
    finally:
        player.close()


def test_a_ros_camera_is_recorded_in_the_form_that_keeps_its_encoding():
    """ros_record_form: compressedDepth for 16-bit and float depth, compressed for 8-bit images, else the image itself;
    a form that is the only one offered as it is; none where no offered form keeps the encoding."""
    t, c, d = "/cam/image_raw", "/cam/image_raw/compressed", "/cam/image_raw/compressedDepth"
    every = [t, c, d]
    assert recording.ros_record_form(t, "16UC1", every)[0] == d
    assert recording.ros_record_form(t, "32FC1", every)[0] == d
    assert recording.ros_record_form(t, "mono16", every)[0] == d
    assert recording.ros_record_form(t, "rgb8", every) == (c, "rgb8: its compressed form")
    assert recording.ros_record_form(t, "bayer_rggb8", every)[0] == c
    assert recording.ros_record_form(t, "rgb16", every)[0] == t
    assert recording.ros_record_form(t, "yuv422", every)[0] == t  # not an encoding of ours: as it is
    assert recording.ros_record_form(t, "16UC1", [t, c])[0] == t  # never the 8-bit JPEG of depth
    assert recording.ros_record_form(t, None, [c]) == (c, "the only form offered")
    assert recording.ros_record_form(t, None, [d])[0] == d
    form, why = recording.ros_record_form(t, None, [c, d])
    assert form is None and "encoding is not known" in why
    form, why = recording.ros_record_form(t, "32FC1", [c, d][:1] + ["/cam/image_raw/other"])
    assert form is None and "none of the offered forms" in why


TWIST = ("geometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular\n" + "=" * 80
         + "\nMSG: geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n")
ORDER = "string item\nuint32 count\nuint8[] blob\n"  # a type of another program, with a byte array (a buffer type)


def write_foreign_bag(path, messages=10):
    """A rosbag2 (library rosbag2, ros2msg schemas) with channels of every kind: a clock (a type of ours), a type
    that xblick lacks (test_msgs/msg/Order), a command channel by type (/cmd_vel, geometry_msgs/msg/Twist) and one by
    name (/r/command/joints), 10 Hz from 1 s."""
    from xblick.msg import Clock, JointState, Time
    mcap = recording.import_mcap()
    with open(path, "wb") as stream:
        writer = mcap.writer.Writer(stream)
        writer.start(profile="ros2", library="rosbag2")
        schema = {"rosgraph_msgs/msg/Clock": MSGDEFS["rosgraph_msgs/msg/Clock"], "test_msgs/msg/Order": ORDER,
                  "geometry_msgs/msg/Twist": TWIST,
                  "sensor_msgs/msg/JointState": MSGDEFS["sensor_msgs/msg/JointState"]}
        ids = {name: writer.register_schema(name, "ros2msg", text.encode()) for name, text in schema.items()}
        topics_ = {"/clock": "rosgraph_msgs/msg/Clock", "/order": "test_msgs/msg/Order",
                   "/cmd_vel": "geometry_msgs/msg/Twist", "/r/command/joints": "sensor_msgs/msg/JointState"}
        channels = {t: writer.register_channel(t, "cdr", ids[n]) for t, n in topics_.items()}
        for i in range(messages):
            ns = 10**9 + i * 10**8
            order = b"\x00\x01\x00\x00" + (4).to_bytes(4, "little") + b"cup\x00" + i.to_bytes(4, "little") + bytes(4)
            payloads = {"/clock": bytes(Clock(Time.from_ns(ns)).serialize()), "/order": order,
                        "/cmd_vel": b"\x00\x01\x00\x00" + bytes(48),
                        "/r/command/joints": bytes(JointState(name=["j"], position=[0.1 * i]).serialize())}
            for topic, channel in channels.items():
                writer.add_message(channel, log_time=ns, publish_time=ns, data=payloads[topic])
        writer.finish()


@pytest.fixture
def own_types(monkeypatch):
    """The type tables as they are: a test that plays a type xblick lacks leaves them unchanged."""
    monkeypatch.setattr(ros, "TYPE_HASHES", dict(ros.TYPE_HASHES))
    monkeypatch.setattr(ros, "BUFFER_FIELDS", dict(ros.BUFFER_FIELDS))


def test_a_schema_gives_the_hash_of_ros(own_types):
    """A ros2msg schema's definitions give a type's RIHS01 hash as ROS has it (rosgraph_msgs/msg/Clock, whose hash
    TYPE_HASHES holds from a Lyrical install), and its buffer status."""
    from types import SimpleNamespace
    text = MSGDEFS["rosgraph_msgs/msg/Clock"]  # as rosbag2 writes it: the type, then the types it uses
    found = recording.schema_definitions("rosgraph_msgs/msg/Clock", SimpleNamespace(encoding="ros2msg",
                                                                                     data=text.encode()))
    assert set(found) == {"rosgraph_msgs/msg/Clock", "builtin_interfaces/msg/Time"}
    assert ros.message_hash("rosgraph_msgs/msg/Clock", found.__getitem__) == ros.TYPE_HASHES["rosgraph_msgs/msg/Clock"]
    ros.add_message_type("test_msgs/msg/Order", {"test_msgs/msg/Order": ORDER}.__getitem__)
    assert ros.BUFFER_FIELDS["test_msgs/msg/Order"] is True and ros.hash_of("test_msgs/msg/Order").startswith("RIHS01_")
    with pytest.raises(ValueError, match="ros2msg"):
        recording.schema_definitions("a/msg/B", SimpleNamespace(encoding="ros2idl", data=b""))


def test_a_rosbag2_plays_every_channel_but_its_commands_unless_asked(sessions, tmp_path, caplog, own_types):  # noqa
    """Spec 15.1.2: of a recording of another program every channel plays, as ros2 bag play plays it, a type that
    xblick lacks too (its hash from the schema); a command channel (every channel that is no camera or sensor data:
    by type, /cmd_vel, by name, a part command, and a type of another program, /order) only with ``commands`` or a
    pattern of keys that asks for it, and one line lists those left out."""
    a, b = sessions
    path = tmp_path / "foreign.mcap"
    write_foreign_bag(path)
    assert recording.command_channels([path]) == ["cmd_vel", "order", "r/command/joints"]
    assert recording.command_channels([path], ["r/command/*"]) == []  # asked for by the pattern
    assert recording.command_channels([path], ["clock"]) == []  # not selected
    with caplog.at_level("WARNING", logger="xblick"):
        player = recording.Player(a, [path])
    try:
        assert player._wanted("clock") and not player._wanted("order")
        assert not player._wanted("cmd_vel") and not player._wanted("r/command/joints")
        said = [r.getMessage() for r in caplog.records if "command channels not played" in r.getMessage()]
        assert len(said) == 1 and "cmd_vel, order, r/command/joints" in said[0] and "--commands" in said[0], said
        player.close()
        player = recording.Player(a, [path], keys=["order", "clock"])  # the exact key: /order plays
        got = []
        reader = b.ros.node.subscriber("/order", "test_msgs/msg/Order", lambda payload, sample: got.append(payload))
        time.sleep(0.5)
        player.run()
        wait_until(lambda: len(got) >= 5)
        assert got[-1][8:12] == b"cup\x00"
        reader.close()
        player.keys = ["*"]
        assert player._wanted("clock") and not player._wanted("cmd_vel")  # a wildcard never plays commands
        player.keys = ["cmd_vel"]
        assert player._wanted("cmd_vel") and not player._wanted("clock")
        player.keys, player.commands = [], True
        assert player._wanted("cmd_vel") and player._wanted("r/command/joints")
        player.keys = ["clock"]
        assert not player._wanted("cmd_vel")  # commands, but not selected by the keys
    finally:
        player.close()


def _play_cli(path, port, *options, answer=None, live_tf=False):
    """``xblick play --exit`` of ``path`` as a program, connected to ``port``: with ``answer`` its stdin a terminal
    that answers the question (b"y\\n"), else no terminal; ``live_tf``: a live publisher of /tf in the session it
    connects to (a running robot). (output, the samples of r/command/joints a reader got)."""
    import os
    import pty
    import select
    import subprocess
    import sys

    with open_session(listen=[f"tcp/127.0.0.1:{port}"]) as s:
        live = s.ros.node.publisher("/tf", TFMessage.TYPE) if live_tf else None
        got = []
        tap = s.declare_subscriber(ros.address_pattern(s, "/r/command/joints", "sensor_msgs/msg/JointState"),
                                   lambda sample: got.append(sample))
        master = slave = None
        if answer is not None:
            master, slave = pty.openpty()
        process = subprocess.Popen([sys.executable, "-m", "xblick.cli", "play", str(path), "--exit", "--report", "0.5",
                                    "--connect", f"tcp/127.0.0.1:{port}", *options],
                                   stdin=slave if slave is not None else subprocess.DEVNULL, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT)
        out, end = b"", time.monotonic() + 60
        try:
            while process.poll() is None and time.monotonic() < end:
                ready, _, _ = select.select([process.stdout], [], [], 0.1)
                if ready:
                    out += os.read(process.stdout.fileno(), 4096)
                if answer is not None and b"? [y/N]" in out:
                    os.write(master, answer)
                    answer = None
            out += process.stdout.read()
        finally:
            if process.poll() is None:
                process.kill()
            process.wait(10)
            for fd in (slave, master):
                if fd is not None:
                    os.close(fd)
        tap.undeclare()
        if live is not None:
            live.close()
        return out.decode(), len(got)


@pytest.mark.parametrize("case", ["no terminal", "--commands", "--key", "terminal yes", "terminal no"])
def test_xblick_play_asks_before_it_plays_commands(tmp_path, case):
    """Spec 15.1.2 on the command line: ``xblick play`` lists the command channels and asks on a terminal; yes plays
    them, no leaves them out; without a terminal it asks nothing and leaves them out with one line, unless
    ``--commands``; a ``--key`` pattern that names a command channel is the confirmation."""
    path = tmp_path / "foreign.mcap"
    write_foreign_bag(path)
    options = {"--commands": ["--commands"], "--key": ["--key", "r/command/*", "--key", "clock"]}.get(case, [])
    answer = {"terminal yes": b"y\n", "terminal no": b"\n"}.get(case)
    out, commands = _play_cli(path, free_port(), *options, answer=answer)
    asked = "play them too? [y/N]" in out
    assert asked == (answer is not None), out
    if asked:
        assert "  cmd_vel\n" in out.replace("\r", "") and "  r/command/joints" in out, out
    played = case in ("--commands", "--key", "terminal yes")
    assert (commands >= 5) == played and (commands == 0) != played, (commands, out)
    assert ("command channels not played" in out) == (not played), out


def test_a_put_of_a_play_with_command_keys_is_refused(sessions, tmp_path):  # noqa: F811
    """A put on the control key has no node and no deadline: a play whose keys can name a command channel is taken
    only as a checked query, never as a put (anyone on the domain could replay a robot's commands)."""
    a, b = sessions
    recorder = recording.Recorder(b, tmp_path, name="cmdput", split=0)
    try:
        reply = recorder._execute(json.dumps({"command": "play", "files": ["x.mcap"],
                                              "keys": ["robot/command/*"]}).encode())
        assert not reply["ok"] and "only as a checked command" in reply["refused"], reply
        reply = recorder._execute(json.dumps({"command": "play", "files": ["x.mcap"], "keys": ["cmd_vel"]}).encode())
        assert not reply["ok"] and "only as a checked command" in reply["refused"], reply
        reply = recorder._execute(json.dumps({"command": "play", "files": ["x.mcap"], "commands": True}).encode())
        assert not reply["ok"] and "only as a checked command" in reply["refused"], reply  # spec 15.1.2
        # a wildcard without a part command plays no command channel: not refused for that (here: no such file)
        reply = recorder._execute(json.dumps({"command": "play", "files": ["x.mcap"], "keys": ["robot/**"]}).encode())
        assert "only as a checked command" not in json.dumps(reply), reply
    finally:
        recorder.close()


POSE_STAMPED = ("std_msgs/Header header\ngeometry_msgs/Pose pose\n" + "=" * 80 + "\nMSG: std_msgs/Header\n"
                "builtin_interfaces/Time stamp\nstring frame_id\n" + "=" * 80 + "\nMSG: builtin_interfaces/Time\n"
                "int32 sec\nuint32 nanosec\n" + "=" * 80 + "\nMSG: geometry_msgs/Pose\ngeometry_msgs/Point position\n"
                "geometry_msgs/Quaternion orientation\n" + "=" * 80 + "\nMSG: geometry_msgs/Point\nfloat64 x\n"
                "float64 y\nfloat64 z\n" + "=" * 80 + "\nMSG: geometry_msgs/Quaternion\nfloat64 x\nfloat64 y\n"
                "float64 z\nfloat64 w\n")


def write_bag(path, channels, messages=3):
    """A rosbag2 (library rosbag2) with ``channels``: {topic: (type, ros2msg text, payload)}, 10 Hz from 1 s."""
    mcap = recording.import_mcap()
    with open(path, "wb") as stream:
        writer = mcap.writer.Writer(stream)
        writer.start(profile="ros2", library="rosbag2")
        ids = {}
        for type_name, text, _ in channels.values():
            if type_name not in ids:
                ids[type_name] = writer.register_schema(type_name, "ros2msg", text.encode())
        registered = {t: writer.register_channel(t, "cdr", ids[n]) for t, (n, _, _) in channels.items()}
        for i in range(messages):
            ns = 10**9 + i * 10**8
            for topic, channel in registered.items():
                writer.add_message(channel, log_time=ns, publish_time=ns, data=channels[topic][2])
        writer.finish()


def robot_moving_bag(path):
    """The review's five channels that can move a robot, none with a part ``command`` nor a known command type, a
    custom type and an action's topic."""
    from xblick.msg import Float64MultiArray, JointState
    array = bytes(Float64MultiArray(data=[0.1, 0.2]).serialize())
    channels = {
        "/forward_position_controller/commands": ("std_msgs/msg/Float64MultiArray",
                                                  MSGDEFS["std_msgs/msg/Float64MultiArray"], array),
        "/forward_velocity_controller/commands": ("std_msgs/msg/Float64MultiArray",
                                                  MSGDEFS["std_msgs/msg/Float64MultiArray"], array),
        "/joint_command": ("sensor_msgs/msg/JointState", MSGDEFS["sensor_msgs/msg/JointState"],
                           bytes(JointState(name=["j"], position=[0.1]).serialize())),
        "/goal_pose": ("geometry_msgs/msg/PoseStamped", POSE_STAMPED, b"\x00\x01\x00\x00" + bytes(64)),
        "/robot/controller/arms/cmd": ("my_msgs/msg/ArmTarget", "float64[] targets\n", b"\x00\x01\x00\x00" + bytes(4)),
        "/fibonacci/_action/feedback": ("example_interfaces/action/Fibonacci_FeedbackMessage",
                                        "int32[] sequence\n", b"\x00\x01\x00\x00" + bytes(4)),
    }
    write_bag(path, channels)
    return sorted(t.lstrip("/") for t in channels)


def camera_only_bag(path):
    """A bag of camera and sensor data only: an image stream, /tf, /tf_static, a clock, joint_states, an IMU and
    diagnostics."""
    from xblick.msg import Clock, DiagnosticArray, Imu, JointState
    image = Image(Header(Time.from_ns(1), "cam"), 4, 4, "rgb8", 0, 12, np.zeros(48, np.uint8))
    tf = bytes(TFMessage([transform("base", "cam", 0.1)]).serialize())
    channels = {
        "/cam/image_raw": ("sensor_msgs/msg/Image", MSGDEFS["sensor_msgs/msg/Image"], bytes(image.serialize())),
        "/tf": ("tf2_msgs/msg/TFMessage", MSGDEFS["tf2_msgs/msg/TFMessage"], tf),
        "/tf_static": ("tf2_msgs/msg/TFMessage", MSGDEFS["tf2_msgs/msg/TFMessage"], tf),
        "/clock": ("rosgraph_msgs/msg/Clock", MSGDEFS["rosgraph_msgs/msg/Clock"],
                   bytes(Clock(Time.from_ns(1)).serialize())),
        "/robot/joint_states": ("sensor_msgs/msg/JointState", MSGDEFS["sensor_msgs/msg/JointState"],
                                bytes(JointState(name=["j"], position=[0.1]).serialize())),
        "/robot/imu": ("sensor_msgs/msg/Imu", MSGDEFS["sensor_msgs/msg/Imu"], bytes(Imu().serialize())),
        "/diagnostics": ("diagnostic_msgs/msg/DiagnosticArray", MSGDEFS["diagnostic_msgs/msg/DiagnosticArray"],
                         bytes(DiagnosticArray().serialize())),
    }
    write_bag(path, channels)


def test_every_channel_that_is_not_sensor_data_is_a_command_channel(sessions, tmp_path, own_types):  # noqa: F811
    """Spec 15.1.2, an allow-list: ros2_control's commands (Float64MultiArray), Isaac Sim's /joint_command
    (JointState not on joint_states), nav2's /goal_pose, a custom type and an action's topic are command channels,
    left out unless asked, though no name part is ``command`` and no type a known command type."""
    a, _ = sessions
    path = tmp_path / "moving.mcap"
    names = robot_moving_bag(path)
    assert recording.command_channels([path]) == names
    player = recording.Player(a, [path])
    try:
        assert not any(player._wanted(n) for n in names)
        assert player._commands_left_out == set(names)
        player.commands = True
        assert all(player._wanted(n) for n in names)
        player.commands, player.keys = False, ["goal_pose"]  # an exact key is the confirmation
        assert player._wanted("goal_pose") and not player._wanted("joint_command")
    finally:
        player.close()
    for name, type_name in [("robot/joint_states", "sensor_msgs/msg/JointState"), ("tf", "tf2_msgs/msg/TFMessage"),
                            ("c/image_raw", "sensor_msgs/msg/Image"), ("diagnostics",
                                                                        "diagnostic_msgs/msg/DiagnosticArray")]:
        assert not recording.is_command_channel(name, type_name), name
    for name, type_name in [("robot/command/joints", "sensor_msgs/msg/JointState"),  # a part command
                            ("robot/target/tf", "tf2_msgs/msg/TFMessage"), ("cmd_vel", "geometry_msgs/msg/Twist"),
                            ("x/_service_event", "rcl_interfaces/srv/SetParameters_Event"), ("y", None),
                            ("c/command/image_raw", "sensor_msgs/msg/Image")]:
        assert recording.is_command_channel(name, type_name), name


def test_a_camera_only_bag_plays_without_a_question(tmp_path):
    """A bag of camera and sensor data only: xblick play on a terminal asks nothing and plays it."""
    path = tmp_path / "camera.mcap"
    camera_only_bag(path)
    assert recording.command_channels([path]) == []
    out, _ = _play_cli(path, free_port(), answer=b"y\n")
    assert "play them too?" not in out and "not played" not in out, out


COMMANDED = "robot/controller/arms/command"


def record_commands(path, count=10, period=0.02):
    """A recorded command stream of ours: a live CommandPublisher's ``count`` commands (stamps 1000 + i, a
    simulation's time, so that the reader's wall-clock age check plays no role) to a live CommandSubscriber, with
    the controller's status (its clock in ``zid`` and ``clock_ns``), recorded by the record node. The stamps."""
    from test_controller import Clock, ready
    from xblick.controller import CommandPublisher, CommandSubscriber
    port = free_port()
    a = open_session(listen=[f"127.0.0.1:{port}"])
    b = open_session(connect=[f"127.0.0.1:{port}"])
    got = []
    reader = CommandSubscriber(b, "robot", "arms", got.append)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", "base_link"))
    with recording.Recording(a, path, ["robot/controller/arms/*"], blocking=False, log_time="receive"):
        time.sleep(0.3)
        stamps = []
        for i in range(count):
            stamps.append(commands.send(joints={"j": 0.1 * i}, stamp_ns=1_000 + i))
            time.sleep(period)
        wait_until(lambda: len(got) == count)
        time.sleep(0.2)
    for closable in (commands, clock, reader, b, a):
        closable.close()
    _, messages = read(path)
    assert sum(k == COMMANDED for k, _ in messages) == count
    assert any(k == "robot/controller/arms/status" and b"clock_ns" in m.data for k, m in messages)
    return stamps


def three_sessions():
    port = free_port()
    a = open_session(listen=[f"127.0.0.1:{port}"])
    return a, open_session(connect=[f"127.0.0.1:{port}"]), open_session(connect=[f"127.0.0.1:{port}"])


def test_a_recorded_command_stream_plays_through_a_command_sender(tmp_path, caplog):
    """Spec 15.1.2: a confirmed command channel /<X>/command goes out through a command sender. Each recorded command
    reaches a new CommandSubscriber once, in order, at the recorded pace, with a fresh command object: the player's
    session, the reader as node, a deadline ahead on the reader's clock and the player's own count. The recording
    is older than any deadline it saw (the file holds no command object, and the recorded statuses' clock is left
    out), so the old deadlines play no role."""
    from test_controller import Clock
    from xblick.controller import CommandSubscriber
    from xblick.msg import RobotState
    from xblick.session import command_clock_ns
    path = tmp_path / "commands.mcap"
    stamps = record_commands(path)
    time.sleep(1.2)  # every deadline of the recording (at most 1 s ahead) has passed
    a, b, c = three_sessions()
    got, arrived, objects = [], [], []
    reader = CommandSubscriber(b, "robot", "arms",
                               lambda cmd: (got.append(cmd.stamp_ns), arrived.append(time.monotonic())))
    clock = Clock(b)
    tap = b.ros.node.subscriber("/" + COMMANDED, RobotState.TYPE,
                                lambda payload, sample: objects.append((sample.command, command_clock_ns())))
    player = recording.Player(a, [path], commands=True)
    try:
        assert player.ready(5.0), player.status()
        with caplog.at_level("WARNING", logger="xblick"):
            player.run()
        wait_until(lambda: len(got) == len(stamps) and len(objects) == len(stamps))
        time.sleep(0.2)
        assert got == stamps and reader.refused == 0  # once each, in order
        assert arrived[-1] - arrived[0] >= 0.5 * 0.02 * (len(stamps) - 1)  # the recorded pace, not at once
        assert [o["count"] for o, _ in objects] == list(range(1, len(stamps) + 1))
        for command, at in objects:
            assert command["zid"] == ros.of(a).zid and command["node"] == ros.of(b).zid
            assert at < command["deadline_ns"] <= at + 10**9  # fresh: ahead on the reader's clock, within its limit
        status = player.status()["commands"]["/" + COMMANDED]
        assert status["sent"] == len(stamps) and status["unsent"] == 0, status
        assert not [r for r in caplog.records if "not sent" in r.getMessage()]
    finally:
        player.close()
        for closable in (tap, clock, reader, c, b, a):
            closable.close()


def test_a_command_channel_is_not_sent_without_confirmation(tmp_path):
    """Without ``commands`` and without a key that names it, a recorded command channel is left out: the reader gets
    nothing and the player has no sender."""
    from test_controller import Clock
    from xblick.controller import CommandSubscriber
    path = tmp_path / "commands.mcap"
    record_commands(path, count=3)
    a, b, c = three_sessions()
    got, refused = [], []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refused.append)
    clock = Clock(b)
    player = recording.Player(a, [path], keys=["robot/**"])
    try:
        assert COMMANDED not in player.topics and player.status()["commands"] == {}
        player.run()
        time.sleep(0.5)
        assert got == [] and refused == []
    finally:
        player.close()
        for closable in (clock, reader, c, b, a):
            closable.close()


def test_a_command_channel_with_two_readers_is_sent_only_to_the_named_one(tmp_path, caplog):
    """Two command readers' clocks on the topic (a simulation and a robot): the playback waits for one reader to
    pin (B4 of the third review) and, as none is named, ends after its wait with one line that says why and names
    both sessions, nothing sent; with ``command_node`` every command goes to that reader, and the other refuses them
    (not_target)."""
    from test_controller import Clock
    from xblick.controller import CommandSubscriber
    path = tmp_path / "commands.mcap"
    stamps = record_commands(path, count=5)
    a, b, c = three_sessions()
    got_b, got_c, refused_c = [], [], []
    reader_b = CommandSubscriber(b, "robot", "arms", lambda cmd: got_b.append(cmd.stamp_ns))
    reader_c = CommandSubscriber(c, "robot", "arms", lambda cmd: got_c.append(cmd.stamp_ns),
                                 on_refused=refused_c.append)
    clocks = [Clock(b), Clock(c)]
    player = recording.Player(a, [path], commands=True, command_wait_s=1.5)
    try:
        sender = player._senders[COMMANDED]
        wait_until(lambda: sender.matched and len(sender.status()["readers"]) == 2)
        time.sleep(0.3)  # both clocks
        with caplog.at_level("WARNING", logger="xblick"):
            player.run()
        time.sleep(0.3)
        assert got_b == [] and got_c == [] and refused_c == []
        status = player.status()["commands"]["/" + COMMANDED]
        assert status["sent"] == 0 and status["unsent"] == 0 and player.sent == 0, status
        lines = [r.getMessage() for r in caplog.records if "no command reader ready" in r.getMessage()]
        assert len(lines) == 1 and "2 readers' clocks" in lines[0] and "the playback ends" in lines[0], lines
        assert ros.of(b).zid in lines[0] and ros.of(c).zid in lines[0], lines
    finally:
        player.close()
    player = recording.Player(a, [path], commands=True, command_node=ros.of(b).zid)
    try:
        assert player.ready(5.0), player.status()
        player.run()
        wait_until(lambda: len(got_b) == len(stamps) and len(refused_c) == len(stamps))
        assert got_b == stamps and got_c == [] and all("(not_target" in r for r in refused_c), refused_c
    finally:
        player.close()
        for closable in (*clocks, reader_b, reader_c, c, b, a):
            closable.close()


def test_a_confirmation_of_command_channels_holds_for_one_playback(sessions, tmp_path):  # noqa: F811
    """Review N5: a position set after a confirmed playback ended starts a new playback, which leaves the command
    channels out; a loop of command channels is asked for at the start, with ``commands`` (keys alone do not do),
    and a playback with command channels that did not start looped is never looped later."""
    from test_controller import Clock
    from xblick.controller import CommandSubscriber
    a, b = sessions
    path = tmp_path / "commands.mcap"
    stamps = record_commands(path, count=3)
    got = []
    reader = CommandSubscriber(b, "robot", "arms", lambda cmd: got.append(cmd.stamp_ns))
    clock = Clock(b)
    recorder = recording.Recorder(a, tmp_path, name="once", split=0)
    try:
        first = recorder.play([path.name], commands=True)
        assert set(first._senders) == {COMMANDED} and first.ready(5.0)
        assert recorder.wait_played(30)
        wait_until(lambda: len(got) == len(stamps))
        assert recorder._set_position(0.0) is None  # played to its end: a new playback from the start
        assert recorder.wait_played(30)
        time.sleep(0.5)
        assert got == stamps  # not again
    finally:
        recorder.close()
        clock.close()
        reader.close()
    with pytest.raises(ValueError, match="looped playback play only with commands"):
        recording.Player(a, [path], loop=True, keys=[COMMANDED, "robot/controller/arms/status"])
    looped = recording.Player(a, [path], loop=True, commands=True)
    looped.set_loop(False)
    looped.set_loop(True)  # it started looped
    looped.close()
    player = recording.Player(a, [path], commands=True)
    try:
        with pytest.raises(ValueError, match="loops only when its start asked for the loop"):
            player.set_loop(True)
    finally:
        player.close()


class _CommandRig:
    """A recorded command stream of 50 commands at 50 Hz and, on three sessions, the player's (a) and a live
    controller's (b: its CommandSubscriber and status clock); ``up()`` brings the controller up (the review's
    probe_play.py)."""

    def __init__(self, tmp_path, count=50, reader=True):
        self.path = tmp_path / "commands.mcap"
        self.stamps = record_commands(self.path, count=count, period=0.02)
        time.sleep(1.2)  # every recorded deadline has passed
        self.a, self.b, self.c = three_sessions()
        self.got, self.at, self.parts = [], [], []
        if reader:
            self.up()

    def up(self, session=None):
        from test_controller import Clock
        from xblick.controller import CommandSubscriber
        session = session or self.b
        self.reader = CommandSubscriber(session, "robot", "arms", lambda cmd: (self.got.append(cmd.stamp_ns),
                                                                               self.at.append(time.monotonic())))
        self.clock = Clock(session)
        self.parts += [self.clock, self.reader]

    def run(self, player):
        import threading
        thread = threading.Thread(target=player.run, daemon=True)
        thread.start()
        return thread

    def close(self, *players):
        for player in players:
            player.close()
        for part in self.parts:
            part.close()
        for s in (self.c, self.b, self.a):
            s.close()


def test_a_command_playback_refuses_a_rate_change_and_a_seek(tmp_path):
    """B3 of the third review (probe_play (b), (d)): while command channels play, a rate change and a seek are
    refused, through the player and through the node's parameters, with one line each; the commands keep the
    recorded pace and each plays once. Before the fix the gaps fell from 20 ms to 1 ms, and a seek to 0 after 30
    commands made 80 of a 50-command recording."""
    rig = _CommandRig(tmp_path)
    recorder = recording.Recorder(rig.a, tmp_path, name="paced", split=0)
    try:
        player = recorder.play([rig.path.name], commands=True)
        wait_until(lambda: len(rig.got) >= 10)
        with pytest.raises(ValueError, match="keeps the rate it started with"):
            player.set_rate(20.0)
        with pytest.raises(ValueError, match="no seek"):
            player.seek(0.0)
        assert "keeps the rate it started with" in recorder._set_rate(20.0)  # the parameter rate: refused
        assert "no seek" in recorder._set_position(0.0)  # the parameter position_s: refused
        assert recorder.wait_played(30)
        wait_until(lambda: len(rig.got) == len(rig.stamps))
        time.sleep(0.3)
        assert rig.got == rig.stamps and player.rate == 1.0  # each once, in order
        gaps = [b - a for a, b in zip(rig.at, rig.at[1:])]
        assert rig.at[-1] - rig.at[0] >= 0.8 * 0.02 * (len(rig.stamps) - 1), gaps  # the recorded pace
    finally:
        recorder.close()
        rig.close()


def test_a_stalled_command_playback_ends_instead_of_catching_up(tmp_path, caplog):
    """B3 (probe_play (c)): the player stalls for 0.4 s before the 10th command (load, a slow disk); it does not send
    the commands behind at once: the command channels end with one line that says how far it got, and nothing goes
    out after the stall. Before the fix the 20 commands behind went out with 0 ms gaps."""
    rig = _CommandRig(tmp_path)
    player = recording.Player(rig.a, [rig.path], commands=True)
    put, calls = player._put, [0]

    def slow_put(key, payload, shift=0):
        if key == COMMANDED:
            calls[0] += 1
            if calls[0] == 10:
                time.sleep(0.4)
        return put(key, payload, shift)

    player._put = slow_put
    try:
        with caplog.at_level("WARNING", logger="xblick"):
            player.run()
        time.sleep(0.3)
        assert rig.got == rig.stamps[:9], rig.got  # the nine before the stall, none after
        lines = [r.getMessage() for r in caplog.records if "the command channels end" in r.getMessage()]
        assert len(lines) == 1 and "behind its recorded time" in lines[0] and "9 command(s) sent" in lines[0], lines
        assert player.status()["commands_ended"] and player.status()["commands"]["/" + COMMANDED]["sent"] == 9
    finally:
        rig.close(player)


def test_a_command_playback_waits_for_its_reader_and_starts_at_the_first_command(tmp_path, caplog):
    """B4 (probe_play (a), (e)): ``run`` waits for the command reader (no ``ready()`` by the caller, as xblick play
    and the node run it): a controller that comes up 0.5 s after the start gets every command from the first one.
    Before the fix 12 were unsent and the first taken was index 12. Without a reader within ``command_wait_s`` the
    playback ends with one line and plays nothing."""
    rig = _CommandRig(tmp_path, reader=False)
    player = recording.Player(rig.a, [rig.path], commands=True)
    try:
        thread = rig.run(player)
        time.sleep(0.5)
        rig.up()
        thread.join(30)
        wait_until(lambda: len(rig.got) == len(rig.stamps))
        assert rig.got == rig.stamps and player.status()["commands"]["/" + COMMANDED]["unsent"] == 0
        assert player.status()["commands"]["/" + COMMANDED]["pinned"] == ros.of(rig.b).zid
    finally:
        player.close()
    for part in rig.parts:
        part.close()
    rig.parts = []
    lonely = recording.Player(rig.a, [rig.path], commands=True, command_wait_s=0.5)
    try:
        start = time.monotonic()
        with caplog.at_level("WARNING", logger="xblick"):
            lonely.run()
        assert time.monotonic() - start < 5 and lonely.sent == 0
        lines = [r.getMessage() for r in caplog.records if "no command reader ready within 0.5 s" in r.getMessage()]
        assert len(lines) == 1 and "the playback ends, nothing was played" in lines[0], lines
    finally:
        rig.close(lonely)


@pytest.mark.parametrize("how", ["new session", "the reader alone", "the clock alone"])
def test_a_command_playback_ends_when_its_reader_goes(tmp_path, caplog, how):
    """B4 (probe_play (f), probe_play_restart): the reader is pinned at the start. When the controller restarts in a
    new session after 10 commands, when its command reader alone closes while its clock goes on, or when its clock
    (its status) stops, the command channels end with one line; a new reader gets nothing. Before the fix the sender
    followed the new session by itself, 1.99 s after the restart, from index 107 of 200."""
    from test_controller import Clock
    from xblick.controller import CommandSubscriber
    rig = _CommandRig(tmp_path, count=200)
    player = recording.Player(rig.a, [rig.path], commands=True)
    got2 = []
    try:
        with caplog.at_level("WARNING", logger="xblick"):
            thread = rig.run(player)
            wait_until(lambda: len(rig.got) >= 10)
            if how != "the clock alone":
                rig.reader.close()
            if how != "the reader alone":
                rig.clock.close()
            if how == "new session":
                rig.parts += [CommandSubscriber(rig.c, "robot", "arms", lambda cmd: got2.append(cmd.stamp_ns)),
                              Clock(rig.c)]
            thread.join(30)
        # the clock alone: commands go on while its last status is fresh (2 s, ros.CLOCK_FRESH_S), then they end
        most = 10 + (2.5 / 0.02 if how == "the clock alone" else 10)
        assert got2 == [] and len(rig.got) < most and len(rig.got) < len(rig.stamps), (len(rig.got), got2)
        lines = [r.getMessage() for r in caplog.records if "the command channels end" in r.getMessage()]
        assert len(lines) == 1 and "it does not go on with another reader" in lines[0], lines
        assert ("a command not sent" in lines[0]) == (how == "the clock alone"), lines
    finally:
        rig.close(player)


def test_xblick_play_takes_commands_over_its_control_key_only_when_confirmed(sessions, tmp_path):  # noqa: F811
    """B5 of the third review: a checked ``play`` request with ``commands`` over the control key of an ``xblick
    play`` that was started without ``--commands`` and whose question was not answered yes is refused (the answer
    binds the process); the record and play node (``xblick recorder``, no terminal) takes it as before."""
    a, b = sessions
    request = json.dumps({"command": "play", "files": ["nothing.mcap"], "commands": True}).encode()
    keys = json.dumps({"command": "play", "files": ["nothing.mcap"], "keys": ["robot/command/*"]}).encode()
    bound = recording.Recorder(b, tmp_path, name="bound", split=0, prog="xblick play", remote_commands=False)
    node = recording.Recorder(b, tmp_path, name="node", split=0)
    try:
        for payload in (request, keys):
            reply = bound._execute(payload, checked=True)
            assert not reply["ok"] and "started without --commands" in reply["refused"], reply
            reply = node._execute(payload, checked=True)  # refused only for the missing file
            assert not reply["ok"] and "nothing.mcap" in reply["refused"], reply
    finally:
        bound.close()
        node.close()


def test_a_target_name_is_no_plain_data():
    """B6: a wrench, joint state or tf channel with a part target, reference, desired, setpoint, goal or cmd in its
    recorded name or its topic is a command channel (before the fix these played unasked)."""
    js, w, tf = "sensor_msgs/msg/JointState", "geometry_msgs/msg/WrenchStamped", "tf2_msgs/msg/TFMessage"
    for key, type_name, topic in [("robot/controller/arms/target/joint_states", js, None),
                                  ("robot/wrench/left/target", w, None), ("robot/target/tf", tf, "/tf"),
                                  ("arm/reference/joint_states", js, None), ("arm/desired/joint_states", js, None),
                                  ("arm/setpoint/joint_states", js, None), ("arm/wrench/goal", w, None),
                                  ("arm/cmd/joint_states", js, None)]:
        assert recording.is_command_channel(key, type_name, topic), key
    for key, type_name in [("robot/joint_states", js), ("robot/wrench/left", w), ("tf", tf)]:
        assert not recording.is_command_channel(key, type_name), key


def test_a_topic_with_a_live_publisher_asks_before_it_plays(sessions, tmp_path):  # noqa: F811
    """B6: a channel that would play unasked whose topic already has a live publisher of another session (playing
    into a running robot): ``live_channels`` names it and the publisher's node; the player leaves it out without
    ``commands`` (a key alone does not confirm it) and plays it with ``commands``."""
    a, b = sessions
    path = tmp_path / "camera.mcap"
    camera_only_bag(path)
    assert recording.live_channels(a, [path]) == {}
    live = b.ros.node.publisher("/tf", TFMessage.TYPE)
    try:
        found = recording.live_channels(a, [path])
        assert list(found) == ["tf"] and found["tf"].startswith("/tf is already published by ") and \
            ros.of(b).zid in found["tf"], found
        player = recording.Player(a, [path], keys=["tf", "clock"], live_channels=found)
        try:
            assert not player._wanted("tf") and player._wanted("clock") and "tf" in player._commands_left_out
        finally:
            player.close()
        player = recording.Player(a, [path], commands=True, live_channels=found)
        try:
            assert player._wanted("tf")
        finally:
            player.close()
    finally:
        live.close()


@pytest.mark.parametrize("answer", [b"y\n", b"\n"])
def test_xblick_play_names_the_live_publisher_and_the_rate_in_its_question(tmp_path, answer):
    """B6 and B3 on the command line: a camera-only bag played into a session where /tf is live: the question names
    the live publisher and the rate (2 here); no leaves /tf out, yes plays it."""
    path = tmp_path / "camera.mcap"
    camera_only_bag(path)
    out, _ = _play_cli(path, free_port(), "--rate", "2", answer=answer, live_tf=True)
    out = out.replace("\r", "")
    assert "these topics are live already" in out and "  tf: /tf is already published by " in out, out
    assert "play them too at rate 2 (2 times the recorded pace, for the whole playback)? [y/N]" in out, out
    assert ("command channels not played: tf" in out) == (answer == b"\n"), out


def test_a_controller_status_plays_only_when_asked_and_without_its_clock(sessions, tmp_path):  # noqa: F811
    """Review N2: a recorded controller status (/<X>/status, with the reader's clock in zid and clock_ns) is no plain
    data: left out by default; asked for, it plays without those two values, since a replayed clock would stop every
    live command sender."""
    from xblick.msg import DiagnosticArray
    a, b = sessions
    path = tmp_path / "commands.mcap"
    record_commands(path, count=3)
    status = "robot/controller/arms/status"
    assert recording.is_command_channel(status, DiagnosticArray.TYPE)
    got = []
    reader = b.ros.node.subscriber("/" + status, DiagnosticArray.TYPE,
                                   lambda payload, sample: got.append(DiagnosticArray.deserialize(payload)))
    player = recording.Player(a, [path])
    try:
        assert not player._wanted(status)
        time.sleep(0.3)
        player.run()
        time.sleep(0.3)
        assert got == []
    finally:
        player.close()
    player = recording.Player(a, [path], keys=[status])
    try:
        time.sleep(0.3)
        player.run()
        wait_until(lambda: len(got) >= 3)
        keys = {kv.key for array in got for s in array.status for kv in s.values}
        assert "active" in keys and not keys & set(ros.CLOCK_KEYS), keys
    finally:
        player.close()
        reader.close()


def test_a_replayed_status_loses_every_value_of_the_recorded_command_reader():
    """Spec 9.10.6, 15.1.2: the recorded reader's refusals per publisher (refused/<gid hex>) and commands_stopped are
    that reader's state, like its clock: a replayed status carries none of them, and keeps the controller's own."""
    from xblick.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    values = [KeyValue(key="active", value="true"), KeyValue(key="zid", value="ab12"),
              KeyValue(key="clock_ns", value="5"), KeyValue(key=ros.REFUSED_PREFIX + "0" * 32, value="3 count"),
              KeyValue(key=ros.STOPPED_KEY, value="its callback raised ValueError: x"),
              KeyValue(key="refused", value="kept: not the reader's")]
    payload = bytes(DiagnosticArray(status=[DiagnosticStatus(name="arms", values=values)]).serialize())
    played = DiagnosticArray.deserialize(recording.Player._without_clock(payload))
    assert [kv.key for kv in played.status[0].values] == ["active", "refused"]


def test_the_parts_of_a_foreign_schema_keep_their_names_or_refuse_the_channel():
    """Spec 15.1.2: rosbag2's ros2msg schema names a used type pkg/Name (a message, pkg/msg/Name) or by its full
    name, which stays as it is. A schema that is a service's or an action's definition (SRV:, ACTION:, what Lyrical
    writes for a service event and an action's topics) or that has no field of its own before such parts gives no
    hash: ValueError with the reason, so that the channel is not played."""
    from types import SimpleNamespace
    sep = "=" * 80

    def schema(text):
        return SimpleNamespace(encoding="ros2msg", data=text.encode())
    found = recording.schema_definitions("a/msg/Outer", schema(
        f"b/Inner inner\nc/msg/Other other\n{sep}\nMSG: b/Inner\nint8 x\n{sep}\nMSG: c/msg/Other\nint8 y\n"))
    assert set(found) == {"a/msg/Outer", "b/msg/Inner", "c/msg/Other"}
    for text, why in ((f"{sep}\nSRV: a/srv/Add\nint64 a\n---\nint64 sum\n", r"service or an action \(SRV: a/srv/Add"),
                      (f"{sep}\nACTION: a/action/Fib\nint32 n\n---\n---\n", r"service or an action \(ACTION:"),
                      (f"# only a comment\n{sep}\nMSG: b/Inner\nint8 x\n", "no field of its own"),
                      (f"b/Inner inner\n{sep}\nMSG: b/x/y/Inner\nint8 x\n", "names no type")):
        with pytest.raises(ValueError, match=why):
            recording.schema_definitions("a/msg/Outer", schema(text))


def test_the_command_test_also_takes_the_played_topic(sessions, tmp_path):  # noqa: F811
    """A prefix with a part command makes every channel below it a command channel: the test takes the recorded name
    and the topic it plays on."""
    a, _ = sessions
    path = tmp_path / "camera.mcap"
    camera_only_bag(path)
    assert recording.command_channels([path]) == []
    assert "robot/joint_states" in recording.command_channels([path], prefix="robot/command")
    player = recording.Player(a, [path], prefix="robot/command")
    try:
        assert not player._wanted("robot/joint_states") and player._wanted("tf")  # /tf takes no prefix
    finally:
        player.close()


RECORDING_0_5 = Path(__file__).parent / "data" / "recording_0_5.mcap"  # made by tests/data/make_recording_0_5.py


def test_a_0_5_recording_puts_only_camera_robot_and_world_tf_on_tf(sessions):  # noqa: F811
    """Of a 0.5 recording's names that end in tf, a camera's, a robot's and a world's play on ROS's /tf; a
    controller's frames (<robot>/controller/<ctl>/tf, spec 9.7) and the commanded <robot>/command/tf (spec 9.6) keep
    their own topics, so that targets never enter the live tf tree."""
    a, _ = sessions
    player = recording.Player(a, [RECORDING_0_5])
    try:
        names = ["rec05/camera/tf", "rec05/robot/tf", "rec05/sim/tf", "rec05/robot/controller/arms/tf",
                 "rec05/robot/command/tf"]
        player._v05.update(names)  # as channels of a 0.5 recording
        assert [player._topic(n) for n in names] == [
            "/tf", "/tf", "/tf", "/rec05/robot/controller/arms/tf", "/rec05/robot/command/tf"]
    finally:
        player.close()


def test_a_recording_of_0_5_plays_on_the_topics_of_0_6(sessions, caplog):  # noqa: F811
    """tests/data/recording_0_5.mcap (xblick 0.5.19's keys) played by spec 15.1: the camera's JPEG and RVL streams with
    their camera_info (RVL on compressedDepth, info record v 5), its tf on /tf, its tf_static on /tf_static, its
    diagnostics on /diagnostics with the camera in hardware_id, the cloud and its compressed form, detections, the
    world's clock on its topic and its events on our key, the robot's joint states; our object with the source play.
    The robot's command channel plays only when --keys names it (spec 15.1.2)."""
    from xblick.camera import INFO_VERSION, query_info
    from xblick.msg import Clock, DiagnosticArray, JointState

    a, b = sessions
    camera, world, robot = "rec05/camera", "rec05/sim", "rec05/robot"
    color = ImageSubscriber(b, f"{camera}/color", transport="compressed", camera_info=True)
    depth = ImageSubscriber(b, f"{camera}/depth", transport="compressed_depth")
    got = {}

    def keep(name):
        return lambda s: got.setdefault(name, []).append(s)

    typed = {"tf": ("/tf", TFMessage.TYPE), "diagnostics": ("/diagnostics", DiagnosticArray.TYPE),
             "cloud": (f"/{camera}/points/cloud", "sensor_msgs/msg/PointCloud2"),
             "cloud_compressed": (f"/{camera}/points/cloud/compressed", "xblick_msgs/msg/CompressedPointCloud2"),
             "boxes": (f"/{camera}/boxer/boxes_3d", Detection3DArray.TYPE), "clock": (f"/{world}/clock", Clock.TYPE),
             "joints": (f"/{robot}/joint_states", JointState.TYPE),
             "command": (f"/{robot}/command/joints", JointState.TYPE),
             "compressed": (topics.compressed(f"{camera}/color"), CompressedImage.TYPE)}
    subs = [b.declare_subscriber(ros.address_pattern(b, topic, type_name), keep(name))
            for name, (topic, type_name) in typed.items()]
    subs.append(b.declare_subscriber(topics.events(ros.of(b).domain, world), keep("events")))
    with caplog.at_level("WARNING", logger="xblick"):
        player = recording.Player(a, [RECORDING_0_5], rate=1.0)
    time.sleep(0.5)
    thread = threading.Thread(target=player.run)
    thread.start()
    try:
        frame = color.latest(timeout=5.0)
        assert frame is not None and frame.encoding == "rgb8" and frame.source == "play"
        d = depth.latest(timeout=5.0)
        assert d is not None and d.encoding == "16UC1" and d.image[0, 0] in {800 + 5 * k for k in range(3)}
        thread.join(timeout=20.0)
        assert player.error is None
        wait_until(lambda: color.camera_info is not None)
        assert color.camera_info.width == 32
        (record,) = query_info(b, f"{camera}/depth", timeout=2.0)
        assert record["v"] == INFO_VERSION == 5 and "compressed_depth" in record["transports"]
        wait_until(lambda: all(got.get(n) for n in typed if n != "command") and got.get("events"), timeout=5.0)
        assert "command" not in got
        assert any("command channels not played" in r.getMessage() and f"{robot}/command/joints" in r.getMessage()
                   for r in caplog.records)
        tf = TFMessage.deserialize(got["tf"][0].payload.to_bytes())
        assert tf.transforms[0].child_frame_id == "cam_moving"
        diagnostics = DiagnosticArray.deserialize(got["diagnostics"][0].payload.to_bytes())
        assert diagnostics.status[0].hardware_id == camera and diagnostics.status[0].name == "rec05_camera"
        meta = ros.frame_meta(ros.decode_attachment(got["compressed"][0].attachment.to_bytes()))
        assert meta["source"] == "play" and meta["v"] == 1
        assert json.loads(got["events"][0].payload.to_bytes())["event"] == "step"
        statics = []
        static = StaticTransformSubscriber(b, "", statics.append)
        wait_until(lambda: {"cam", "cam_optical"} <= {t.child_frame_id for m in statics for t in m.transforms})
        static.close()
    finally:
        thread.join()
        player.close()
    # with --keys naming the command, it plays
    player = recording.Player(a, [RECORDING_0_5], rate=1.0, keys=[f"{robot}/command/*"])
    time.sleep(0.5)
    try:
        player.run()
        wait_until(lambda: got.get("command"), timeout=5.0)
        assert JointState.deserialize(got["command"][-1].payload.to_bytes()).name == ["j1"]
    finally:
        player.close()
        for s in subs:
            s.undeclare()
        for c in (color, depth):
            c.close()
