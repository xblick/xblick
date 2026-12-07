"""C++ and Python against each other, every transport in both directions: the C++ tools (cpp/tools) publish and
receive the test patterns that pattern() and cloud_pattern() compute here.

Needs the C++ build: XBLICK_CPP_BUILD=<CMake build directory with xblick-cpp-camera and xblick-cpp-probe>
(CI sets it; skipped without). The cuda cases need a GPU (CUDA_VISIBLE_DEVICES) and are skipped without one."""

import json
import os
import socket
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from xblick import _core, diagnostics, ros, stamps, topics
from xblick.camera import CameraPublisher, ImageSubscriber, query_info
from xblick.msg import CameraInfo, CompressedImage, DiagnosticArray, Image
from xblick.points import XYZRGB, PointCloudPublisher, PointCloudSubscriber, points_dtype
from xblick.session import open_session, replies

BUILD = os.environ.get("XBLICK_CPP_BUILD")
pytestmark = pytest.mark.skipif(not BUILD, reason="XBLICK_CPP_BUILD (the C++ build directory) is not set")
needs_cuda = pytest.mark.skipif(_core.cuda_device_count() == 0, reason="no CUDA device")
W, H = 64, 48


def tool(name: str) -> str:
    path = Path(BUILD) / name
    if not path.exists():
        raise FileNotFoundError(f"{path} does not exist: build the C++ tools (cmake --build {BUILD})")
    return str(path)


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def pattern(encoding: str, seq: int) -> np.ndarray:
    """cpp/tools/tools.hpp: the same frames on both sides."""
    y, x = np.mgrid[0:H, 0:W]
    if encoding == "rgb8":
        return np.stack([(x + 2 * y + 3 * c + seq) & 0xFF for c in range(3)], axis=-1).astype(np.uint8)
    return ((7 * x + 13 * y + 5 * seq) & 0xFFFF).astype(np.uint16)


def checksum(image: np.ndarray) -> int:
    return int(np.frombuffer(np.ascontiguousarray(image).tobytes(), np.uint8).sum(dtype=np.uint64)) & 0xFFFFFFFF


# --------------------------------------------------------------------------------- C++ publishes, Python reads


@pytest.fixture
def cpp_camera():
    started = []

    def start(encoding="rgb8", codec="jpeg", cuda=False, device_frames=False, jpeg_frames=False, points=False,
              diagnostics=False, params=False, extra=()):
        port = free_port()
        start.port = port
        cmd = [tool("xblick-cpp-camera"), "--listen", f"127.0.0.1:{port}", "--base", "t/cpp/color",
               "--encoding", encoding, "--codec", codec, "--size", str(W), str(H), "--fps", "30", "--seconds", "60"]
        if cuda:
            cmd += ["--cuda-device", "0"] + (["--device-frames"] if device_frames else [])
        if jpeg_frames:
            cmd += ["--jpeg-frames"]
        if points:
            cmd += ["--points"] + (["--rays"] if points == "rays" else [])
        if diagnostics:
            cmd += ["--diagnostics"]
        if params:
            cmd += ["--params"]
        cmd += list(extra)
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True)
        started.append(proc)
        assert proc.stdout.readline().strip() == "ready", "the C++ camera did not start"
        sessions.append(open_session(connect=[f"127.0.0.1:{port}"]))
        return sessions[-1]

    sessions = []  # closed at the end: a session left open keeps its threads (its ROS node's) running
    yield start
    for session in sessions:
        session.close()
    for proc in started:
        proc.terminate()
        proc.wait(10)


def bytes_address(session, topic: str, type_name: str) -> str:
    """The address on which our publishers put a topic's bytes (spec 6: ``K/_buf_cpu`` for a buffer type, else ``K``),
    with ``*`` for the hash, for a plain Zenoh subscriber."""
    pattern = ros.data_pattern(topics.domain_of(session), topic, type_name)
    return ros.cpu_group_key(pattern) if ros.is_buffer(type_name, ros.STREAM_QOS) else pattern


def meta_of(sample) -> dict:
    """Our JSON object after ROS's 33 bytes of a sample's attachment (spec 5.2)."""
    return ros.frame_meta(ros.decode_attachment(sample.attachment.to_bytes()))


def first_frame(sub, timeout=15.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        frame = sub.latest(timeout=0.1)
        if frame is not None:
            return frame
    raise TimeoutError(f"no frame from C++ on {sub.base} ({sub.transport})")


@pytest.mark.parametrize("transport", ["raw", "shm", "auto"])
def test_cpp_to_python_exact(cpp_camera, transport):
    session = cpp_camera()
    sub = ImageSubscriber(session, "t/cpp/color", transport, camera_info=True)
    frame = first_frame(sub)
    assert frame.encoding == "rgb8" and frame.source == "test" and frame.header.frame_id == "t_cpp_color"
    np.testing.assert_array_equal(frame.image, pattern("rgb8", frame.seq))
    assert 0 <= frame.age_at_send_ns < 1_000_000_000  # the C++ publisher's publish_ns and stamp
    assert sub.transport == ("shm" if transport == "auto" else transport)
    end = time.monotonic() + 5
    while sub.camera_info is None and time.monotonic() < end:
        time.sleep(0.05)
    info = sub.camera_info
    assert isinstance(info, CameraInfo) and info.width == W and info.k[0] == 500.0
    sub.close()  # with auto: its chooser thread ends with it
    session.close()


@pytest.mark.parametrize("cuda", [False, pytest.param(True, marks=needs_cuda)])
def test_cpp_relay_publisher(cpp_camera, cuda):
    """A relay's publisher (PublisherOptions transports and relayed_from, publish with an Origin): only its rings are
    offered (no raw, compressed or camera_info key gets a sample), its info record says relayed_from, and the frames
    carry the source's seq, source and frame_id."""
    transports = ["shm", "cuda"] if cuda else ["shm"]
    session = cpp_camera(cuda=cuda, device_frames=cuda, extra=["--transports", ",".join(transports),
                                                               "--relayed-from", "the-source-host", "--origin-seq", "1000"])
    records = query_info(session, "t/cpp/color", timeout=2.0)
    assert len(records) == 1
    assert records[0]["transports"] == transports and records[0]["relayed_from"] == "the-source-host"
    leaked = []
    subs = [session.declare_subscriber(bytes_address(session, topic, type_name),
                                       lambda s: leaked.append(str(s.key_expr)))
            for topic, type_name in ((topics.image_raw("t/cpp/color"), Image.TYPE),
                                     (topics.compressed("t/cpp/color"), CompressedImage.TYPE),
                                     (topics.camera_info("t/cpp/color"), CameraInfo.TYPE))]
    for transport in transports:
        frame = first_frame(ImageSubscriber(session, "t/cpp/color", transport))
        assert frame.seq >= 1000 and frame.source == "origin" and frame.header.frame_id == "OriginCamera"
        image = frame.image.numpy() if transport == "cuda" else frame.image
        np.testing.assert_array_equal(image, pattern("rgb8", frame.seq - 999))  # the tool's frame n: origin n + 999
    time.sleep(0.5)
    assert leaked == []
    for s in subs:
        s.undeclare()
    session.close()


def test_cpp_publish_ns_per_transport(cpp_camera):
    """C++ takes publish_ns right before each transport's put: of one frame, the compressed sample (encoded, put after
    the raw one) is older at send than the raw one; publish_called_ns is the same for both."""
    session = cpp_camera()
    got = {}
    subs = [session.declare_subscriber(bytes_address(session, topic, type_name), lambda s, t=t: got.setdefault(
        t, {}).__setitem__(meta_of(s)["seq"], s))
        for t, topic, type_name in (("raw", topics.image_raw("t/cpp/color"), Image.TYPE),
                                    ("compressed", topics.compressed("t/cpp/color"), CompressedImage.TYPE))]
    end = time.monotonic() + 15
    while not (set(got.get("raw", {})) & set(got.get("compressed", {}))) and time.monotonic() < end:
        time.sleep(0.05)
    both = sorted(set(got.get("raw", {})) & set(got.get("compressed", {})))
    assert both, {t: len(v) for t, v in got.items()}
    for seq in both:
        raw, compressed = got["raw"][seq], got["compressed"][seq]
        meta = [meta_of(s) for s in (raw, compressed)]
        assert meta[0]["publish_called_ns"] == meta[1]["publish_called_ns"] <= meta[0]["publish_ns"]
        assert stamps.age_at_send_ns(compressed) >= stamps.age_at_send_ns(raw) >= 0
    for s in subs:
        s.undeclare()
    session.close()


def test_cpp_to_python_jpeg(cpp_camera):
    session = cpp_camera()
    frame = first_frame(ImageSubscriber(session, "t/cpp/color", "compressed"))
    assert frame.encoding == "rgb8"
    error = np.abs(frame.image.astype(int) - pattern("rgb8", frame.seq)).mean()
    assert error < 4, f"JPEG differs by {error:.1f} on average"
    session.close()


@pytest.mark.parametrize("codec", ["png", "rvl"])
def test_cpp_to_python_depth(cpp_camera, codec):
    session = cpp_camera(encoding="16UC1", codec=codec)
    for transport in ("compressed_depth" if codec == "rvl" else "compressed", "raw", "shm"):
        frame = first_frame(ImageSubscriber(session, "t/cpp/color", transport))
        assert frame.encoding == "16UC1"
        np.testing.assert_array_equal(frame.image, pattern("16UC1", frame.seq))
    session.close()


@needs_cuda
@pytest.mark.parametrize("device_frames", [False, True])
def test_cpp_to_python_cuda(cpp_camera, device_frames):
    session = cpp_camera(cuda=True, device_frames=device_frames)
    frame = first_frame(ImageSubscriber(session, "t/cpp/color", "cuda"))
    np.testing.assert_array_equal(frame.image.numpy(), pattern("rgb8", frame.seq))
    if device_frames:  # the CPU representations come from the publisher's download
        frame = first_frame(ImageSubscriber(session, "t/cpp/color", "shm"))
        np.testing.assert_array_equal(frame.image, pattern("rgb8", frame.seq))
    session.close()


def compressed_messages(session, base: str) -> list:
    """The compressed messages as they arrive (not decoded): to see which JPEG bytes were sent."""
    received = []
    session.declare_subscriber(bytes_address(session, topics.compressed(base), CompressedImage.TYPE),
                               lambda sample: received.append(CompressedImage.deserialize(sample.payload.to_bytes())))
    return received


def wait_for(received: list, timeout=15.0):
    end = time.monotonic() + timeout
    while not received and time.monotonic() < end:
        time.sleep(0.02)
    assert received, "no compressed message"
    return received[-1]


def test_cpp_jpeg_frames_pass_through(cpp_camera):
    """An MJPEG camera's JPEG goes out as it is (the tool marks it with a comment segment), without pixel subscribers
    (publish_jpeg) and with them (publish with the JPEG; the pixels are the decoded frame, here the pattern)."""
    session = cpp_camera(jpeg_frames=True)
    received = compressed_messages(session, "t/cpp/color")
    message = wait_for(received)
    assert b"xblick-test-jpeg " in bytes(message.data) and message.format == "rgb8; jpeg compressed bgr8"
    frame = first_frame(ImageSubscriber(session, "t/cpp/color", "raw"))  # now somebody takes the pixels
    np.testing.assert_array_equal(frame.image, pattern("rgb8", frame.seq))
    received.clear()
    message = wait_for(received)
    assert b"xblick-test-jpeg " in bytes(message.data)
    sub = ImageSubscriber(session, "t/cpp/color", "compressed")
    decoded = first_frame(sub)
    assert np.abs(decoded.image.astype(int) - pattern("rgb8", decoded.seq)).mean() < 4
    session.close()


@needs_cuda
def test_cpp_jpeg_frames_with_device_frames(cpp_camera):
    session = cpp_camera(cuda=True, device_frames=True, jpeg_frames=True)
    received = compressed_messages(session, "t/cpp/color")
    frame = first_frame(ImageSubscriber(session, "t/cpp/color", "cuda"))
    np.testing.assert_array_equal(frame.image.numpy(), pattern("rgb8", frame.seq))
    assert b"xblick-test-jpeg " in bytes(wait_for(received).data)
    session.close()


def test_cpp_diagnostics_name_their_session(cpp_camera):
    """A C++ DiagnosticsPublisher's samples carry the session's zid, in Zenoh's own format (the admin space's, Python's
    str of a ZenohId); the message is the same for a reader that ignores the attachment (before 0.3.29)."""
    session = cpp_camera(diagnostics=True)
    samples = []
    subscriber = session.declare_subscriber(diagnostics.pattern(session), samples.append)
    end = time.monotonic() + 10
    while not samples and time.monotonic() < end:
        time.sleep(0.05)
    assert samples, "no diagnostics from C++"
    camera, array = diagnostics.read(samples[0])
    assert camera == "t/cpp" and [s.name for s in array.status] == ["cpp_camera"]
    assert DiagnosticArray.deserialize(samples[0].payload.to_bytes()) == array
    peers = [str(z) for z in session.info.peers_zid()]  # the C++ camera's session alone
    assert len(peers) == 1 and diagnostics.sender(samples[0]) == peers[0]
    meta = meta_of(samples[0])
    assert meta["v"] == 1 and meta["source"] == "" and meta["seq"] >= 1
    subscriber.undeclare()
    session.close()


# --------------------------------------------------------------------------------- Python publishes, C++ reads


def probe(port: int, transport: str, frames: int = 3, *extra, timeout: float = 20) -> list[dict]:
    proc = subprocess.Popen([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--base", "t/py/color",
                             "--transport", transport, "--frames", str(frames), "--timeout", f"{timeout:g}", *extra],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    return proc


def run_python_camera(port, proc, encoding="rgb8", codec="png", cuda=False):
    session = open_session(listen=[f"127.0.0.1:{port}"])
    info = CameraInfo.pinhole(W, H, 500.0, 500.0, (W - 1) / 2, (H - 1) / 2, frame_id="PyCamera")
    pub = CameraPublisher(session, "t/py/color", encoding=encoding, frame_id="PyCamera", source="py", codec=codec,
                          camera_info=info, cuda_device=0 if cuda else None)
    end = time.monotonic() + 30
    try:
        while proc.poll() is None and time.monotonic() < end:
            if pub.subscribed:
                pub.publish(pattern(encoding, pub.seq + 1))  # the frame publish() is about to number
            time.sleep(1 / 30)
        out, err = proc.communicate(timeout=10)
    finally:
        pub.close()
        session.close()
    assert proc.returncode == 0, f"C++ probe failed ({proc.returncode}): {err}"
    return [json.loads(line) for line in out.splitlines()]


@pytest.mark.parametrize("transport,expected", [("raw", "raw"), ("compressed", "compressed"), ("shm", "shm"),
                                                ("auto", "shm")])
def test_python_to_cpp(transport, expected):
    port = free_port()
    records = run_python_camera(port, probe(port, transport, 3, "--camera-info"))
    assert len(records) == 3
    for r in records:
        assert r["transport"] == expected and r["encoding"] == "rgb8" and r["source"] == "py"
        assert r["checksum"] == checksum(pattern("rgb8", r["seq"])), r
    assert any((r["camera_info"] or {}).items() >= {"width": W, "fx": 500.0}.items() for r in records)


@pytest.mark.parametrize("transport", ["compressed", "shm"])
def test_python_to_cpp_max_hz_and_age_at_send(transport):
    """C++ with max_hz 5 takes at most a frame per 200 ms period of the stamps, the newest; the age at send it
    reads is the Python publisher's (frames stamped 30 ms before they are published)."""
    port = free_port()
    proc = probe(port, transport, 1000, "--max-hz", "5", timeout=4)  # more than come: it ends at its timeout
    session = open_session(listen=[f"127.0.0.1:{port}"])
    pub = CameraPublisher(session, "t/py/color", encoding="rgb8", frame_id="PyCamera", source="py", codec="png")
    end = time.monotonic() + 30
    try:
        while proc.poll() is None and time.monotonic() < end:
            if pub.subscribed:
                pub.publish(pattern("rgb8", pub.seq + 1), stamp_ns=time.time_ns() - 30_000_000)
            time.sleep(1 / 30)
        out, err = proc.communicate(timeout=10)
    finally:
        pub.close()
        session.close()
    records = [json.loads(line) for line in out.splitlines()]
    assert proc.returncode == 2 and "skipped for max-hz" in err, err  # fewer frames than asked for: the limit
    stamps = [r["stamp_ns"] for r in records]
    # a frame per period of 200 ms of the stamps (periods from the epoch: the first may come early in its period)
    assert len(records) >= 5 and len({s // 200_000_000 for s in stamps}) == len(stamps), np.diff(stamps)
    assert all(30_000_000 <= r["age_at_send_ns"] < 200_000_000 for r in records), records
    skipped = int(err.rsplit("skipped for max-hz", 1)[1].split()[0])
    assert skipped >= 2 * len(records), err


def test_cpp_max_hz_says_once_that_a_publishers_stamps_do_not_advance():
    """C++'s twin of test_ros_readers.py's: frames whose stamp stays the same all lie in one period of max_hz, so the
    first is taken and no other; one line on stderr says why, and every later frame is counted as skipped."""
    port = free_port()
    proc = probe(port, "compressed", 1000, "--max-hz", "5", timeout=3)
    session = open_session(listen=[f"127.0.0.1:{port}"])
    pub = CameraPublisher(session, "t/py/color", encoding="rgb8", frame_id="PyCamera", source="py", codec="png")
    end = time.monotonic() + 30
    try:
        while proc.poll() is None and time.monotonic() < end:
            if pub.subscribed:
                pub.publish(pattern("rgb8", pub.seq + 1), stamp_ns=1_000_000_000)
            time.sleep(1 / 30)
        out, err = proc.communicate(timeout=10)
    finally:
        pub.close()
        session.close()
    assert len(out.splitlines()) == 1 and err.count("header stamps do not advance") == 1, err
    assert "t/py/color" in err and "max_hz 5 " in err, err
    assert int(err.rsplit("skipped for max-hz", 1)[1].split()[0]) >= 5, err


@pytest.mark.parametrize("codec", ["png", "rvl"])
def test_python_to_cpp_depth(codec):
    port = free_port()
    transport = "compressed_depth" if codec == "rvl" else "compressed"  # RVL: image_transport's compressedDepth
    for r in run_python_camera(port, probe(port, transport), encoding="16UC1", codec=codec):
        assert r["encoding"] == "16UC1" and r["checksum"] == checksum(pattern("16UC1", r["seq"]))


def test_python_to_cpp_shm_view():
    port = free_port()
    for r in run_python_camera(port, probe(port, "shm", 3, "--view")):
        assert r["valid"] and r["checksum"] == checksum(pattern("rgb8", r["seq"]))


@needs_cuda
def test_python_to_cpp_cuda():
    port = free_port()
    for r in run_python_camera(port, probe(port, "cuda"), cuda=True):
        assert r["transport"] == "cuda" and r["checksum"] == checksum(pattern("rgb8", r["seq"]))


# ------------------------------------------------------------------------------------- point clouds, both ways


def cloud_pattern(seq: int) -> np.ndarray:
    """cpp/tools/tools.hpp cloud_pattern: point i, byte k = (7i + 3k + seq) mod 256 (layout xyzrgb, 16 bytes)."""
    i = np.arange(W * H, dtype=np.uint64)[:, None]
    k = np.arange(16, dtype=np.uint64)[None, :]
    return ((7 * i + 3 * k + seq) & 0xFF).astype(np.uint8).reshape(-1).view(points_dtype(*XYZRGB)).reshape(H, W)


@pytest.mark.parametrize("transport", ["raw", "shm", "auto"])
def test_cpp_to_python_points(cpp_camera, transport):
    session = cpp_camera(points=True)
    sub = PointCloudSubscriber(session, "t/cpp/color", transport)
    got = first_frame(sub)
    assert got.points.tobytes() == cloud_pattern(got.seq).tobytes()
    assert [f.name for f in got.fields] == ["x", "y", "z", "rgb"] and got.header.frame_id == "t_cpp_color"
    assert sub.transport == ("shm" if transport == "auto" else transport)
    sub.close()  # with auto: its chooser thread ends with it
    session.close()


@needs_cuda
@pytest.mark.parametrize("device_frames", [False, True])
def test_cpp_to_python_points_cuda(cpp_camera, device_frames):
    session = cpp_camera(cuda=True, device_frames=device_frames, points=True)
    sub = PointCloudSubscriber(session, "t/cpp/color", local="cuda")
    got = first_frame(sub)
    assert sub.transport == "cuda" and got.numpy().tobytes() == cloud_pattern(got.seq).tobytes()
    if device_frames:  # the host representations come from the publisher's download
        got = first_frame(PointCloudSubscriber(session, "t/cpp/color", "shm"))
        assert got.points.tobytes() == cloud_pattern(got.seq).tobytes()
    sub.close()  # auto: its chooser thread ends with it
    session.close()


def ray_cloud_rays() -> np.ndarray:
    """cpp/tools/tools.hpp ray_cloud_rays: a pinhole camera's rays."""
    y, x = np.mgrid[0:H, 0:W].astype(np.float32)
    return np.stack([(x - np.float32(W) / 2) / np.float32(60), (y - np.float32(H) / 2) / np.float32(60),
                     np.ones_like(x)], -1)


def ray_cloud_pattern(seq: int) -> np.ndarray:
    """cpp/tools/tools.hpp ray_cloud_pattern: a cloud on ray_cloud_rays, computed the same way."""
    y, x = np.mgrid[0:H, 0:W]
    z = (800 + 3 * x + 5 * y + seq % 100).astype(np.float32) * np.float32(0.001)
    z[(x + 2 * y + seq) % 11 == 0] = np.nan
    points = np.zeros((H, W), points_dtype(*XYZRGB))
    rays = ray_cloud_rays()
    points["x"], points["y"], points["z"] = rays[..., 0] * z, rays[..., 1] * z, rays[..., 2] * z
    points["rgb"] = (((x + y) & 0xFF) << 16 | (y & 0xFF) << 8 | ((x + seq) & 0xFF)).astype(np.uint32).view(np.float32)
    return points


def same_cloud(got: np.ndarray, expected: np.ndarray):
    """The same points: equal numbers, NaN at the same places (whatever bits a NaN has), equal colours."""
    for name in "xyz":
        np.testing.assert_array_equal(got[name], expected[name])
    assert got["rgb"].tobytes() == expected["rgb"].tobytes()


def test_cpp_to_python_points_compressed(cpp_camera):
    """C++'s cloud/compressed, read by Python: the rays asked once, the cloud exactly the C++ one (millimetre
    ranges, PNG colours)."""
    session = cpp_camera(points="rays")
    sub = PointCloudSubscriber(session, "t/cpp/color", "compressed")
    for _ in range(3):
        got = first_frame(sub)
        same_cloud(got.points, ray_cloud_pattern(got.seq))
    parts = ros.parse_key(got.key)  # the sample's key: the topic's bytes address (spec 9.2)
    assert sub.transport == "compressed" and (parts.topic, parts.group) == ("/t/cpp/color/cloud/compressed",
                                                                            ros.CPU_GROUP)
    assert got.header.frame_id == "t_cpp_color" and not got.is_dense
    other = PointCloudSubscriber(session, "t/cpp/color", "shm")  # the same cloud whole
    whole = first_frame(other)
    same_cloud(whole.points, ray_cloud_pattern(whole.seq))
    session.close()


def test_python_to_cpp_points_compressed():
    """Python's cloud/compressed, read by C++."""
    port = free_port()
    records = run_python_points(port, probe(port, "compressed", 3, "--points"), rays=True)
    assert len(records) == 3
    for r in records:
        assert r["transport"] == "compressed" and r["fields"] == ["x", "y", "z", "rgb"] and r["point_step"] == 16
        assert (r["height"], r["width"], r["frame_id"], r["source"]) == (H, W, "PyCamera", "py")
        assert r["checksum"] == checksum(ray_cloud_pattern(r["seq"])), r


def run_python_points(port, proc, cuda=False, rays=False):
    session = open_session(listen=[f"127.0.0.1:{port}"])
    pub = PointCloudPublisher(session, "t/py/color", fields=XYZRGB[0], point_step=16, frame_id="PyCamera",
                              source="py", cuda_device=0 if cuda else None,
                              rays=ray_cloud_rays() if rays else None, color_codec="png")
    end = time.monotonic() + 30
    try:
        while proc.poll() is None and time.monotonic() < end:
            if pub.subscribed:
                pattern_of = ray_cloud_pattern if rays else cloud_pattern
                pub.publish(pattern_of(pub.seq + 1))  # the cloud publish() is about to number
            time.sleep(1 / 30)
        out, err = proc.communicate(timeout=10)
    finally:
        pub.close()
        session.close()
    assert proc.returncode == 0, f"C++ probe failed ({proc.returncode}): {err}"
    return [json.loads(line) for line in out.splitlines()]


@pytest.mark.parametrize("transport,expected,extra", [("raw", "raw", ()), ("shm", "shm", ()), ("auto", "shm", ()),
                                                      ("shm", "shm", ("--view",))])
def test_python_to_cpp_points(transport, expected, extra):
    port = free_port()
    records = run_python_points(port, probe(port, transport, 3, "--points", *extra))
    assert len(records) == 3
    for r in records:
        assert r["transport"] == expected and r["fields"] == ["x", "y", "z", "rgb"] and r["point_step"] == 16
        assert (r["height"], r["width"], r["frame_id"], r["source"]) == (H, W, "PyCamera", "py") and r["valid"]
        assert r["checksum"] == checksum(cloud_pattern(r["seq"])), r


@needs_cuda
def test_python_to_cpp_points_cuda():
    port = free_port()
    for r in run_python_points(port, probe(port, "auto", 3, "--points", "--local", "cuda"), cuda=True):
        assert r["transport"] == "cuda" and r["checksum"] == checksum(cloud_pattern(r["seq"])), r


# ------------------------------------------------------------------------------------------------- parameters


def test_cpp_parameters_from_python(cpp_camera):
    """The C++ camera's parameters (Parameters, --params) through Python's client: descriptors and values, checks in
    the same words, a writer's refusal, a write changing another parameter in the event, read-only."""
    from xblick.parameters import RESTART, ParameterClient, find_nodes

    session = cpp_camera(params=True)
    end = time.monotonic() + 10
    while "t/cpp/cpp_camera" not in find_nodes(session, 0.3) and time.monotonic() < end:
        time.sleep(0.1)
    client = ParameterClient(session, "t/cpp/cpp_camera")
    events = []
    client.on_event(events.append)
    descriptors, values = client.all()
    by = {d.name: (d, v.value()) for d, v in zip(descriptors, values)}
    assert sorted(by) == ["codec", "fps", "pattern.auto_shift", "pattern.shift"]
    assert by["fps"][1] == 30.0 and by["fps"][0].additional_constraints == "unit: Hz"
    assert by["codec"][0].read_only and by["codec"][0].additional_constraints == "choices: jpeg, png, rvl"
    assert by["pattern.shift"][0].integer_range[0].to_value == 255
    results = client.set({"fps": 47.25, "pattern.shift": 13, "codec": "png", "pattern.auto_shift": "no"})
    assert [r.reason for r in results] == ["47.25 is not 1 plus a multiple of 0.5", "the camera refused 13", RESTART,
                                           "string given, the parameter is bool"]
    assert client.set({"pattern.shift": 40})[0].successful
    end = time.monotonic() + 5
    while not any(e.changed_parameters for e in events) and time.monotonic() < end:
        time.sleep(0.05)
    changed = {p.name: p.value.value() for e in events for p in e.changed_parameters}
    assert changed == {"pattern.shift": 40, "pattern.auto_shift": False}
    assert client.set_atomically({"fps": 10.0, "pattern.shift": 300}).reason == "pattern.shift: 300 is outside 0 to 255"
    assert client.get(["fps"])[0].value() == 30.0  # atomically: nothing taken
    client.close()
    session.close()


def service_client(session, node: str, service: str):
    """Our ROS client of one parameter service of the node ``/<node>`` (spec 9.5)."""
    from xblick.parameters import ROS_SERVICES

    return ros.of(session).node.client(f"/{node}/{service}", ROS_SERVICES[service])


def service_replies(session, client, payload: bytes, tail, timeout: float = 5.0) -> list:
    """The replies to one request with ROS's 33 bytes and ``tail`` after them (spec 5.2.4)."""
    end = time.monotonic() + timeout
    while not client.matched:
        assert time.monotonic() < end, f"no service {client.topic}"
        time.sleep(0.02)
    return replies(session, client.key, timeout, **client.request_options(payload, tail))


def read_target(session, node: str, ok_count: int = 1):
    """The read before a command (session.one_node on the ROS service): our read object to list_parameters, asked
    until ``ok_count`` nodes answered; the target of the one answer (None with several)."""
    from xblick import session as zs
    from xblick.msg import ListParametersRequest

    lister = service_client(session, node, "list_parameters")
    try:
        end = time.monotonic() + 10
        while True:
            answers = service_replies(session, lister, bytes(ListParametersRequest([], 0).serialize()),
                                      zs.READ_OBJECT, 2.0)
            answered = zs.command_clock_ns()
            ok = [r.ok for r in answers if r.ok is not None]
            if len(ok) == ok_count:
                break
            assert time.monotonic() < end, f"{len(ok)} nodes answer /{node}/list_parameters, not {ok_count}"
            time.sleep(0.05)
        return zs.target_of(ok[0], answered, ros_head=True) if ok_count == 1 else None
    finally:
        lister.close()


def test_cpp_parameters_check_node_and_deadline(cpp_camera):
    """The C++ Parameters (the C++ camera's) as a receiver of commands on ROS's services (spec 9.5, 5.2.4): its read
    names its session and clock; a set to it is checked (last_checked); one past its deadline is refused (Expired) and
    its writer never runs; one meant for another node is refused; one with our object but no target is refused,
    as a set of ROS's 33 bytes alone while ROS sets are off. Then the two-node case without timing: a Python node of the same name, the
    only one when the read before the set ran; the C++ node, which the session reaches afterwards, refuses the set
    meant for the Python node."""
    from xblick import session as zs
    from xblick.msg import (GetParametersRequest, GetParametersResponse, Parameter, ParameterValue,
                            SetParametersAtomicallyRequest, SetParametersRequest)
    from xblick.msg import SetParametersResponse
    from xblick.parameters import ROS_SETS_OFF, ParameterClient, Parameters, find_nodes

    def request(value):
        return bytes(SetParametersRequest([Parameter("pattern.shift", ParameterValue.of(value))]).serialize())

    session = cpp_camera(params=True)
    end = time.monotonic() + 10
    while "t/cpp/cpp_camera" not in find_nodes(session, 0.3) and time.monotonic() < end:
        time.sleep(0.1)
    key = "t/cpp/cpp_camera"
    client = ParameterClient(session, key)
    assert client.set({"pattern.shift": 7})[0].successful and client.last_checked
    setter = service_client(session, key, "set_parameters")
    to = read_target(session, key)
    assert to.node != zs.node_id(session)  # the C++ program's session
    with pytest.raises(zs.Expired, match="not executed: its deadline had passed 8\\."):
        zs.command(session, setter.key, 2.0, zs.CommandTarget(to.node, to.offset_ns - 10**10), setter,
                   payload=request(9))
    with pytest.raises(zs.NoAnswer, match="1 other node\\(s\\) refused it as not meant for them"):
        zs.command(session, setter.key, 1.0, zs.CommandTarget("0" * 32, 0), setter, payload=request(10))
    assert client.get(["pattern.shift"])[0].value() == 7  # neither applied
    # our object without node and deadline: refused (both languages, session.refuse_on_receipt); ROS's 33 bytes
    # alone: a stock client's set, refused while ROS sets are off (spec 9.9.3, 5.3.6)
    (reply,) = service_replies(session, setter, request(10), zs.READ_OBJECT)
    assert reply.err is not None and zs._schema(reply) == zs.INVALID_COMMAND, reply
    (reply,) = service_replies(session, setter, request(10), None)
    assert [r.reason for r in SetParametersResponse.deserialize(reply.ok.payload.to_bytes()).results] == [ROS_SETS_OFF]
    assert client.get(["pattern.shift"])[0].value() == 7
    assert client.set({"pattern.shift": 11})[0].successful
    # malformed and extreme objects (the review's): each an error reply of its case, nothing applied, the node answers
    # afterwards; an atomic set with a refused value meant for another node: refused as such, on receipt
    now = zs.command_clock_ns() + to.offset_ns
    atomic = bytes(SetParametersAtomicallyRequest([Parameter("pattern.shift", ParameterValue.of(300))]).serialize())
    cases = [(b'{"xblick_command": 1, "x": ' + b"[" * 100000 + b"]" * 100000 + b"}", request(12), zs.INVALID_COMMAND),
             (json.dumps({"xblick_command": 1, "node": to.node, "deadline_ns": -2**63}).encode(), request(12),
              zs.INVALID_COMMAND),
             (json.dumps({"xblick_command": 1, "node": to.node, "deadline_ns": 2**63 - 1}).encode(), request(12),
              zs.INVALID_COMMAND),
             (json.dumps({"xblick_command": 1, "node": to.node, "deadline_ns": now + 10**10}).encode() + b"garbage",
              request(12), zs.INVALID_COMMAND),
             (json.dumps({"xblick_command": 1, "node": "0" * 32, "deadline_ns": now + 10**10}).encode(), b"not cdr",
              zs.NOT_TARGET)]
    for tail, payload, schema in cases:
        (reply,) = service_replies(session, setter, payload, tail)
        assert reply.err is not None and zs._schema(reply) == schema, (tail[:80], reply)
    atomic_setter = service_client(session, key, "set_parameters_atomically")
    (reply,) = service_replies(session, atomic_setter, atomic,
                               json.dumps({"xblick_command": 1, "node": "0" * 32, "deadline_ns": now + 10**10}).encode())
    assert reply.err is not None and zs._schema(reply) == zs.NOT_TARGET
    assert client.get(["pattern.shift"])[0].value() == 11
    for c in (setter, atomic_setter):
        c.close()
    client.close()
    session.close()

    # the second node: a Python node "cpp_camera" in t/cpp2 alone first, then a C++ one of that name
    port = free_port()
    python_side = open_session(listen=[f"127.0.0.1:{port}"])
    twin = Parameters(python_side, "cpp_camera", "t/cpp2")
    twin.declare("pattern.shift", 0)
    try:
        with open_session(connect=[f"127.0.0.1:{port}"]) as s:
            to = read_target(s, "t/cpp2/cpp_camera")
            cpp = subprocess.Popen([tool("xblick-cpp-camera"), "--connect", f"127.0.0.1:{port}", "--base",
                                    "t/cpp2/color", "--size", str(W), str(H), "--fps", "30", "--seconds", "60",
                                    "--params"], stdout=subprocess.PIPE, text=True)
            setter = service_client(s, "t/cpp2/cpp_camera", "set_parameters")
            getter = service_client(s, "t/cpp2/cpp_camera", "get_parameters")
            try:
                assert cpp.stdout.readline().strip() == "ready"
                read_target(s, "t/cpp2/cpp_camera", ok_count=2)  # the C++ node is reached
                (ok,) = zs.command(s, setter.key, 2.0, to, setter, payload=request(5))
                assert zs.checked(ok, to, ros_head=True)
                values = {json.loads(ros.decode_attachment(r.ok.attachment.to_bytes()).tail)["zid"]:
                          r.ok.payload.to_bytes()
                          for r in service_replies(s, getter, bytes(GetParametersRequest(["pattern.shift"]).serialize()),
                                                   zs.READ_OBJECT, 2.0) if r.ok}
                assert twin["pattern.shift"] == 5 and len(values) == 2
                cpp_zid = next(z for z in values if z != to.node)
                assert GetParametersResponse.deserialize(values[cpp_zid]).values[0].value() == 0  # refused there
            finally:
                setter.close()
                getter.close()
                cpp.terminate()
                cpp.wait(10)
    finally:
        twin.close()
        python_side.close()


def test_python_parameters_from_cpp():
    """Python's Parameters through the C++ client (xblick-cpp-probe --params): the same descriptors, values and
    checks."""
    from xblick.parameters import Parameters

    port = free_port()
    session = open_session(listen=[f"127.0.0.1:{port}"])
    params = Parameters(session, "boxer", "t/py")
    params.declare("threshold", 0.3, range=(0.0, 1.0, 0.05), unit="1")
    params.declare("mode", "fast", choices=["fast", "accurate"])
    params.declare("labels", ["cup", "a, b"])
    try:
        def probe_params(*extra):
            out = subprocess.run([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--params",
                                  "t/py/boxer", *extra], capture_output=True, text=True, timeout=30, check=True)
            return [json.loads(line) for line in out.stdout.splitlines()]

        lines = probe_params("--set", "threshold:=0.45")
        assert lines[0] == {"set": "threshold", "successful": True, "reason": "", "checked": True}
        assert {p["name"]: p["value"] for p in lines[1:]} == {"labels": '[cup, "a, b"]', "mode": "fast",
                                                             "threshold": "0.45"}
        assert probe_params("--set", "threshold:=0.47")[0]["reason"] == "0.47 is not 0 plus a multiple of 0.05"
        assert probe_params("--set", "mode:=slow")[0]["reason"] == "slow is none of fast, accurate"
        assert params["threshold"] == 0.45
    finally:
        params.close()
        session.close()



def test_cpp_auto_refuses_a_remote_source_without_its_form(cpp_camera):
    """A publisher that offers only raw (as the Jetson's ecam24 node in raw mode), not on this host's rings: C++'s
    auto says so (ProtocolError) instead of waiting for compressed frames that never come, as Python does."""
    cpp_camera(extra=["--transports", "raw"])
    proc = subprocess.run([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{cpp_camera.port}", "--base",
                           "t/cpp/color", "--transport", "auto", "--frames", "1", "--timeout", "10"],
                          capture_output=True, text=True, timeout=30)
    assert proc.returncode != 0 and "offers no compressed transport" in proc.stderr, (proc.returncode, proc.stderr)


# Interop case 7 (spec 16.4, 7.3 rule 4): on one PC, the form a reader of auto takes from a publisher of the other
# language, for each local setting, without and with a GPU ring and a device of the reader:
# (publisher has a CUDA ring, local, reader's device, form taken)
FORMS = [(False, "shm", None, "shm"), (False, "cuda", None, "shm"), (False, "auto", None, "shm"),
         (False, "auto", 0, "shm"), (True, "shm", None, "shm"), (True, "cuda", None, "cuda"),
         (True, "auto", None, "shm"), (True, "auto", 0, "cuda")]


def _form_cases():
    return [pytest.param(*case, marks=[needs_cuda] if case[0] or case[2] is not None else [],
                         id=f"{'gpu' if case[0] else 'host'}-{case[1]}-{'dev' if case[2] is not None else 'nodev'}")
            for case in FORMS]


@pytest.mark.parametrize("ring_cuda,local,device,expected", _form_cases())
def test_cpp_reader_selects_the_form_of_a_python_publisher(ring_cuda, local, device, expected):
    """Case 7, Python publisher, C++ reader (xblick-cpp-probe --local, --cuda-device)."""
    port = free_port()
    extra = ["--local", local] + (["--cuda-device", str(device)] if device is not None else [])
    records = run_python_camera(port, probe(port, "auto", 3, *extra), cuda=ring_cuda)
    assert len(records) == 3 and {r["transport"] for r in records} == {expected}, records
    for r in records:
        assert r["checksum"] == checksum(pattern("rgb8", r["seq"])), r


@pytest.mark.parametrize("ring_cuda,local,device,expected", _form_cases())
def test_python_reader_selects_the_form_of_a_cpp_publisher(cpp_camera, ring_cuda, local, device, expected):
    """Case 7, C++ publisher (xblick-cpp-camera, --cuda-device for its ring), Python reader (ImageSubscriber local,
    device)."""
    session = cpp_camera(cuda=ring_cuda)
    sub = ImageSubscriber(session, "t/cpp/color", "auto", local=local, device=device)
    frame = first_frame(sub)
    assert sub.transport == expected, (sub.transport, local, device)
    image = frame.image.numpy() if expected == "cuda" else frame.image  # a CUDA ring's frames stay on a GPU
    np.testing.assert_array_equal(np.asarray(image), pattern("rgb8", frame.seq))
    sub.close()
    session.close()


@pytest.mark.parametrize("lag", [0, 1, 2])
def test_cpp_auto_moves_to_a_ring_that_appears_and_back(monkeypatch, lag):
    """The C++ subscriber keeps its transport up to date as the Python one does (test_camera.py): it reads a stream of
    another host as compressed, moves to the ring of a publisher that starts later on its own host (a relay), and back
    when that one stops; every frame once, also from a relay that republishes a frame ``lag`` frames late."""
    from xblick import _core

    port = free_port()
    proc = probe(port, "auto", 150, timeout=40)
    session = open_session(listen=[f"127.0.0.1:{port}"])
    with monkeypatch.context() as patched:  # as a publisher on another PC is seen from here: the PC id of a
        patched.setattr(_core, "host_id", lambda: "0c9a1f6e-5b0d-4a52-9d3e-7f1b2c3d4e5f")  # session (ros.Ros.pc_id)
        remote = open_session(connect=[f"127.0.0.1:{port}"])
        source = CameraPublisher(remote, "t/py/color", encoding="rgb8", frame_id="PyCamera", source="py", codec="png")
    relay, stamp, wanted = None, 0, {}
    end = time.monotonic() + 45
    try:
        while proc.poll() is None and time.monotonic() < end:
            if source.subscribed or relay is not None:
                stamp += 1
                source.publish(pattern("rgb8", stamp), stamp_ns=stamp * 1_000_000)
                if relay is not None and stamp - lag > 45:  # created at 45
                    relay.publish(pattern("rgb8", stamp - lag), stamp_ns=(stamp - lag) * 1_000_000)
                if stamp in (40, 100):  # the probe's want token: while no source has a ring on this host
                    wanted[stamp] = [r for r in replies(session, topics.wanted_on(topics.domain_of(session),
                                                                                   _core.host_id()), 1.0,
                                                        liveliness=True) if r.ok is not None]
                if stamp == 45:  # only rings and raw, as a relay: nothing of it on the compressed key
                    relay = CameraPublisher(session, "t/py/color", encoding="rgb8", frame_id="PyCamera", source="relay",
                                            codec=None)
                elif stamp == 105:
                    relay.close()
                    relay = None
            time.sleep(1 / 30)
        out, err = proc.communicate(timeout=10)
        # the ring addresses name the PC (spec 6.6): the source on the other PC saw no ring reader of its PC
        assert source._host_ring is None, "the source on another PC wrote its ring"
    finally:
        if relay is not None:
            relay.close()
        source.close()
        remote.close()
        session.close()
    assert proc.returncode == 0, f"C++ probe failed ({proc.returncode}): {err}"
    records = [json.loads(line) for line in out.splitlines()]
    stamps = [r["stamp_ns"] for r in records]
    assert stamps == sorted(set(stamps)), "a frame twice, or out of order: " + " ".join(
        f"{r['stamp_ns'] // 1_000_000}{r['transport'][0]}" for r in records) + "\n" + err
    routes = [r["transport"] for i, r in enumerate(records) if i == 0 or records[i - 1]["transport"] != r["transport"]]
    assert routes == ["compressed", "shm", "compressed"], (routes, err)
    # asked this host's relay for the stream; not while a source (the stand-in here is one) had a ring on this host
    assert len(wanted[40]) == 1 and wanted[100] == []
    for r in records:
        assert r["checksum"] == checksum(pattern("rgb8", r["stamp_ns"] // 1_000_000)), r
    first_ring = next(i for i, r in enumerate(records) if r["transport"] == "shm")
    around = stamps[max(0, first_ring - 10):first_ring + 10]  # nothing lost on the way to the ring
    assert around == list(range(around[0], around[-1] + 1_000_000, 1_000_000)), around


def test_cpp_auto_closes_during_a_move(monkeypatch):
    """A C++ subscriber destroyed while it waits for the first frame of the ring it moves to (a relay that sends
    nothing) ends the handover at once instead of after its 2 s: the probe stops right after its last frame. The
    source holds back the probe's last frames until the probe has begun to move (it declared its ring subscriber)."""
    frames, last_ones = 30, 3
    port = free_port()
    proc = probe(port, "auto", frames, timeout=30)
    session = open_session(listen=[f"127.0.0.1:{port}"])
    with monkeypatch.context() as patched:  # as a publisher on another PC is seen from here: the PC id of a
        patched.setattr(_core, "host_id", lambda: "0c9a1f6e-5b0d-4a52-9d3e-7f1b2c3d4e5f")  # session (ros.Ros.pc_id)
        remote = open_session(connect=[f"127.0.0.1:{port}"])
        source = CameraPublisher(remote, "t/py/color", encoding="rgb8", frame_id="PyCamera", source="py", codec="png")
    relay, stamp, moving_since, last = None, 0, None, None
    moving_deadline = time.monotonic() + 40  # set when the relay starts
    end = time.monotonic() + 30
    try:
        while proc.poll() is None and time.monotonic() < end:
            if relay is not None and moving_since is None and relay.subscribed:
                moving_since = time.monotonic()  # the probe declared its ring subscriber: it is in the handover
            if stamp == frames - last_ones and moving_since is None:
                assert time.monotonic() < moving_deadline, "the probe did not begin to move to the relay's ring"
            elif source.subscribed and stamp < frames:
                stamp += 1
                source.publish(pattern("rgb8", stamp), stamp_ns=stamp * 1_000_000)
                if stamp == 20:
                    relay = CameraPublisher(session, "t/py/color", encoding="rgb8", frame_id="PyCamera",
                                            source="relay", codec=None)  # never publishes
                    moving_deadline = time.monotonic() + 10
                if stamp == frames:  # the probe's last frame
                    last = time.monotonic()
            time.sleep(1 / 30)
        out, err = proc.communicate(timeout=10)
        stopped = time.monotonic()
    finally:
        if relay is not None:
            relay.close()
        source.close()
        remote.close()
        session.close()
    assert proc.returncode == 0, f"C++ probe failed ({proc.returncode}): {err}"
    assert last - moving_since < 1.0, f"the probe's last frame came {last - moving_since:.2f} s into the handover"
    assert stopped - last < 1.0, f"the probe stopped {stopped - last:.2f} s after its last frame"
    stamps = [json.loads(line)["stamp_ns"] for line in out.splitlines()]
    assert len(stamps) == frames and stamps == sorted(set(stamps)), stamps  # by the network, the ring sent nothing


# ------------------------------------------------------------------------- commands on a topic (spec 9.10)

COMMAND_TOPIC = "/robot/controller/arms/command"


def command_reader(port: int, seconds: float = 20, extra=(), stderr=None) -> tuple[subprocess.Popen, str]:
    """The C++ command reader (probe --command-read), listening on ``port``, and its session's zid."""
    proc = subprocess.Popen([tool("xblick-cpp-probe"), "--listen", f"127.0.0.1:{port}", "--command-read",
                             COMMAND_TOPIC, "--seconds", str(seconds), *extra], stdout=subprocess.PIPE, text=True,
                            stderr=stderr)
    first = proc.stdout.readline().split()
    assert first[:1] == ["ready"], f"the C++ command reader did not start: {first}"
    return proc, first[1]


class StatusBeat:
    """A controller's status on ``session`` every 20 ms: it carries the command reader's clock (spec 9.10.7)."""

    def __init__(self, session):
        import threading
        from xblick.controller import ControllerPublisher
        self.status = ControllerPublisher(session, "robot", "arms", ["time"], [], "base_link")
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.wait(0.02):
            self.status.status({"active": "true"})

    def close(self):
        self._stop.set()
        self._thread.join()
        self.status.close()


def lines_until(proc: subprocess.Popen, done, timeout: float = 15.0) -> list[dict]:
    """The probe's JSON lines until ``done(lines)`` or its end."""
    lines, end = [], time.monotonic() + timeout
    while time.monotonic() < end and not done(lines):
        line = proc.stdout.readline()
        if not line:
            break
        lines.append(json.loads(line))
    return lines


def test_python_commands_reach_a_cpp_reader_and_its_refusals_match():
    """Python's CommandPublisher to the C++ reader (ros::CommandReader, the checks of spec 9.10.4): three commands
    taken with counts 1 to 3, the deadline still ahead right before the effect. Then samples that break a rule, put
    by hand from Python: each refused by C++ with its case, as Python's reader refuses them (test_controller)."""
    from xblick.controller import Command, CommandPublisher, command_message
    from xblick.msg import RobotState
    from xblick.session import command_clock_ns
    port = free_port()
    proc, cpp_zid = command_reader(port)
    session = open_session(connect=[f"127.0.0.1:{port}"])
    try:
        commands = CommandPublisher(session, "robot", "arms", "base_link")
        assert commands.ready(10.0), commands.status()
        # decision 131: the C++ reader names the publishers it knows, so ready() waited for this one
        assert commands.status()["known_by_reader"] is True, commands.status()
        for k in range(3):
            commands.send(joints={"j": 0.1 * k})
        taken = lines_until(proc, lambda got: len(got) == 3)
        assert [line.get("taken") for line in taken] == [1, 2, 3] and all(t["late"] is None for t in taken), taken
        commands.close()  # the reader holds one publisher at a time (busy, C2 of review 4): its token goes first
        # by hand: an announced publisher (this session's) so that the object decides, and one gid nobody announced
        announced = ros.of(session).node.publisher(COMMAND_TOPIC, RobotState.TYPE)
        time.sleep(0.5)
        me = ros.of(session).zid
        payload = bytes(command_message(Command(time.time_ns(), "base_link", {}, {"j": 0.0})).serialize())

        def tail(n, /, **changes):
            t = {"v": 1, "seq": n, "publish_ns": time.time_ns(), "source": "", "xblick_command": 1,
                 "node": cpp_zid, "deadline_ns": command_clock_ns() + 200_000_000, "count": n,
                 "start": "0123456789abcdef", "zid": me}
            t.update(changes)
            return {k: v for k, v in t.items() if v is not None}

        cases = [(b"", announced.gid, "without xblick's part"), ({"v": 1}, announced.gid, "(no_command,"),
                 (tail(1, count=None), announced.gid, "(malformed,"), (tail(1, node="0123abcd"), announced.gid,
                                                                       "(not_target,"),
                 (tail(1), bytes(range(16)), "(unknown_publisher,"),
                 (tail(1, deadline_ns=command_clock_ns() - 1), announced.gid, "(expired,"),
                 (tail(1, deadline_ns=command_clock_ns() + 5 * 10**9), announced.gid, "(ahead,"),
                 (tail(1, start=None), announced.gid, "(malformed,"),
                 (tail(5), announced.gid, None), (tail(5), announced.gid, "(count,"),
                 (tail(5 + 2**20 + 1), announced.gid, "(count,"), (tail(2**63 - 1), announced.gid, "(count,"),
                 (tail(5 + 2**20), announced.gid, None), (tail(1, start="fedcba9876543210"), announced.gid, None)]
        key = ros.data_key(ros.of(session).domain, COMMAND_TOPIC, RobotState.TYPE, ros.hash_of(RobotState.TYPE))
        for t, gid, expected in cases:  # one at a time: the reader takes its commands every 20 ms, refuses at once
            payload = bytes(command_message(Command(time.time_ns(), "base_link", {}, {"j": 0.0})).serialize())
            ros._raw(session).put(key, payload, attachment=ros.encode_attachment(1, time.time_ns(), gid, t))
            (line,) = lines_until(proc, lambda lines: len(lines) == 1)
            if expected is None:
                assert line.get("taken") == t["count"], (t, line)
            else:
                assert expected in line.get("refused", ""), (expected, line)
        announced.close()
    finally:
        session.close()
        proc.terminate()
        proc.wait(10)


def _case_of(line) -> str:
    """The case of a reader's result: ``taken``, or the case its refusal names (``(<case>, publisher``; a plain
    sample's reason names no case)."""
    import re
    if line == "taken" or (isinstance(line, dict) and "taken" in line):
        return "taken"
    reason = line if isinstance(line, str) else line.get("refused", "")
    if "without xblick's part" in reason:
        return "plain"
    found = re.search(r"\((\w+), publisher", reason)
    return found.group(1) if found else f"? {line}"


def test_both_command_readers_give_each_sample_the_same_case():
    """B7 of the third review: Python's CommandSubscriber (the reference) and C++'s ros::CommandReader get the same
    samples and give each the same case: the payload's checks (stamps 5000, 5000, 4000: stale twice; a wall-clock
    stamp 5 s old: age; a payload that does not decode, poses without their frame, a joint twice, two stamps:
    payload, and the reader goes on) and the object's (plain, no_command, malformed, not_target,
    unknown_publisher, expired, ahead, count, and busy: a second publisher while the reader holds the first, C2 of the
    fourth review). Before the fix C++ took the stale and the old ones, and stopped for good on the payload that does
    not decode (the review's probe_cpp.py)."""
    import threading
    from xblick.controller import Command, CommandSubscriber, command_message
    from xblick.msg import RobotState
    from xblick.session import command_clock_ns
    port = free_port()
    proc, cpp_zid = command_reader(port, seconds=60)
    a = open_session(connect=[f"127.0.0.1:{port}"])
    b = open_session(connect=[f"127.0.0.1:{port}"])
    py_results, lock = [], threading.Lock()

    def note(result):
        with lock:
            py_results.append(result)

    reader = CommandSubscriber(b, "robot", "arms", lambda c: note("taken"), on_refused=note)
    try:
        announced = ros.of(a).node.publisher(COMMAND_TOPIC, RobotState.TYPE)
        second = ros.of(a).node.publisher(COMMAND_TOPIC, RobotState.TYPE)  # a second sender: busy (C2, review 4)
        time.sleep(0.8)
        me, py_zid = ros.of(a).zid, ros.of(b).zid

        def payload(stamp, **change):
            m = command_message(Command(stamp, "base_link", {}, {"j": 0.0}))
            if change.get("no_frame"):
                m = command_message(Command(stamp, "", {"tcp": ([0, 0, 0], [1, 0, 0, 0])}, {}))
            if change.get("twice"):
                m.joint_state.name = ["j", "j"]
                m.joint_state.position = np.array([0.1, 0.2])
            if change.get("two_stamps"):
                m.multi_dof_joint_state.header.stamp = m.multi_dof_joint_state.header.stamp.from_ns(stamp + 1)
            return bytes(m.serialize())

        def tail(node, n, /, **changes):
            t = {"v": 1, "seq": n, "publish_ns": time.time_ns(), "source": "", "xblick_command": 1, "node": node,
                 "deadline_ns": command_clock_ns() + 500_000_000, "count": n, "start": "0123456789abcdef",
                 "zid": me}
            t.update(changes)
            return {k: v for k, v in t.items() if v is not None}

        wall = time.time_ns()
        rows = [  # (payload, object changes, gid: the announced one unless named, expected case)
            (payload(5000), {}, None, "taken"), (payload(5000), {}, None, "stale"), (payload(4000), {}, None, "stale"),
            (payload(wall - 5 * 10**9), {}, None, "age"), (b"\x00\x01\x00\x00garbage", {}, None, "payload"),
            (payload(6000, no_frame=True), {}, None, "payload"), (payload(6001, twice=True), {}, None, "payload"),
            (payload(6002, two_stamps=True), {}, None, "payload"), (payload(7000), {}, None, "taken"),
            (payload(7001), "plain", None, "plain"), (payload(7002), "no_command", None, "no_command"),
            (payload(7003), {"count": None}, None, "malformed"), (payload(7004), {"node": "0123abcd"}, None,
                                                                   "not_target"),
            (payload(7005), {}, bytes(range(16)), "unknown_publisher"),
            (payload(7006), {"deadline_ns": command_clock_ns() - 1}, None, "expired"),
            (payload(7007), {"deadline_ns": command_clock_ns() + 5 * 10**9}, None, "ahead"),
            (payload(7008), {"count": 2}, None, "count"), (payload(8000), {}, None, "taken"),
            (payload(8001), {}, "second", "busy"), (payload(8002), {}, None, "taken")]
        key = ros.data_key(ros.of(a).domain, COMMAND_TOPIC, RobotState.TYPE, ros.hash_of(RobotState.TYPE))
        cpp_cases, py_cases = [], []
        for n, (data, changes, gid, expected) in enumerate(rows, start=1):
            gid = announced.gid if gid is None else second.gid if gid == "second" else gid
            for node in (cpp_zid, py_zid):
                if changes == "plain":
                    t = b""
                elif changes == "no_command":
                    t = {"v": 1}
                else:
                    changes_now = dict(changes)
                    if "deadline_ns" in changes_now:  # made now, as the sample goes
                        changes_now["deadline_ns"] = (command_clock_ns() - 1 if expected == "expired"
                                                      else command_clock_ns() + 5 * 10**9)
                    t = tail(node, n, **changes_now)
                with lock:
                    before = len(py_results)
                ros._raw(a).put(key, data, attachment=ros.encode_attachment(1, time.time_ns(), gid, t))
                # both readers get every sample: each gives one result, the one it is not meant for not_target (or
                # a case checked before the target, the same in both)
                (line,) = lines_until(proc, lambda lines: len(lines) == 1)
                end = time.monotonic() + 5
                while len(py_results) == before and time.monotonic() < end:
                    time.sleep(0.01)
                time.sleep(0.05)
                with lock:
                    py = _case_of(py_results[-1]) if len(py_results) == before + 1 else f"{len(py_results) - before}"
                mine, other = (_case_of(line), py) if node == cpp_zid else (py, _case_of(line))
                (cpp_cases if node == cpp_zid else py_cases).append(mine)
                assert other in ("not_target", mine), (n, node == cpp_zid, mine, other)
        expected = [row[3] for row in rows]
        assert py_cases == expected, list(zip(expected, py_cases))
        assert cpp_cases == expected, list(zip(expected, cpp_cases))
        reader.check()
        second.close()
        announced.close()
    finally:
        reader.close()
        b.close()
        a.close()
        proc.terminate()
        proc.wait(10)


def test_both_command_readers_keep_the_newest_commands_when_full():
    """B7 and m2: a controller that takes its commands too slowly (C++: every 1.5 s, Python: a callback that waits)
    and a burst of 100. Both keep the newest 64 waiting (the default depth) and refuse the older ones that find the
    queue full as ``overrun``; the C++ reader destroyed with commands waiting refuses them as ``closed`` with one
    line. Before the fix C++ took the oldest 64 and refused the newest 36 (``full``), Python took all 100."""
    import threading
    from xblick.controller import CommandPublisher, CommandSubscriber
    stamps = [20_000 + i for i in range(100)]
    port = free_port()
    proc, cpp_zid = command_reader(port, seconds=30, extra=("--take-every-ms", "400"))
    session = open_session(connect=[f"127.0.0.1:{port}"])
    try:
        commands = CommandPublisher(session, "robot", "arms", "base_link", lead=1.0, node=cpp_zid)
        assert commands.ready(10.0), commands.status()
        commands.send(joints={"j": 0.1}, stamp_ns=19_999)  # its take: the burst goes out right after one
        assert lines_until(proc, lambda got: len(got) == 1)[0].get("stamp_ns") == 19_999
        for stamp in stamps:
            commands.send(joints={"j": 0.1}, stamp_ns=stamp)
        lines = lines_until(proc, lambda got: sum("taken" in x for x in got) == 64, timeout=10)
        taken = [x["stamp_ns"] for x in lines if "taken" in x]
        overrun = [x for x in lines if "(overrun, publisher" in x.get("refused", "")]
        assert taken == stamps[-64:] and len(overrun) == 36, (taken[:3], len(overrun), lines[:3])
        commands.close()
    finally:
        session.close()
        proc.terminate()
        proc.wait(10)
    # destroyed with commands waiting: refused as closed, one line (stderr), not told to on_refused (stdout)
    port = free_port()
    proc, cpp_zid = command_reader(port, seconds=4, extra=("--take-every-ms", "100000"), stderr=subprocess.PIPE)
    session = open_session(connect=[f"127.0.0.1:{port}"])
    try:
        commands = CommandPublisher(session, "robot", "arms", "base_link", lead=1.0, node=cpp_zid)
        assert commands.ready(3.0), commands.status()
        for stamp in range(30_000, 30_005):
            assert commands.send(joints={"j": 0.1}, stamp_ns=stamp) is not None
        out, err = proc.communicate(timeout=30)
        assert "destroyed with 5 command(s) waiting: refused (closed)" in err, err
        assert "closed" not in out and "taken" not in out, out
        commands.close()
    finally:
        session.close()
        if proc.poll() is None:
            proc.terminate()
            proc.wait(10)

    port = free_port()
    a = open_session(listen=[f"127.0.0.1:{port}"])
    b = open_session(connect=[f"127.0.0.1:{port}"])
    got, refusals, gate, entered = [], [], threading.Event(), threading.Event()

    def slow(command):
        entered.set()
        gate.wait(10)
        got.append(command.stamp_ns)

    reader = CommandSubscriber(b, "robot", "arms", slow, on_refused=refusals.append)
    status = StatusBeat(b)
    try:
        commands = CommandPublisher(a, "robot", "arms", "base_link", lead=1.0)
        assert commands.ready(10.0), commands.status()
        commands.send(joints={"j": 0.1}, stamp_ns=19_999)
        end = time.monotonic() + 5
        while not entered.is_set() and time.monotonic() < end:
            time.sleep(0.01)
        for stamp in stamps:
            commands.send(joints={"j": 0.1}, stamp_ns=stamp)
        end = time.monotonic() + 5
        while reader._waiting < 64 or commands.status()["sent"] < 101:
            assert time.monotonic() < end, (reader._waiting, commands.status())
            time.sleep(0.01)
        time.sleep(0.2)
        gate.set()
        end = time.monotonic() + 10
        while len(got) < 65 and time.monotonic() < end:
            time.sleep(0.01)
        assert got == [19_999] + stamps[-64:], got[:3]
        assert len(refusals) == 36 and all("(overrun, publisher" in r for r in refusals), refusals[:2]
        commands.close()
    finally:
        reader.close()
        status.close()
        b.close()
        a.close()


def test_a_stopped_simulation_controller_beside_a_working_robot_controller():
    """Coordinator's rule after the merge: a stopped command reader gives no clock (C++ CommandReader::status_values,
    Python ControllerPublisher.status), so it does not count among "two readers' clocks". A simulation's C++
    controller stops at its first command; a robot's Python controller then comes up on the same domain. The sender
    that commanded the simulation is bound to it and sends nothing to the robot (C1 of the fourth review: it never
    moves to another reader by itself); a sender made afterwards, which names no reader and sees one clock, sends to
    the robot; and the stopped simulation's status carries no zid and no clock_ns."""
    from xblick.controller import CommandPublisher, CommandSubscriber
    from xblick.msg import DiagnosticArray
    port = free_port()
    proc, cpp_zid = command_reader(port, extra=("--fail-at", "1"))
    a = open_session(connect=[f"127.0.0.1:{port}"])
    b = open_session(connect=[f"127.0.0.1:{port}"])
    got, statuses = [], []
    tap = ros.of(a).node.subscriber("/robot/controller/arms/status", DiagnosticArray.TYPE,
                                    lambda payload, sample: statuses.append(DiagnosticArray.deserialize(payload)))
    robot = status = None
    try:
        first = CommandPublisher(a, "robot", "arms", "base_link")  # names no reader: bound at its first command
        assert first.ready(10.0), first.status()
        assert first.send(joints={"j": 0.0}, stamp_ns=4_000) is not None
        assert first.status()["bound"] == cpp_zid, first.status()
        assert "stopped" in lines_until(proc, lambda lines: len(lines) == 1)[0], "the simulation's controller failed"
        robot = CommandSubscriber(b, "robot", "arms", lambda c: got.append(c.stamp_ns))
        status = StatusBeat(b)
        end = time.monotonic() + 3  # the running sender keeps its stream going, as in the review's probe
        stamp = 4_000
        while time.monotonic() < end:
            stamp += 1
            assert first.send(joints={"j": 0.0}, stamp_ns=stamp) is None, first.status()
            time.sleep(0.02)
        reason = first.status()["last_unsent"]
        assert f"bound to the reader of session {cpp_zid}" in reason and "rebind" in reason, reason
        assert got == [], got
        first.close()
        commands = CommandPublisher(a, "robot", "arms", "base_link")  # names no reader, made after the stop
        assert commands.ready(10.0), commands.status()
        for stamp in (5_000, 5_001, 5_002):
            assert commands.send(joints={"j": 0.1}, stamp_ns=stamp) is not None, commands.status()
        end = time.monotonic() + 5
        while len(got) < 3 and time.monotonic() < end:
            time.sleep(0.01)
        assert got == [5_000, 5_001, 5_002] and "readers' clocks" not in commands.status()["last_unsent"]
        simulation = [{kv.key: kv.value for kv in s.values} for array in statuses for s in array.status]
        simulation = [v for v in simulation if "commands_stopped" in v]
        assert simulation and not any("zid" in v or "clock_ns" in v for v in simulation), simulation[-1:]
        commands.close()
    finally:
        for closable in (status, robot, tap):
            if closable is not None:
                closable.close()
        b.close()
        a.close()
        proc.terminate()
        proc.wait(10)


def test_a_stopped_reader_is_seen_by_the_sender_across_languages():
    """N3/N4 across the languages: the C++ command reader's application fails at its first command (CommandReader::
    execute): the reader stops and says so in its status (commands_stopped), and Python's CommandPublisher then sends
    nothing, send() returns None with the reader's reason (review 3, B2). And the other way: Python's
    CommandSubscriber whose callback raises; ros::CommandSender's commands that went out after the stop are refused
    (stopped, refused_by_reader), and a sender started after the stop sends nothing."""
    from xblick.controller import CommandPublisher, CommandSubscriber
    port = free_port()
    proc, cpp_zid = command_reader(port, extra=("--fail-at", "1"))
    session = open_session(connect=[f"127.0.0.1:{port}"])
    try:
        commands = CommandPublisher(session, "robot", "arms", "base_link")
        assert commands.ready(10.0), commands.status()
        assert commands.send(joints={"j": 0.0}) is not None
        assert "stopped" in lines_until(proc, lambda got: len(got) == 1)[0], "the C++ application failed"
        end = time.monotonic() + 5
        while commands.send(joints={"j": 0.1}) is not None and time.monotonic() < end:
            time.sleep(0.02)
        assert commands.send(joints={"j": 0.2}) is None
        last = commands.status()["last_unsent"]  # bound to that reader (C1 of the fourth review)
        assert f"bound to the reader of session {cpp_zid}" in last and "stopped taking commands" in last, \
            commands.status()
        commands.close()
    finally:
        session.close()
        proc.terminate()
        proc.wait(10)

    port = free_port()
    session = open_session(listen=[f"127.0.0.1:{port}"])

    def fail(command):
        raise RuntimeError("the controller failed")

    reader = CommandSubscriber(session, "robot", "arms", fail)
    status = StatusBeat(session)
    try:
        out = subprocess.run([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--command-send",
                              COMMAND_TOPIC, "--count", "3", "--timeout", "10", "--linger-ms", "500"],
                             capture_output=True, text=True, timeout=60)
        assert out.returncode == 0, out.stderr
        result = json.loads(out.stdout.strip().splitlines()[-1])
        sent = result["sent"]  # 10 ms apart, the status every 20 ms: the stop may come after more than one
        assert 1 <= sent and sent + result["unsent"] == 3, result
        if sent > 1:
            assert result["refused_by_reader"].startswith(f"{sent - 1} stopped (reader session "), result
        assert len(result["start"]) == 16 and result["ignored_statuses"] == 0, result
        with pytest.raises(RuntimeError, match="the controller failed"):
            reader.check()
        out = subprocess.run([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--command-send",
                              COMMAND_TOPIC, "--count", "3", "--timeout", "3"],
                             capture_output=True, text=True, timeout=60)
        result = json.loads(out.stdout.strip().splitlines()[-1])
        assert result["sent"] == 0 and "stopped taking commands" in result["last_unsent"], result
    finally:
        reader.close()
        status.close()
        session.close()


def test_cpp_commands_reach_a_python_reader():
    """ros::CommandSender (probe --command-send) to Python's CommandSubscriber: it follows the clock in Python's
    controller status and sends three commands with counts 1 to 3, all taken."""
    from xblick.controller import CommandSubscriber
    port = free_port()
    session = open_session(listen=[f"127.0.0.1:{port}"])
    got, refusals = [], []
    reader = CommandSubscriber(session, "robot", "arms", got.append, on_refused=refusals.append)
    status = StatusBeat(session)
    try:
        out = subprocess.run([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--command-send",
                              COMMAND_TOPIC, "--count", "3", "--timeout", "10"], capture_output=True, text=True,
                             timeout=60)
        assert out.returncode == 0, out.stderr
        result = json.loads(out.stdout.strip().splitlines()[-1])
        assert result["sent"] == 3 and result["unsent"] == 0 and result["count"] == 3, result
        # decision 131: ros::CommandSender::ready() waited until the Python reader named its gid
        assert result["ready"] is True and result["known_by_reader"] is True, result
        end = time.monotonic() + 5
        while len(got) < 3 and time.monotonic() < end:
            time.sleep(0.01)
        assert len(got) == 3 and refusals == [], (got, refusals)
    finally:
        reader.close()
        status.close()
        session.close()


def test_a_cpp_sender_sends_nothing_to_a_status_without_a_reader_beside_a_tap():
    """Review 3, B1 across the languages: a Python controller status without a command reader gives no clock, and a
    status with a clock whose session announces no subscription to the command topic (a forged or left-over
    status) is no reader either; a tap of the command topic (a recorder) is matched all the same. ros::CommandSender
    sends nothing in both cases (it sent 3 of 3 before)."""
    from xblick.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    port = free_port()
    session = open_session(listen=[f"127.0.0.1:{port}"])
    status = StatusBeat(session)  # no CommandSubscriber in this session
    tap = ros._raw(session).declare_subscriber(
        ros.data_pattern(session.ros.domain, COMMAND_TOPIC, "moveit_msgs/msg/RobotState"), lambda sample: None)
    probe = [tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--command-send", COMMAND_TOPIC, "--count",
             "3", "--timeout", "3"]
    try:
        result = json.loads(subprocess.run(probe, capture_output=True, text=True, timeout=60).stdout.splitlines()[-1])
        assert result["sent"] == 0 and "no clock" in result["last_unsent"], result
        status.close()
        status = None
        forged = session.ros.node.publisher(topics.controller("robot", "arms", topics.STATUS), DiagnosticArray.TYPE)
        stop = threading.Event()

        def beat():
            while not stop.wait(0.02):
                values = [KeyValue(key=k, value=v) for k, v in ros.clock_values(session.ros.zid).items()]
                forged.put(bytes(DiagnosticArray(status=[DiagnosticStatus(name="arms", values=values)]).serialize()))
        thread = threading.Thread(target=beat, daemon=True)
        thread.start()
        result = json.loads(subprocess.run(probe, capture_output=True, text=True, timeout=60).stdout.splitlines()[-1])
        stop.set()
        thread.join()
        forged.close()
        assert result["sent"] == 0 and "no subscription token of session" in result["last_unsent"], result
    finally:
        tap.undeclare()
        if status is not None:
            status.close()
        session.close()


def test_a_cpp_sender_without_a_clock_sends_nothing_and_counts():
    """ros::CommandSender with a matched reader but no controller status (no clock): nothing sent, every command
    counted unsent with the reason; the Python reader takes nothing."""
    from xblick.controller import CommandSubscriber
    port = free_port()
    session = open_session(listen=[f"127.0.0.1:{port}"])
    got = []
    reader = CommandSubscriber(session, "robot", "arms", got.append)
    try:
        out = subprocess.run([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--command-send",
                              COMMAND_TOPIC, "--count", "3", "--timeout", "2"], capture_output=True, text=True,
                             timeout=60)
        assert out.returncode == 0, out.stderr
        result = json.loads(out.stdout.strip().splitlines()[-1])
        assert result["sent"] == 0 and result["unsent"] == 3 and "no clock of a reader" in result["last_unsent"]
        assert sum("command(s) not sent" in line for line in out.stderr.splitlines()) == 1, out.stderr
        assert got == []
    finally:
        reader.close()
        session.close()


def test_captured_command_samples_read_alike_in_both_languages():
    """The bytes of a command sample of each side, captured by a plain Zenoh subscriber, read by the other side's
    rules: Python's check_topic_command and C++'s (via _core.topic_command) agree on the C++ sender's sample and on
    the Python sender's, and both take each for the reader it names."""
    from xblick import session as sessions
    from xblick.controller import CommandPublisher, CommandSubscriber
    port = free_port()
    a = open_session(listen=[f"127.0.0.1:{port}"])
    captured = []
    tap = ros._raw(a).declare_subscriber(f"{ros.of(a).domain}{COMMAND_TOPIC}/**",
                                         lambda s: captured.append((bytes(s.attachment.to_bytes()),
                                                                    sessions.command_clock_ns())))
    reader = CommandSubscriber(a, "robot", "arms", lambda c: None)
    status = StatusBeat(a)
    try:
        out = subprocess.run([tool("xblick-cpp-probe"), "--connect", f"127.0.0.1:{port}", "--command-send",
                              COMMAND_TOPIC, "--count", "1", "--timeout", "10"], capture_output=True, text=True,
                             timeout=60)
        assert json.loads(out.stdout.strip().splitlines()[-1])["sent"] == 1, out
        b = open_session(connect=[f"127.0.0.1:{port}"])
        commands = CommandPublisher(b, "robot", "arms", "base_link")
        assert commands.ready(10.0)
        commands.send(joints={"j": 0.0})
        end = time.monotonic() + 5
        while len(captured) < 2 and time.monotonic() < end:
            time.sleep(0.01)
        assert len(captured) == 2, captured
        me = ros.of(a).zid
        for attachment, now in captured:  # read with the clock of its arrival
            tail = ros.decode_attachment(attachment).tail
            refusal, fields = sessions.check_topic_command(tail, me)
            py = refusal[0] if refusal else (sessions.topic_command_late(fields["deadline_ns"], now) or ("",))[0]
            cpp = _core.topic_command(tail, me, now, sessions.TOPIC_MAX_AHEAD_NS)
            assert py == cpp[0] == "", (tail, py, cpp)
            assert (fields["node"], fields["zid"], fields["deadline_ns"], fields["count"]) == cpp[1:]
            assert fields["start"] == _core.topic_command_start(tail, me) and len(fields["start"]) == 16
            # and both refuse it for another reader alike
            assert sessions.check_topic_command(tail, "0123abcd")[0][0] == _core.topic_command(
                tail, "0123abcd", now, sessions.TOPIC_MAX_AHEAD_NS)[0] == "not_target"
        commands.close()
        b.close()
    finally:
        tap.undeclare()
        reader.close()
        status.close()
        a.close()
