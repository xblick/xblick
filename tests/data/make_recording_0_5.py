"""Makes tests/data/recording_0_5.mcap with xblick 0.5.19: a small recording of 0.5's keys for the play mapping of
0.6 (docs/project/one-wire-format-spec.md, section 15.1; tests/test_recording.py plays it).

Run it with a Python that has xblick 0.5.19 with [record] (not this tree's xblick), from any directory:

    <venv of 0.5.19>/bin/python tests/data/make_recording_0_5.py tests/data/recording_0_5.mcap

It records 3 frames of: a colour stream (JPEG) with camera_info, a 16-bit depth stream (RVL) with camera_info, the
camera's tf_static and tf, its diagnostics, a cloud on a ray table (cloud and cloud/compressed), a vision node's
Detection3DArray, a simulated world's clock and events, and a robot's joint states and its command (a command
channel, which plays only when named)."""

import shutil
import socket
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

import xblick
from xblick import recording
from xblick.camera import CameraPublisher, StaticTransformPublisher, TransformPublisher
from xblick.codecs import RVL
from xblick.detections import DetectionPublisher
from xblick.diagnostics import DiagnosticsPublisher
from xblick.msg import (BoundingBox3D, CameraInfo, Detection3D, Detection3DArray, Header, JointState,
                        ObjectHypothesis, ObjectHypothesisWithPose, Point, Pose, Quaternion, Time, Transform,
                        TransformStamped, Vector3)
from xblick.points import XYZRGB, PointCloudPublisher, points_dtype
from xblick.session import open_session
from xblick.sim import SimPublisher

CAMERA, ROBOT, WORLD = "rec05/camera", "rec05/robot", "rec05/sim"
W, H, FRAMES = 32, 24, 3


def stamped(parent: str, child: str, x: float, stamp_ns: int) -> TransformStamped:
    return TransformStamped(Header(Time.from_ns(stamp_ns), parent), child,
                            Transform(Vector3(x, 0.0, 0.0), Quaternion(0.0, 0.0, 0.0, 1.0)))


def rays() -> np.ndarray:
    y, x = np.mgrid[0:H, 0:W].astype(np.float32)
    return np.stack([(x - W / 2) / 30, (y - H / 2) / 30, np.ones_like(x)], -1)


def cloud(k: int) -> np.ndarray:
    points = np.zeros((H, W), points_dtype(*XYZRGB))
    z = np.full((H, W), 1.0 + 0.1 * k, np.float32)
    r = rays()
    points["x"], points["y"], points["z"] = r[..., 0] * z, r[..., 1] * z, z
    return points


def main(out: Path):
    assert xblick.__version__.startswith("0.5."), f"xblick {xblick.__version__}: run this with xblick 0.5"
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    a = open_session(listen=[f"127.0.0.1:{port}"])
    b = open_session(connect=[f"127.0.0.1:{port}"])
    info = CameraInfo.pinhole(W, H, 30.0, 30.0, (W - 1) / 2, (H - 1) / 2, frame_id="cam_optical")
    color = CameraPublisher(a, f"{CAMERA}/color", encoding="rgb8", frame_id="cam_optical", camera_info=info,
                            source="rec05")
    depth = CameraPublisher(a, f"{CAMERA}/depth", encoding="16UC1", frame_id="cam_optical", camera_info=info,
                            codec=RVL, source="rec05")
    static = StaticTransformPublisher(a, CAMERA, [stamped("world", "cam", 1.0, 0),
                                                  stamped("cam", "cam_optical", 0.0, 0)])
    moving = TransformPublisher(a, CAMERA)
    diagnostics = DiagnosticsPublisher(a, CAMERA, "rec05_camera")
    points = PointCloudPublisher(a, f"{CAMERA}/points", fields=XYZRGB[0], point_step=16, frame_id="cam_optical",
                                 rays=rays(), color_codec="png", source="rec05")
    boxes = DetectionPublisher(a, f"{CAMERA}/boxer/boxes_3d", Detection3DArray)
    sim = SimPublisher(a, ROBOT, world=WORLD, control_hz=None, state_hz=None)
    keys = [f"{CAMERA}/color/image_raw/compressed", f"{CAMERA}/color/camera_info",
            f"{CAMERA}/depth/image_raw/compressed", f"{CAMERA}/depth/camera_info", f"{CAMERA}/tf_static",
            f"{CAMERA}/tf", f"{CAMERA}/diagnostics", f"{CAMERA}/points/cloud", f"{CAMERA}/points/cloud/compressed",
            f"{CAMERA}/boxer/boxes_3d", f"{WORLD}/clock", f"{WORLD}/events", f"{ROBOT}/joint_states",
            f"{ROBOT}/command/joints"]
    work = Path(tempfile.mkdtemp())
    recorder = recording.Recorder(b, work, name="rec05", split=0, look_every=0.5)
    try:
        recorder.record(keys=keys)
        end = time.monotonic() + 15
        while not (color.subscribed and depth.subscribed and points.subscribed) and time.monotonic() < end:
            time.sleep(0.05)
        time.sleep(1.0)
        for k in range(FRAMES):
            stamp = 1_700_000_000_000_000_000 + k * 100_000_000
            y, x = np.mgrid[0:H, 0:W]
            color.publish(np.stack([(x + 2 * y + 3 * c + k) & 0xFF for c in range(3)], -1).astype(np.uint8),
                          stamp_ns=stamp)
            depth.publish(((7 * x + 13 * y + 5 * k + 800) & 0xFFFF).astype(np.uint16), stamp_ns=stamp)
            moving.publish([stamped("cam", "cam_moving", 0.1 * k, stamp)])
            diagnostics.publish(DiagnosticsPublisher.OK, f"frame {k}", {"frames": k})
            points.publish(cloud(k), stamp_ns=stamp)
            box = Detection3D(Header(Time.from_ns(stamp), "cam_optical"),
                              [ObjectHypothesisWithPose(ObjectHypothesis("mug", 0.9))],
                              BoundingBox3D(Pose(Point(0.0, 0.0, 1.0 + k), Quaternion(0.0, 0.0, 0.0, 1.0)),
                                            Vector3(0.1, 0.1, 0.1)), str(k))
            boxes.publish(Detection3DArray(Header(Time.from_ns(stamp), "cam_optical"), [box]))
            sim.clock(stamp)
            sim.event(stamp, "step", k=k)
            sim.joint_states(JointState(Header(Time.from_ns(stamp), ""), ["j1"], [0.1 * k], [], []))
            sim.command_joints(JointState(Header(Time.from_ns(stamp), ""), ["j1"], [0.2 * k], [], []))
            time.sleep(0.15)
        time.sleep(1.0)
        recorder.stop()
        (path,) = recorder.files
        shutil.copyfile(path, out)
        print(f"{out}: {out.stat().st_size} bytes, xblick {xblick.__version__}")
    finally:
        recorder.close()
        for c in (color, depth, static, moving, diagnostics, points, boxes, sim):
            c.close()
        b.close()
        a.close()
        shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve())
