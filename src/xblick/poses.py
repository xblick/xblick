"""Poses at a stamp, from TFMessages on ROS's global ``/tf_static`` and ``/tf`` (spec 9.3, 9.6): a transform between
a camera's frames at an image's stamp, a robot's frames at a depth frame's time.

The simulation stamps a camera's pose with each image; a robot's poses come with its state, at its own rate, so an
image's stamp falls between two of them. :class:`PoseBuffer` gives the pose of the stamp where there is one, else the
pose interpolated between the two around it (translation linearly, rotation along the shorter arc), if they are at
most ``max_gap`` apart; it never extrapolates.

:class:`TransformBuffer` is the lookup for nodes, as tf2's buffer: it keeps every transform of ``/tf_static`` and
``/tf``, of every program. A fixed transform (``/tf_static``, e.g. a fixed camera's pose in the room from ``xblick cam
--pose``) holds at every stamp, a changing one (``/tf``, e.g. a robot's moving camera) is looked up at the stamp as
above, and a chain of both is composed. So a node works alike with a fixed camera and with a moving one:

    transforms = TransformBuffer(session, "test/camera")
    world_from_image = transforms.lookup(topics.WORLD, image.header.frame_id, image.header.stamp.to_ns(), 0.2)
    # 4x4; TransformError (one line naming the frames) if there is none

``CameraPoses`` takes one camera's poses in the world from ``/tf`` (the transforms from the world to its frame or to
a frame that its frame hangs off on ``/tf_static``), ``RobotPoses`` one robot's frames (the messages that link the
world to the robot's map). Both ignore every other program's transforms there.
"""

from __future__ import annotations

import argparse
import threading
import time

import numpy as np
import zenoh

from . import topics
from .camera import StaticTransformSubscriber, TransformSubscriber
from .msg import Header, Point, Pose, Quaternion, TFMessage, Time, Transform, TransformStamped, Vector3

OPTICAL_SUFFIX = "_optical"  # a body frame's optical frame (REP 103): <body>_optical
# the optical frame (x right, y down, z forward) in the body frame (x forward, y left, z up), REP 103
BODY_FROM_OPTICAL = np.array([[0.0, 0.0, 1.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
POSE_EXAMPLE = "0 0 1.5 0 10 0"  # a webcam on a monitor: 1.5 m high, looking 10 degrees down


def rotation_from_quaternion(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quaternion_from_rotation(r: np.ndarray) -> tuple[float, float, float, float]:
    """(x, y, z, w) of a rotation matrix, w >= 0 (Shepperd's method: the largest of w, x, y, z first)."""
    trace = np.trace(r)
    k = int(np.argmax([trace, r[0, 0], r[1, 1], r[2, 2]]))
    if k == 0:
        s = 2.0 * np.sqrt(1.0 + trace)
        q = (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s, s / 4.0
    elif k == 1:
        s = 2.0 * np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        q = s / 4.0, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s, (r[2, 1] - r[1, 2]) / s
    elif k == 2:
        s = 2.0 * np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        q = (r[0, 1] + r[1, 0]) / s, s / 4.0, (r[1, 2] + r[2, 1]) / s, (r[0, 2] - r[2, 0]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        q = (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, s / 4.0, (r[1, 0] - r[0, 1]) / s
    q = np.array(q) if q[3] >= 0 else -np.array(q)
    return tuple(float(v) for v in q)


def matrix_of(t: TransformStamped) -> np.ndarray:
    """The 4x4 pose of a TransformStamped's child frame in its parent frame."""
    q, p = t.transform.rotation, t.transform.translation
    out = np.eye(4)
    out[:3, :3] = rotation_from_quaternion(q.x, q.y, q.z, q.w)
    out[:3, 3] = (p.x, p.y, p.z)
    return out


def transform_of(matrix: np.ndarray) -> Transform:
    """A 4x4 pose as a geometry_msgs/Transform (for a TransformStamped)."""
    x, y, z, w = quaternion_from_rotation(matrix[:3, :3])
    return Transform(Vector3(*map(float, matrix[:3, 3])), Quaternion(x, y, z, w))


def pose_of(matrix: np.ndarray) -> Pose:
    """A 4x4 pose as a geometry_msgs/Pose (e.g. a Detection3D's box centre)."""
    x, y, z, w = quaternion_from_rotation(matrix[:3, :3])
    return Pose(Point(*map(float, matrix[:3, 3])), Quaternion(x, y, z, w))


def interpolate(a: np.ndarray, b: np.ndarray, s: float) -> np.ndarray:
    """The pose a share ``s`` (0..1) of the way from ``a`` to ``b`` (4x4 each, or stacks of them): translation
    linearly, rotation along the shorter arc (slerp)."""
    if a.ndim == 3:
        return np.stack([interpolate(x, y, s) for x, y in zip(a, b, strict=True)])
    qa, qb = np.array(quaternion_from_rotation(a[:3, :3])), np.array(quaternion_from_rotation(b[:3, :3]))
    if np.dot(qa, qb) < 0.0:
        qb = -qb
    angle = np.arccos(np.clip(np.dot(qa, qb), -1.0, 1.0))
    q = qa + s * (qb - qa) if angle < 1e-6 else (np.sin((1 - s) * angle) * qa + np.sin(s * angle) * qb) / np.sin(angle)
    q /= np.linalg.norm(q)
    out = np.eye(4)
    out[:3, :3] = rotation_from_quaternion(*q)
    out[:3, 3] = a[:3, 3] + s * (b[:3, 3] - a[:3, 3])
    return out


class PoseBuffer:
    """Poses (4x4, or stacks of them) by stamp, the newest ``keep``; looked up at a stamp: exact, or interpolated
    between the neighbours if at most ``max_gap`` seconds apart."""

    def __init__(self, keep: int = 600, max_gap: float = 0.1):
        self.values: dict[int, np.ndarray] = {}
        self.keep = keep
        self.max_gap_ns = max_gap * 1e9
        self._lock = threading.Lock()

    def add(self, stamp_ns: int, value: np.ndarray):
        with self._lock:
            self.values[stamp_ns] = value
            while len(self.values) > self.keep:
                self.values.pop(next(iter(self.values)))

    def at(self, stamp_ns: int) -> tuple[np.ndarray | None, bool]:
        """(pose or None, final): final is False while a later pose may still make it available."""
        with self._lock:
            if stamp_ns in self.values:
                return self.values[stamp_ns], True
            before = max((t for t in self.values if t < stamp_ns), default=None)
            after = min((t for t in self.values if t > stamp_ns), default=None)
            if after is None:
                return None, False
            if before is None or after - before > self.max_gap_ns:
                return None, True
            a, b = self.values[before], self.values[after]
        return interpolate(a, b, (stamp_ns - before) / (after - before)), True

    def wait(self, stamp_ns: int, seconds: float) -> np.ndarray | None:
        """The pose at this stamp, waiting up to ``seconds`` for the poses around it; None if they do not come or are
        too far apart."""
        end = time.monotonic() + seconds
        while True:
            value, final = self.at(stamp_ns)
            if final or time.monotonic() >= end:
                return value
            time.sleep(0.003)


class CameraPoses:
    """A camera's poses in the world. On ROS's ``/tf`` (the default): the transforms from the world to ``frame`` or to
    a frame that ``frame`` hangs off on ``/tf_static`` (its body frame for its optical one), and no other; ``frame`` is
    then needed (a camera's images name it, Frame.header.frame_id). On another topic of the same messages, ``key``
    (e.g. xblick-vslam's ``<camera>/vslam/tf``, which carries this camera's poses only): every transform whose parent is
    the world. ``frame`` is then the child frame they are of, after the first."""

    def __init__(self, session: zenoh.Session, camera: str, key: str | None = None, max_gap: float = 0.1,
                 frame: str | None = None):
        self.camera = topics.check_name(camera)
        self.buffer = PoseBuffer(600, max_gap)
        self.frame: str | None = frame
        self._own_topic = key is not None and key.strip("/") != topics.TF
        if not self._own_topic and frame is None:
            raise ValueError(f"CameraPoses of {camera}: on /tf, the frame of the camera is needed (frame=, the images' "
                             "frame_id): /tf carries the transforms of every program")
        self._lock = threading.Lock()
        self._parents: dict[str, str] = {}  # child -> parent on /tf_static: the chain from ``frame`` up
        self._static = (StaticTransformSubscriber(session, self.camera, self._on_static) if not self._own_topic
                        else None)
        self._subscriber = _TfSubscriber(session, key or topics.tf(), self._on_message)

    def _on_static(self, message: TFMessage):
        with self._lock:
            for t in message.transforms:
                self._parents[t.child_frame_id] = t.header.frame_id

    def _own(self) -> set[str]:
        """``frame`` and the frames it hangs off on /tf_static."""
        with self._lock:
            own, frame = set(), self.frame
            while frame is not None and frame not in own:
                own.add(frame)
                frame = self._parents.get(frame)
            return own

    def _on_message(self, message: TFMessage):
        own = None if self._own_topic else self._own()
        for t in message.transforms:
            if t.header.frame_id != topics.WORLD or (own is not None and t.child_frame_id not in own):
                continue
            if self._own_topic:
                self.frame = t.child_frame_id
            self.buffer.add(t.header.stamp.to_ns(), matrix_of(t))

    def wait(self, stamp_ns: int, seconds: float) -> np.ndarray | None:
        self._subscriber.check()
        if self._static is not None:
            self._static.check()
        return self.buffer.wait(stamp_ns, seconds)

    def close(self):
        self._subscriber.close()
        if self._static is not None:
            self._static.close()


class RobotPoses:
    """A robot's frames in the world from ROS's ``/tf`` (topics.py: world -> map -> odom -> root, the robot's frames
    relative to the root): the messages with the transform from the world to the map, which a RobotStatePublisher
    sends (RobotStatePublisher.tf), and no other program's; per message the world pose of every frame in it; ``frames``
    their names, those of its first message. A later message of the robot with other frames is an error."""

    def __init__(self, session: zenoh.Session, robot: str, max_gap: float = 0.1):
        self.robot = topics.check_name(robot)
        self.frames: list[str] | None = None
        self.buffer = PoseBuffer(200, max_gap)
        self._subscriber = _TfSubscriber(session, topics.tf(self.robot), self._on_message)

    @staticmethod
    def _of_a_robot(message: TFMessage) -> bool:
        return any(t.header.frame_id == topics.WORLD and t.child_frame_id == topics.MAP for t in message.transforms)

    def _on_message(self, message: TFMessage):
        if not self._of_a_robot(message):
            return  # another program's transforms on /tf (a camera's pose, a world's bodies)
        links = {t.child_frame_id: (t.header.frame_id, matrix_of(t)) for t in message.transforms}
        world_from = {topics.WORLD: np.eye(4)}

        def resolve(frame: str) -> np.ndarray:
            if frame not in world_from:
                if frame not in links:
                    raise ValueError(f"{self.robot} on /tf: frame {frame} is not linked to {topics.WORLD}")
                parent, pose = links[frame]
                world_from[frame] = resolve(parent) @ pose
            return world_from[frame]

        names = [t.child_frame_id for t in message.transforms]
        if self.frames is None:
            self.frames = names
        elif names != self.frames:
            raise ValueError(f"{self.robot} on /tf: the frames changed ({self.frames} before, now {names})")
        self.buffer.add(message.transforms[0].header.stamp.to_ns(), np.stack([resolve(n) for n in names]))

    def wait(self, stamp_ns: int, seconds: float) -> dict[str, np.ndarray] | None:
        """Every frame's pose in the world at this stamp; None as :meth:`PoseBuffer.wait`."""
        self._subscriber.check()
        stack = self.buffer.wait(stamp_ns, seconds)
        return None if stack is None else dict(zip(self.frames, stack, strict=True))

    def close(self):
        self._subscriber.close()


class TransformError(LookupError):
    """No transform between two frames at a stamp: a frame no transform names, frames that are not connected, or no
    changing pose at the stamp. The message is one line naming the frames and the topics."""


class TransformBuffer:
    """The transforms of ROS's ``/tf_static`` (a late reader gets them from the publishers' caches) and ``/tf`` (or
    ``tf_key``, a topic of the same messages, e.g. xblick-vslam's ``<camera>/vslam/tf``), of every program, looked up
    as tf2's buffer (spec 9.3). A transform on ``/tf_static`` holds at every stamp. A changing one is kept per child
    frame in a :class:`PoseBuffer`: exact at its stamps, interpolated between two at most ``max_gap`` seconds apart,
    never extrapolated. :meth:`lookup` composes the chain between two frames. A child frame has one parent; a frame on
    both topics, or one whose parent changes, is an error (raised by :meth:`check` and :meth:`lookup`). ``camera``
    names the camera in the messages of errors (and no topic)."""

    def __init__(self, session: zenoh.Session, camera: str, tf_key: str | None = None, max_gap: float = 0.1,
                 static_timeout: float = 10.0):
        self.camera = topics.check_name(camera)
        self.static_key = topics.tf_static()
        self.tf_key = topics.tf() if not tf_key or tf_key.strip("/") == topics.TF else topics.topic(tf_key)
        self.max_gap = max_gap
        self._static: dict[str, tuple[str, np.ndarray]] = {}  # child -> (parent, parent_from_child)
        self._moving: dict[str, tuple[str, PoseBuffer]] = {}  # child -> (parent, its poses by stamp)
        self._lock = threading.Lock()
        self._static_subscriber = StaticTransformSubscriber(session, self.camera, self._on_static, static_timeout)
        self._subscriber = _TfSubscriber(session, self.tf_key, self._on_tf)

    def _on_static(self, message: TFMessage):
        with self._lock:
            for t in message.transforms:
                self._link(self._static, t, self.static_key)
                self._static[t.child_frame_id] = (t.header.frame_id, matrix_of(t))

    def _on_tf(self, message: TFMessage):
        with self._lock:
            for t in message.transforms:
                self._link(self._moving, t, self.tf_key)
                if t.child_frame_id not in self._moving:
                    self._moving[t.child_frame_id] = (t.header.frame_id, PoseBuffer(600, self.max_gap))
                self._moving[t.child_frame_id][1].add(t.header.stamp.to_ns(), matrix_of(t))

    def _link(self, links: dict, t: TransformStamped, key: str):
        """Checks a transform against the links known: one parent per child, each child on one of the topics."""
        child, parent = t.child_frame_id, t.header.frame_id
        other = self._moving if links is self._static else self._static
        if child in other:
            raise ValueError(f"{key}: frame {child!r} is on both {self.static_key} and {self.tf_key}")
        if child in links and links[child][0] != parent:
            raise ValueError(f"{key}: frame {child!r} had the parent {links[child][0]!r}, now {parent!r}")

    def _from_root(self, frame: str, stamp_ns: int):
        """(root frame, root_from_frame) at the stamp; or (None, reason, final) for a changing link without a pose."""
        pose, seen = np.eye(4), {frame}
        while True:
            if frame in self._static:
                parent, step = self._static[frame]
            elif frame in self._moving:
                parent, buffer = self._moving[frame]
                step, final = buffer.at(stamp_ns)
                if step is None:
                    why = ("the poses around it are more than " f"{self.max_gap:g} s apart, or it is before the first"
                           if final else "none at or after it yet (never extrapolated)")
                    return None, f"{self.tf_key}: no pose of {frame!r} in {parent!r} at stamp {stamp_ns}: {why}", final
            else:
                return frame, pose
            if parent in seen:
                raise TransformError(f"{self.camera}: the transforms form a cycle through {parent!r}")
            seen.add(parent)
            pose, frame = step @ pose, parent

    def _try(self, target: str, source: str, stamp_ns: int):
        """(target_from_source, None, True), or (None, reason, final)."""
        with self._lock:
            ends = [self._from_root(f, stamp_ns) for f in (source, target)]
            known = set(self._static) | set(self._moving) | {p for p, _ in self._static.values()} | {
                p for p, _ in self._moving.values()}
        for end in ends:
            if end[0] is None:
                return end
        (source_root, root_from_source), (target_root, root_from_target) = ends
        if source_root != target_root:
            unknown = [f for f in (source, target) if f not in known]
            why = (f"no transform names {' or '.join(repr(f) for f in unknown)}" if unknown
                   else f"{source!r} leads to {source_root!r}, {target!r} to {target_root!r}")
            return None, (f"no transform from {source!r} to {target!r} on {self.static_key} and {self.tf_key}: "
                          f"{why}"), False
        return np.linalg.inv(root_from_target) @ root_from_source, None, True

    def lookup(self, target: str, source: str, stamp_ns: int, timeout: float) -> np.ndarray:
        """The 4x4 pose of frame ``source`` in frame ``target`` at the stamp (``target_from_source``: p_target =
        T p_source), waiting up to ``timeout`` seconds for the transforms to come. TransformError if there is none:
        at once for a stamp between two poses too far apart or before the first, else after the timeout."""
        self.check()
        end = time.monotonic() + timeout
        while True:
            pose, why, final = self._try(target, source, stamp_ns)
            if pose is not None:
                return pose
            if final or time.monotonic() >= end:
                raise TransformError(why)
            time.sleep(0.003)

    def check(self):
        self._static_subscriber.check()
        self._subscriber.check()

    def close(self):
        self._subscriber.close()
        self._static_subscriber.close()


def pose_from(x: float, y: float, z: float, yaw: float, pitch: float, roll: float) -> np.ndarray:
    """The 4x4 pose of a position (metres) and an orientation (degrees) as ROS's roll-pitch-yaw: rotated by yaw about
    z, then pitch about the new y, then roll about the new x. For a body frame (x forward, y left, z up) a positive
    pitch looks down."""
    a, b, c = np.radians([yaw, pitch, roll])
    rz = np.array([[np.cos(a), -np.sin(a), 0.0], [np.sin(a), np.cos(a), 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[np.cos(b), 0.0, np.sin(b)], [0.0, 1.0, 0.0], [-np.sin(b), 0.0, np.cos(b)]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, np.cos(c), -np.sin(c)], [0.0, np.sin(c), np.cos(c)]])
    out = np.eye(4)
    out[:3, :3] = rz @ ry @ rx
    out[:3, 3] = (x, y, z)
    return out


def fixed_camera_transforms(body_frame: str, world_from_body: np.ndarray, stamp_ns: int) -> list[TransformStamped]:
    """A fixed camera's transforms for its ``tf_static``: its body frame in ``world``, and its optical frame
    (``<body_frame>_optical``, the images' frame) in the body frame."""
    header = Header(Time.from_ns(stamp_ns), topics.WORLD)
    return [TransformStamped(header, body_frame, transform_of(world_from_body)),
            TransformStamped(Header(Time.from_ns(stamp_ns), body_frame), body_frame + OPTICAL_SUFFIX,
                             transform_of(BODY_FROM_OPTICAL))]


def add_pose_argument(parser: argparse.ArgumentParser, frame_option: str = "--frame-id"):
    """``--pose X Y Z YAW PITCH ROLL``: a camera's fixed pose in the room (``fixed_camera_transforms``)."""
    parser.add_argument(
        "--pose", type=float, nargs=6, default=None, metavar=("X", "Y", "Z", "YAW", "PITCH", "ROLL"),
        help="the camera's fixed pose in the room: its body frame (x forward, y left, z up) in the frame world, X Y Z "
             "in metres, YAW PITCH ROLL in degrees (a positive pitch looks down). Published once on "
             f"ROS's /tf_static and kept for later readers, with the step to the optical frame: the images "
             f"are then in <{frame_option.lstrip('-')}>{OPTICAL_SUFFIX}. Nodes that need the camera's pose in the "
             "room (xblick-boxer, collect_views) look it up there. Example, a webcam on a monitor 1.5 m high, looking "
             f"slightly down: --pose {POSE_EXAMPLE} (default: no pose)")


class _TfSubscriber(TransformSubscriber):
    """TransformSubscriber on any topic of TFMessages (``/tf`` for ``tf``, else ``/<key>``)."""

    def __init__(self, session, key: str, callback):
        from . import ros
        self.key = ros.TF_TOPIC if key.strip("/") == topics.TF else topics.topic(key)
        self._callback = callback
        self._error: BaseException | None = None
        self._subscriber = ros.of(session).node.subscriber(self.key, TFMessage.TYPE, self._take,
                                                           ros.TF_QOS if self.key == ros.TF_TOPIC else ros.STREAM_QOS)
