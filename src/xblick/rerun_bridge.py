"""Camera streams in the Rerun viewer (rerun.io, open source): ``xblick rerun``.

Each stream's ``image_raw/compressed`` goes to the viewer on the timeline ``capture`` (the frame's header stamp), at
the entity of the stream's base, e.g. ``test/camera/color``: a JPEG or 8-bit PNG as it is (not decoded and
encoded again); 16-bit images decoded, ``16UC1`` as a depth image in millimetres (REP 118: in 3D views a point cloud),
``mono16`` (infrared) as a grey image. Its ``camera_info`` becomes a pinhole camera at the same entity (logged when it
changes), so the image also shows in 3D views.

What it shows is its selection: the streams named as arguments and the topics named by the options (``--points``,
``--detections``, ``--segmentation``, ``--trajectory``, ``--bodies``, ``--imu``, ``--diagnostics``), nothing else,
but the transforms of their cameras (below). Without a selection it shows everything it finds (below).

Body tracking results (``--bodies``) on ``<camera>/bodies`` (JSON of xblick-azure-kinect's ``xblick-k4abt``, model
``K4ABT_BODY_32``; ``<camera>`` = a stream's base without its last part) or ``<camera>/<node>/bodies`` (the same
JSON from a node, xblick-gem-x's ``gem_x``) are drawn as skeletons at that topic's entity, each in its own frame, in
3D and projected into the image of every bridged stream of that camera whose frame the camera's transforms relate to
the bodies' ``frame_id`` (or that is the same frame). The bodies' publisher is reached like every other program,
through the PCs' Zenoh routers (docs/concepts/sessions.md, "Zenoh routers").

A camera's IMU (``--imu <camera>/imu``) goes to time series (linear acceleration in m/s^2, angular velocity in rad/s,
x y z each), its diagnostics (``--diagnostics <camera>/diagnostics``) to a text log (each publisher's level and
message) and time series (their numeric values), at ``<camera>/imu`` and ``<camera>/diagnostics/<publisher>``.

The layout (``--layout-after``, 2 s): the bridge sends the viewer its layout once, that long after the start, made
from what arrived by then: a 3D view, a 2D view per stream (colour before depth and IR) with the results that are
drawn over it, and below them tabs of the classifications, IMU, diagnostics, rates and ages. Until then the viewer
arranges the data itself. What is added or first arrives later goes only into the viewer's data (its streams panel),
so that nothing the user arranged is rearranged.

The selection is a set of live parameters of the bridge's node ``xblick/<name>`` (``--name``, default ``rerun``),
named as the options: ``streams``, ``points``, ``detections``, ``segmentation``, ``trajectory``, ``bodies``, ``imu``,
``diagnostics``, ``no_transforms`` (string arrays). A set (``xblick param --node xblick/rerun --set
bodies:='[test/camera/bodies]'``, the terminal interface's Rerun tab) makes that part of the selection exactly the
given topics at once: a new one is subscribed to, a removed one is not any more, and what the viewer has of it stays
there. ``drawn_over`` (read-only) names each result drawn over images and over which. Started without a selection,
the parameters are read-only.

Point cloud streams (``clouds``, e.g. ``test/camera/points`` of xblick-points) go to the viewer as
coloured 3D points at the stream's entity, placed by the cloud's frame like a camera stream, at most ``cloud_rate``
clouds per second (a viewer keeps everything it was sent; 30 clouds of 6 MB a second fill its memory fast). On the
publisher's host they come from shared memory (the bridge needs the points themselves, so a compressed cloud would
only cost an encoding and a decoding); elsewhere compressed (``cloud/compressed``, points.py) where the publisher has
rays, and as sensor_msgs/PointCloud2, the whole cloud each time, where it has none, which a network link may not carry.
A node's cloud (``<camera>/<node>/<name>``, e.g. xblick-tapnext's ``test/camera/tapnext/tracks``) belongs
to that camera; with an ``object_id`` field its points are coloured by it, and with ``u, v`` (pixels of the image of
the cloud's frame) its points are also drawn in the 2D view of the bridged stream of that frame, at
``<stream>/<node>/<name>``, as 2D detections are (only those with ``visible`` 1, where the cloud has that field).

Results of vision nodes (``detections``, keys ``<camera>/<node>/<name>`` of vision_msgs, e.g.
``test/camera/boxer/boxes_3d``): a Detection3DArray as 3D boxes at that key's entity, placed by its header's
frame like a stream (3D views; and projected into the 2D views of that camera's streams, as bodies are: the object
poses of xblick-foundationpose and xblick-nemo over the images); a Detection2DArray as rectangles (rotated by
their theta) in the image of the bridged stream of that camera whose frame is the header's (its 2D view), at
``<stream>/<node>/<name>``, and only once that stream's camera_info has told its frame. Each box is labelled with
its best hypothesis (``class_id score``) and its tracking id, and coloured by its class; an empty message clears them.
A Classification (classes without a place, e.g. xblick-vjepa2's actions of a clip) as a line of a text log at that
key's entity, its hypotheses best first (``class_id score``), the layout getting a view of it once it arrives.

Label images (``segmentations``, image streams ``<camera>/<node>/<name>`` of mono8 or mono16 whose pixels are ids,
0 for none, e.g. xblick-sam3's ``test/camera/sam3/instances``): a segmentation image (a colour per id,
drawn over the image) in the 2D view of the bridged stream of that camera whose frame is the label image's
(its header's), at ``<stream>/<node>/<name>``, like 2D detections; the ids of an instance image are those of the
node's detections of the same stamp.

Of what it bridges, per topic on the capture timeline: the age at send (stamps.py: from the capture to the put of the
sample, on the publisher's clock alone) in ms at ``ages/<topic>``, the age at receive (from the capture to its
arrival here, which needs synchronised clocks across PCs) in ms at ``ages_received/<topic>``, and the rate (samples
arriving here a second, over the last second) in Hz at ``rates/<topic>``; the newest of each, with the samples a
second the publisher sent that never arrived (gaps in the attachment's seq), as a Markdown table at ``ages_now``
(about once a second). ``ages=False`` (``--no-ages``) leaves all of them out.

``xblick rerun`` without a selection bridges everything that answers ``**/info``: image and point cloud streams,
label images (their info record says ``labels``) and detections (kind ``detections``), and of each of their cameras
the bodies (``<camera>/bodies``, ``<camera>/*/bodies``), IMU and diagnostics; in a session in ROS 2 also the cameras
that exist only as ROS topics (ros.camera_streams: image topics, PointCloud2 topics; never the ROS copies of our
programs' streams); and looks again every ``--report`` seconds, so that a node started later appears too (in the
viewer's data).

A ROS topic (a leading ``/``, e.g. ``/resize/image``, ``/velodyne_points``) is a stream or a point cloud stream of
the selection as well, at the entity of its name. An image topic is read as ImageSubscriber reads it with ``auto``
(the topic, else image_transport's ``<topic>/compressed``, else its ``<topic>/compressedDepth``), decoded, with the
camera_info beside it (ROS's convention) as its pinhole; 16UC1 as depth in millimetres, 32FC1 as depth in metres.
A ROS camera has no transforms here (ROS's are on its global ``/tf`` and ``/tf_static``, which the bridge does not
read), no bodies, IMU or diagnostics: its streams are drawn at their own entity's origin.

A camera's transforms come with its streams and results (``--no-transforms <camera>`` leaves them out). Its fixed
transforms on ``<camera>/tf_static`` (tf2_msgs/TFMessage, e.g. the Azure Kinect's depth camera ->
colour camera) place its streams and its bodies: each at its frame's pose relative to the root of the camera's
transform tree, which is the camera's entity. Without them, or for a frame they do not name, a stream is drawn at
the camera's origin. Everything is drawn in camera axes (x right, y down, z forward: the scene's up is -y), unless a
camera's pose in the world comes on ROS's ``/tf`` (a transform from ``world`` to a frame of the camera, its streams'
or one they hang off on ``/tf_static``, e.g. from the simulation; /tf's other transforms, a robot's or another
camera's, are left out): then that camera's entity moves through the world with it, the root of its transform tree placed
where the pose of the named frame puts it, on the capture timeline, and the scene's up is the world's z. A fixed
camera's pose in the world on its ``tf_static`` (``xblick cam --pose``) makes ``world`` the root of its tree: its
streams sit at their poses in the world, z up.

A node's poses of a camera in the world (``trajectories``, any key of tf2_msgs/TFMessage with parent frame ``world``,
e.g. xblick-vslam's ``test/camera/vslam/tf``) go to the entity ``trajectories/<key>``, outside the moving camera: its
path so far as a line, and ``pose`` with axes at the newest pose. ``<camera>/tf`` (``camera_path``, the terminal
interface's "tf (path)") is the camera's own path, to compare with: ROS's ``/tf``, of it only the transforms from the
world to the camera's frames (its info records' and streams' frames and those they hang off on ``/tf_static``).

The viewer has no way to tell the bridge which streams it shows: the bridge subscribes to every stream it bridges for
as long as it is in the selection, and their publishers render and encode for it all that time (a publisher that
renders only while somebody subscribes, like the teleoperation server's head camera, renders while the bridge shows
it). Needs the extra ``rerun``.
"""

from __future__ import annotations

import collections
import colorsys
import dataclasses
import json
import os
import shutil
import sys
import threading
import time
import zlib
from collections import Counter
from functools import partial
from pathlib import Path

import numpy as np
import zenoh

from . import ros, topics
from . import stamps
from .camera import (ImageSubscriber, ProtocolError, StaticTransformSubscriber, TransformSubscriber, _check_encoding,
                     find_streams, parse_attachment, sample_reader)
from .codecs import JPEG, decompress, parse_format
from .encodings import EncodingError
from .detections import DetectionSubscriber
from .msg import (CameraInfo, Classification, CompressedImage, Detection2DArray, DiagnosticArray, DiagnosticStatus, Imu,
                  TFMessage)
from .points import PointCloudSubscriber, unpack_rgb
from .poses import _TfSubscriber, rotation_from_quaternion
from .session import close_at_exit, forget_at_exit


def rotation_of(q) -> np.ndarray:
    """The rotation of a geometry_msgs/Quaternion."""
    return rotation_from_quaternion(q.x, q.y, q.z, q.w)

_MEDIA_TYPES = {JPEG: "image/jpeg", "png": "image/png"}
_SIXTEEN_BIT = ("mono16", "16UC1")
# a decoded frame's encoding (a ROS camera's, _log_frame) -> Rerun's colour model; depth -> its meter
_FRAME_COLOR_MODELS = {"rgb8": "RGB", "bgr8": "BGR", "rgba8": "RGBA", "bgra8": "BGRA", "mono8": "L", "8UC1": "L",
                       "mono16": "L"}
_DEPTH_METERS = {"16UC1": 1000.0, "32FC1": 1.0}
TIMELINE = "capture"
BODIES = "bodies"
BODIES_VERSION = 1  # xblick-azure-kinect's kBodiesVersion
FRUSTUM_M = 0.15  # a camera's image in 3D views this far in front of it (Rerun's default covered the scene)

# joint -> parent joint, in the SDK's joint order (Azure Kinect Body Tracking SDK, k4abt_joint_id_t and its documented
# joint hierarchy)
K4ABT_BODY_32 = {
    "Pelvis": None, "SpineNaval": "Pelvis", "SpineChest": "SpineNaval", "Neck": "SpineChest",
    "ClavicleLeft": "SpineChest", "ShoulderLeft": "ClavicleLeft", "ElbowLeft": "ShoulderLeft",
    "WristLeft": "ElbowLeft", "HandLeft": "WristLeft", "HandtipLeft": "HandLeft", "ThumbLeft": "WristLeft",
    "ClavicleRight": "SpineChest", "ShoulderRight": "ClavicleRight", "ElbowRight": "ShoulderRight",
    "WristRight": "ElbowRight", "HandRight": "WristRight", "HandtipRight": "HandRight", "ThumbRight": "WristRight",
    "HipLeft": "Pelvis", "KneeLeft": "HipLeft", "AnkleLeft": "KneeLeft", "FootLeft": "AnkleLeft",
    "HipRight": "Pelvis", "KneeRight": "HipRight", "AnkleRight": "KneeRight", "FootRight": "AnkleRight",
    "Head": "Neck", "Nose": "Head", "EyeLeft": "Head", "EarLeft": "Head", "EyeRight": "Head", "EarRight": "Head",
}
SKELETONS = {"K4ABT_BODY_32": K4ABT_BODY_32}


def import_rerun():
    """The rerun module, or a message on how to install it."""
    try:
        import rerun
    except ModuleNotFoundError as error:
        if error.name != "rerun":
            raise
        from .extras import missing_extra

        raise SystemExit(missing_extra("xblick rerun needs the Rerun SDK", "rerun")) from error
    return rerun


def viewer_executable() -> str:
    """The Rerun viewer to spawn: rerun-sdk's ``rerun`` next to this Python (a venv not activated has it there, not
    on PATH), else the one on PATH; SystemExit naming both places without one."""
    beside = Path(sys.executable).parent / "rerun"
    if beside.is_file() and os.access(beside, os.X_OK):
        return str(beside)
    found = shutil.which("rerun")
    if found:
        return found
    raise SystemExit(f"xblick rerun: no Rerun viewer, neither {beside} (rerun-sdk installs it next to Python: "
                     "xblick[rerun]) nor 'rerun' on PATH")


AGES_LEGEND = ("age at send: capture to sent, on the sender's clock; age at receive: capture to arrival here, "
               "which needs synchronised clocks across PCs; dropped: samples the publisher sent that did not arrive "
               "(gaps in the attachment's seq); rate: samples arriving here a second")


def _seq(sample: zenoh.Sample) -> int | None:
    """The sample's attachment seq (None without one, or one this version does not read)."""
    try:
        return parse_attachment(sample.attachment.to_bytes() if sample.attachment is not None else None).get("seq")
    except ValueError:
        return None


def ages_table(rows: dict[str, dict]) -> str:
    """The newest rate, ages and drops per topic as a Markdown table with its legend; a row whose publisher ended
    (``ended``: the wall clock of its last sample, s) says so with that time instead of its numbers."""
    def cell(row, key, form):
        return form.format(row[key]) if row.get(key) is not None else "-"

    lines = ["| topic | rate Hz | age at send ms | age at receive ms | dropped/s |", "| --- | --: | --: | --: | --: |"]
    for topic, r in sorted(rows.items()):
        if r.get("ended") is not None:
            lines.append(f"| {topic} | ended {time.strftime('%H:%M:%S', time.localtime(r['ended']))} | - | - | - |")
        else:
            lines.append(f"| {topic} | {cell(r, 'rate', '{:.1f}')} | {cell(r, 'send', '{:.1f}')} "
                         f"| {cell(r, 'receive', '{:.1f}')} | {cell(r, 'dropped', '{:d}')} |")
    return "\n".join(lines) + "\n\n" + AGES_LEGEND + "\n"


def label_color(label: str) -> tuple[int, int, int]:
    """A colour of its own for each class (the same in every run)."""
    r, g, b = colorsys.hsv_to_rgb((zlib.crc32(label.encode()) % 360) / 360.0, 0.75, 0.95)
    return int(255 * r), int(255 * g), int(255 * b)


def detection_label(detection) -> tuple[str, str]:
    """(class of the best hypothesis, its label with score and tracking id) of a Detection2D or Detection3D."""
    best = max(detection.results, key=lambda h: h.hypothesis.score, default=None)
    name = best.hypothesis.class_id if best is not None else ""
    text = f"{name} {best.hypothesis.score:.2f}" if best is not None else ""
    if detection.id:
        text = f"{text} #{detection.id}".strip()
    return name, text


def cloud_camera(key: str) -> str:
    """The camera a point cloud stream belongs to: a camera's own (``test/camera/points``) or a node's
    (``test/camera/tapnext/tracks``); cameras are ``<namespace>/<camera>`` (topics.py)."""
    return camera_of(key) if key.count("/") <= 2 else camera_of(camera_of(key))


def camera_of(base: str) -> str:
    """The camera a stream belongs to: its base without the last part (``test/camera/depth`` ->
    ``test/camera``)."""
    camera, _, _ = base.rpartition("/")
    if not camera:
        raise ValueError(f"stream {base!r} has no camera part")
    return camera


TRAIL_POINTS = 2000  # a trajectory's line keeps this many points, its oldest going first
PATH_QUERY_S = 1.0  # a camera's path (camera_path): how long its streams' info records are asked for their frames


def camera_path(key: str) -> bool:
    """An entry ``<camera>/tf`` (``<namespace>/<camera>/tf``): the camera's own path, read from ROS's ``/tf``. A
    node's poses are ``<camera>/<node>/tf``, a topic of their own."""
    return key.count("/") == 2 and key.endswith("/" + topics.TF)


def _hung_off(frames: set[str], parents: dict[str, str]) -> set[str]:
    """``frames`` and every frame they hang off (``parents``: child -> parent)."""
    own = set()
    for frame in frames:
        while frame is not None and frame not in own:
            own.add(frame)
            frame = parents.get(frame)
    return own
TRAIL_STEP_M = 0.005  # a new point of the line once the pose moved this far
TRAIL_PERIOD_S = 0.2  # the line goes to the viewer this often
TRAIL_RADIUS_M = 0.005
TRAIL_AXES_M = 0.2


KINDS = ("bases", "clouds", "detections", "segmentations", "trajectories", "bodies", "imu", "diagnostics")
PLACED_KINDS = ("bases", "clouds", "detections", "segmentations", "bodies")  # what a camera's transforms place


def camera_of_entry(kind: str, key: str) -> str | None:
    """The camera an entry of the selection belongs to (None: a trajectory, which is in the world, and a ROS topic,
    whose camera has no transforms or extras of ours)."""
    if ros.is_topic(key):
        return None
    if kind == "bases":
        return camera_of(key)
    if kind in ("clouds", "bodies"):  # the camera's own (<camera>/bodies) or a node's (<camera>/<node>/bodies)
        return cloud_camera(key)
    if kind in ("detections", "segmentations"):
        return camera_of(camera_of(key))
    if kind in ("imu", "diagnostics"):
        return camera_of(key)
    return None


def check_entry(kind: str, key: str) -> str:
    """A key of the selection checked for its kind (ValueError saying what is expected); the key."""
    if kind not in KINDS:
        raise ValueError(f"{kind!r}: one of {', '.join(KINDS)}")
    if ros.is_topic(key):
        if kind not in ("bases", "clouds"):
            raise ValueError(f"{kind} {key!r}: a ROS topic (a leading /) is a stream or a point cloud stream only")
        return ros.check_ros_name(key)
    key = topics.check_name(key)
    last = {"bodies": BODIES, "imu": topics.IMU, "diagnostics": topics.DIAGNOSTICS}.get(kind)
    if last is not None and (not key.endswith("/" + last) or key.count("/") < 2):
        expected = "<camera>/bodies or <camera>/<node>/bodies" if kind == "bodies" else f"<camera>/{last}"
        raise ValueError(f"{kind} {key!r}: {expected} expected, a camera being <namespace>/<camera>")
    if kind in ("detections", "segmentations") and key.count("/") < 2:
        raise ValueError(f"detections or segmentation {key!r}: <camera>/<node>/<name> expected")
    if kind in ("bases", "clouds") and key.count("/") < 1:
        raise ValueError(f"stream {key!r} has no camera part")
    return key


# xblick rerun's options that name what it shows (their dest) -> the bridge's kind of the selection
SELECTION_OPTIONS = {"streams": "bases", "points": "clouds", "detections": "detections",
                     "segmentation": "segmentations", "trajectory": "trajectories", "bodies": "bodies", "imu": "imu",
                     "diagnostics": "diagnostics", "no_transforms": "no_transforms"}
DRAWN_OVER = "drawn_over"


def declare_selection(params, bridge: RerunBridge, live: bool, said=None):
    """The bridge's selection as parameters of its node, named as the options (SELECTION_OPTIONS), string arrays.
    ``live``: a set makes that kind exactly the given keys at once (``RerunBridge.select``; refused with the reason
    when a key does not fit), ``said(line)`` told what changed; else read-only (a bridge started without a selection
    shows everything found). And ``drawn_over``, read-only: ``<result>: <stream>, ...`` per result drawn over images."""
    def read(kind):
        return bridge.selection()[kind]

    def write(kind, value):
        try:
            added, removed = bridge.select(**{kind: list(value)})
        except ValueError as error:
            return str(error)
        if said is not None and (added or removed):
            said(", ".join(filter(None, [f"now also {', '.join(added)}" if added else "",
                                         f"no longer {', '.join(removed)}" if removed else ""])))
        if said is not None and kind == "no_transforms":
            said(f"transforms (tf_static, tf) of {', '.join(bridge.cameras) or 'no camera'}")
        return None

    for name, kind in SELECTION_OPTIONS.items():
        what = ("cameras whose transforms are left out" if kind == "no_transforms"
                else f"the {name} shown ({'the arguments' if name == 'streams' else '--' + name.replace('_', '-')})")
        params.declare(name, [], description=what + ("; a set changes what is bridged at once" if live else
                                                     "; started without a selection: it shows everything found"),
                       read_only=not live, read=partial(read, kind), write=partial(write, kind) if live else None)
    params.declare(DRAWN_OVER, [], read_only=True, read=lambda: [f"{key}: {', '.join(images)}" for key, images
                                                                in bridge.drawn_over().items()],
                   description="each result drawn over images, and over which: <result>: <stream>, ...")


class UnshownEncoding(ProtocolError):
    """A ROS camera's frame of an encoding the bridge does not show."""


class _OwnSample:
    """A sample on a key of ours (``xblick/<domain>/<name>``) with ``key_expr`` its name, as 0.5's key."""

    __slots__ = ("attachment", "encoding", "key_expr", "payload")

    def __init__(self, sample: zenoh.Sample):
        self.key_expr = str(sample.key_expr).split("/", 2)[2]
        self.encoding = sample.encoding
        self.payload = sample.payload
        self.attachment = sample.attachment


def own_reader(session: zenoh.Session, name: str, callback):
    """A subscriber on the key of ours of ``name`` (spec 11), a pattern with ``*`` too (``<camera>/*/bodies``), that
    calls ``callback(_OwnSample)``: JSON without a message type, such as xblick-k4abt's and xblick-gem-x's bodies."""
    return session.declare_subscriber(topics.own(topics.domain_of(session), name),
                                      lambda sample: callback(_OwnSample(sample)))


class RerunBridge:
    """Logs the frames and calibrations of camera streams, the point clouds of point cloud streams (``clouds``), and the
    results of nodes, to a Rerun recording. ``rr``: the rerun module, initialised and connected to a viewer or file by
    the caller. ``frames`` counts what was logged per stream base and per topic. Errors in Zenoh's callbacks are kept
    and raised by :meth:`check`. :meth:`add` bridges more later (a node that started after the bridge),
    :meth:`remove` stops bridging some, :meth:`select` makes the selection what it is given.

    ``camera_extras`` (as before 0.5.10, and ``xblick rerun`` without a selection): each camera of what is bridged
    brings its bodies (``<camera>/bodies``, ``<camera>/*/bodies``), IMU and diagnostics. Without it only what is named
    is bridged (``bodies``, ``imu``, ``diagnostics``). Either way a camera's transforms (``tf_static``, ``tf``) come
    with what they place (``PLACED_KINDS``), unless the camera is in ``no_transforms``.

    ``layout_after`` None: the layout (blueprint) is sent at the start and again when what it is made from changes. A
    number: sent once, that many seconds after the start, from what has arrived by then (the frames of the streams
    tell where results are drawn); what is added or arrives later goes only into the viewer's data, so that nothing the
    user arranged is rearranged.

    ``drop_unshown`` (``xblick rerun`` without a selection, where ROS cameras come from discovery): a ROS camera whose
    encoding is not shown ends its own entry instead of the bridge; :meth:`unshown` hands it over once, and it is not
    added again. Without it such a camera's error ends the bridge (:meth:`check`), as for a topic named."""

    def __init__(self, session: zenoh.Session, rr, bases: list[str], clouds: list[str] = (), cloud_rate: float = 5.0,
                 detections: list[str] = (), segmentations: list[str] = (), stale_after: float = 0.0,
                 ages: bool = True, trajectories: list[str] = (), bodies: list[str] = (), imu: list[str] = (),
                 diagnostics: list[str] = (), no_transforms: list[str] = (), camera_extras: bool = True,
                 layout_after: float | None = None, drop_unshown: bool = False):
        if not any((bases, clouds, detections, segmentations, trajectories, bodies, imu, diagnostics)):
            raise ValueError("nothing to bridge")
        self.rr = rr
        self._session = session
        self._cloud_rate = cloud_rate
        self.camera_extras = camera_extras
        self.drop_unshown = drop_unshown
        self._unshown: dict[str, str] = {}  # ROS image topic -> why it is not shown (drop_unshown), for good
        self._unshown_new: list[tuple[str, str]] = []  # those not handed over by unshown() yet
        self.bases, self.clouds, self.detections, self.segmentations, self.cameras = [], [], [], [], []
        self.trajectories, self.bodies, self.imu, self.diagnostics = [], [], [], []
        self.no_transforms = [topics.check_name(c) for c in no_transforms]
        self._entry_subs: dict[tuple[str, str], list] = {}  # (kind, key) -> what subscribes to it
        self._camera_subs: dict[str, list] = {}  # camera -> its transforms' subscribers
        self._select_lock = threading.RLock()  # add, remove, select: one at a time
        self._drawn_at: dict[str, set] = {}  # 2D result key -> the images it was drawn over
        self._layout_once = layout_after is not None
        self._layout_due = not self._layout_once  # the layout may be sent now (once-mode: only by the layout thread)
        self.layout_sent = False
        self._trails: dict[str, collections.deque] = {}  # trajectory key -> the points of its path
        self._trail_logged_at: dict[str, float] = {}  # trajectory key -> when its line went to the viewer (monotonic s)
        self._path_frames: dict[str, set] = {}  # a camera's path (camera_path) -> the frames its info records name
        self._path_parents: dict[str, dict] = {}  # a camera's path -> child -> parent on /tf_static
        self._detections_frame: dict[str, str] = {}  # 3D detections key -> frame of its boxes
        self.frames = Counter()
        self._calibration: dict[str, tuple] = {}
        self._frame_id: dict[str, str] = {}  # stream base -> its camera's frame (camera_info's header)
        self._sixteen_bit: set[str] = set()  # streams of depth or IR images (not where 2D results are drawn)
        self._segmentation_at: set[str] = set()  # entities of label images (their annotation context logged)
        self._bodies_at: dict[str, set] = {}  # bodies entity -> ids of the bodies drawn there
        self._bodies_frame: dict[str, tuple[str, str]] = {}  # bodies topic (entity) -> its camera, its bodies' frame
        self._overlays: dict[str, list[str]] | None = None  # stream -> the bodies and 3D boxes its 2D view shows
        self._tf: dict[str, dict] = {}  # camera -> child frame -> (parent frame, rotation, translation)
        self._placed: dict[str, tuple] = {}  # entity -> the pose logged for it
        self._with_imu: set[str] = set()  # cameras whose IMU came
        self._with_diagnostics: set[str] = set()  # cameras whose diagnostics came
        self._classifications: set[str] = set()  # keys of Classifications that came
        self._ages = ages
        self._age_now: dict[str, dict] = {}  # topic -> its newest rate, ages and dropped a second
        self._arrivals: dict[str, collections.deque] = {}  # topic -> its arrival times (monotonic s), the last 1 s
        self._gaps: dict[str, collections.deque] = {}  # topic -> (arrival, samples missing before it), the last 1 s
        self._last_seq: dict[str, int] = {}
        self._age_text_at = 0.0  # when ages_now was logged last
        self._detection_by_key: dict[str, DetectionSubscriber] = {}
        self._layout = None  # what the last blueprint was made from
        self._results: dict[str, tuple[float, int]] = {}  # entity of a result on screen -> when it came, its stamp
        self._lock = threading.Lock()
        self._error: BaseException | None = None
        self._transforms = []
        self._detection_readers = []
        self._world_readers = []
        self._cloud_threads = []
        self._in_world = False  # a camera's pose in the world came: the scene is drawn z up
        self._closed = threading.Event()
        # every stream is drawn in its camera's axes; without this, 3D views put +y up and show the cameras upside down
        rr.log("/", rr.ViewCoordinates.RDF, static=True)
        self.add(bases, clouds, detections, segmentations, trajectories, bodies, imu, diagnostics)
        self._stale_thread = None
        if stale_after > 0:
            self._stale_thread = threading.Thread(target=self._clear_stale, args=(stale_after,),
                                                  name="stale results", daemon=True)
            self._stale_thread.start()
        self._layout_thread = None
        if layout_after is not None:
            self._layout_thread = threading.Thread(target=self._send_layout_once, args=(layout_after,),
                                                   name="xblick-rerun layout", daemon=True)
            self._layout_thread.start()
        close_at_exit(self, "the Rerun bridge")  # its threads call Rerun and Zenoh: stopped at the end

    def _send_layout_once(self, after: float):
        if self._closed.wait(after):
            return
        with self._lock:
            self._layout_due = True
            try:
                self._update_blueprint()
            except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
                self._error = error
            finally:
                self._layout_due = False

    def _clear_stale(self, stale_after: float):
        """Bodies, boxes and masks stay in the viewer until something clears them, and a node that ended or waits (for
        the robot's poses, say) sends no empty result that would: clear what its topic did not renew for this long."""
        rr = self.rr
        try:
            while not self._closed.wait(min(0.25, stale_after)):
                with self._lock:
                    now = time.monotonic()
                    for entity, (came, stamp) in list(self._results.items()):
                        if now - came < stale_after:
                            continue
                        del self._results[entity]
                        rr.set_time(TIMELINE, timestamp=np.datetime64(stamp + int((now - came) * 1e9), "ns"))
                        bodies = self._bodies_at.get(entity)
                        if bodies is None:
                            rr.log(entity, rr.Clear(recursive=False))
                        else:
                            for body in bodies:
                                rr.log(f"{entity}/{body}", rr.Clear(recursive=False))
                            bodies.clear()
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            self._error = error

    def selection(self) -> dict[str, list[str]]:
        """What it bridges now, by kind (KINDS), and ``no_transforms``."""
        with self._select_lock:
            return {**{kind: list(getattr(self, kind)) for kind in KINDS}, "no_transforms": list(self.no_transforms)}

    def add(self, bases: list[str] = (), clouds: list[str] = (), detections: list[str] = (),
            segmentations: list[str] = (), trajectories: list[str] = (), bodies: list[str] = (), imu: list[str] = (),
            diagnostics: list[str] = ()) -> list[str]:
        """Bridge these as well; those already bridged are skipped. Returns the new ones (not a camera's extras)."""
        given = dict(bases=bases, clouds=clouds, detections=detections, segmentations=segmentations,
                     trajectories=trajectories, bodies=bodies, imu=imu, diagnostics=diagnostics)
        with self._select_lock:
            new = {kind: [k for k in dict.fromkeys(check_entry(kind, k) for k in keys) if k not in getattr(self, kind)
                          and not (kind == "bases" and k in self._unshown)]
                   for kind, keys in given.items()}
            both = (set(new["segmentations"]) | set(self.segmentations)) & (set(new["bases"]) | set(self.bases))
            if both:
                raise ValueError(f"{sorted(both)}: a stream and a segmentation")
            added = [k for kind in ("bases", "clouds", "detections", "segmentations", "trajectories", "bodies", "imu",
                                    "diagnostics") for k in new[kind]]
            if self.camera_extras:
                # the Azure Kinect tracker's <camera>/bodies, a node's below the camera (xblick-gem-x's
                # <camera>/gem_x/bodies), each drawn as its own entity; the camera's IMU and diagnostics
                known = {camera_of_entry(kind, k) for kind in PLACED_KINDS for k in getattr(self, kind)}
                for camera in dict.fromkeys(camera_of_entry(kind, k) for kind in PLACED_KINDS for k in new[kind]):
                    if camera is None or camera in known:
                        continue
                    extras = {"bodies": [f"{camera}/{BODIES}", f"{camera}/*/{BODIES}"],
                              # the camera's statuses on ROS's /diagnostics, named as in 0.5 (_subscribe)
                              "imu": [f"{camera}/{topics.IMU}"], "diagnostics": [f"{camera}/{topics.DIAGNOSTICS}"]}
                    for kind, keys in extras.items():
                        new[kind] += [k for k in keys if k not in getattr(self, kind) and k not in new[kind]]
            for kind in KINDS:
                for key in new[kind]:
                    with self._lock:
                        getattr(self, kind).append(key)
                    self._subscribe(kind, key)
            self._sync_cameras()
            with self._lock:
                self._update_blueprint()
            return added

    def remove(self, bases: list[str] = (), clouds: list[str] = (), detections: list[str] = (),
               segmentations: list[str] = (), trajectories: list[str] = (), bodies: list[str] = (),
               imu: list[str] = (), diagnostics: list[str] = ()) -> list[str]:
        """Stop bridging these (those not bridged are skipped): their subscriptions end; what the viewer has of them
        stays there. Returns those removed."""
        given = dict(bases=bases, clouds=clouds, detections=detections, segmentations=segmentations,
                     trajectories=trajectories, bodies=bodies, imu=imu, diagnostics=diagnostics)
        removed = []
        with self._select_lock:
            for kind, keys in given.items():
                for key in keys:
                    if key not in getattr(self, kind):
                        continue
                    self._unsubscribe(kind, key)
                    with self._lock:
                        getattr(self, kind).remove(key)
                        for table in (self._age_now, self._arrivals, self._gaps, self._last_seq, self._drawn_at):
                            table.pop(key, None)
                    removed.append(key)
            self._sync_cameras()
        return removed

    def select(self, no_transforms: list[str] | None = None, **wanted: list[str]) -> tuple[list[str], list[str]]:
        """Each kind given (KINDS) becomes exactly these keys, and ``no_transforms`` (when given) the cameras whose
        transforms are left out; checked whole first (ValueError, nothing changed). Returns (added, removed)."""
        unknown = sorted(set(wanted) - set(KINDS))
        if unknown:
            raise ValueError(f"{unknown}: no kinds of the selection ({', '.join(KINDS)})")
        with self._select_lock:
            checked = {kind: list(dict.fromkeys(check_entry(kind, k) for k in keys)) for kind, keys in wanted.items()}
            bases = checked.get("bases", self.bases)
            both = set(checked.get("segmentations", self.segmentations)) & set(bases)
            if both:
                raise ValueError(f"{sorted(both)}: a stream and a segmentation")
            if no_transforms is not None:
                self.no_transforms = list(dict.fromkeys(topics.check_name(c) for c in no_transforms))
            removed = self.remove(**{kind: [k for k in getattr(self, kind) if k not in keys]
                                     for kind, keys in checked.items()})
            added = self.add(**{kind: [k for k in keys if k not in getattr(self, kind)]
                                for kind, keys in checked.items()})
            self._sync_cameras()
        return added, removed

    def drawn_over(self) -> dict[str, list[str]]:
        """Result key -> the bridged image streams it is drawn over now: a 2D result (boxes, label image, a node's
        cloud with pixels) where it was drawn, a 3D result or bodies where the layout's 2D views show them."""
        with self._lock:
            out = {key: set(images) for key, images in self._drawn_at.items()}
            for stream, entities in (self._overlays or {}).items():
                for entity in entities:
                    out.setdefault(entity, set()).add(stream)
        return {key: sorted(images) for key, images in sorted(out.items())}

    def _sync_cameras(self):
        """The cameras whose transforms it takes: those of what they place, but those in no_transforms."""
        wanted = list(dict.fromkeys(camera_of_entry(kind, k) for kind in PLACED_KINDS for k in getattr(self, kind)))
        wanted = [c for c in wanted if c is not None and c not in self.no_transforms]
        session = self._session
        for camera in [c for c in self.cameras if c not in wanted]:
            for reader in self._camera_subs.pop(camera):
                reader.close()
                for readers in (self._transforms, self._world_readers):
                    if reader in readers:
                        readers.remove(reader)
            with self._lock:
                self.cameras.remove(camera)
        for camera in [c for c in wanted if c not in self.cameras]:
            with self._lock:
                self.cameras.append(camera)
            static = StaticTransformSubscriber(session, camera, partial(self._on_transforms, camera))
            world = TransformSubscriber(session, camera, partial(self._on_world, camera))
            self._transforms.append(static)
            self._world_readers.append(world)
            self._camera_subs[camera] = [static, world]

    def _subscribe(self, kind: str, key: str):
        """The subscriptions of one entry (``_entry_subs``)."""
        session = self._session
        subs = []
        if kind == "bases" and ros.is_topic(key):  # a ROS camera's image topic: read in a thread, as a cloud
            stop = threading.Event()
            thread = threading.Thread(target=self._bridge_ros_image, args=(session, key, stop),
                                      name=f"xblick-rerun {key}", daemon=True)
            self._cloud_threads.append((thread, stop))
            thread.start()
            subs.append((thread, stop))
        elif kind == "bases":
            # the compressed form: compressed, or compressedDepth for an RVL stream (spec 9.1)
            subs += [sample_reader(session, topics.camera_info(key), CameraInfo.TYPE, partial(self._on_info, key)),
                     sample_reader(session, topics.compressed(key), CompressedImage.TYPE, partial(self._on_image, key)),
                     sample_reader(session, topics.compressed_depth(key), CompressedImage.TYPE,
                                   partial(self._on_image, key))]
        elif kind == "segmentations":
            subs.append(sample_reader(session, topics.compressed(key), CompressedImage.TYPE,
                                      partial(self._on_segmentation, key)))
        elif kind == "bodies":  # JSON on a key of ours, as in 0.5 on its key
            subs.append(own_reader(session, key, partial(self._on_bodies, camera_of_entry(kind, key))))
        elif kind == "imu":
            subs.append(sample_reader(session, topics.topic(key), Imu.TYPE, partial(self._on_imu, camera_of(key))))
        elif kind == "diagnostics":
            camera = camera_of(key)
            subs.append(sample_reader(session, topics.diagnostics(), DiagnosticArray.TYPE,
                                      lambda sample, c=camera: self._on_diagnostics_of(c, sample)))
        elif kind == "trajectories" and camera_path(key):
            # the camera's own path (the entry "tf (path)"): ROS's /tf, of it only the transforms from the world to
            # the camera's frame and to the frames it hangs off on /tf_static, as poses.CameraPoses keeps them
            camera = key.rpartition("/")[0]
            self._trails[key] = collections.deque(maxlen=TRAIL_POINTS)
            self._path_frames[key] = {r["frame_id"] for _, r in find_streams(session, camera, timeout=PATH_QUERY_S)
                                      if r.get("frame_id")}
            self._path_parents[key] = {}
            static = StaticTransformSubscriber(session, camera, partial(self._on_path_static, key))
            reader = _TfSubscriber(session, topics.TF, partial(self._on_camera_path, key, camera))
            self._world_readers.append(reader)
            subs += [static, reader]
        elif kind == "trajectories":
            self._trails[key] = collections.deque(maxlen=TRAIL_POINTS)
            reader = _TfSubscriber(session, key, partial(self._on_trajectory, key))
            self._world_readers.append(reader)
            subs.append(reader)
        elif kind == "detections":
            reader = DetectionSubscriber(session, key, partial(self._on_detections, key))
            self._detection_by_key[key] = reader
            self._detection_readers.append(reader)
            subs.append(reader)
        elif kind == "clouds":
            stop = threading.Event()
            thread = threading.Thread(target=self._bridge_cloud, args=(session, key, self._cloud_rate, stop),
                                      name=f"xblick-rerun {key}", daemon=True)
            self._cloud_threads.append((thread, stop))
            thread.start()
            subs.append((thread, stop))
        self._entry_subs[(kind, key)] = subs

    def _unsubscribe(self, kind: str, key: str):
        for sub in self._entry_subs.pop((kind, key), []):
            if isinstance(sub, tuple):  # a cloud's thread
                thread, stop = sub
                stop.set()
                thread.join()
                self._cloud_threads.remove(sub)
            elif hasattr(sub, "undeclare"):
                sub.undeclare()
            else:
                sub.close()
                for readers in (self._detection_readers, self._world_readers):
                    if sub in readers:
                        readers.remove(sub)
        self._detection_by_key.pop(key, None)

    def _log_age(self, topic: str, age_ns: int | None, stamp_ns: int | None = None, seq: int | None = None):
        """A sample of ``topic`` arrived (the time set by the caller: its stamp): its rate, age at send (``age_ns``)
        and age at receive (now less ``stamp_ns``) as time series, the samples missing before it by its ``seq``;
        the newest of all at ``ages_now`` about once a second. Called with the lock held."""
        if not self._ages:
            return
        rr = self.rr
        now = time.monotonic()
        arrivals = self._arrivals.setdefault(topic, collections.deque())
        arrivals.append(now)
        while arrivals[0] < now - 1.0:
            arrivals.popleft()
        rate = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0]) if len(arrivals) > 1 and arrivals[-1] > arrivals[0] \
            else 0.0
        gaps = self._gaps.setdefault(topic, collections.deque())
        if seq is not None:
            last = self._last_seq.get(topic)
            if last is not None and seq > last + 1:
                gaps.append((now, seq - last - 1))
            self._last_seq[topic] = seq  # a seq not above the last: the publisher started again
        while gaps and gaps[0][0] < now - 1.0:
            gaps.popleft()
        row = self._age_now.setdefault(topic, {})
        row["rate"], row["dropped"], row["at"] = rate, sum(n for _, n in gaps), time.time()
        row.pop("ended", None)  # its publisher is back
        if len(arrivals) > 1:
            rr.log(f"rates/{topic}", rr.Scalars([rate]))
        if age_ns is not None:
            row["send"] = age_ns / 1e6
            rr.log(f"ages/{topic}", rr.Scalars([row["send"]]))
        if stamp_ns:
            row["receive"] = (time.time_ns() - stamp_ns) / 1e6
            rr.log(f"ages_received/{topic}", rr.Scalars([row["receive"]]))
        first = len(self._age_now) == 1 and self._age_text_at == 0.0
        if first or now - self._age_text_at >= 1.0:
            self._age_text_at = now
            rr.log("ages_now", rr.TextDocument(ages_table(self._age_now), media_type="text/markdown"))
        if first:
            self._update_blueprint()  # the ages' views

    def mark_ended(self, found: dict[str, list[str]]):
        """``xblick rerun`` without a selection, after each look (``found``: what it found, by kind): the rows of the
        ages table whose publisher is gone say "ended" with the time of their last sample, as the terminal interface's
        Rerun tab says "gone since". A row is gone when its key was not found; a camera's bodies, IMU and diagnostics,
        which the look does not find by themselves, when nothing of their camera was found."""
        if not self._ages:
            return
        keys = {k for ks in found.values() for k in ks}
        cameras = {camera_of_entry(kind, k) for kind, ks in found.items() if kind in PLACED_KINDS for k in ks} - {None}
        with self._lock:
            looked_for = set(self.bases + self.clouds + self.detections + self.segmentations)
            changed = False
            for topic, row in self._age_now.items():
                alive = topic in keys or (topic not in looked_for and any(topic.startswith(c + "/") for c in cameras))
                if alive or row.get("ended") is not None:
                    continue
                row["ended"] = row.get("at", time.time())
                changed = True
            if changed:
                self.rr.set_time(TIMELINE, timestamp=np.datetime64(time.time_ns(), "ns"))
                self.rr.log("ages_now", self.rr.TextDocument(ages_table(self._age_now), media_type="text/markdown"))

    def _bridge_cloud(self, session: zenoh.Session, base: str, rate: float, stop: threading.Event):
        """Thread of one point cloud stream: the newest cloud, at most ``rate`` a second, until ``stop`` (set by
        remove and close)."""
        try:
            subscriber = PointCloudSubscriber(session, base)
            try:
                while not stop.is_set():
                    started = time.monotonic()
                    got = subscriber.latest(timeout=0.5)
                    if got is not None and not stop.is_set():
                        self._log_cloud(base, got)
                        stop.wait(max(0.0, 1.0 / rate - (time.monotonic() - started)))
            finally:
                subscriber.close()
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            self._error = error

    def _bridge_ros_image(self, session: zenoh.Session, topic: str, stop: threading.Event):
        """Thread of a ROS camera's image topic (the module's docstring): each frame as it comes, with the camera_info
        beside it, until ``stop`` (set by remove and close)."""
        try:
            subscriber = ImageSubscriber(session, topic, transport="auto", camera_info=True)
            try:
                while not stop.is_set():
                    try:
                        frame = subscriber.latest(timeout=0.5)
                        if frame is not None and not stop.is_set():
                            self._log_frame(topic, frame, subscriber.camera_info)
                    except (UnshownEncoding, EncodingError) as error:
                        if not self.drop_unshown:
                            raise
                        with self._lock:
                            self._unshown[topic] = str(error)
                            self._unshown_new.append((topic, str(error)))
                        return  # unshown() hands it over; the caller removes the entry
            finally:
                subscriber.close()
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            self._error = error

    def unshown(self) -> list[tuple[str, str]]:
        """(ROS image topic, why) of the cameras that ``drop_unshown`` ended since the last call, each once; their
        entries are removed here (in the caller's thread) and never added again."""
        with self._lock:
            dropped, self._unshown_new = self._unshown_new, []
        if dropped:
            self.remove(bases=[topic for topic, _ in dropped])
        return dropped

    def _log_frame(self, base: str, frame, info):
        """A decoded frame (a ROS camera's) at the entity ``base``, its camera_info (None: none yet) as its
        pinhole."""
        rr = self.rr
        image, encoding = frame.image, frame.encoding
        if encoding not in _FRAME_COLOR_MODELS and encoding not in _DEPTH_METERS:
            raise UnshownEncoding(f"{base}: {encoding} images are not shown ({', '.join(_FRAME_COLOR_MODELS)}, "
                                f"{', '.join(_DEPTH_METERS)})")
        if encoding in _DEPTH_METERS:
            archetype = rr.DepthImage(image, meter=_DEPTH_METERS[encoding])
        else:
            archetype = rr.Image(image, color_model=_FRAME_COLOR_MODELS[encoding])
        stamp = frame.header.stamp.to_ns()
        with self._lock:
            if info is not None:
                self._log_pinhole(base, info)
            if (encoding in _DEPTH_METERS or encoding == "mono16") and base not in self._sixteen_bit:
                self._sixteen_bit.add(base)
                self._update_blueprint()  # depth and IR views go last
            rr.set_time(TIMELINE, timestamp=np.datetime64(stamp, "ns"))
            rr.log(base, archetype)
            self._log_age(base, None, stamp, None)
            self.frames[base] += 1

    def _log_cloud(self, base: str, cloud):
        points = cloud.points
        names = {f.name for f in cloud.fields}
        if not {"x", "y", "z"} <= names:
            raise ProtocolError(f"{base}: a cloud without x, y, z ({', '.join(sorted(names))})")
        xyz = np.stack([points["x"], points["y"], points["z"]], -1).reshape(-1, 3)
        valid = np.isfinite(xyz).all(axis=1)
        colors = None
        if "rgb" in names:
            colors = unpack_rgb(points["rgb"]).reshape(-1, 3)
        elif "object_id" in names:  # a colour per object, as label_color gives each class one
            ids = points["object_id"].reshape(-1)
            palette = {int(o): label_color(str(int(o))) for o in np.unique(ids)}
            colors = np.array([palette[int(o)] for o in ids], np.uint8).reshape(-1, 3)
        rr = self.rr
        with self._lock:
            entity = base
            if cloud.header.frame_id == topics.WORLD:
                # a cloud in the world (e.g. a reconstruction): beside the cameras at the root, not below the camera
                # whose pose moves; the scene is drawn z up as with the cameras' poses
                entity = f"{topics.WORLD}/{base}"
                if not self._in_world:
                    rr.log("/", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
                    self._in_world = True
            elif not ros.is_topic(base) and self._frame_id.get(base) != cloud.header.frame_id:
                self._frame_id[base] = cloud.header.frame_id
                self._place(cloud_camera(base))
            rr.set_time(TIMELINE, timestamp=np.datetime64(cloud.stamp_ns, "ns"))
            rr.log(entity, rr.Points3D(xyz[valid], colors=None if colors is None else colors[valid]))
            if {"u", "v"} <= names and base.count("/") > 2 and not ros.is_topic(base):
                self._log_cloud_2d(base, cloud, colors)
            rr.set_time(TIMELINE, timestamp=np.datetime64(cloud.stamp_ns, "ns"))
            self._log_age(base, cloud.age_at_send_ns, cloud.stamp_ns, cloud.seq)
            self.frames[base] += 1

    def _log_cloud_2d(self, base: str, cloud, colors):
        """A node's cloud with pixels (``u, v``) over the image of its frame. Called with the lock held."""
        image = self._image_of(base, cloud.header.frame_id)
        if image is None:
            self.frames[f"{base} (no image of frame {cloud.header.frame_id!r} yet)"] += 1
            return
        points = cloud.points
        uv = np.stack([points["u"], points["v"]], -1).reshape(-1, 2)
        shown = np.isfinite(uv).all(axis=1)
        if "visible" in {f.name for f in cloud.fields}:
            shown &= points["visible"].reshape(-1) == 1
        camera = cloud_camera(base)
        self._drawn_at.setdefault(base, set()).add(image)
        self.rr.log(f"{image}/{base[len(camera) + 1:]}",
                    self.rr.Points2D(uv[shown], colors=None if colors is None else colors[shown], radii=3.0))

    def _on_world(self, camera: str, message: TFMessage):
        if self._error is not None:
            return
        try:
            self._log_world(camera, message)
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            self._error = error

    def _log_world(self, camera: str, message: TFMessage):
        """The camera's pose in the world from ROS's ``/tf``, which carries the transforms of every program (a robot's
        frames, the poses of other cameras): of them only those from the world to a frame of this camera (``_own``),
        as poses.CameraPoses keeps them."""
        rr = self.rr
        with self._lock:
            own = self._own(camera)
            for t in message.transforms:
                if t.header.frame_id != topics.WORLD or t.child_frame_id not in own:
                    continue  # another program's transform
                # the named frame in the world, and in the root of the camera's static transforms
                r_wc = rotation_of(t.transform.rotation)
                t_wc = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
                _, r_rc, t_rc = self._pose(camera, t.child_frame_id)
                rotation = r_wc @ r_rc.T
                translation = t_wc - rotation @ t_rc
                if not self._in_world:
                    rr.log("/", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
                    self._in_world = True
                rr.set_time(TIMELINE, timestamp=np.datetime64(t.header.stamp.to_ns(), "ns"))
                rr.log(camera, rr.Transform3D(translation=translation, mat3x3=rotation))
                self.frames[topics.tf(camera)] += 1

    def _on_trajectory(self, key: str, message: TFMessage):
        if self._error is not None:
            return
        try:
            self._log_trajectory(key, message)
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            self._error = error

    def _log_trajectory(self, key: str, message: TFMessage):
        rr = self.rr
        entity = f"trajectories/{key}"
        with self._lock:
            for t in message.transforms:
                if t.header.frame_id != topics.WORLD:
                    raise ProtocolError(f"{key}: a pose in {t.header.frame_id!r}, not in {topics.WORLD!r}")
                position = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
                if not self._in_world:
                    rr.log("/", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
                    self._in_world = True
                rr.set_time(TIMELINE, timestamp=np.datetime64(t.header.stamp.to_ns(), "ns"))
                rr.log(f"{entity}/pose", rr.Transform3D(translation=position,
                                                        mat3x3=rotation_of(t.transform.rotation)))
                rr.log(f"{entity}/pose", rr.TransformAxes3D(axis_length=TRAIL_AXES_M), static=True)
                trail = self._trails[key]
                if not trail or np.linalg.norm(position - trail[-1]) >= TRAIL_STEP_M:
                    trail.append(position)
                # the whole line each time, so not at the poses' rate: a viewer keeps everything it was sent
                now = time.monotonic()
                if len(trail) >= 2 and now - self._trail_logged_at.get(key, 0.0) >= TRAIL_PERIOD_S:
                    self._trail_logged_at[key] = now
                    rr.log(entity, rr.LineStrips3D([np.stack(trail)], colors=[label_color(key)], radii=TRAIL_RADIUS_M))
            self.frames[entity] += 1

    def _on_detections(self, key: str, message):
        if self._error is not None:
            return
        try:
            if isinstance(message, Detection2DArray):
                self._log_detections_2d(key, message)
            elif isinstance(message, Classification):
                self._log_classification(key, message)
            else:
                self._log_detections_3d(key, message)
            reader = self._detection_by_key.get(key)
            if reader is not None:
                with self._lock:
                    self.rr.set_time(TIMELINE, timestamp=np.datetime64(message.header.stamp.to_ns(), "ns"))
                    self._log_age(key, reader.age_at_send_ns, message.header.stamp.to_ns(), reader.seq)
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            self._error = error

    def _log_detections_3d(self, key: str, message):
        rr = self.rr
        boxes = [d.bbox for d in message.detections]
        labels = [detection_label(d) for d in message.detections]
        with self._lock:
            if self._detections_frame.get(key) != message.header.frame_id:
                self._detections_frame[key] = message.header.frame_id
                self._place(camera_of(camera_of(key)))
                self._update_blueprint()
            rr.set_time(TIMELINE, timestamp=np.datetime64(message.header.stamp.to_ns(), "ns"))
            self._results[key] = (time.monotonic(), message.header.stamp.to_ns())
            if not boxes:
                rr.log(key, rr.Clear(recursive=False))
            else:
                rr.log(key, rr.Boxes3D(
                    centers=[(b.center.position.x, b.center.position.y, b.center.position.z) for b in boxes],
                    half_sizes=[(b.size.x / 2, b.size.y / 2, b.size.z / 2) for b in boxes],
                    quaternions=[rr.Quaternion(xyzw=[b.center.orientation.x, b.center.orientation.y,
                                                     b.center.orientation.z, b.center.orientation.w]) for b in boxes],
                    labels=[text for _, text in labels], colors=[label_color(name) for name, _ in labels]))
            self.frames[key] += 1

    def _log_classification(self, key: str, message: Classification):
        rr = self.rr
        best = sorted(message.results, key=lambda h: h.score, reverse=True)
        with self._lock:
            if key not in self._classifications:
                self._classifications.add(key)
                self._update_blueprint()
            rr.set_time(TIMELINE, timestamp=np.datetime64(message.header.stamp.to_ns(), "ns"))
            rr.log(key, rr.TextLog(" | ".join(f"{h.class_id} {h.score:.2f}" for h in best) or "(none)", level="INFO"))
            self.frames[key] += 1

    def _log_detections_2d(self, key: str, message):
        camera = camera_of(camera_of(key))
        rr = self.rr
        with self._lock:
            image = self._image_of(key, message.header.frame_id)
            if image is None:
                self.frames[f"{key} (no image of frame {message.header.frame_id!r} yet)"] += 1
                return
            entity = f"{image}/{key[len(camera) + 1:]}"
            self._drawn_at.setdefault(key, set()).add(image)
            rr.set_time(TIMELINE, timestamp=np.datetime64(message.header.stamp.to_ns(), "ns"))
            self._results[entity] = (time.monotonic(), message.header.stamp.to_ns())
            if not message.detections:
                rr.log(entity, rr.Clear(recursive=False))
                self.frames[key] += 1
                return
            strips, texts, colors = [], [], []
            for d in message.detections:
                c, s = np.cos(d.bbox.center.theta), np.sin(d.bbox.center.theta)
                hx, hy = d.bbox.size_x / 2, d.bbox.size_y / 2
                corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy), (-hx, -hy)]
                strips.append([(d.bbox.center.position.x + c * x - s * y, d.bbox.center.position.y + s * x + c * y)
                               for x, y in corners])
                name, text = detection_label(d)
                texts.append(text)
                colors.append(label_color(name))
            rr.log(entity, rr.LineStrips2D(strips, labels=texts, colors=colors))
            self.frames[key] += 1

    def _image_of(self, key: str, frame_id: str) -> str | None:
        """The bridged stream of the camera of ``key`` (``<camera>/<node>/<name>``) in frame ``frame_id``, if its
        camera_info told it yet; a colour one before a 16-bit one (depth, IR) of the same frame. Called with the lock
        held."""
        camera = camera_of(camera_of(key))
        streams = [b for b in self.bases if not ros.is_topic(b) and camera_of(b) == camera
                   and self._frame_id.get(b) == frame_id]
        return min(streams, key=lambda b: b in self._sixteen_bit, default=None)

    def _on_segmentation(self, key: str, sample: zenoh.Sample):
        self._guarded(self._log_segmentation, key, sample)

    def _log_segmentation(self, key: str, sample: zenoh.Sample):
        _check_encoding(str(sample.key_expr), str(sample.encoding), CompressedImage)
        message = CompressedImage.deserialize(sample.payload.to_bytes())
        ids, encoding = decompress(message)
        if encoding not in ("mono8", "mono16"):
            raise ProtocolError(f"{key}: a label image of encoding {encoding}, mono8 or mono16 expected")
        rr = self.rr
        with self._lock:
            image = self._image_of(key, message.header.frame_id)
            if image is None:
                self.frames[f"{key} (no image of frame {message.header.frame_id!r} yet)"] += 1
                return
            camera = camera_of(camera_of(key))
            entity = f"{image}/{key[len(camera) + 1:]}"
            self._drawn_at.setdefault(key, set()).add(image)
            if entity not in self._segmentation_at:
                # id 0 is "none": transparent (Rerun colours every id, 0 too, which tinted the whole image)
                rr.log(entity, rr.AnnotationContext([rr.ClassDescription(info=(0, "none", (0, 0, 0, 0)))]),
                       static=True)
                self._segmentation_at.add(entity)
            rr.set_time(TIMELINE, timestamp=np.datetime64(message.header.stamp.to_ns(), "ns"))
            self._results[entity] = (time.monotonic(), message.header.stamp.to_ns())
            rr.log(entity, rr.SegmentationImage(ids, opacity=0.5))
            self._log_age(key, stamps.age_at_send_ns(sample), message.header.stamp.to_ns(), _seq(sample))
            self.frames[key] += 1

    def _guarded(self, handle, key: str, sample: zenoh.Sample, *more):
        if self._error is not None:
            return
        try:
            handle(key, sample, *more)
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            self._error = error

    def _on_info(self, base: str, sample: zenoh.Sample):
        self._guarded(self._log_info, base, sample)

    def _on_image(self, base: str, sample: zenoh.Sample):
        self._guarded(self._log_image, base, sample)

    def _on_bodies(self, camera: str, sample: zenoh.Sample):
        self._guarded(self._log_bodies, camera, sample)

    def _on_imu(self, camera: str, sample: zenoh.Sample):
        self._guarded(self._log_imu, camera, sample)

    def _on_diagnostics(self, camera: str, sample: zenoh.Sample):
        self._guarded(self._log_diagnostics, camera, sample)

    def _on_diagnostics_of(self, camera: str, sample):
        """A sample of ROS's /diagnostics: logged for ``camera`` when its statuses name it (``hardware_id``)."""
        try:
            array = DiagnosticArray.deserialize(sample.payload.to_bytes())
        except Exception:  # noqa: BLE001 - _log_diagnostics says it
            self._on_diagnostics(camera, sample)
            return
        mine = [status for status in array.status if status.hardware_id == camera]  # spec 9.3
        if mine:
            self._guarded(self._log_diagnostics, camera, sample, dataclasses.replace(array, status=mine))

    def _log_imu(self, camera: str, sample: zenoh.Sample):
        key = str(sample.key_expr)
        _check_encoding(key, str(sample.encoding), Imu)
        imu = Imu.deserialize(sample.payload.to_bytes())
        rr = self.rr
        with self._lock:
            if camera not in self._with_imu:
                for name in ("linear_acceleration", "angular_velocity"):
                    rr.log(f"{camera}/imu/{name}", rr.SeriesLines(names=["x", "y", "z"]), static=True)
                self._with_imu.add(camera)
                self._update_blueprint()
            rr.set_time(TIMELINE, timestamp=np.datetime64(imu.header.stamp.to_ns(), "ns"))
            a, w = imu.linear_acceleration, imu.angular_velocity
            rr.log(f"{camera}/imu/linear_acceleration", rr.Scalars([a.x, a.y, a.z]))
            rr.log(f"{camera}/imu/angular_velocity", rr.Scalars([w.x, w.y, w.z]))
            self.frames[key] += 1

    _LEVELS = {DiagnosticStatus.OK: ("OK", "INFO"), DiagnosticStatus.WARN: ("WARN", "WARN"),
               DiagnosticStatus.ERROR: ("ERROR", "ERROR"), DiagnosticStatus.STALE: ("STALE", "DEBUG")}

    def _log_diagnostics(self, camera: str, sample, diagnostics: DiagnosticArray | None = None):
        """``diagnostics``: the camera's statuses of the sample (ROS's /diagnostics), at ``<camera>/diagnostics``
        as in 0.5; None: decoded here, to raise what is wrong with the sample."""
        key = f"{camera}/{topics.DIAGNOSTICS}"
        if diagnostics is None:
            _check_encoding(key, str(sample.encoding), DiagnosticArray)
            diagnostics = DiagnosticArray.deserialize(sample.payload.to_bytes())
        rr = self.rr
        with self._lock:
            if camera not in self._with_diagnostics:
                self._with_diagnostics.add(camera)
                self._update_blueprint()
            rr.set_time(TIMELINE, timestamp=np.datetime64(diagnostics.header.stamp.to_ns(), "ns"))
            for status in diagnostics.status:
                entity = f"{camera}/diagnostics/{rr.escape_entity_path_part(status.name or 'unnamed')}"
                word, level = self._LEVELS.get(status.level, (str(status.level), "WARN"))
                rr.log(entity, rr.TextLog(f"{status.name} {word}: {status.message}", level=level))
                for kv in status.values:
                    try:
                        value = float(kv.value)
                    except ValueError:
                        continue  # serial, firmware, processing, ...: in the text, not a curve
                    rr.log(f"{entity}/{rr.escape_entity_path_part(kv.key)}", rr.Scalars([value]))
            self.frames[key] += 1

    def _log_info(self, base: str, sample: zenoh.Sample):
        _check_encoding(str(sample.key_expr), str(sample.encoding), CameraInfo)
        info = CameraInfo.deserialize(sample.payload.to_bytes())
        with self._lock:
            if self._frame_id.get(base) != info.header.frame_id:
                self._frame_id[base] = info.header.frame_id
                self._place(camera_of(base))
                self._update_blueprint()
            self._log_pinhole(base, info)

    def _log_pinhole(self, base: str, info: CameraInfo):
        """A stream's calibration as its pinhole, when it changed. Called with the lock held."""
        calibration = (info.width, info.height, tuple(np.asarray(info.k, float)))
        if self._calibration.get(base) == calibration:
            return
        self._calibration[base] = calibration
        rr = self.rr
        # static, as the streams' poses: logged once per calibration, it must reach a viewer that connects later
        # (--serve keeps a bounded buffer, from which images push older messages; without the pinhole a viewer
        # shows no 2D stream in the 3D view) and hold for every frame, whatever its stamp
        rr.log(base, rr.Pinhole(image_from_camera=np.asarray(info.k, float).reshape(3, 3),
                                resolution=[info.width, info.height], camera_xyz=rr.ViewCoordinates.RDF,
                                image_plane_distance=FRUSTUM_M), static=True)

    def _log_image(self, base: str, sample: zenoh.Sample):
        _check_encoding(str(sample.key_expr), str(sample.encoding), CompressedImage)
        message = CompressedImage.deserialize(sample.payload.to_bytes())
        original, codec = parse_format(message.format)
        rr = self.rr
        if original in _SIXTEEN_BIT:
            pixels, encoding = decompress(message)
            if pixels.dtype != np.uint16:
                raise ProtocolError(f"{base}: {original} decoded to {pixels.dtype}, not 16-bit")
            archetype = rr.DepthImage(pixels, meter=1000.0) if encoding == "16UC1" else rr.Image(pixels)
        else:
            archetype = rr.EncodedImage(contents=bytes(message.data), media_type=_MEDIA_TYPES[codec])
        with self._lock:
            if original in _SIXTEEN_BIT and base not in self._sixteen_bit:
                self._sixteen_bit.add(base)
                self._update_blueprint()  # depth and IR views go last
            rr.set_time(TIMELINE, timestamp=np.datetime64(message.header.stamp.to_ns(), "ns"))
            rr.log(base, archetype)
            self._log_age(base, stamps.age_at_send_ns(sample), message.header.stamp.to_ns(), _seq(sample))
            self.frames[base] += 1

    def _log_bodies(self, camera: str, sample: zenoh.Sample):
        key = str(sample.key_expr)
        result = json.loads(sample.payload.to_bytes())
        if result.get("v") != BODIES_VERSION:
            raise ProtocolError(f"{key}: bodies version {result.get('v')}, this bridge reads {BODIES_VERSION}")
        skeleton = SKELETONS.get(result["model"])
        if skeleton is None:
            raise NotImplementedError(f"{key}: body model {result['model']!r} (known: {', '.join(SKELETONS)})")
        joints = list(skeleton)
        entity = key
        rr = self.rr
        with self._lock:
            if self._bodies_frame.get(entity) != (camera, result["frame_id"]):
                self._bodies_frame[entity] = (camera, result["frame_id"])
                self._place(camera)
                self._update_blueprint()
            if entity not in self._bodies_at:
                rr.log(entity, rr.AnnotationContext([rr.ClassDescription(
                    info=(0, result["model"]),
                    keypoint_annotations=[(k, name) for k, name in enumerate(joints)],
                    keypoint_connections=[(joints.index(parent), k) for k, parent in enumerate(skeleton.values())
                                          if parent is not None])]), static=True)
                self._bodies_at[entity] = set()
            rr.set_time(TIMELINE, timestamp=np.datetime64(result["stamp_ns"], "ns"))
            self._results[entity] = (time.monotonic(), result["stamp_ns"])
            drawn = set()
            for body in result["bodies"]:
                positions = np.array([body["joints"][name]["position_mm"] for name in joints], np.float32) / 1000
                rr.log(f"{entity}/{body['id']}",
                       rr.Points3D(positions, class_ids=0, keypoint_ids=np.arange(len(joints))))
                drawn.add(body["id"])
            for gone in self._bodies_at[entity] - drawn:
                rr.log(f"{entity}/{gone}", rr.Clear(recursive=False))
            self._bodies_at[entity] = drawn
            self._log_age(key, stamps.age_at_send_ns(sample), result["stamp_ns"], _seq(sample))
            self.frames[key] += 1

    def _on_transforms(self, camera: str, message: TFMessage):
        tree = {t.child_frame_id: (t.header.frame_id, rotation_of(t.transform.rotation),
                                   np.array([t.transform.translation.x, t.transform.translation.y,
                                             t.transform.translation.z]))
                for t in message.transforms}
        with self._lock:
            # /tf_static carries the transforms of every program, each in messages of its own: kept together, as a tf
            # buffer keeps them (a message of another program does not take the place of this camera's)
            self._tf.setdefault(camera, {}).update(tree)
            tree = self._tf[camera]
            # a fixed camera's pose in the room (xblick cam --pose): the root of its tree is the world, drawn z up
            if not self._in_world and any(parent == topics.WORLD for parent, _, _ in tree.values()):
                self.rr.log("/", self.rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
                self._in_world = True
            self._place(camera)
            self._update_blueprint()

    def _own(self, camera: str) -> set[str]:
        """The frames of a camera: those of its streams, bodies and boxes, and every frame they hang off on
        /tf_static. Called with the lock held."""
        frames = {f for b, f in self._frame_id.items() if f is not None and not ros.is_topic(b)
                  and (camera_of(b) if b in self.bases else cloud_camera(b)) == camera}
        frames |= {f for c, f in self._bodies_frame.values() if c == camera}
        frames |= {f for k, f in self._detections_frame.items() if camera_of(camera_of(k)) == camera}
        return _hung_off(frames, {child: parent for child, (parent, _, _) in self._tf.get(camera, {}).items()})

    def _on_path_static(self, key: str, message: TFMessage):
        with self._lock:
            self._path_parents[key].update({t.child_frame_id: t.header.frame_id for t in message.transforms})

    def _on_camera_path(self, key: str, camera: str, message: TFMessage):
        """A message on ROS's ``/tf`` for the path of a camera (``camera_path``): its transforms from the world to the
        camera's frames (those of its info records and of its bridged streams, and the frames they hang off on
        /tf_static), the others left out."""
        if self._error is not None:
            return
        with self._lock:
            own = _hung_off(self._path_frames[key] | self._own(camera), self._path_parents[key])
        mine = [t for t in message.transforms if t.header.frame_id == topics.WORLD and t.child_frame_id in own]
        if mine:
            self._on_trajectory(key, TFMessage(transforms=mine))

    def _pose(self, camera: str, frame: str) -> tuple[str, np.ndarray, np.ndarray]:
        """(root frame, rotation, translation) of a frame in the root of the camera's transform tree."""
        tree = self._tf.get(camera, {})
        rotation, translation, seen = np.eye(3), np.zeros(3), {frame}
        while frame in tree:
            parent, r, t = tree[frame]
            if parent in seen:
                raise ProtocolError(f"{topics.tf_static(camera)}: the transforms form a cycle through {parent!r}")
            seen.add(parent)
            rotation, translation, frame = r @ rotation, r @ translation + t, parent
        return frame, rotation, translation

    def _place(self, camera: str):
        """Log the pose of every stream and of the bodies of a camera whose frame is known, where it changed (Rerun:
        parent from child, as tf2). Called with the lock held."""
        rr = self.rr
        entities = {b: self._frame_id.get(b) for b in self.bases if not ros.is_topic(b) and camera_of(b) == camera}
        entities.update({c: self._frame_id.get(c) for c in self.clouds
                         if not ros.is_topic(c) and cloud_camera(c) == camera})
        entities.update({e: f for e, (c, f) in self._bodies_frame.items() if c == camera})
        for key, frame in self._detections_frame.items():
            if camera_of(camera_of(key)) == camera:
                entities[key] = frame
        for entity, frame in entities.items():
            if frame is None:
                continue
            _, rotation, translation = self._pose(camera, frame)
            pose = (tuple(rotation.reshape(-1)), tuple(translation))
            if self._placed.get(entity) != pose:
                self._placed[entity] = pose
                rr.log(entity, rr.Transform3D(translation=translation, mat3x3=rotation), static=True)

    def _update_blueprint(self):
        """The layout: one 3D view, one 2D view per stream (time series beneath); a stream in the frame tree of a
        camera's bodies or 3D boxes shows them projected into its image (Rerun draws no 3D content below a pinhole, so
        they sit beside the streams and the view names them). Sent again when that changes (once-mode: only while
        ``_layout_due``); called with the lock held."""
        if not self._layout_due:
            return

        def root(frame: str, camera: str) -> str:
            return self._pose(camera, frame)[0]

        # entity -> (camera, frame), of what is bridged now
        drawn_in_3d = {e: cf for e, cf in self._bodies_frame.items()
                       if any(zenoh.KeyExpr(k).intersects(zenoh.KeyExpr(e)) for k in self.bodies)}
        drawn_in_3d.update({k: (camera_of(camera_of(k)), f) for k, f in self._detections_frame.items()
                            if k in self.detections})
        overlays = {b: [e for e, (c, f) in sorted(drawn_in_3d.items())
                        if c == camera_of(b) and root(self._frame_id[b], c) == root(f, c)]
                    for b in self.bases if self._frame_id.get(b) is not None}
        overlays = {b: es for b, es in overlays.items() if es}
        # the images: colour before depth and IR, those with a node's results in them first
        order = sorted(self.bases, key=lambda b: (b in self._sixteen_bit, b not in overlays, b))
        layout = (tuple(order), sorted((b, tuple(es)) for b, es in overlays.items()), sorted(self._with_imu),
                  sorted(self._with_diagnostics), sorted(self._classifications), self._with_ages())
        if layout == self._layout:
            return
        self._layout = layout
        self._overlays = overlays
        rrb = self.rr.blueprint
        # the 3D view on the left; on the right the images, below them classifications, IMU and diagnostics as tabs
        images = [rrb.Spatial2DView(origin=b, name=b,
                                    contents=["$origin/**"] + [f"{e}/**" for e in overlays.get(b, [])])
                  for b in order]
        series = [rrb.TextLogView(origin=key, name=key) for key in sorted(self._classifications)]
        series += [rrb.TimeSeriesView(origin=f"{camera}/imu", name=f"{camera}/imu")
                   for camera in sorted(self._with_imu)]
        for camera in sorted(self._with_diagnostics):
            series += [rrb.TextLogView(origin=f"{camera}/diagnostics", name=f"{camera}/diagnostics"),
                       rrb.TimeSeriesView(origin=f"{camera}/diagnostics", name=f"{camera}/diagnostics values")]
        if self._with_ages():
            series += [rrb.TextDocumentView(origin="ages_now", name="rates and ages now"),
                       rrb.TimeSeriesView(origin="rates", name="rate Hz"),
                       rrb.TimeSeriesView(origin="ages", name="age at send ms"),
                       rrb.TimeSeriesView(origin="ages_received", name="age at receive ms")]
        side = ([rrb.Grid(*images)] if images else []) + ([rrb.Tabs(*series)] if series else [])
        if len(side) == 2:
            side = [rrb.Vertical(*side, row_shares=[3, 1])]
        self.rr.send_blueprint(rrb.Blueprint(rrb.Horizontal(rrb.Spatial3DView(origin="/", name="3D"), *side)))
        self.layout_sent = True

    def _with_ages(self) -> bool:
        """The layout has the rates' and ages' views: once an age came, or in once-mode whenever ages are on."""
        return bool(self._age_now) or (self._ages and self._layout_once)

    def check(self):
        """Raise the error a callback met, if any."""
        if self._error is not None:
            raise self._error
        for transforms in self._transforms:
            transforms.check()
        for reader in self._detection_readers + self._world_readers:
            reader.check()

    def close(self):
        forget_at_exit(self)
        self._closed.set()
        for thread in (self._stale_thread, self._layout_thread):
            if thread is not None:
                thread.join()
        self._stale_thread = self._layout_thread = None
        for _, stop in self._cloud_threads:
            stop.set()
        with self._select_lock:
            for kind, key in list(self._entry_subs):
                self._unsubscribe(kind, key)
            for camera in list(self._camera_subs):
                for reader in self._camera_subs.pop(camera):
                    reader.close()
        self._transforms = []
        self._detection_readers = []
        self._world_readers = []
