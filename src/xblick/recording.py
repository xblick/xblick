"""Recordings of xblick's topics as MCAP files, and playing them back: ``xblick record``, ``xblick play``.

MCAP (mcap.dev) is rosbag2's default storage: a recording opens in ``ros2 bag``, Foxglove and every MCAP reader. A
recording of 0.6 (docs/project/one-wire-format-spec.md, section 15.1 rule 4) names each typed channel by its ROS topic,
with its type's definition as the schema (``ros2msg``, msgdefs.py) and its ``topic_type_hash``, as ``ros2 bag record``
writes it, and no Zenoh key; a key of ours (JSON, such as a world's events or bodies) keeps its Zenoh key and encoding
in the channel's metadata. Streams and detections also keep their publisher's info record, so that ``play`` serves them
as their publishers did.

**What is recorded.** What ``xblick rerun`` finds (``find_streams``, looked for again every few seconds): every
image stream's compressed form (``image_raw/compressed``, JPEG or lossless PNG, or ``image_raw/compressedDepth`` for
RVL) and ``camera_info``; label images the same; detections; point clouds (``cloud``) only with ``points``: they are
large and come again from depth and colour. Streams without a compressed form (float disparity, feature maps) are left
out. And, by topic below each namespace: a robot's ``joint_states``, ``odom``, ``wrench/*`` and commands, each camera's
``imu`` and bodies, a node's ``tf`` and ``odom`` (``<camera>/<node>/...``, e.g. cuVSLAM's), and ROS's global ``/tf``,
``/tf_static`` and ``/diagnostics``. ``/tf_static`` is one channel: each message holds every static transform of the
file so far, offered transient local, as tf2's static broadcaster sends them (``ros2 bag play`` then feeds a late tf2
listener); it is also asked for at the start of each file, as it is published once. The recorder reads what goes over
the network, never shared memory, so it runs on any PC that reaches the robot's routers. Cameras of stock ROS nodes
(ros.camera_streams, below ``prefix``) are recorded under their topics as they are: of an image topic ``T`` the one
of image_transport's ``T/compressedDepth``, ``T/compressed`` and ``T`` that keeps its encoding (``ros_record_form``),
and its ``camera_info`` beside it (ROS's convention); with ``points`` its PointCloud2 topics.

**One node records and plays** (``Recorder``; ``xblick record`` starts it recording, ``xblick play`` playing,
both take every command later). On our key ``xblick/<domain>/<name>/control`` (plain text or JSON ``{"command": ...}``) it takes

* ``record``: a new file ``<dir>/<name>_<UTC time>.mcap``, and after ``split`` seconds the next one; refused while it
  plays (it would record its own playback);
* ``play`` with ``files`` (relative to ``<dir>``, or absolute; played one after another) and optionally ``rate``,
  ``loop``, ``prefix``, ``keys`` and ``cuda_device`` (``Player``); ends a playback before, refused while it records;
* ``pause`` and ``resume`` (a playback), ``stop`` (what it does: the file is complete, or the playback ends).

* ``step`` (a playback in lockstep, below) with ``frames``, ``until_ns`` or ``key``.

It publishes its state (JSON: ``state`` idle, starting (record: until ready), recording, playing or paused, with the
file's or the playback's numbers) on ``xblick/<domain>/<name>/status`` every second and answers a query there; a refused
command's reason is its ``refused``.
While it does not record it subscribes to nothing (the publishers encode nothing for it). The control key is a
queryable too: a command sent as a query (``request``) is answered once it took effect, with its result (JSON
``{"v":1,"ok":true,"command":...,"result":{...}}``, or ``"ok":false`` with ``refused`` or ``error``). Such a command
may name its node and carry a deadline (session.CommandQuery): the node is checked on receipt, the deadline just
before the command acts, inside its locks (record: before it subscribes; play: before it ends a playback that runs;
stop: before it ends a playback, then the recording; pause, resume, step: before the playback is told). Refused, it
is an error reply. A play acts in two steps: building the new playback (a decoder, CUDA) comes after the check and
can take longer than the deadline. A put on the control key has neither check, so a ``play`` that asks for command
channels (``commands``, or keys that can name one: a pattern with a part ``command``, or an exact name) is refused
there with one line and taken only as a query with our command object.

**Recording a simulation.** ``record`` with ``keys`` (a list of key expressions) subscribes to exactly those (no
discovery), looks for their publishers and answers *ready* once it is subscribed to all of them, with the keys it
found a publisher for (``publishers``: blocking publishers' counts, and streams' info records) and the literal ones it
did not (``missing``); ``file`` names the file (one, not split). ``log_time``: ``receive`` (the default: when it came)
or ``header`` (the message's own stamp: header, the first transform of a TFMessage, a Clock, a JSON sample's
``stamp_ns``; the simulated time, so that a recording plays back on the simulation's time line). ``blocking``: for
the keys of blocking publishers (those that asked for it, ``blocking=True``; they answer ``<key>/sent`` with their
counts) the recorder blocks instead of dropping (its queue full, Zenoh holds them up, they block too), refuses to start
if one does not yet know of its subscription, and at ``stop`` checks each: every sample put after *ready* must be in
the file (by the attachment's seq; a key whose blocking publisher appears later, from its first sample on). A mismatch
is an error (RecordingError; ``ok`` false over Zenoh), and the file's metadata record ``xblick_recording`` says
what was checked. Every other key (dropping publishers', the default, e.g. a robot's) it records as they come and
drops when behind, never blocking for them nor checking them: ready lists them as ``dropping``, stop reports their
received and dropped samples. The defaults never block: nothing is held up by a recording unless it asked for it. ``Recording`` runs it in-process on a private
session.

**Playback.** ``Player`` publishes a recording's samples on their topics and keys (below ``prefix``, by default
none: as the robot would; ROS's global ``/tf``, ``/tf_static`` and ``/diagnostics`` take no prefix), at the recorded
pace, with the recorded stamps and the source ``play``: a node reading them cannot tell them from the robot's. A
recording of 0.5 (its channels name 0.5's Zenoh keys) is mapped to the topics of 0.6 (spec 15.1). Every channel plays,
of a recording of ours or of another program, a type xblick lacks with the hash of its schema; a command channel only
with ``commands`` or when ``keys`` names it (``Player._wanted``, spec 15.1.2); ``xblick play`` asks on a terminal
(``command_channels``).
Looped, each pass moves every stamp (headers, transforms, a JSON sample's ``stamp_ns``; not ``tf_static``) on by the
recording's length and one period of its slowest channel, so that time goes on as a camera's does: nodes that take
only newer frames go on as well.
Each image stream goes out through a ``CameraPublisher`` as a camera's does: the recorded JPEG or PNG as it is to
compressed subscribers, decoded once into the shared-memory ring (and with ``cuda_device`` into a CUDA ring) for the
nodes on this PC, and raw; with its recorded ``camera_info``. It answers ``<base>/info`` for streams and detections, and
``/tf_static`` from its publisher's cache. ``pace``: ``wall`` (the default: the recorded pace, times ``rate``), or in lockstep:
``step`` (a frame, the messages of one log time, only when told: :meth:`Player.step`, the command ``step``) or
``clock`` (up to the time of each rosgraph_msgs/Clock sample on the key ``clock``, e.g. a policy's clock); in lockstep
every key blocks instead of dropping, so that a reader gets every frame.
"""

from __future__ import annotations

import array
import bisect
import dataclasses
import datetime
import fnmatch
import json
import logging
import queue
import re
import threading
import time
from pathlib import Path

import numpy as np
import zenoh

from . import _core, declaration, ros, topics
from .camera import (FIND_PERIOD, INFO_VERSION, SENT_VERSION, CameraPublisher, JsonPublisher, ProtocolError, _tail,
                     _undeclare, blocking_qos, find_streams)
from .codecs import CODEC_ENCODINGS, JPEG, RVL, decompress, parse_format
from .encodings import EncodingError, image_to_numpy
from .encodings import info as encoding_info
from .msg import CameraInfo, Clock, CompressedImage, DiagnosticArray, Image, Message, PointCloud2, TFMessage, Time
from .msgdefs import MSGDEFS
from .parameters import Parameters
from .session import (CommandQuery, CommandRefused, answer_attachment, close_at_exit, forget_at_exit, join_at_exit,
                      node_id, one_node, refuse, replies)
from .session import command as send_once
from .stamps import header_stamp  # recording.header_stamp: its old home

log = logging.getLogger("xblick")

STATUS_VERSION = 3
REPLY_VERSION = 1  # of a request's reply
COMMANDS = ("record", "stop", "play", "pause", "resume", "step")
RECORD_OPTIONS = ("keys", "blocking", "log_time", "file", "ready_timeout")
# a video playback's options (video.VideoPlayer, video.SHARED and PER_VIDEO): xblick recorder play sends them too
VIDEO_OPTIONS = ("streams", "offsets_ms", "camera_infos", "frame_ids", "poses", "size", "scale", "start", "end",
                 "fps", "hfov", "vfov")
PLAY_OPTIONS = ("files", "rate", "loop", "prefix", "keys", "cuda_device", "pace", "clock", "commands",
                "command_node", "command_wait_s") + VIDEO_OPTIONS
# A playback of command channels (spec 15.1.2, B3 and B4 of the third review): it waits at most COMMAND_WAIT_S s for
# its command readers before the pace starts; a command channel's message later than one recorded period of its
# channel at the rate, at least COMMAND_LATE_S s, after it was due ends the command channels (no catching up)
COMMAND_WAIT_S = 5.0
COMMAND_LATE_S = 0.05
LIVE_LOOK_S = 1.0  # xblick play looks this long for live publishers of the topics it plays unasked (live_channels)
STEP_OPTIONS = ("frames", "until_ns", "key")
OPTIONS = {"record": RECORD_OPTIONS, "play": PLAY_OPTIONS, "step": STEP_OPTIONS}
LOG_TIMES = ("receive", "header")
PACES = ("wall", "step", "clock")
# keys of the topics that are not streams, below a namespace (the robot's, e.g. robot; its cameras' are <ns>/<camera>;
# a simulation's world, e.g. sim, has tf, clock and events; a robot's controllers report below {ns}/controller)
# ROS's global tf, tf_static and diagnostics (spec 9.3) besides them
PATTERNS = ("{ns}/joint_states", "{ns}/odom", "{ns}/wrench/*", "{ns}/command/*", "{ns}/controller/**",
            "{ns}/clock", "{ns}/events", "{ns}/*/imu", "{ns}/*/bodies", "{ns}/*/*/bodies", "{ns}/*/*/odom",
            "tf", "tf_static", "diagnostics")
CDR = "application/cdr;"
JSON = "application/json"
READY_TIMEOUT = 2.0  # s a record with keys looks for their publishers at most
STOP_TIMEOUT = 5.0  # s a blocking stop waits at most for the publishers' counts and the samples still under way
GID_HEX = re.compile(r"[0-9a-f]{32}")  # a publisher's gid in a count's key and record (spec 11)
METADATA = "xblick_recording"      # the MCAP metadata record of a recording with keys: what was recorded and checked


class RecordingError(RuntimeError):
    """A recording that is not what was asked for: a blocking recording that lost samples, or could not be checked.
    ``result`` has the numbers (Recorder.stop's)."""

    def __init__(self, message: str, result: dict | None = None):
        super().__init__(message)
        self.result = result


def import_mcap():
    """The mcap module, or a message on how to install it."""
    try:
        import mcap.reader
        import mcap.writer
    except ModuleNotFoundError as error:
        if error.name != "mcap":
            raise
        from .extras import missing_extra

        raise SystemExit(missing_extra("xblick record and play need the mcap package", "record")) from error
    return mcap


def control_key(name: str, domain: int) -> str:
    """The record and play node's commands: our key ``xblick/<domain>/<name>/control``."""
    return topics.own(domain, f"{topics.check_name(name)}/control")


def status_key(name: str, domain: int) -> str:
    """Its status: our key ``xblick/<domain>/<name>/status``."""
    return topics.own(domain, f"{topics.check_name(name)}/status")


def position_text(play: dict) -> str:
    """Where a playback is, from its status's ``play``: ``at 8.0 s of 12.0 s`` (a recording has its length; a video's
    status has none), and looped ``, pass 2``. The position is within the pass, so a loop's goes back to 0 at each
    pass: the pass (counted from 1) says how far it went."""
    text = f"at {play.get('position_s', 0.0):.1f} s"
    if play.get("duration_s"):
        text += f" of {play['duration_s']:.1f} s"
    if play.get("loop"):
        text += f", pass {play.get('passes', 0) + 1}"
    return text


def parse_command(payload: bytes) -> tuple[str, dict]:
    """(command, its options) of a control sample: plain text, or JSON ``{"command": ..., <options>}`` (OPTIONS:
    ``record``'s, ``play``'s with ``files`` required, ``step``'s)."""
    text = payload.decode().strip()
    request = json.loads(text) if text.startswith("{") else {"command": text}
    command = request.pop("command", None)
    if command not in COMMANDS:
        raise ValueError(f"control: {command!r}, one of {', '.join(COMMANDS)} expected")
    allowed = OPTIONS.get(command, ())
    unknown = set(request) - set(allowed)
    if unknown:
        raise ValueError(f"control: {command} takes {', '.join(allowed) or 'no options'}, not {sorted(unknown)}")
    if command == "play" and not request.get("files"):
        raise ValueError(f"control: play takes {', '.join(PLAY_OPTIONS)} (files required)")
    return command, request


def check_keys(keys) -> list[str]:
    """Key expressions to record: ROS name tokens, or the wildcards ``*`` and ``**``; at least one."""
    if isinstance(keys, str) or not keys:
        raise ValueError(f"keys {keys!r}: a list of key expressions")
    checked = []
    for key in keys:
        tokens = str(key).strip("/").split("/")
        topics.check_name("/".join(t for t in tokens if t not in ("*", "**")) or "x")
        checked.append("/".join(tokens))
    if len(set(checked)) != len(checked):
        raise ValueError(f"keys {keys}: one of them twice")
    return checked


def is_literal(key: str) -> bool:
    return "*" not in key


def compressed_form(record: dict):
    """The topic function of an image stream's compressed form by its info record: ``compressed``, else
    ``compressed_depth`` (an RVL stream's, spec 9.1); None for a stream without one."""
    transports = record.get("transports", ())
    if "compressed" in transports:
        return topics.compressed
    if "compressed_depth" in transports:
        return topics.compressed_depth
    return None




ROS_COPY = "xblick_ros_copy"  # channel metadata of a copy for ROS's tools (ROS's /tf_static): not played back
# rosbag2's offered_qos_profiles of tf2's static broadcaster (reliable, transient local, depth 1), as ros2 bag record
# writes it: ros2 bag play then offers the copy transient local, so that a tf2 listener that starts later gets it
TF_STATIC_QOS_PROFILE = (
    "- history: keep_last\n  depth: 1\n  reliability: reliable\n  durability: transient_local\n  deadline:\n"
    "    sec: 9223372036\n    nsec: 854775807\n  lifespan:\n    sec: 9223372036\n    nsec: 854775807\n"
    "  liveliness: automatic\n  liveliness_lease_duration:\n    sec: 9223372036\n    nsec: 854775807\n"
    "  avoid_ros_namespace_conventions: false")


class _File:
    """One MCAP file being written: its channels and schemas. Used by the writer thread only."""

    def __init__(self, path: Path, compression: str, own=None):
        mcap = import_mcap()
        self.path = path
        self.own = own  # the Zenoh key of one of our keys (a name below xblick/<domain>/)
        self._stream = open(path, "wb")  # noqa: SIM115 - closed by finish()
        self._writer = mcap.writer.Writer(self._stream, compression=mcap.writer.CompressionType[compression.upper()])
        self._writer.start(profile="ros2", library=f"xblick {_core.__version__}")
        self._schemas: dict[str, int] = {}
        self._channels: dict[tuple[str, str], int] = {}
        self._static: dict[str, object] = {}  # child frame -> its TransformStamped, of every camera's tf_static so far
        self.messages = 0  # the samples recorded
        self.bytes = 0

    def _schema(self, name: str) -> int:
        if name not in self._schemas:
            self._schemas[name] = self._writer.register_schema(name, "ros2msg", MSGDEFS[name].encode())
        return self._schemas[name]

    def _channel(self, key: str, encoding: str, info: dict | None) -> int:
        """A channel of 0.6 (spec 15.1.4): a typed one named by its topic ``/<key>``, with its schema and no Zenoh
        key; a JSON one (a key of ours) keeps its Zenoh key in the metadata; ROS's /tf_static offered transient
        local, as rosbag2 records tf2's."""
        channel = self._channels.get((key, encoding))
        if channel is not None:
            return channel
        schema, message_encoding = 0, encoding  # unknown types: unchanged, under their encoding
        metadata = {}
        if encoding.startswith(CDR):
            name = encoding[len(CDR):]
            if name in MSGDEFS:
                schema, message_encoding = self._schema(name), "cdr"
            if name in ros.TYPE_HASHES:
                metadata["topic_type_hash"] = ros.hash_of(name)
            if key == topics.TF_STATIC:
                metadata["offered_qos_profiles"] = TF_STATIC_QOS_PROFILE
        else:
            if encoding == JSON:
                message_encoding = "json"
            metadata.update({"zenoh_key": self.own(key), "zenoh_encoding": encoding})
        if info is not None:
            metadata["xblick_info"] = json.dumps(info, separators=(",", ":"))
        channel = self._writer.register_channel(key if ros.is_topic(key) else f"/{key}", message_encoding, schema,
                                                metadata)
        self._channels[(key, encoding)] = channel
        return channel

    def write(self, key: str, encoding: str, payload: bytes, log_ns: int, received_ns: int, info: dict | None):
        """One sample, logged at ``log_ns``, published (MCAP's publish time) at ``received_ns``, when it came. A
        message on ROS's /tf_static goes in with every static transform of the file so far (one publisher's cache
        of depth 1 then holds all of them, as tf2's static broadcaster sends them)."""
        if key == topics.TF_STATIC and encoding == CDR + TFMessage.TYPE:
            try:
                for t in TFMessage.deserialize(payload).transforms:
                    self._static[t.child_frame_id] = t
                payload = bytes(TFMessage(transforms=list(self._static.values())).serialize())
            except Exception as error:  # noqa: BLE001 - a sample that does not decode stays recorded as it is
                log.warning(f"/{key}: no TFMessage ({error}); recorded as it came")
        channel = self._channel(key, encoding, info)
        self._writer.add_message(channel, log_ns, payload, received_ns)
        self.messages += 1
        self.bytes += len(payload)

    def metadata(self, name: str, values: dict):
        """An MCAP metadata record: string values (others as JSON)."""
        self._writer.add_metadata(name, {k: v if isinstance(v, str) else json.dumps(v, separators=(",", ":"))
                                         for k, v in values.items()})

    def finish(self):
        self._writer.finish()
        self._stream.close()


ROSBAG_METADATA = "metadata.yaml"  # a rosbag2 directory's file (ros2 bag record -o <dir>)
SQLITE_MAGIC = b"SQLite format 3\x00"  # rosbag2's sqlite3 storage (.db3)


class RosbagError(ValueError):
    """A rosbag2 that xblick play cannot read: the sqlite3 storage, or a directory without MCAP files."""


def rosbag_files(path: str | Path) -> list[Path]:
    """The files to play for ``path``: a rosbag2 directory (it has metadata.yaml) is its MCAP files in the order of
    metadata.yaml's ``relative_file_paths`` (the order they were recorded in; by name ``bag_10`` would come before
    ``bag_2``), another path itself. RosbagError for rosbag2's sqlite3 storage (a directory of .db3 files, or such a
    file), for a bag rosbag2 compressed (its files or its messages), for a metadata.yaml without
    ``relative_file_paths`` and for a file it names that is missing or not MCAP."""
    path = Path(path)
    if path.is_dir() and (path / ROSBAG_METADATA).is_file():
        metadata = rosbag_metadata(path / ROSBAG_METADATA)
        if metadata["compression_format"] or metadata["compression_mode"] not in ("", "none", "NONE"):
            raise RosbagError(
                f"{path}: a rosbag2 with rosbag2's compression (compression_mode {metadata['compression_mode'] or '?'}, "
                f"compression_format {metadata['compression_format'] or '?'}); xblick play reads uncompressed MCAP "
                "files only. Convert it with ros2 bag convert -i BAG -o OUT.yaml, OUT.yaml naming an output bag with "
                "storage_id: mcap and no compression_mode")
        names = metadata["relative_file_paths"]
        if names is None:
            if any(path.glob("*.db3")):
                raise RosbagError(sqlite_text(path))
            raise RosbagError(f"{path}: its {ROSBAG_METADATA} has no relative_file_paths (the order of its files); "
                              "ros2 bag reindex writes it")
        if not names:
            raise RosbagError(f"{path}: a rosbag2 directory without MCAP files")
        files = [path / name for name in names]
        for f in files:
            if f.suffix == ".db3":
                raise RosbagError(sqlite_text(path))
            if f.suffix != ".mcap":
                raise RosbagError(f"{path}: {f.name} (in {ROSBAG_METADATA}) is no MCAP file")
            if not f.is_file():
                raise RosbagError(f"{path}: {f.name} (in {ROSBAG_METADATA}) is missing")
        return files
    if path.is_file():
        if path.suffix == ".zstd":
            raise RosbagError(f"{path}: a file of a rosbag2 with rosbag2's compression; xblick play reads uncompressed "
                              "MCAP files only (zstd -d makes the MCAP file of it)")
        with open(path, "rb") as stream:
            if stream.read(len(SQLITE_MAGIC)) == SQLITE_MAGIC:
                raise RosbagError(sqlite_text(path))
    return [path]


def rosbag_metadata(path: Path) -> dict:
    """What ``rosbag_files`` needs of a rosbag2's metadata.yaml, as rosbag2 writes it (block style, the keys below
    ``rosbag2_bagfile_information``): ``relative_file_paths`` (a list, None without the key), ``compression_format``
    and ``compression_mode`` ("" without them). The list may be a block (``- name`` lines) or a flow ``[a, b]``."""
    found = {"relative_file_paths": None, "compression_format": "", "compression_mode": ""}
    lines = path.read_text().splitlines()
    i = 0
    while i < len(lines):
        line = lines[i].split(" #")[0].rstrip()
        key, sep, rest = line.strip().partition(":")
        indent = len(line) - len(line.lstrip(" "))
        i += 1
        if not sep or key not in found:
            continue
        rest = rest.strip()
        if key != "relative_file_paths":
            found[key] = rest.strip("'\"")
            continue
        if rest.startswith("["):
            found[key] = [n.strip().strip("'\"") for n in rest.strip("[]").split(",") if n.strip()]
            continue
        names = []
        while i < len(lines):
            item = lines[i].split(" #")[0].rstrip()
            if not item.strip():
                i += 1
                continue
            if len(item) - len(item.lstrip(" ")) < indent or not item.strip().startswith("- "):
                break
            names.append(item.strip()[2:].strip().strip("'\""))
            i += 1
        found[key] = names
    return found


def sqlite_text(path: Path) -> str:
    return (f"{path}: a rosbag2 in the sqlite3 storage; xblick play reads rosbag2's MCAP storage only. Convert it "
            "with ros2 bag convert -i BAG -o OUT.yaml, OUT.yaml naming an output bag with storage_id: mcap and "
            "all_topics: true; or record with ros2 bag record -s mcap")


# message types of commands (command_type): a channel of one is a command channel, whatever its name
COMMAND_TYPES = frozenset({"geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped", "moveit_msgs/msg/RobotState"})
COMMAND_TYPE_PACKAGES = ("trajectory_msgs/", "control_msgs/")


def command_type(type_name: str | None) -> bool:
    """Whether ``type_name`` carries commands to a robot: geometry_msgs' Twist and TwistStamped (a base's
    ``/cmd_vel``), every type of trajectory_msgs and control_msgs, and a controller's command of ours
    (moveit_msgs/msg/RobotState, controller.py)."""
    return type_name is not None and (type_name in COMMAND_TYPES or type_name.startswith(COMMAND_TYPE_PACKAGES))


# The channels that play without being confirmed (spec 15.1.2). This is an allow-list on purpose, not a list of
# command types: a recording can hold any type of any program (ros2_control's std_msgs/Float64MultiArray on
# /forward_position_controller/commands, Isaac Sim's sensor_msgs/JointState on /joint_command, nav2's
# geometry_msgs/PoseStamped on /goal_pose, a custom type, an action's or a service's topics), and no list of command
# names and types can ever be complete. A channel plays unasked only when its type is camera or sensor data and its
# name is no command name; every other channel can move a robot, and the user confirms it.
DATA_TYPES = frozenset({
    "sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/CameraInfo",
    "sensor_msgs/msg/PointCloud2", "sensor_msgs/msg/Imu", "rosgraph_msgs/msg/Clock",
    "vision_msgs/msg/Detection2DArray", "vision_msgs/msg/Detection3DArray", "vision_msgs/msg/Classification",
    "xblick_msgs/msg/CompressedPointCloud2", "xblick_msgs/msg/Rays", "xblick_msgs/msg/ShmImage",
    "xblick_msgs/msg/CudaImage", "xblick_msgs/msg/ShmPointCloud2", "xblick_msgs/msg/CudaPointCloud2"})
# types that are data only on topics of these names (the last part of the played topic): a JointState elsewhere is
# Isaac Sim's /joint_command; a DiagnosticArray on /<X>/status is a controller's status, whose clock (zid, clock_ns)
# would stop every live command sender (spec 9.10.7). Decided 2026-11-29: beyond the review's list are a robot's odom
# and wrench/<sensor>, a controller's record, a world's bodies and the JSON events and bodies of our keys.
DATA_TOPICS = {"tf2_msgs/msg/TFMessage": ("/tf", "/tf_static")}  # data only on these whole topics, else a target
DATA_NOT_NAMED = {"diagnostic_msgs/msg/DiagnosticArray": ("status",)}  # data but on topics of these names
DATA_TYPES_BY_NAME = {
    "sensor_msgs/msg/JointState": ("joint_states",),
    "tf2_msgs/msg/TFMessage": ("bodies",),
    "nav_msgs/msg/Odometry": ("odom",),
    "std_msgs/msg/Float64MultiArray": ("record",),
    JSON: ("events", "bodies")}
DATA_BELOW = {"geometry_msgs/msg/WrenchStamped": "wrench"}  # data below a name part: <robot>/wrench/<sensor>
# B6 of the third review: a wrench, a joint state or a tf channel with one of these parts in its recorded name or its
# topic is a target that a controller follows (<ctl>/target/joint_states, robot/wrench/left/target, a 0.5
# <robot>/target/tf that plays on /tf), not data, whatever the tables above say
TARGET_PARTS = frozenset({"target", "reference", "desired", "setpoint", "goal", "cmd"})
TARGET_TYPES = frozenset({"geometry_msgs/msg/WrenchStamped", "sensor_msgs/msg/JointState", "tf2_msgs/msg/TFMessage"})


def names_a_target(name: str, type_name: str | None) -> bool:
    """Whether a channel of a TARGET_TYPES type has a part of TARGET_PARTS in ``name`` (a recorded name or a
    topic): then it is no plain data (spec 15.1.2)."""
    return type_name in TARGET_TYPES and bool(TARGET_PARTS & set(name.strip("/").split("/")))


def plain_data(topic: str, type_name: str | None) -> bool:
    """Whether a channel played on ``topic`` is camera or sensor data by its type (DATA_TYPES, DATA_TOPICS,
    DATA_NOT_NAMED, and DATA_TYPES_BY_NAME and DATA_BELOW on topics of those names), which plays without being
    confirmed (spec 15.1.2). ``type_name``: the schema's name, ``JSON`` for a JSON channel of ours, None when not
    known."""
    parts = topic.strip("/").split("/")
    if type_name is None:
        return False
    if type_name in DATA_NOT_NAMED:
        return parts[-1] not in DATA_NOT_NAMED[type_name]
    return (type_name in DATA_TYPES or "/" + "/".join(parts) in DATA_TOPICS.get(type_name, ())
            or parts[-1] in DATA_TYPES_BY_NAME.get(type_name, ())
            or (type_name in DATA_BELOW and DATA_BELOW[type_name] in parts[:-1]))


def play_topic(key: str, v05: bool, prefix: str = "") -> str:
    """The topic a recorded name plays on (spec 15.1): a 0.5 recording's ``<camera>/tf``, ``<robot>/tf`` and
    ``<world>/tf`` on ROS's ``/tf``, its ``<camera>/tf_static`` on ``/tf_static``, its diagnostics on
    ``/diagnostics``; ROS's global topics without the prefix; every other name ``/<prefix>/<name>``. A controller's
    frames ``<robot>/controller/<ctl>/tf`` and the commanded ``<robot>/command/tf`` keep their own topics (spec
    9.6, 9.7): a name with a part ``controller`` or ``command`` never goes to ``/tf``. ``v05``: a channel of a
    recording of 0.5 (``of_05``)."""
    last = key.rpartition("/")[2]
    own_tf = bool({"controller", topics.COMMAND} & set(key.split("/")[:-1]))
    if key in (topics.TF, topics.TF_STATIC, topics.DIAGNOSTICS) or (
            v05 and last in (topics.TF, topics.TF_STATIC, topics.DIAGNOSTICS) and not own_tf):
        return "/" + last
    return topics.topic(f"{prefix}/{key}" if prefix else key)


def channel_type(channel, schema) -> str | None:
    """A recorded channel's type for ``is_command_channel``: its schema's name, ``JSON`` for a JSON channel, a 0.5
    channel's CDR type without a schema from its encoding (``channel_key``), None when not known."""
    if schema is not None:
        return schema.name
    if channel.message_encoding == "json":
        return JSON
    try:
        encoding = channel_key(channel, schema)[1]
    except ValueError:
        return None
    return encoding[len(CDR):] if encoding is not None and encoding.startswith(CDR) else None


def is_command_channel(key: str, type_name: str | None, topic: str | None = None) -> bool:
    """A channel that can move a robot, which ``xblick play`` plays only when asked (``Player``'s ``commands``, spec
    15.1.2): every channel that is no plain data on the topic it plays on (``plain_data``; ``topic``, by default
    ``/<key>``), and whatever its type one with a part ``command`` (ros.commanding) in its recorded name or its topic,
    or a message type of commands (``command_type``), or a target's name (``names_a_target``, in its recorded name or
    its topic)."""
    topic = topics.topic(key) if topic is None else topic
    return (ros.commanding(key) or ros.commanding(topic) or command_type(type_name)
            or names_a_target(key, type_name) or names_a_target(topic, type_name)
            or not plain_data(topic, type_name))


SENT_COMMAND_TYPE = "moveit_msgs/msg/RobotState"  # what a command reader of ours takes on /<X>/command (controller.py)


def sent_as_command(topic: str, type_name: str | None) -> bool:
    """Whether a played channel goes out through a command sender (ros.CommandSender, spec 15.1.2): a controller's
    command topic ``/<X>/command`` of the type its readers of ours take, whose readers refuse a sample without a
    fresh command object (spec 9.10). Every other command channel plays as plain ROS samples: a stock robot's
    ``/cmd_vel``, whose stock readers ignore our part, and ``/<robot>/command/joints`` and ``command/tf``, which have
    no status topic and no sender of ours (spec 9.10.11)."""
    return type_name == SENT_COMMAND_TYPE and topic.rpartition("/")[2] == topics.COMMAND and ros.commanding(topic)


def confirmed_by_keys(key: str, keys) -> bool:
    """Whether a pattern of ``keys`` asks for the command channel ``key``: one that matches it and itself names a
    command (a part ``command``), or names it exactly (spec 15.1.2): ``robot/**`` plays no command."""
    return any(fnmatch.fnmatchcase(key, k) and (ros.commanding(k) or k == key) for k in keys)


def command_channels(files, keys=(), prefix: str = "") -> list[str]:
    """The command channels (``is_command_channel``) of MCAP recordings, ours or another program's, that ``keys``
    selects (all without keys) and does not ask for already (``confirmed_by_keys``): those ``xblick play`` asks about.
    Files that are no MCAP recordings (videos) have none."""
    from . import video as videos

    mcap = import_mcap()
    keys = list(keys)
    found = set()
    for path in [p for f in files for p in rosbag_files(f)]:
        if videos.is_video_input(str(path)):
            continue
        with open(path, "rb") as stream:
            summary = mcap.reader.make_reader(stream).get_summary()
        if summary is None:
            raise ValueError(f"{path}: no summary (an unfinished file: mcap recover)")
        for channel in summary.channels.values():
            key = key_of(channel)
            schema = summary.schemas.get(channel.schema_id)
            if key is None or not is_command_channel(key, channel_type(channel, schema),
                                                     play_topic(key, of_05(channel), prefix)):
                continue
            if keys and not any(fnmatch.fnmatchcase(key, k) for k in keys):
                continue
            if not confirmed_by_keys(key, keys):
                found.add(key)
    return sorted(found)


def live_channels(session: zenoh.Session, files, keys=(), prefix: str = "",
                  look_s: float = LIVE_LOOK_S) -> dict[str, str]:
    """The channels of MCAP recordings that would play unasked (no command channel, selected by ``keys``) whose ROS
    topic already has a live publisher of another session in ROS's graph, looked for during ``look_s`` s (B6 of the
    third review; spec 15.1.2): key -> a line that names the topic and the publishers' nodes ("/tf is already
    published by /robot_state_publisher (session <zid>)"). ``xblick play`` asks about them as about command channels:
    playing into a live system can move a robot through code that closes a loop on such a topic. JSON channels of our
    keys and videos have no ROS topic and are not looked at."""
    from . import video as videos

    mcap = import_mcap()
    keys = list(keys)
    wanted: dict[str, str] = {}  # topic -> key
    for path in [p for f in files for p in rosbag_files(f)]:
        if videos.is_video_input(str(path)):
            continue
        with open(path, "rb") as stream:
            summary = mcap.reader.make_reader(stream).get_summary()
        if summary is None:
            raise ValueError(f"{path}: no summary (an unfinished file: mcap recover)")
        for channel in summary.channels.values():
            key = key_of(channel)
            if key is None or channel.message_encoding == "json":
                continue
            topic = play_topic(key, of_05(channel), prefix)
            if is_command_channel(key, channel_type(channel, summary.schemas.get(channel.schema_id)), topic):
                continue
            if keys and not any(fnmatch.fnmatchcase(key, k) for k in keys):
                continue
            wanted.setdefault(topic, key)
    if not wanted:
        return {}
    own = ros.of(session).zid
    found: dict[str, set[str]] = {}
    end = time.monotonic() + look_s
    while True:  # a session just opened learns the graph's tokens in the first moments: asked until look_s passed
        for token in ros.publishers(session, min(0.5, max(end - time.monotonic(), 0.05))):
            if token.topic in wanted and token.zid != own:
                found.setdefault(token.topic, set()).add(f"{token.fully_qualified_node} (session {token.zid})")
        if time.monotonic() >= end:
            break
        time.sleep(0.1)
    return {wanted[topic]: f"{topic} is already published by {', '.join(sorted(nodes))}"
            for topic, nodes in found.items()}


_SCHEMA_SEPARATOR = re.compile(r"^={3,}\s*$", re.M)


def schema_definitions(type_name: str, schema) -> dict[str, str]:
    """type name (``pkg/msg/Name``) -> its .msg text, of an MCAP schema in the encoding ``ros2msg`` (rosbag2's: the
    type's text, then each type it uses after a line of ``=`` and ``MSG: pkg/Name``). ValueError for another schema."""
    if schema is None or schema.encoding != "ros2msg":
        raise ValueError(f"{type_name}: its schema is not in the encoding ros2msg "
                         f"({schema.encoding if schema is not None else 'no schema'})")
    blocks = _SCHEMA_SEPARATOR.split(schema.data.decode())
    found = {type_name: blocks[0]}
    for block in blocks[1:]:
        head, _, text = block.lstrip("\n").partition("\n")
        if head.startswith(("SRV: ", "ACTION: ")):  # rosbag2's for a service event and an action's topics
            raise ValueError(f"{type_name}: its schema is the definition of a service or an action "
                             f"({head.strip()}), not of the message type; its hash cannot be derived from it")
        if not head.startswith("MSG: "):
            raise ValueError(f"{type_name}: a part of its schema without a line MSG: <type> ({head[:60]!r})")
        parts = head[len("MSG: "):].strip().split("/")
        if len(parts) == 2:  # rosbag2 names a message type pkg/Name
            found[f"{parts[0]}/msg/{parts[1]}"] = text
        elif len(parts) == 3 and parts[1] in ("msg", "srv", "action") and all(parts):  # a full name stays as it is
            found["/".join(parts)] = text
        else:
            raise ValueError(f"{type_name}: a part of its schema names no type pkg/Name or pkg/<msg|srv|action>/Name "
                             f"({head[:60]!r})")
    own_fields = [line for line in blocks[0].splitlines() if line.strip() and not line.lstrip().startswith("#")]
    if len(blocks) > 1 and not own_fields:  # parts of types that no field of the type uses
        raise ValueError(f"{type_name}: its schema has no field of its own before the parts of other types; its "
                         "hash cannot be derived from it")
    return found


def _definition(type_name: str, definitions: dict[str, str]) -> str:
    """A type's .msg text of a schema (``schema_definitions``); ValueError for a type the schema lacks."""
    text = definitions.get(type_name)
    if text is None:
        raise ValueError(f"{type_name}: no definition in the schema")
    return text


def key_of(channel) -> str | None:
    """The name of a channel's messages, by which a playback knows it (a 0.5 key: a topic without its leading ``/``):
    a 0.5 recording's ``zenoh_key``, a 0.6 JSON channel's key of ours without ``xblick/<domain>/``, else the topic
    without its ``/`` (0.6 and rosbag2); None for 0.5's copy for ROS's tools (``ROS_COPY``), which is not played."""
    if ROS_COPY in channel.metadata:
        return None
    key = channel.metadata.get("zenoh_key")
    if key is None:
        return channel.topic.lstrip("/")
    parts = key.split("/")
    if len(parts) > 2 and parts[0] == topics.OWN and parts[1].isdigit():
        return "/".join(parts[2:])
    return key


def of_05(channel) -> bool:
    """A channel of a recording of 0.5 (spec 15.1.4): a Zenoh key with a CDR encoding in its metadata."""
    return "zenoh_key" in channel.metadata and str(channel.metadata.get("zenoh_encoding", "")).startswith(CDR)


def channel_key(channel, schema) -> tuple[str | None, str | None]:
    """(name, encoding) of a channel: a 0.5 recording's or a JSON channel's from its metadata; a 0.6 recording's
    and a rosbag2's from its ROS topic (``key_of``) and its CDR type, ``application/cdr;<type>``; (None, None) for a
    copy for ROS's tools (``ROS_COPY``). ValueError for a channel that is neither."""
    if ROS_COPY in channel.metadata:
        return None, None
    key, encoding = channel.metadata.get("zenoh_key"), channel.metadata.get("zenoh_encoding")
    if key is not None and encoding is not None:
        if encoding.startswith(CDR) and "@" in encoding:  # 0.5's types of ours, <type>@<version> (spec 15.1)
            encoding = encoding.partition("@")[0]
        return key_of(channel), encoding
    if key is None and channel.message_encoding == "cdr" and schema is not None and schema.encoding == "ros2msg":
        try:
            ros.check_ros_name(channel.topic)
        except ros.RosError as error:
            raise ValueError(f"channel {channel.topic}: {error}") from None
        return key_of(channel), CDR + schema.name
    raise ValueError(f"channel {channel.topic}: neither xblick record's (a topic with a ros2msg schema, or "
                     f"zenoh_key and zenoh_encoding) nor rosbag2's; it has {channel.message_encoding!r}")


def rosbag_streams(channels, wanted) -> tuple[set[str], set[str]]:
    """The image streams of a rosbag2's channels (no zenoh_key): the bases with a sensor_msgs/Image on
    ``<base>/image_raw``, and those with a sensor_msgs/CompressedImage on ``<base>/image_raw/compressed``
    (image_transport's names, as live reading maps them)."""
    raw, compressed = set(), set()
    for channel, schema in channels:
        if ("zenoh_key" in channel.metadata or "xblick_info" in channel.metadata or schema is None
                or not wanted(key_of(channel))):
            continue
        key = key_of(channel)
        if schema.name == Image.TYPE and key.endswith("/" + topics.IMAGE_RAW):
            raw.add(key[: -len(topics.IMAGE_RAW) - 1])
        elif schema.name == CompressedImage.TYPE and key.endswith("/" + topics.COMPRESSED):
            compressed.add(key[: -len(topics.COMPRESSED) - 1])
    return raw, compressed


COMPRESSED_DEPTH = f"{topics.IMAGE_RAW}/{ros.COMPRESSED_DEPTH}"  # image_transport's compressedDepth of image_raw
DEPTH_ENCODINGS = ("16UC1", "mono16", "32FC1")  # the encodings image_transport's compressedDepth takes
PROBE_S = 1.0  # s xblick record waits for one message of a ROS camera to read its encoding (Recorder._look_ros)


def ros_record_form(image: str, encoding: str | None, offers: list[str]) -> tuple[str | None, str]:
    """(the topic xblick record takes of the ROS camera ``image``, why), or (None, why) for none. ``offers``: the
    forms its publishers offer of ``image``, ``image/compressed``, ``image/compressedDepth``; ``encoding``: the
    camera's (needed only for more than one form). The form keeps the encoding: compressedDepth for 16-bit and float
    depth, compressed for 8-bit images, else the image itself. image_transport offers every installed plugin for every
    image, and its compressed form of depth is 8-bit JPEG (16-bit depth clamped to 0-255; 32FC1 not published)."""
    if len(offers) == 1:
        return offers[0], "the only form offered"
    if encoding is None:
        return None, "its encoding is not known (no image topic, and the compressed format names none)"
    compressed, depth = ros.compressed_topic(image), ros.compressed_depth_topic(image)
    if encoding in DEPTH_ENCODINGS and depth in offers:
        return depth, f"{encoding}: its compressedDepth form"
    if encoding not in DEPTH_ENCODINGS and _eight_bit(encoding) and compressed in offers:
        return compressed, f"{encoding}: its compressed form"
    if image in offers:
        return image, f"{encoding}: raw, no compressed form keeps it"
    return None, f"{encoding}: none of the offered forms ({', '.join(offers)}) keeps it"


def _eight_bit(encoding: str) -> bool:
    try:
        return encoding_info(encoding).dtype == np.uint8
    except EncodingError:
        return False


def rosbag_depth_streams(channels, wanted) -> set[str]:
    """The image streams of a rosbag2's channels (no zenoh_key) that have only ROS's compressedDepth: a
    sensor_msgs/CompressedImage on ``<base>/image_raw/compressedDepth`` and neither ``<base>/image_raw`` nor
    ``<base>/image_raw/compressed`` (``rosbag_streams``)."""
    raw, compressed = rosbag_streams(channels, wanted)
    depth = set()
    for channel, schema in channels:
        if ("zenoh_key" in channel.metadata or "xblick_info" in channel.metadata or schema is None
                or not wanted(key_of(channel))):
            continue
        key = key_of(channel)
        if schema.name == CompressedImage.TYPE and key.endswith("/" + COMPRESSED_DEPTH):
            depth.add(key[: -len(COMPRESSED_DEPTH) - 1])
    return depth - raw - compressed


def raw_codec(encoding: str) -> str | None:
    """The compressed form a playback camera offers for a rosbag2's raw frames, as a live camera's: JPEG for 8-bit
    colour and grey, RVL for 16-bit depth, none for other encodings (float depth)."""
    for codec in (JPEG, RVL):
        if encoding in CODEC_ENCODINGS[codec]:
            return codec
    return None


def glob_any(pattern: str) -> bool:
    """Something matches the glob ``pattern``."""
    import glob

    return bool(glob.glob(pattern))


def _label(publisher: tuple[str, str]) -> str:
    """A blocking publisher (key, gid) in a line: the key, and the gid's first 8 digits where it has one."""
    key, gid = publisher
    return f"{key} (publisher {gid[:8]})" if gid else key


class Recorder:
    """The record and play node (module docstring): records the topics into ``directory`` (:meth:`record`), plays
    recordings (:meth:`play`); controlled by its methods or over Zenoh. Errors of its threads are raised by
    :meth:`check`. ``prog``: the command its log lines start with (``xblick record`` or ``xblick play``).
    ``remote_commands``: whether a checked ``play`` request over its control key may play command channels (spec
    15.1.2); the record and play node (``xblick recorder``) takes them, ``xblick play`` only when it was started with
    ``--commands`` or its question was answered yes (B5 of the third review: the answer binds the process)."""

    def __init__(self, session: zenoh.Session, directory: Path, name: str = "recorder", namespace: str = "*",
                 prefix: str = "", points: bool = False, split: float = 600.0, compression: str = "lz4",
                 look_every: float = 5.0, queue_size: int = 20000, prog: str = "xblick record",
                 remote_commands: bool = True):
        self.session = session
        self.prog = prog
        self.remote_commands = bool(remote_commands)
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.name = name
        declaration.add_name(session, name)  # what the program declares (declaration.py)
        self._domain = topics.domain_of(session)
        self._static_so_far: bytes | None = None  # the last /tf_static message: into each new file
        self.patterns = [p.format(ns=namespace) for p in PATTERNS]
        self.prefix = prefix
        self.points = points
        self.split = split
        self.compression = compression
        self.look_every = look_every
        self._queue: queue.Queue = queue.Queue(maxsize=queue_size)
        self._lock = threading.Lock()
        self._subscribers: dict[str, zenoh.Subscriber] = {}
        self._info: dict[str, dict] = {}  # key -> the info record of its stream or detections
        self._skipped: set[str] = set()  # streams without a compressed form, said once
        self._file: _File | None = None
        self._recording = threading.Event()
        self._stopping = threading.Event()  # no new subscriptions, the discovery ends
        self._drained = threading.Event()  # the subscriptions are gone: the writer ends once the queue is empty
        self._error: BaseException | None = None
        self._write_error: BaseException | None = None  # the writer's, of the current recording
        self._player: Player | None = None
        self._player_thread: threading.Thread | None = None
        self._play_lock = threading.Lock()  # one play or stop at a time
        self._player_lock = threading.Lock()  # the swap of _player (also by its thread when it ends by itself)
        self.refused: str | None = None  # why the last command was refused
        self.failed: str | None = None  # why the last recording is not what was asked for (RecordingError)
        self.dropped = 0
        self.files: list[Path] = []
        self._threads: list[threading.Thread] = []
        # the recording's settings (record) and what it got
        self.keys: list[str] | None = None  # None: what it finds (find_streams and PATTERNS)
        self.blocking = False
        self.log_time = "receive"
        self._path: Path | None = None  # the file asked for (keys), else <name>_<UTC time>.mcap, split
        self._ready: dict | None = None
        self._recorded: list[Path] = []  # this recording's files
        self._counts_lock = threading.Lock()
        self._received: dict[str, int] = {}  # key -> samples queued for the file in this recording
        # A blocking publisher is (key, gid): its recorded key and its gid as 32 hex digits ("" on a key of ours,
        # whose samples have no ROS bytes); several publishers on one topic (a robot's, a world's and a camera's on
        # /tf) are counted and checked each on its own (_ask_sent)
        self._seqs: dict[tuple[str, str], array.array] = {}  # blocking: publisher -> its seqs, in the order they came
        self._unsequenced: dict[tuple[str, str], str] = {}  # blocking: publisher -> why a sample of it has no seq
        self._ready_reports: dict[tuple[str, str], dict] = {}  # blocking publishers' counts at ready
        self._blocking: set[tuple[str, str]] = set()  # blocking publishers: the only ones it blocks for and checks
        self._dropped_by_key: dict[str, int] = {}  # samples it dropped (queue full), by key
        self._summary: dict | None = None  # a recording with keys: what was recorded and checked (file metadata)
        self._status = session.declare_publisher(status_key(name, self._domain),
                                                 encoding=zenoh.Encoding.APPLICATION_JSON)
        self._status_queryable = session.declare_queryable(status_key(name, self._domain), self._answer_status)
        self._control = session.declare_subscriber(control_key(name, self._domain), self._on_control)
        self._control_queryable = session.declare_queryable(control_key(name, self._domain), self._on_request)
        self._closed = threading.Event()
        self._status_thread = threading.Thread(target=self._publish_status, name="xblick-record status",
                                               daemon=True)
        self._status_thread.start()
        # the playback's rate, changed while it plays (the terminal interface's Parameters tab; xblick param)
        # the playback's controls (the terminal interface's Parameters tab; xblick param), MCAP and video alike;
        # the values the playback changes itself (its position, its end) announced by refresh() once a second
        self._last_play: dict | None = None  # the last play's arguments: position_s set after its end plays it again
        p = self.parameters = Parameters(session, name, "xblick")
        p.declare("rate", 1.0, range=(0.01, 100.0), description="the playback's rate: times the recorded (or the "
                  "video's) pace; applies to the playback now (not while command channels play)",
                  read=lambda: self._player.rate if self._player is not None else 1.0, write=self._set_rate)
        p.declare("paused", False, description="true pauses the playback, false resumes it",
                  read=lambda: self._player is not None and self._player.paused, write=self._set_paused)
        p.declare("position_s", 0.0, unit="s", description="where the playback is in its files; set: it goes on "
                  "from there (0: from the start; after the end: plays them again), the stamps growing; not while "
                  "command channels play",
                  read=lambda: round(self._player.position_s, 3) if self._player is not None else 0.0,
                  write=self._set_position)
        p.declare("loop", False, description="from the beginning again at the end",
                  read=lambda: self._player is not None and self._player.loop, write=self._set_loop)
        p.declare("duration_s", 0.0, unit="s", read_only=True, description="the length of the files playing",
                  read=lambda: round(self._player.duration_s, 3) if self._player is not None else 0.0)
        p.declare("file", "", read_only=True, description="the file playing now",
                  read=lambda: self._player.file if self._player is not None else "")
        p.check_overrides()
        close_at_exit(self, f"the recorder {name}")  # its threads write, publish and play: stopped at the end

    def _playing(self, what: str):
        player = self._player
        if player is None:
            raise RuntimeError(f"nothing is playing ({what} is a playback's: xblick recorder play ...)")
        return player

    @staticmethod
    def _refused(control) -> str | None:
        """A control's writer: None when done, else why not (the parameter's refusal)."""
        try:
            control()
            return None
        except (ValueError, RuntimeError, OSError) as error:
            return str(error)

    def _set_rate(self, value):
        return self._refused(lambda: self._playing("the rate").set_rate(float(value)))

    def _set_paused(self, value):
        def control():
            player = self._playing("pausing")
            player.pause() if value else player.resume()
        return self._refused(control)

    def _set_loop(self, value):
        return self._refused(lambda: self._playing("looping").set_loop(bool(value)))

    def _set_position(self, value):
        def control():
            if self._player is None and self._last_play is not None:  # played to its end: from the start again
                # a new playback: the confirmation of command channels held for the last one only (spec 15.1.2)
                self.play(**dict(self._last_play, commands=False), _leave_out_commands=True)
                if value:
                    self._player.seek(float(value))
                return
            self._playing("a position").seek(float(value))
        return self._refused(control)

    # ------------------------------------------------------------------------------------------- state

    @property
    def state(self) -> str:
        player = self._player
        if player is not None:
            return "paused" if player.paused else "playing"
        if not self._recording.is_set():
            return "idle"
        # subscribed, looking for the publishers, the file not open yet
        return "starting" if self._file is None and not self._stopping.is_set() else "recording"

    def status(self) -> dict:
        player = self._player
        with self._lock:
            f = self._file
            return {"v": STATUS_VERSION, "name": self.name, "state": self.state,
                    "file": str(f.path) if f else None, "messages": f.messages if f else 0,
                    "bytes": f.bytes if f else 0, "topics": len(self._subscribers), "dropped": self.dropped,
                    "keys": self.keys, "blocking": self.blocking, "log_time": self.log_time,
                    "files": [str(p) for p in self.files],
                    "play": player.status() if player is not None else None, "refused": self.refused,
                    "failed": self.failed, "error": repr(self._error) if self._error else None}

    def _answer_status(self, query: zenoh.Query):
        # names this node and its clock: the read before a command (request), whose answer the command is sent to
        query.reply(status_key(self.name, self._domain), json.dumps(self.status()),
                    encoding=zenoh.Encoding.APPLICATION_JSON,
                    attachment=answer_attachment(node_id(self.session)))

    def _publish_status(self):
        while not self._closed.wait(1.0):
            self._status.put(json.dumps(self.status()))
            if hasattr(self, "parameters"):
                self.parameters.refresh()

    def _on_control(self, sample: zenoh.Sample):
        self._start(threading.Thread(target=self._command, args=(sample.payload.to_bytes(),), daemon=True))

    def _on_request(self, query: zenoh.Query):
        self._start(threading.Thread(target=self._answer_request, args=(query,), daemon=True))

    def _start(self, thread: threading.Thread):
        """A command's own thread, waited for at the end of the program (it replies over Zenoh)."""
        thread.start()
        join_at_exit(thread, f"a command of the recorder {self.name}")

    def _answer_request(self, query: zenoh.Query):
        """A command sent as a query: answered once it took effect (its result) or was refused, whatever the query
        holds. Its node checked on receipt, its deadline just before it acts (``_execute``); refused so, an error
        reply (session.refuse)."""
        try:
            try:
                # a key of ours (no ROS head); command=False: recording.request sends no command object when the
                # node's status does not name the node (session.command without a target), and such a query of a
                # plain play still executes, unchecked (``checked``: command channels only with the object)
                received = CommandQuery(query, node_id(self.session), control_key(self.name, self._domain),
                                        ros_head=False, command=False)
                received.check_node()
                payload = query.payload.to_bytes() if query.payload is not None else b""
                reply = self._execute(payload, received.check_deadline, checked=received.kind == "ours")
            except CommandRefused as refused:
                self.refused = str(refused)
                print(f"{self.prog}: refused: {refused}", flush=True)
                refuse(query, refused)
                return
            except BaseException as error:  # noqa: BLE001 - nothing may leave a query without a reply; in this thread
                # also SystemExit (record without the mcap package): it would end only this thread, unanswered
                query.reply_err(f"{control_key(self.name, self._domain)}: {type(error).__name__}: {error}")
                return
            query.reply(control_key(self.name, self._domain), json.dumps(reply),
                        encoding=zenoh.Encoding.APPLICATION_JSON,
                        attachment=answer_attachment(received.zid, received.checked))
        finally:
            query.drop()

    def _command(self, payload: bytes):
        """A control sample: done, or refused (its reason in the status and the log; the node goes on)."""
        self._execute(payload)

    def _execute(self, payload: bytes, gate=None, checked: bool = False) -> dict:
        """Do a command: the reply of a request (REPLY_VERSION): ``ok`` and its ``result``, or why it was refused or
        failed (also in the status and the log). ``gate``: called just before the command acts, inside its locks
        (CommandQuery.check_deadline; its CommandRefused goes to the caller). ``checked``: a query with our command
        object (node and deadline); a ``play`` whose keys can name a command channel is taken only so, never as a put
        on the control key or a query without the object (anyone on the domain could replay a robot's commands)."""
        self.refused = None  # the reason of this command's refusal, if it is refused
        command = None
        try:
            command, options = parse_command(payload)
            asks = command == "play" and (options.get("commands") or any(
                ros.commanding(k) or not any(c in k for c in "*?[") for k in options.get("keys") or ()))
            if asks and not checked:
                raise ValueError("a play that asks for command channels (commands, or keys that can name one) is "
                                 "taken only as a checked command (recording.request or xblick recorder with a "
                                 "target), not as a put")
            if asks and not self.remote_commands:
                raise ValueError("a play that asks for command channels (commands, or keys that can name one): "
                                 f"this {self.prog} was started without --commands and its question was not answered "
                                 "yes, so it plays no command channel for a request over its control key")

            def now():
                if gate is not None:
                    gate()

            result = {"record": lambda: self.record(**options, _gate=now), "stop": lambda: self.stop(_gate=now),
                      "pause": lambda: (now(), self.pause(), self.status())[2],
                      "resume": lambda: (now(), self.resume(), self.status())[2],
                      "play": lambda: self.play(**options, _gate=now).status(),
                      "step": lambda: (now(), self.step(**options))[1]}[command]()
            return {"v": REPLY_VERSION, "ok": True, "command": command, "result": result}
        except RecordingError as error:
            print(f"{self.prog}: {command} failed: {error}", flush=True)
            return {"v": REPLY_VERSION, "ok": False, "command": command, "error": str(error), "result": error.result}
        except (ValueError, RuntimeError, OSError, json.JSONDecodeError, TypeError) as error:
            self.refused = f"{type(error).__name__}: {error}"
            print(f"{self.prog}: refused: {self.refused}", flush=True)
            return {"v": REPLY_VERSION, "ok": False, "command": command, "refused": self.refused}

    def check(self):
        if self._error is not None:
            raise self._error

    # ------------------------------------------------------------------------------------------- start, stop

    def record(self, keys: list[str] | None = None, blocking: bool = False, log_time: str = "receive",
               file: str | None = None, ready_timeout: float = READY_TIMEOUT, _gate=None) -> dict:
        """Start recording (module docstring): what it finds, or exactly ``keys``, into a new file (open when this
        returns; ``file``: that one, relative to the directory or absolute, never overwritten). Returns *ready*: the
        file, the keys, the publishers found (``publishers``: blocking ones' counts; ``streams``: keys with an info
        record) and the literal keys without one (``missing``). Nothing new if it records already (and nothing
        else is asked for). Refused (RuntimeError) while it plays; RecordingError if a blocking publisher does not
        know of the subscription after ``ready_timeout`` s."""
        if self._player is not None:
            raise RuntimeError("it plays: stop the playback before recording (it would record it)")
        import_mcap()
        if log_time not in LOG_TIMES:
            raise ValueError(f"log_time {log_time!r}: one of {', '.join(LOG_TIMES)}")
        keys = check_keys(keys) if keys is not None else None
        if blocking and keys is None:
            raise ValueError("blocking needs keys: each key's count is checked against its publisher's")
        path = None
        if file is not None:
            path = Path(file) if Path(file).is_absolute() else self.directory / file
            if path.suffix != ".mcap":
                raise ValueError(f"file {file}: an .mcap file")
            if path.exists():
                raise FileExistsError(f"{path}: exists (a recording is never overwritten)")
            path.parent.mkdir(parents=True, exist_ok=True)
        with self._lock:
            if _gate is not None:  # a command's deadline, just before it acts (``_execute``)
                _gate()
            if self._recording.is_set():
                if keys is None and not blocking and file is None and log_time == "receive":
                    return self._ready
                raise RuntimeError("it records already: stop that recording first")
            self._stopping.clear()
            self._drained.clear()
            self.keys, self.blocking, self.log_time, self._path = keys, blocking, log_time, path
            self._recorded, self._summary, self._ready_reports, self.failed = [], None, {}, None
            self._write_error = None
            self._blocking = set()
            with self._counts_lock:
                self._received, self._seqs, self._unsequenced, self._dropped_by_key = {}, {}, {}, {}
            self._recording.set()
        try:
            for pattern in keys or self.patterns:
                self._subscribe(pattern, None)
            ready = self._look_for_publishers(ready_timeout) if keys is not None else {
                "publishers": {}, "streams": [], "missing": [], "unmatched": []}
            if blocking and ready["unmatched"]:
                raise RecordingError(f"blocking publishers of {', '.join(ready['unmatched'])} do not know of the "
                                     f"recorder's subscription after {ready_timeout} s (their samples would be lost); "
                                     "not recording", ready)
            first = self._open()
        except BaseException:
            self._abort()
            raise
        self._threads = [threading.Thread(target=self._write, args=(first,), name="xblick-record writer",
                                          daemon=True)]
        if keys is None:
            self._threads.append(threading.Thread(target=self._look, name="xblick-record discovery", daemon=True))
        elif blocking and not all(is_literal(k) for k in keys):
            self._threads.append(threading.Thread(target=self._watch_blocking, name="xblick-record blocking",
                                                  daemon=True))
        for thread in self._threads:
            thread.start()
        self._ready = {"state": "recording", "file": str(first.path), "keys": keys, "blocking": blocking,
                       "log_time": log_time, **ready}
        return self._ready

    def stop(self, _gate=None) -> dict:
        """Stop what it does: recording (the file is complete when this returns; ``recording``: its numbers and,
        with keys, the check) or playing (``played``: the playback's status). A blocking recording that lost samples
        or could not be checked raises RecordingError (the file is complete all the same)."""
        played = self._stop_playing(_gate)
        recorded = self._stop_recording()
        return {"state": self.state, "recording": recorded, "played": played}

    def _abort(self):
        """A record refused after it subscribed: undone, no file."""
        with self._lock:
            self._stopping.set()
            subscribers, self._subscribers = list(self._subscribers.values()), {}
        self._drained.set()  # blocked deliveries give up
        for subscriber in subscribers:
            _undeclare(subscriber)
        while True:
            try:
                self._queue.get_nowait()
            except queue.Empty:
                break
        with self._lock:
            self._recording.clear()

    def _stop_recording(self) -> dict | None:
        with self._lock:
            if not self._recording.is_set() or self._stopping.is_set():
                return None
            self._stopping.set()
        reports = self._final_reports() if self.blocking else None
        with self._lock:
            subscribers, self._subscribers = list(self._subscribers.values()), {}
        for subscriber in subscribers:
            _undeclare(subscriber)
        if self.keys is not None:
            with self._counts_lock:
                self._summary = (self._check_counts(reports) if self.blocking else
                                 {"v": 1, "keys": self.keys, "blocking": False, "log_time": self.log_time,
                                  "received": dict(self._received), "dropped": dict(self._dropped_by_key)})
        self._drained.set()
        for thread in self._threads:
            thread.join()
        self._threads = []
        with self._lock:
            self._recording.clear()
        with self._counts_lock:
            result = {"files": [str(p) for p in self._recorded], "received": dict(self._received),
                      "dropped": self.dropped, "check": self._summary}
        if self._write_error is not None:  # the cause of what is missing
            self.failed = f"not written completely: {self._write_error!r}"
            raise RecordingError(f"{self._recorded[-1]}: {self.failed}", result) from self._write_error
        if self._summary is not None and self._summary.get("ok") is False:
            self.failed = "; ".join(self._summary["errors"])
            raise RecordingError(f"{self._recorded[-1]}: {self.failed}", result)
        return result

    # ------------------------------------------------------------------------------------------- publishers' counts

    def _ask_sent(self) -> dict[tuple[str, str], dict]:
        """The blocking publishers' counts of the recorded keys, by publisher (key, gid): a topic's publisher answers
        ``<topic>/sent/<gid>``, a publisher of a key of ours ``<key>/sent`` (gid "")."""
        found: dict[tuple[str, str], dict] = {}
        for pattern in self.keys:
            if pattern.endswith(topics.TF_STATIC):
                continue
            for reply in replies(self.session, topics.own(self._domain, f"{pattern}/{topics.SENT}/**"), 1.0):
                if reply.ok is None:
                    continue
                where = str(reply.ok.key_expr)
                record = json.loads(reply.ok.payload.to_bytes())
                if not isinstance(record, dict) or record.get("v") != SENT_VERSION or "key" not in record:
                    raise ProtocolError(f"{where}: {record!r} is no count of version {SENT_VERSION}")
                gid = record.get("gid", "")
                last = where.rsplit("/", 1)[1]
                if not (where.endswith(f"/{topics.SENT}/{gid}") if gid else last == topics.SENT) or (
                        gid and not GID_HEX.fullmatch(gid)):
                    raise ProtocolError(f"{where}: {record!r}: its gid and its key do not agree")
                publisher = (record["key"], gid)
                if publisher in found:
                    raise RecordingError(f"{where}: two counts of one publisher ({_label(publisher)})")
                found[publisher] = record
        return found

    @staticmethod
    def _by_key(reports: dict[tuple[str, str], dict]) -> dict[str, dict]:
        """The ready reply's publishers: per key the sum of its blocking publishers' counts, whether all know of the
        subscription, and each publisher's count by gid."""
        out: dict[str, dict] = {}
        for (key, gid), r in sorted(reports.items()):
            entry = out.setdefault(key, {"sent": 0, "matched": True, "publishers": {}})
            entry["sent"] += r["sent"]
            entry["matched"] = entry["matched"] and bool(r.get("matched"))
            entry["publishers"][gid] = {f: r[f] for f in ("sent", "seq", "matched")}
        return out

    def _ask_info(self, pattern: str):
        """The info records of the streams and detections a key expression names, into _info by recorded key."""
        for suffix in ("/" + topics.COMPRESSED, "/" + topics.COMPRESSED_DEPTH, "/" + topics.CLOUD, ""):
            if pattern.endswith(suffix):
                base = pattern[: len(pattern) - len(suffix)]
                break
        for reply in replies(self.session, topics.own(self._domain, f"{base}/{topics.INFO}"), 1.0):
            if reply.ok is None:
                continue
            try:
                record = json.loads(reply.ok.payload.to_bytes())
            except json.JSONDecodeError:
                continue  # no info record (find_streams skips those too)
            if not isinstance(record, dict):
                continue
            found = topics.base_of_info(self._domain, str(reply.ok.key_expr))
            kind = record.get("kind")
            form = compressed_form(record)
            key = {"image": form(found).lstrip("/") if form is not None else None,
                   "points": f"{found}/{topics.CLOUD}", "detections": found}.get(kind)
            if key is not None:
                self._info[key] = record

    def _look_for_publishers(self, timeout: float) -> dict:
        """Look for the keys' publishers until every literal key has one (blocking ones knowing of the subscription,
        image streams with their info record) or ``timeout`` s passed: the ready reply's publishers."""
        deadline = time.monotonic() + timeout
        literal = [k for k in self.keys if is_literal(k) and not k.endswith(topics.TF_STATIC)]
        first = True
        while True:
            reports = self._ask_sent()
            for pattern in self.keys:
                if pattern.endswith(topics.TF_STATIC):
                    continue
                if first or (pattern.endswith("/" + topics.COMPRESSED) and pattern not in self._info):
                    self._ask_info(pattern)
            first = False
            reported = {k for k, _ in reports}
            missing = [k for k in literal if k not in reported and k not in self._info]
            unmatched = sorted({k for (k, _), r in reports.items() if not r.get("matched")})
            no_info = [k for k in literal if k.endswith("/" + topics.COMPRESSED) and k not in self._info]
            if (not missing and not unmatched and not no_info) or time.monotonic() >= deadline:
                break
            time.sleep(FIND_PERIOD)
        self._ready_reports = reports
        if self.blocking:
            with self._counts_lock:
                self._blocking = set(reports)
        return {"publishers": self._by_key(reports),
                # recorded as they come, best effort: no blocking publisher (the robot's), never blocked for nor
                # checked (a wildcard: those of its keys without a blocking publisher)
                "dropping": [k for k in self.keys if k not in reported and not k.endswith(topics.TF_STATIC)],
                "streams": sorted(k for k in self._info if any(fnmatch.fnmatchcase(k, p.replace("**", "*"))
                                                               for p in self.keys)),
                "missing": missing, "unmatched": unmatched}

    def _watch_blocking(self):
        """Thread (blocking, wildcard keys): blocking publishers that appear after ready, so that it blocks for them
        and checks them (from their first sample on); the others stay dropping."""
        try:
            while not self._stopping.wait(1.0):
                found = self._ask_sent()
                with self._counts_lock:
                    self._blocking |= set(found)
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            self._error = error

    def _arrived(self, reports: dict[tuple[str, str], dict]) -> bool:
        """Every sample the publishers reported is here (the last seq of each publisher)."""
        with self._counts_lock:
            for publisher, report in reports.items():
                ready = self._ready_reports.get(publisher)
                if ready is not None and report["sent"] == ready["sent"]:
                    continue  # nothing after ready
                if report["sent"] and (publisher not in self._seqs or self._seqs[publisher][-1] < report["seq"]):
                    return False
        return True

    def _final_reports(self) -> dict[tuple[str, str], dict]:
        """The blocking publishers' counts at stop, asked until every publisher that had a count at ready or was found
        later has one and its samples arrived, at most STOP_TIMEOUT s."""
        deadline = time.monotonic() + STOP_TIMEOUT
        while True:
            reports = self._ask_sent()
            with self._counts_lock:
                wanted = set(self._ready_reports) | self._blocking
            if (wanted <= set(reports) and self._arrived(reports)) or time.monotonic() >= deadline:
                return reports
            time.sleep(FIND_PERIOD)

    def _check_counts(self, reports: dict[tuple[str, str], dict]) -> dict:
        """Each blocking publisher's samples against its count (module docstring): the summary, ``ok`` and
        ``errors``; per key the sums over its blocking publishers and each one's numbers by gid (``publishers``).
        Called with _counts_lock held, after the subscriptions ended."""
        errors, counts, dropping = [], {}, {}
        blocking = set(self._ready_reports) | self._blocking
        blocking_keys = {k for k, _ in blocking}
        keys = {k for k, _ in reports} | set(self._received) | blocking_keys | set(self._dropped_by_key)
        for key in sorted(k for k in keys if not k.endswith(topics.TF_STATIC)):
            if key not in blocking_keys:  # dropping publishers' only: best effort, not checked
                dropping[key] = {"received": self._received.get(key, 0), "dropped": self._dropped_by_key.get(key, 0)}
                continue
            counts[key] = {"received": self._received.get(key, 0), "sent": 0, "expected": 0, "lost": 0,
                           "publishers": {}}
        for publisher in sorted(blocking):
            key, gid = publisher
            if key.endswith(topics.TF_STATIC):
                continue
            label = _label(publisher)
            seqs = self._seqs.get(publisher, array.array("q"))
            entry = counts[key]["publishers"][gid] = {"received": len(seqs)}
            report = reports.get(publisher)
            if publisher in self._unsequenced:
                errors.append(f"{label}: {self._unsequenced[publisher]}")
                continue
            if report is None:
                errors.append(f"{label}: its blocking publisher did not report its count at stop (gone before stop?)")
                continue
            if any(b <= a for a, b in zip(seqs, seqs[1:])):
                errors.append(f"{label}: samples out of order or twice")
                continue
            ready = self._ready_reports.get(publisher)
            if ready is not None:  # what was put after ready must all be here
                expected = report["sent"] - ready["sent"]
                after = len(seqs) - bisect.bisect_right(seqs, ready["seq"])  # seqs: from when it blocked for it
                lost = expected - after
            elif seqs:  # found after ready: from its first sample on, none between and none after the last
                lost = (seqs[-1] - seqs[0] + 1 - len(seqs)) + (report["seq"] - seqs[-1])
                expected = len(seqs) + lost
            else:
                expected, lost = report["sent"], max(0, report["sent"] - len(seqs))
            entry.update(sent=report["sent"], expected=expected, lost=lost)
            for field, value in (("sent", report["sent"]), ("expected", expected), ("lost", lost)):
                counts[key][field] += value
            if lost:
                errors.append(f"{label}: {lost} of {expected} samples published after ready are not in the recording")
        return {"v": 1, "keys": self.keys, "blocking": True, "log_time": self.log_time, "ok": not errors,
                "errors": errors, "counts": counts, "dropping": dropping}

    # ------------------------------------------------------------------------------------------- playback

    def play(self, files: list, rate: float = 1.0, loop: bool = False, prefix: str = "", keys: list = (),
             cuda_device: int | None = None, pace: str = "wall", clock: str | None = None,
             streams: list | None = None, commands: bool = False, command_node: str | None = None,
             command_wait_s: float = COMMAND_WAIT_S, live_channels: dict | None = None, _gate=None,
             _leave_out_commands: bool = False, **video) -> Player:
        """Play ``files`` (relative to the directory, or absolute) in a thread of its own; a playback before ends.
        MCAP recordings (told by their content) play one after another (Player); videos and image sequences at once,
        one stream each (``streams``; the other options for them in ``video``: video.VideoPlayer). ``commands``: the
        recordings' command channels play too (Player); ``command_node``: the session of the command reader they go
        to, when several readers' clocks come (Player); ``command_wait_s``: how long the playback waits for them;
        ``live_channels``: channels that count as command channels because their topics are live (live_channels,
        xblick play). Refused
        (RuntimeError) while it records; a missing file is a FileNotFoundError; options of the other kind, or both
        kinds of files, a ValueError."""
        from . import video as videos

        if self._recording.is_set():
            raise RuntimeError("it records: stop the recording before playing (it would record the playback)")
        if not files:
            raise ValueError("play: no files")
        given = [str(f) if Path(f).is_absolute() else str(self.directory / f) for f in files]
        for path in given:
            if not Path(path).exists() and not (videos._is_glob(path) and glob_any(path)):
                raise FileNotFoundError(f"{path}: no such recording or video")
        given = [str(p) for path in given for p in rosbag_files(path)]  # a rosbag2 directory: its MCAP files
        kinds = {videos.is_video_input(path) for path in given}
        if kinds == {True, False}:
            raise ValueError("MCAP recordings and videos together: play one kind at a time (recordings play one "
                             "after another, videos at once)")
        is_video = kinds == {True}
        video_given = sorted(k for k, v in video.items() if v not in (None, (), [])) + (["streams"] if streams else [])
        if not is_video and video_given:
            raise ValueError(f"{', '.join(video_given)}: options for videos, these are MCAP recordings")
        if is_video:
            mcap_given = [name for name, used in (("prefix", prefix), ("keys", list(keys)), ("clock", clock),
                                                  (f"pace {pace}", pace != "wall"), ("commands", commands),
                                                  ("command_node", command_node),
                                                  ("live_channels", bool(live_channels))) if used]
            if mcap_given:
                raise ValueError(f"{', '.join(mcap_given)}: for MCAP recordings, these are videos")
            if not streams:
                raise ValueError("videos need their stream bases (streams; --stream, or --camera, once per video)")
            infos = video.get("camera_infos")
            if infos:  # as the files: relative to the node's directory
                infos = [infos] if isinstance(infos, str) else infos
                video["camera_infos"] = [str(f) if Path(f).is_absolute() else str(self.directory / f) for f in infos]
        with self._play_lock:
            if _gate is not None:  # a command's deadline, just before it acts (``_execute``)
                _gate()
            self._stop_playing_locked()
            if is_video:
                player = videos.VideoPlayer(self.session, given, list(streams), rate=rate, loop=loop,
                                            cuda_device=cuda_device, **video)
            else:
                player = Player(self.session, [Path(p) for p in given], prefix=prefix, rate=rate, loop=loop,
                                keys=list(keys), cuda_device=cuda_device, pace=pace, clock=clock,
                                commands=commands, command_node=command_node, command_wait_s=command_wait_s,
                                live_channels=live_channels, leave_out_commands=_leave_out_commands)
            self._last_play = dict(files=list(files), rate=rate, loop=loop, prefix=prefix, keys=list(keys),
                                   cuda_device=cuda_device, pace=pace, clock=clock, streams=streams,
                                   commands=commands, command_node=command_node, command_wait_s=command_wait_s,
                                   live_channels=live_channels, **video)
            thread = threading.Thread(target=self._run_player, args=(player,), name="xblick-play", daemon=True)
            with self._player_lock:
                self._player, self._player_thread = player, thread
            thread.start()
        print(f"{self.prog}: playing {', '.join(given)}" + (" (loop)" if loop else "")
              + (f", paced by {pace}" + (f" {clock}" if clock else "") if pace != "wall" else ""), flush=True)
        return player

    def _take_player(self, player: Player | None = None) -> Player | None:
        """The current player, which is none from now on (only if it is ``player``, when given)."""
        with self._player_lock:
            current = self._player
            if current is None or (player is not None and current is not player):
                return None
            self._player = None
            return current

    def _run_player(self, player: Player):
        player.run()
        if player.error is not None:
            self._error = player.error  # raised by check()
        if self._take_player(player) is player:  # ended by itself: the node is idle again
            player.close()
            print(f"{self.prog}: played {player.sent} messages", flush=True)
        self.parameters.refresh()  # its end in a ParameterEvent at once

    def wait_played(self, timeout: float | None = None) -> bool:
        """Wait for the playback to end (True; at once without one)."""
        thread = self._player_thread
        if thread is not None:
            thread.join(timeout)
            return not thread.is_alive()
        return True

    def pause(self):
        self._playback("pause").pause()

    def resume(self):
        self._playback("resume").resume()

    def step(self, frames: int | None = None, until_ns: int | None = None, key: str | None = None) -> dict:
        """A playback paced by steps one step on (Player.step)."""
        return self._playback("step").step(frames=frames, until_ns=until_ns, key=key)

    def _playback(self, command: str) -> Player:
        player = self._player
        if player is None:
            raise RuntimeError(f"{command}: nothing is playing")
        return player

    def _stop_playing(self, gate=None) -> dict | None:
        with self._play_lock:
            if gate is not None:  # a command's deadline, just before it acts (``_execute``)
                gate()
            return self._stop_playing_locked()

    def _stop_playing_locked(self) -> dict | None:
        thread = self._player_thread
        player = self._take_player()
        if player is None:
            return None
        player.end()
        thread.join()
        player.close()
        print(f"{self.prog}: playback stopped, {player.sent} messages", flush=True)
        return player.status()

    def close(self):
        forget_at_exit(self)
        try:
            self.stop()
        finally:
            self._closed.set()
            self._status_thread.join()
            self._control.undeclare()
            self._control_queryable.undeclare()
            self._status_queryable.undeclare()
            self._status.undeclare()
            self.parameters.close()

    # ------------------------------------------------------------------------------------------- threads

    def _subscribe(self, key: str, info: dict | None):
        """Records ``key``, a name or a pattern of 0.5's form (``robot/joint_states``, ``robot/wrench/*``): the topics
        ``/<key>`` of every type, through plain Zenoh subscribers of ROS's keys (the bytes on ``K`` and
        ``K/_buf_cpu``: our publishers send them to any subscriber, spec 6.1.2), and our JSON keys
        ``xblick/<domain>/<key>``. ROS's ``/tf_static`` through a transient-local reader, which gets the publishers'
        caches."""
        with self._lock:
            if key in self._subscribers or not self._recording.is_set() or self._stopping.is_set():
                return
            if info is not None:
                self._info[key] = info
            if key == topics.TF_STATIC:
                self._subscribers[key] = self.session.ros.node.subscriber(
                    ros.TF_STATIC_TOPIC, TFMessage.TYPE,
                    lambda payload, sample: self._take(key, CDR + TFMessage.TYPE, payload, sample.meta),
                    ros.TF_STATIC_READ_QOS, daemon=True)
                return
            typed = f"{self._domain}/{key}/*/*"
            canon = zenoh.KeyExpr.autocanonize  # "**/*" is "*/**" in Zenoh's canonical form
            self._subscribers[key] = [
                self.session.declare_subscriber(canon(typed), self._on_typed),
                self.session.declare_subscriber(canon(ros.cpu_group_key(typed)), self._on_typed),
                self.session.declare_subscriber(canon(topics.own(self._domain, key)), self._on_own)]

    def _subscribe_ros(self, topic: str, type_name: str):
        """A ROS camera's topic (``_look``), through a ROS reader: a stock publisher of a buffer type sends only to a
        reader with a token."""
        name = topic.lstrip("/")
        with self._lock:
            if name in self._subscribers or not self._recording.is_set() or self._stopping.is_set():
                return
            encoding = CDR + type_name
            self._subscribers[name] = self.session.ros.node.subscriber(
                topic, type_name, lambda payload, sample: self._take(name, encoding, payload, sample.meta),
                daemon=True)

    def _on_typed(self, sample: zenoh.Sample):
        """A sample of a topic: its name and type from its key (``<domain>/<topic>/<DDS type>/<hash>``, then
        nothing or ``_buf_cpu``), our fields from its attachment."""
        parts = str(sample.key_expr).split("/")
        at = next((i for i, part in enumerate(parts) if "::" in part), None)
        if at is None or at < 2 or len(parts) not in (at + 2, at + 3) or parts[at + 2:] not in ([], [ros.CPU_GROUP]):
            return  # a ring note or a private address: not the bytes
        try:
            attachment = ros.decode_attachment(sample.attachment.to_bytes() if sample.attachment is not None else None)
            type_name = ros.type_of_dds(parts[at])
        except ros.RosError:
            return  # no ROS sample: ROS's readers drop it too
        self._take("/".join(parts[1:at]), CDR + type_name, sample.payload.to_bytes(), ros.frame_meta(attachment),
                   attachment.gid.hex())

    def _on_own(self, sample: zenoh.Sample):
        """A sample of a key of ours (JSON: a world's events), our object as its attachment."""
        key = str(sample.key_expr).split("/", 2)[2]
        try:
            meta = json.loads(sample.attachment.to_bytes()) if sample.attachment is not None else None
        except ValueError:
            meta = None
        self._take(key, str(sample.encoding), sample.payload.to_bytes(), meta if isinstance(meta, dict) else None, "")

    def _take(self, key: str, encoding: str, payload: bytes, meta: dict | None, gid: str | None = None):
        """A sample into the writer's queue (or dropped, counted); ``meta``: our fields of its attachment, None
        without them; ``gid``: its publisher's (32 hex digits from ROS's bytes, "" on a key of ours, None where the
        reader does not tell it: never a blocking publisher's)."""
        item = (key, encoding, payload, time.time_ns())
        with self._counts_lock:
            blocking = gid is not None and (key, gid) in self._blocking
        if blocking:
            # blocks: Zenoh holds the blocking publishers up meanwhile (a simulation's: they block too); never for a
            # dropping publisher's samples (the robot's), which must not be held up
            while True:
                try:
                    self._queue.put(item, timeout=0.5)
                    break
                except queue.Full:
                    if self._error is not None or self._drained.is_set():
                        self._drop(key)  # the writer failed or the recording ended: the check says so
                        return
        else:
            try:
                self._queue.put_nowait(item)
            except queue.Full:
                self._drop(key)  # the disk is behind: shown in the status
                return
        with self._counts_lock:
            self._received[key] = self._received.get(key, 0) + 1
            if blocking:
                self._sequence((key, gid), meta)

    def _drop(self, key: str):
        with self._counts_lock:
            self.dropped += 1
            self._dropped_by_key[key] = self._dropped_by_key.get(key, 0) + 1

    def _sequence(self, publisher: tuple[str, str], meta: dict | None):
        """Our seq of a blocking publisher's sample (with _counts_lock)."""
        if publisher in self._unsequenced:
            return
        if not meta:
            self._unsequenced[publisher] = ("a sample without xblick's part of the attachment (publish it with "
                                            "blocking=True)")
            return
        seq = meta.get("seq")
        if not isinstance(seq, int):
            self._unsequenced[publisher] = "a sample without seq in its attachment"
            return
        self._seqs.setdefault(publisher, array.array("q")).append(seq)

    def _look(self):
        """Thread: the streams and detections, looked for every look_every seconds; in ROS 2 the ROS cameras too
        (``_look_ros``)."""
        probes, decided = {}, {}  # _look_ros's, of this recording
        try:
            graph = self.session.ros.graph
            while not self._stopping.is_set():
                for base, record in find_streams(self.session, self.prefix, min(2.0, self.look_every)):
                    kind = record.get("kind")
                    if kind == "image":
                        form = compressed_form(record)
                        if form is None:
                            if base not in self._skipped:
                                self._skipped.add(base)
                                print(f"{self.prog}: {base} has no compressed form: not recorded", flush=True)
                            continue
                        self._subscribe(form(base).lstrip("/"), record)
                        self._subscribe(topics.camera_info(base).lstrip("/"), None)
                    elif kind == "detections":
                        self._subscribe(base, record)
                    elif kind == "points" and self.points:
                        self._subscribe(topics.cloud(base).lstrip("/"), record)
                if graph is not None:  # after find_streams: the graph, made before it, knows ROS's publishers by then
                    self._look_ros(graph, probes, decided)
                self._stopping.wait(self.look_every)
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            self._error = error
        finally:
            for subscriber, _ in probes.values():
                _undeclare(subscriber)

    def _look_ros(self, graph: ros.Graph, probes: dict, decided: dict):
        """The cameras that exist only as ROS topics (ros.camera_streams): of each image topic ``T`` the form
        ``ros_record_form`` picks by its encoding, and its camera_info beside it; with ``points`` the PointCloud2
        topics. Said once each. Where its publishers offer more than one form, the encoding comes from one message of
        the first offered of ``T``, ``T/compressed``, ``T/compressedDepth`` (``probes``: image -> (subscriber,
        [encoding])), waited for up to PROBE_S here, else taken on a later look. ``decided``: image -> form, of this
        recording."""
        found = ros.camera_streams(graph, self.prefix)
        offered = {(t.topic, t.type_name) for t in graph.publishers() if not graph.by_xblick(t.zid)}  # stock
        forms = {}  # image -> the forms its publishers offer, in the probe's order
        for image in found["images"]:
            if image in decided:
                continue
            forms[image] = [topic for topic, kind in ((image, ros.IMAGE_TYPE),
                                                      (ros.compressed_topic(image), ros.COMPRESSED_TYPE),
                                                      (ros.compressed_depth_topic(image), ros.COMPRESSED_TYPE))
                            if (topic, kind) in offered]
            if len(forms[image]) > 1 and image not in probes:
                probes[image] = self._probe(forms[image][0], image)
        end = time.monotonic() + PROBE_S
        while (any(not probes[i][1] for i in forms if i in probes) and time.monotonic() < end
               and not self._stopping.is_set()):
            self._stopping.wait(0.02)
        for image, offers in forms.items():
            if not offers:  # gone meanwhile
                continue
            encoding = unread = None
            if image in probes:
                if not probes[image][1]:
                    continue  # no message yet: a later look
                encoding, unread = probes[image][1][0]
                _undeclare(probes.pop(image)[0])
            form, why = (None, unread) if unread is not None else ros_record_form(image, encoding, offers)
            decided[image] = form
            if form is None:
                print(f"{self.prog}: the ROS camera {image}: {why}: not recorded", flush=True)
                continue
            print(f"{self.prog}: recording the ROS camera {image} as {form} ({why}) and "
                  f"{ros.camera_info_topic(image)}", flush=True)
            self._subscribe_ros(form, ros.COMPRESSED_TYPE if form != image else ros.IMAGE_TYPE)
            self._subscribe_ros(ros.camera_info_topic(image), ros.CAMERA_INFO_TYPE)
        for cloud in found["clouds"] if self.points else ():
            self._subscribe_ros(cloud, ros.CLOUD_TYPE)

    def _probe(self, topic: str, image: str):
        """(subscriber, [(encoding, None) or (None, why)]): the encoding of ``topic``'s first message, an Image's, or
        the one a CompressedImage's format names (``"<encoding>; ..."``; None if it names none); ``why`` if that
        message cannot be read."""
        got: list = []

        def take(payload, *_):
            if got:
                return
            try:
                if topic == image:
                    got.append((Image.deserialize(payload).encoding, None))
                else:
                    text = CompressedImage.deserialize(payload).format
                    got.append((text.split(";")[0].strip() if ";" in text else None, None))
            except Exception as error:  # noqa: BLE001 - said in the camera's line, the camera not recorded
                got.append((None, f"its first message on {topic} cannot be read ({type(error).__name__}: {error})"))

        kind = ros.IMAGE_TYPE if topic == image else ros.COMPRESSED_TYPE
        return self.session.ros.node.subscriber(topic, kind, take, daemon=True), got

    def _log_ns(self, key: str, encoding: str, payload: bytes, received_ns: int) -> int:
        return received_ns if self.log_time == "receive" else header_stamp(key, encoding, payload)

    def _open(self) -> _File:
        if self._path is not None and not self._recorded:
            path = self._path
        else:
            stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H-%M-%S.%fZ")
            path = self.directory / f"{self.name}_{stamp}.mcap"
        f = _File(path, self.compression, lambda name: topics.own(self._domain, name))
        with self._lock:
            self._file = f
            self.files.append(f.path)
            self._recorded.append(f.path)
        print(f"{self.prog}: recording to {f.path}", flush=True)
        # what is published once: the static transforms so far, so that every file has them
        with self._lock:
            static = self._static_so_far
        if static is not None:
            key, encoding, payload = topics.TF_STATIC, CDR + TFMessage.TYPE, static
            received = time.time_ns()
            f.write(key, encoding, payload, self._log_ns(key, encoding, payload, received), received, None)
        return f

    def _close(self, f: _File):
        f.finish()
        print(f"{self.prog}: {f.path} complete, {f.messages} messages, {f.bytes / 1e6:.1f} MB", flush=True)

    def _write(self, f: _File):
        """Thread: the queue into the files (``f`` the first), a new one after split seconds (not into a file asked
        for); at stop the rest of the queue, and the summary as the last file's metadata."""
        try:
            opened = time.monotonic()
            while True:
                try:
                    key, encoding, payload, received = self._queue.get(timeout=0.2)
                except queue.Empty:
                    if self._drained.is_set():
                        break
                    continue
                if self.split and self._path is None and time.monotonic() - opened > self.split:
                    self._close(f)
                    f = self._open()
                    opened = time.monotonic()
                f.write(key, encoding, payload, self._log_ns(key, encoding, payload, received), received,
                        self._info.get(key))
                if key == topics.TF_STATIC:
                    with self._lock:
                        self._static_so_far = payload
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check() and stop()
            self._error = self._write_error = error
        finally:
            if self._summary is not None:
                f.metadata(METADATA, self._summary)
            self._close(f)
            with self._lock:
                self._file = None


STATES = {"record": "recording", "stop": "idle", "play": "playing", "pause": "paused", "resume": "playing",
          "step": "playing"}


def send_command(session: zenoh.Session, name: str, command: str, **options) -> dict:
    """Send a command (COMMANDS; ``play``'s options PLAY_OPTIONS) to a record and play node and return its status once
    it took effect: ``request`` (the command as a query, checked and sent once), then the node's status. A refusal is
    a RuntimeError with its reason; NotReached, NoAnswer and the rest as ``request``. (Before 0.5.2 it put the
    command on the control key, which a session just opened can lose and two nodes of the name both take; the node
    still takes such a put.)"""
    request(session, name, command, **options)
    return query_status(session, name)


def request(session: zenoh.Session, name: str, command: str, timeout: float = 30.0, **options) -> dict:
    """Send a command to a record and play node as a query and return its result once it took effect: ``record``'s
    ready, ``stop``'s numbers, ``play``'s and ``step``'s playback status. A refusal is a RuntimeError, a recording
    that failed its check a RecordingError (with the numbers in ``result``). Not sent unless exactly one node of
    that name answers its status first and the query ends before its timeout (session.count, best effort:
    RuntimeError, TimeoutError for none); then sent once (session.command): NotReached (a TimeoutError, nothing
    sent), Expired (refused by the node: past its deadline, not executed), NoAnswer (no TimeoutError: sent once, no
    answer within ``timeout`` s; not sent again), PartlyAnswered, RuntimeError for an error reply. The command names
    the node that answered the status and has a deadline, the end of the ``timeout`` (session.ask_once), when that
    node takes part (its status answer names it)."""
    payload = json.dumps({"command": command, **options})
    parse_command(payload.encode())  # bad ones fail here, not in the node
    # one node of that name as far as its status shows (best effort; session.count), then once (session.command)
    try:
        to = one_node(session, status_key(name, topics.domain_of(session)), min(timeout, 10.0))
    except RuntimeError as error:
        raise RuntimeError(f"{error} (the command {command})") from None
    except TimeoutError as error:
        raise TimeoutError(f"{error} (the command {command})") from None
    answers = send_once(session, control_key(name, topics.domain_of(session)), timeout, to, payload=payload)
    reply = json.loads(answers[0].payload.to_bytes())
    if not isinstance(reply, dict) or reply.get("v") != REPLY_VERSION:
        raise ProtocolError(f"{name}: {reply!r} is no reply of version {REPLY_VERSION}")
    if reply["ok"]:
        return reply["result"]
    if "refused" in reply:
        raise RuntimeError(f"{name}: {command} refused: {reply['refused']}")
    raise RecordingError(f"{name}: {command}: {reply['error']}", reply.get("result"))


def query_status(session: zenoh.Session, name: str, timeout: float = 2.0) -> dict:
    """The node's status. Asked again every FIND_PERIOD seconds until ``timeout``: a session just opened knows no
    queryable yet (find_streams)."""
    return json.loads(status_replies(session, name, timeout)[0].payload.to_string())


def status_replies(session: zenoh.Session, name: str, timeout: float = 2.0) -> list:
    """The successful replies of the first status query that has any (one per node of that name), asked again every
    FIND_PERIOD seconds until ``timeout``; TimeoutError when none answers."""
    end = time.monotonic() + timeout
    while (remaining := end - time.monotonic()) > 0:
        answers = [r.ok for r in replies(session, status_key(name, topics.domain_of(session)), min(remaining, 1.0))
                   if r.ok is not None]
        if answers:
            return answers
        time.sleep(min(FIND_PERIOD, max(0.0, end - time.monotonic())))
    raise TimeoutError(f"no record and play node {name!r} answered on {status_key(name, topics.domain_of(session))}")


class Recording:
    """An in-process recording of one file, e.g. an offline batch's episode, without a node of its own: a Recorder on
    ``session`` (give the publishers the same session; a private one, ``open_session(local_router=False)``, reaches
    nobody else and needs no router) records ``keys`` into ``path`` from :meth:`start` (entering a with block) to
    :meth:`stop` (leaving it), which raises RecordingError if a blocking recording lost samples. Leaving the block
    on an exception stops without raising a RecordingError over it (the file's metadata says what is missing).

        session = xblick.open_session(local_router=False)
        sim = SimPublisher(session, "robot", blocking=True)        # before start: ready finds them
        with Recording(session, "episodes/0001.mcap", sim.keys) as recording:
            ...                                                     # the episode
        recording.result["check"]["counts"]
    """

    def __init__(self, session: zenoh.Session, path, keys: list[str], blocking: bool = True,
                 log_time: str = "header", ready_timeout: float = READY_TIMEOUT, name: str = "episode",
                 compression: str = "lz4"):
        self.path = Path(path).absolute()
        self.keys = check_keys(keys)
        self.blocking = blocking
        self.log_time = log_time
        self.ready_timeout = ready_timeout
        self.recorder = Recorder(session, self.path.parent, name=name, split=0, compression=compression)
        self.ready: dict | None = None
        self.result: dict | None = None

    def start(self) -> dict:
        try:
            self.ready = self.recorder.record(keys=self.keys, blocking=self.blocking, log_time=self.log_time,
                                              file=str(self.path), ready_timeout=self.ready_timeout)
        except BaseException:
            self.recorder.close()
            raise
        return self.ready

    def stop(self) -> dict:
        """The file complete; the recording's numbers (Recorder.stop's ``recording``)."""
        try:
            self.result = self.recorder.stop()["recording"]
            self.recorder.check()
        except RecordingError as error:
            self.result = error.result
            raise
        finally:
            self.recorder.close()
        return self.result

    def __enter__(self) -> Recording:
        self.start()
        return self

    def __exit__(self, kind, error, traceback):
        if kind is None:
            self.stop()
            return
        try:
            self.stop()
        except RecordingError:
            pass  # the exception that ended the block goes on


# ----------------------------------------------------------------------------------------------- playback


def message_types() -> dict[str, type]:
    """The message classes by their ROS name."""
    found, todo = {}, [Message]
    while todo:
        cls = todo.pop()
        todo.extend(cls.__subclasses__())
        if cls.TYPE:
            found[cls.TYPE] = cls
    return found


def shift_stamps(message, ns: int):
    """Every set (non-zero) Time in ``message`` moved on by ``ns``, in place, through nested messages and lists."""
    for f in dataclasses.fields(message):
        value = getattr(message, f.name)
        if isinstance(value, Time):
            if value.to_ns():
                setattr(message, f.name, Time.from_ns(value.to_ns() + ns))
        elif dataclasses.is_dataclass(value):
            shift_stamps(value, ns)
        elif isinstance(value, (list, tuple)):
            for item in value:
                if dataclasses.is_dataclass(item):
                    shift_stamps(item, ns)


FIRST_INFO_S = 2.0  # recorded seconds after the streams' first frames a stream's first camera_info is looked for


class Paced:
    """What a playback's pace needs, MCAP's (Player) and a video's (video.VideoPlayer): ``pace`` ``wall`` at ``rate``
    times the file's pace (``set_rate`` while it plays), :meth:`pause` and :meth:`resume` (the pace goes on from where
    it paused), :meth:`end`; ``step`` in lockstep, a frame (the messages of one log time) per :meth:`step`."""

    def __init__(self, rate: float, pace: str):
        if not rate > 0:
            raise ValueError(f"rate {rate}: > 0")
        if pace not in PACES:
            raise ValueError(f"pace {pace!r}: one of {', '.join(PACES)}")
        self.pace = pace
        self.rate = rate
        self.log_time_ns: int | None = None  # the log time of the last frame played (moved on with the stamps, looped)
        self.finished = False  # played to the end (or ended)
        self._grant = threading.Condition()  # lockstep: what may be played
        self._frames = 0  # frames still allowed by the current step
        self._until: int | None = None  # log time up to which frames are allowed (a step's until_ns, the clock)
        self._key: str | None = None  # a step up to the next message of this key (fnmatch) and the rest of its frame
        self._key_seen = False
        self._requested = 0  # steps asked for
        self._completed = 0  # steps done
        self._ended = threading.Event()
        self._playing = threading.Event()
        self._playing.set()
        self._shift = 0.0  # s paused so far
        self._paused_at = 0.0
        self._anchor: tuple[int, float] | None = None  # (log time, monotonic s less the pauses) the pace counts from
        self._epoch = 0  # counts the seeks: a frame waited for in an older one is not sent
        self._seek_s: float | None = None  # a seek asked for, not yet done

    @property
    def paused(self) -> bool:
        return not self._playing.is_set()

    def set_rate(self, rate: float):
        """A new rate, from the frame played last on (the next one is due its recorded period at this rate later)."""
        if not rate > 0:
            raise ValueError(f"rate {rate}: > 0")
        with self._grant:
            if self._anchor is not None and self.log_time_ns is not None:
                self._anchor = (self.log_time_ns, time.monotonic() - self._shift)
            self.rate = rate
            self._grant.notify_all()

    def step(self, frames: int | None = None, until_ns: int | None = None, key: str | None = None,
             timeout: float = 60.0) -> dict:
        """Play on (pace ``step``): ``frames`` frames (default 1), the frames up to log time ``until_ns``, or up to
        the next message on ``key`` (fnmatch) and the rest of its frame; returns once they went out: the log time of
        the last frame played, the messages sent, and whether the recording ended."""
        if self.pace != "step":
            raise RuntimeError(f"step: the playback is paced by {self.pace} (play it with pace step)")
        if sum(x is not None for x in (frames, until_ns, key)) > 1:
            raise ValueError("step: frames, until_ns or key, one of them")
        if frames is None and until_ns is None and key is None:
            frames = 1
        if frames is not None and (not isinstance(frames, int) or frames < 1):
            raise ValueError(f"step: frames {frames!r}, 1 or more")
        with self._grant:
            if not self.finished and not self._ended.is_set():
                self._frames, self._until, self._key, self._key_seen = frames or 0, until_ns, key, False
                self._requested += 1
                mine = self._requested
                self._grant.notify_all()
                if not self._grant.wait_for(lambda: self._completed >= mine or self.finished
                                            or self._ended.is_set(), timeout):
                    raise TimeoutError(f"step: not done within {timeout} s")
            return {"log_time_ns": self.log_time_ns, "sent": self.sent, "end": self.finished}

    def _admit(self, t: int) -> bool:
        """Lockstep: wait until the frame at log time ``t`` may go (True), or the end (False). A frame not allowed
        completes the step that came before."""
        with self._grant:
            while True:
                if self._ended.is_set():
                    return False
                if self._frames > 0:
                    self._frames -= 1
                    return True
                if self._until is not None and t <= self._until:
                    return True
                if self._key is not None and not self._key_seen:
                    return True
                if self.pace == "step" and self._completed < self._requested:
                    self._until, self._key = None, None
                    self._completed = self._requested
                    self._grant.notify_all()
                self._grant.wait(0.2)

    def _finish(self):
        with self._grant:
            self.finished = True
            self._grant.notify_all()

    def pause(self):
        with self._grant:
            if self._playing.is_set():
                self._playing.clear()
                self._paused_at = time.monotonic()
            self._grant.notify_all()

    def resume(self):
        with self._grant:
            if not self._playing.is_set():
                self._shift += time.monotonic() - self._paused_at  # the pace goes on from where it paused
                self._playing.set()
            self._grant.notify_all()

    def end(self):
        """Make :meth:`run` return."""
        self._ended.set()
        with self._grant:
            self._grant.notify_all()

    @property
    def duration_s(self) -> float:
        """The files' length in seconds (0: not known)."""
        return 0.0

    @property
    def file(self) -> str:
        """The file playing now."""
        return ""

    def set_loop(self, loop: bool):
        self.loop = bool(loop)

    def seek(self, position_s: float):
        """Go on from ``position_s`` seconds of the files (0: their start); the stamps go on growing (as a loop's).
        ValueError outside the files' length."""
        if not 0 <= position_s <= self.duration_s:
            raise ValueError(f"position {position_s:g} s: between 0 and the length, {self.duration_s:g} s")
        with self._grant:
            self._seek_s = float(position_s)
            self._epoch += 1
            self._grant.notify_all()

    def _wait_for(self, t: int, epoch: int | None = None) -> float | None:
        """Pace wall: wait until log time ``t`` is due at the rate (counted from the first log time waited for, or
        from ``_anchor``; paused time does not count): the monotonic time it was due, None at the end; Seeked if a
        seek came since ``epoch``. Several threads may wait at once (a video's streams)."""
        with self._grant:
            if self._anchor is None:
                self._anchor = (t, time.monotonic() - self._shift)
            while True:
                if self._ended.is_set():
                    return None
                if epoch is not None and epoch != self._epoch:
                    raise Seeked()
                if not self._playing.is_set():
                    self._grant.wait(0.2)
                    continue
                (t0, m0) = self._anchor
                due = m0 + (t - t0) / 1e9 / self.rate + self._shift
                wait = due - time.monotonic()
                if wait <= 0:
                    return due
                self._grant.wait(wait)


class Seeked(Exception):
    """Raised by Paced._wait_for when a seek came while waiting: the frame waited for is not sent."""


class Player(Paced):
    """Plays MCAP recordings (``record``'s, and rosbag2's MCAP files, whose ROS topics map to keys as live reading
    maps them: ``/a/b`` is ``a/b``; image_transport's ``<base>/image_raw``, ``<base>/image_raw/compressed`` or, alone
    and decoded, ``<base>/image_raw/compressedDepth`` with ``<base>/camera_info`` a stream of ours through a CameraPublisher, ``<base>/cloud`` a cloud stream with its info
    record; ``channel_key``, ``rosbag_streams``) back onto Zenoh, below
    ``prefix``, at ``rate`` times the recorded pace, ``loop``-ing if asked; ``keys``: only channels whose Zenoh key
    matches one of these patterns (fnmatch); ``cuda_device``: image streams also in a CUDA ring on that device.
    :meth:`run` blocks until the end (or :meth:`end`); :meth:`pause` and :meth:`resume` hold it (the recorded pace
    goes on from where it paused). ``pace`` ``step``: a frame (the messages of one log time) only when :meth:`step`
    allows it; ``clock``: up to the time of each rosgraph_msgs/Clock sample on the key ``clock``; in both every key
    blocks instead of dropping (pause and rate are for the wall clock's pace). The record and play node
    (``Recorder``) runs it.

    A playback of command channels (spec 15.1.2) keeps the recorded pace or ends: only pace ``wall``; its rate is the
    one it started with (``set_rate`` and ``seek`` refused while command channels play); a command channel's message
    later than one recorded period of its channel at the rate (at least COMMAND_LATE_S) after it was due ends the
    command channels with one line, the other channels go on (no catching up). Its command senders' readers must be
    ready before the pace starts (``run`` waits up to ``command_wait_s`` s, else the playback ends with one line);
    the first reader's session is pinned: when that reader goes, restarts or its clock stops, or a command is not
    sent, the command channels end with one line, never going on with another session. ``live_channels``: key -> why,
    channels that play only with ``commands`` although they are plain data (their topics are live, xblick play)."""

    def __init__(self, session: zenoh.Session, files: list[Path], prefix: str = "", rate: float = 1.0,
                 loop: bool = False, keys: list[str] = (), cuda_device: int | None = None, pace: str = "wall",
                 clock: str | None = None, commands: bool = False, command_node: str | None = None,
                 leave_out_commands: bool = False, command_wait_s: float = COMMAND_WAIT_S,
                 live_channels: dict | None = None):
        self.mcap = import_mcap()
        super().__init__(rate, pace)
        if not command_wait_s > 0:
            raise ValueError(f"command_wait_s {command_wait_s!r}: above 0")
        self.command_wait_s = float(command_wait_s)
        self.live_channels = dict(live_channels or {})
        self.commands_ended: str | None = None  # why the command channels ended (the class's docstring)
        self._due: float | None = None  # the monotonic time the message being put was due (pace wall)
        self._late_s: dict[str, float] = {}  # command channel -> how late its message may be
        self._pinned: dict[str, str] = {}  # sent command channel -> its reader's session (pinned at ready)
        self._reader_gone: dict[str, str] = {}  # sent command channel -> why its pinned reader went
        self._reader_watch: list = []  # liveliness subscribers of the command topics' readers
        self._readers_seen: dict[str, set[str]] = {}  # sent command channel -> sessions with a subscription token
        if (pace == "clock") != (clock is not None):
            raise ValueError("pace clock needs the key of its clock (clock), and only it takes one")
        self.clock = topics.check_name(clock) if clock is not None else None
        self.session = session
        self.files = [p for f in files for p in rosbag_files(f)]
        self.prefix = topics.check_name(prefix) if prefix else ""
        self.loop = loop
        self.keys = list(keys)
        self.commands = bool(commands)  # the command channels play too (_wanted)
        self.command_node = command_node  # the session of the reader the command channels go to (CommandSender)
        self.leave_out_commands = leave_out_commands  # no command channel plays, whatever keys and commands say
        self._looped_at_start = bool(loop)  # a loop of command channels is asked for at the start only (set_loop)
        self._played_commands: set[str] = set()  # the command channels it plays (_wanted)
        self._senders: dict[str, ros.CommandSender] = {}  # key -> its command sender (sent_as_command)
        self._commands_left_out: set[str] = set()  # command channels not played (_wanted), in one line
        self._channel_kinds: dict[str, tuple[str | None, bool]] | None = None  # key -> (type, rosbag2's), _kind
        self._unplayable: dict[str, str] = {}  # key -> why it cannot be played (a type without a usable schema)
        self.cuda_device = cuda_device
        self.sent = 0
        self.error: BaseException | None = None
        self.position_s = 0.0  # recorded seconds since the start of the files played
        self.passes = 0  # looped: the passes completed
        self._types: dict[str, type | None] = {}  # key -> its message class (None: JSON) for moving its stamps on
        self._unmovable: dict[str, str] = {}  # key -> why its stamps cannot be moved on (no loop, no seek then)
        self._pass_ns = 0  # looped: what each pass moves the stamps on by
        self._file = ""
        self._start_ns, self._end_ns = self._span()
        self._domain = topics.domain_of(session)
        self._publishers: dict = {}  # name -> its ros.RosPublisher (a topic) or JsonPublisher (a key of ours)
        self._shared: dict[str, ros.RosPublisher] = {}  # ROS's global topics (/tf, /tf_static, /diagnostics)
        self._v05: set[str] = set()  # names of channels of a recording of 0.5 (spec 15.1)
        self._cameras: dict[str, CameraPublisher] = {}  # recorded stream base -> its publisher
        self._raw_streams: set[str] = set()  # bases whose frames are a rosbag2's sensor_msgs/Image on image_raw
        self._depth_streams: set[str] = set()  # bases whose frames are a rosbag2's image_raw/compressedDepth only
        self._queryables: list = []
        self._encodings: dict[str, str] = {}  # key -> its Zenoh encoding
        self._static: dict[str, object] = {}  # child frame -> its TransformStamped, of every /tf_static played
        self._seq: dict[str, int] = {}
        self._host = _core.host_id()
        self._qos = blocking_qos() if pace != "wall" else ros.STREAM_QOS  # lockstep: every frame reaches its readers
        if self.loop and not self.commands and not self.leave_out_commands:
            self._kind("")  # every channel's kind
            asked = sorted(k for k, (t, _, _) in self._channel_kinds.items()
                           if is_command_channel(k, t, self._topic(k)) and confirmed_by_keys(k, self.keys))
            if asked:
                raise ValueError(f"{', '.join(asked)}: command channels in a looped playback play only with commands "
                                 "(--commands) given together with the loop, which repeats them on each pass")
        self._serve()
        if self._commands_left_out:
            log.warning(f"command channels not played: {', '.join(sorted(self._commands_left_out))} "
                        "(--commands plays them, or --keys naming them)")
        self._clock_subscriber = (session.ros.node.subscriber(topics.topic(self.clock), Clock.TYPE, self._on_clock)
                                  if self.clock is not None else None)
        if self._played_commands and pace != "wall":  # TODO(David): commands in lockstep (a simulation's clock)?
            played = ", ".join(sorted(self._played_commands))
            self.close()
            raise ValueError(f"{played}: command channels play only at the recorded pace (pace wall), not paced by "
                             f"{pace}: a step or a clock could release them in a burst (leave them out with keys, "
                             "or play without --commands)")
        self._late_s = self._late_limits()
        for key in self._senders:  # the readers of each sent command topic, for the pinned one (run)
            self._watch_readers(key)

    def _late_limits(self) -> dict[str, float]:
        """Per played command channel: s its message may be late (the class's docstring): one mean recorded period
        of the channel (the files' span over its messages) at the rate, at least COMMAND_LATE_S."""
        if not self._played_commands:
            return {}
        counts: dict[str, int] = {}
        for _, summary in self._summaries():
            stats = summary.statistics
            for channel_id, n in (stats.channel_message_counts.items() if stats is not None else ()):
                key = key_of(summary.channels[channel_id])
                if key in self._played_commands:
                    counts[key] = counts.get(key, 0) + n
        span = (self._end_ns - self._start_ns) if self._start_ns is not None else 0
        return {key: max(COMMAND_LATE_S, (span / (counts[key] - 1) / 1e9 / self.rate) if counts.get(key, 0) > 1
                         else 0.0) for key in self._played_commands}

    def _watch_readers(self, key: str):
        """The subscription tokens of a sent command topic's readers: a token of the pinned session that goes means
        that reader went or restarted (``_reader_gone``)."""
        topic = self._senders[key].topic
        pattern = "/".join([ros.ADMIN_SPACE, str(self.session.ros.domain), "*", "*", "*", ros.SUBSCRIPTION,
                            "*", "*", "*", ros.mangle(topic), "**"])
        seen = self._readers_seen.setdefault(key, set())

        def on_token(sample, key=key, seen=seen):
            try:
                token = ros.parse_token(str(sample.key_expr))
            except ros.RosError:
                return
            if sample.kind == zenoh.SampleKind.PUT:
                seen.add(token.zid)
                return
            seen.discard(token.zid)  # safe side: a session with two subscriptions waits for the other one again
            if self._pinned.get(key) == token.zid and key not in self._reader_gone:
                self._reader_gone[key] = (f"the subscription of its reader {token.fully_qualified_node} (session "
                                          f"{token.zid}) went (the reader closed or restarted)")
        self._reader_watch.append(ros._raw(self.session).liveliness().declare_subscriber(pattern, on_token,
                                                                                          history=True))

    @property
    def topics(self) -> list[str]:
        """The recorded keys it plays."""
        return list(self._publishers) + [topics.compressed(b) for b in self._cameras]

    def status(self) -> dict:
        return {"kind": "mcap", "files": [str(f) for f in self.files], "position_s": round(self.position_s, 3),
                "duration_s": round(self.duration_s, 3), "file": self.file, "sent": self.sent,
                "passes": self.passes, "rate": self.rate, "loop": self.loop, "prefix": self.prefix,
                "cuda_device": self.cuda_device, "pace": self.pace, "clock": self.clock,
                "log_time_ns": self.log_time_ns, "finished": self.finished,
                "commands": {s.topic: dict(s.status(), pinned=self._pinned.get(k)) for k, s in self._senders.items()},
                "commands_ended": self.commands_ended}

    def _not_ready(self) -> str | None:
        """Why a sent command channel's reader is not ready, by the sender's own rule (CommandSender.reader: matched,
        a fresh clock of a reader that takes commands, its subscription in ROS's graph) and this player's watch of
        that subscription (``_watch_readers``), None when every one is."""
        for key, s in self._senders.items():
            target = s.reader()
            if isinstance(target, str):
                return target
            if target[0] not in self._readers_seen.get(key, ()):
                return f"{s.topic}: no subscription of the reader of session {target[0]} in ROS's graph yet"
        return None

    def ready(self, timeout: float) -> bool:
        """Waits up to ``timeout`` s until every command channel's sender has a matched reader and its clock (one
        reader's, or the one of ``command_node``); True then, and at once without command channels. ``run`` waits
        for this itself (up to ``command_wait_s``) before the pace starts."""
        end = time.monotonic() + timeout
        while self._not_ready() is not None:
            if time.monotonic() >= end or self._ended.is_set():
                return False
            time.sleep(0.01)
        return True

    def _start_commands(self) -> bool:
        """Before the pace starts (``run``): wait for the senders' readers (``command_wait_s``) and pin each one's
        session (CommandSender.target); False, with one line, when none came: the playback ends."""
        if not self._senders or self.commands_ended is not None:
            return True
        if not self.ready(self.command_wait_s):
            if self._ended.is_set():
                return False
            why = self._not_ready()
            self.commands_ended = f"no command reader ready within {self.command_wait_s:g} s ({why})"
            log.warning(f"{', '.join(sorted(self._senders))}: {self.commands_ended}: the playback ends, nothing was "
                        "played")
            return False
        for key, s in self._senders.items():
            target = s.reader()  # the same rule as ready: the reader the next command would go to
            if isinstance(target, str):
                self.commands_ended = f"{s.topic}: its reader went just as the playback started ({target})"
                log.warning(f"{', '.join(sorted(self._senders))}: {self.commands_ended}: the playback ends, nothing "
                            "was played")
                return False
            self._pinned[key] = target[0]
            s.pin(target[0])  # the sender sends to this reader only from now on, never to another session
        return True

    def _commands_play(self) -> bool:
        return bool(self._played_commands) and self.commands_ended is None

    def _end_commands(self, why: str):
        """The command channels end (the class's docstring), the other channels go on; one line."""
        self.commands_ended = why
        sent = sum(s.sent for s in self._senders.values())
        log.warning(f"{', '.join(sorted(self._played_commands))}: the command channels end: {why}; at "
                    f"{self.position_s:.3f} s of {self.duration_s:.3f} s"
                    + (f", {sent} command(s) sent" if self._senders else "")
                    + (" (the other channels go on)" if set(self._publishers) - self._played_commands
                       or self._cameras else ""))

    def set_rate(self, rate: float):
        if self._commands_play():
            raise ValueError(f"{', '.join(sorted(self._played_commands))}: a playback with command channels keeps "
                             f"the rate it started with ({self.rate:g}): give the rate at its start (--rate)")
        super().set_rate(rate)

    # ------------------------------------------------------------------------------------------- lockstep

    def _on_clock(self, payload: bytes, sample):
        """A clock sample (pace clock): frames up to its time may go."""
        try:
            t = Clock.deserialize(payload).clock.to_ns()
        except BaseException as error:  # noqa: BLE001 - ends the playback, raised by Recorder.check()
            self.error = error
            self.end()
            return
        with self._grant:
            self._until = t if self._until is None else max(self._until, t)
            self._grant.notify_all()

    # ------------------------------------------------------------------------------------------- serving

    def _out(self, key: str) -> str:
        return f"{self.prefix}/{key}" if self.prefix else key

    def _topic(self, key: str) -> str:
        """The topic a recorded name plays on (play_topic)."""
        return play_topic(key, key in self._v05 or self._kind(key)[2], self.prefix)

    def _publisher(self, key: str, encoding: str):
        """The publisher of a played name: a JSON one on our key, a typed one on its topic (``_topic``), one per
        global topic for all names that go there."""
        if not encoding.startswith(CDR):
            return JsonPublisher(self.session, self._out(key), blocking=self.pace != "wall", source="play")
        type_name, topic = encoding[len(CDR):], self._topic(key)
        if topic in self._shared:
            return self._shared[topic]
        if sent_as_command(topic, type_name):  # a fresh command object for the live reader (spec 15.1.2, 9.10)
            from .controller import MAX_COMMAND_AGE
            sender = ros.CommandSender(self.session.ros.node, topic, type_name, ros.status_topic_of(topic),
                                       MAX_COMMAND_AGE, self.command_node)
            self._senders[key] = sender
            return sender
        qos = {ros.TF_STATIC_TOPIC: ros.TF_STATIC_QOS, ros.TF_TOPIC: ros.TF_QOS}.get(topic, self._qos)
        publisher = self.session.ros.node.publisher(topic, type_name, qos)
        if topic in (ros.TF_TOPIC, ros.TF_STATIC_TOPIC, "/" + topics.DIAGNOSTICS):
            self._shared[topic] = publisher
        return publisher

    def _summaries(self):
        for path in self.files:
            with open(path, "rb") as stream:
                summary = self.mcap.reader.make_reader(stream).get_summary()
            if summary is None:
                raise ValueError(f"{path}: no summary (an unfinished file: mcap recover)")
            yield path, summary

    def _span(self) -> tuple[int | None, int | None]:
        """The first and the last message's log time of the files (None without statistics)."""
        start = end = None
        for _, summary in self._summaries():
            stats = summary.statistics
            if stats is None or not stats.message_count:
                return None, None
            start = stats.message_start_time if start is None else min(start, stats.message_start_time)
            end = stats.message_end_time if end is None else max(end, stats.message_end_time)
        return start, end

    @property
    def duration_s(self) -> float:
        return (self._end_ns - self._start_ns) / 1e9 if self._start_ns is not None else 0.0

    @property
    def file(self) -> str:
        return self._file

    def _movable(self, what: str):
        """ValueError unless every channel's stamps can be moved on (for a loop or a seek)."""
        if self._unmovable:
            key, why = next(iter(self._unmovable.items()))
            raise ValueError(f"{why}: it cannot be {what} (leave it out with keys)")

    def set_loop(self, loop: bool):
        if loop and self._played_commands and not self._looped_at_start:
            raise ValueError(f"{', '.join(sorted(self._played_commands))}: a playback with command channels loops "
                             "only when its start asked for the loop (it would repeat the commands on each pass)")
        if loop:
            self._movable("looped")
            if not self._pass_ns:
                self._pass_ns = self._loop_length()
        self.loop = bool(loop)

    def seek(self, position_s: float):
        if self._commands_play():
            raise ValueError(f"{', '.join(sorted(self._played_commands))}: a playback with command channels plays "
                             "its commands once, in their recorded pace: no seek (it would repeat or skip commands)")
        self._movable("sought")
        super().seek(position_s)

    def _period_ns(self) -> int:
        """The mean period of the slowest channel (a pass's or a seek's gap in the stamps), 1 ms if not known."""
        if self._start_ns is None:
            return 1_000_000
        try:
            return self._loop_length() - (self._end_ns - self._start_ns)
        except ValueError:
            return 1_000_000

    def _loop_length(self) -> int:
        """ns a pass moves the stamps on by: from the first message to the last, and the mean period of the slowest
        channel (one message: none), so that each channel keeps its pace from one pass to the next. A tf_static has no
        pace: published once, also when a file holds it twice (ros2 bag record of a transient-local /tf_static), it
        would make the gap between two passes as long as the recording."""
        start = end = None
        counts: dict[str, int] = {}
        for path, summary in self._summaries():
            stats = summary.statistics
            if stats is None or not stats.message_count:
                raise ValueError(f"{path}: no messages or no statistics, cannot loop it")
            start = stats.message_start_time if start is None else min(start, stats.message_start_time)
            end = stats.message_end_time if end is None else max(end, stats.message_end_time)
            for channel_id, n in stats.channel_message_counts.items():
                key = key_of(summary.channels[channel_id])
                if key is not None and self._wanted(key) and not key.endswith(topics.TF_STATIC):
                    counts[key] = counts.get(key, 0) + n
        span = end - start
        periods = [span // (n - 1) for n in counts.values() if n > 1]
        if span <= 0 or not periods:
            raise ValueError(f"{', '.join(map(str, self.files))}: shorter than two messages of a channel, cannot loop")
        return span + max(periods)

    def _kind(self, key: str) -> tuple[str | None, bool, bool]:
        """A recorded name's message type (``channel_type``: JSON for a JSON channel, None when not known), whether its
        channel is a rosbag2's (a recording that is not ours: a file whose MCAP header names another library than
        xblick's, and a channel without ``zenoh_key`` and ``xblick_info`` in its metadata) and whether it is one of
        0.5 (``of_05``)."""
        if self._channel_kinds is None:
            kinds = {}
            for path, summary in self._summaries():
                with open(path, "rb") as stream:
                    ours = self.mcap.reader.make_reader(stream).get_header().library.startswith("xblick")
                for channel in summary.channels.values():
                    name = key_of(channel)
                    schema = summary.schemas.get(channel.schema_id)
                    rosbag = not ours and "zenoh_key" not in channel.metadata and "xblick_info" not in channel.metadata
                    if name is not None:
                        kinds[name] = (channel_type(channel, schema), rosbag, of_05(channel))
            self._channel_kinds = kinds
        return self._channel_kinds.get(key, (None, False, False))

    def _wanted(self, key: str) -> bool:
        """Whether a recorded name plays (spec 15.1.2), one rule for recordings of ours and of other programs (a
        rosbag2): every channel without ``keys``, else those that match one of them, as ``ros2 bag play`` plays them.
        A command channel (``is_command_channel``: a part ``command``, or a message type of commands) plays only with
        ``commands`` (``xblick play`` asked, or ``--commands``) or when a pattern of ``keys`` asks for it
        (``confirmed_by_keys``): a playback commands a robot only when asked to, also with a pattern such as
        ``robot/**``. One line lists the command channels left out. A channel whose type cannot be published (no
        usable schema: ``_unplayable``) does not play."""
        if key in self._unplayable:
            return False
        type_name = self._kind(key)[0]
        matched = not self.keys or any(fnmatch.fnmatchcase(key, k) for k in self.keys)
        if key in self.live_channels:  # a live topic (live_channels): only with commands, a key alone is no answer
            if not self.leave_out_commands and matched and self.commands:
                self._played_commands.add(key)
                return True
            if matched:
                self._commands_left_out.add(key)
            return False
        if is_command_channel(key, type_name, self._topic(key)):
            if not self.leave_out_commands and (confirmed_by_keys(key, self.keys) or (matched and self.commands)):
                self._played_commands.add(key)
                return True
            if matched:
                self._commands_left_out.add(key)  # said in one line after _serve
            return False
        return matched

    def _first_frames(self, bases: set[str], raw: set[str] = frozenset(),
                      clouds: set[str] = frozenset(), depth: set[str] = frozenset()) -> dict[str, tuple]:
        """The first compressed frame (its codec; for a base in ``raw`` the first sensor_msgs/Image on
        ``image_raw``, a rosbag2's) and camera_info of each image stream, from the files; a stream without camera_info
        (label images) none, looked for until FIRST_INFO_S recorded seconds after the last first frame. And the first
        cloud of each key in ``clouds`` (a rosbag2's, for its info record), as ``(cloud, None)``."""
        first = {b: [None, None] for b in bases} | {k: [None, None] for k in clouds}
        framed_at = None  # log time all streams had a frame
        for log_time, key, payload in self._messages():
            if framed_at is not None and log_time - framed_at > FIRST_INFO_S * 1e9:
                break
            if key in clouds:
                base, i, kind = key, 0, PointCloud2
            elif key.endswith("/" + COMPRESSED_DEPTH) and (key[: -len(COMPRESSED_DEPTH) - 1] in depth
                                                           or key[: -len(COMPRESSED_DEPTH) - 1] in bases):
                base, i, kind = key[: -len(COMPRESSED_DEPTH) - 1], 0, CompressedImage
            elif key.endswith("/" + topics.COMPRESSED) and key[: -len(topics.COMPRESSED) - 1] not in raw:
                base, i, kind = key[: -len(topics.COMPRESSED) - 1], 0, CompressedImage
            elif key.endswith("/" + topics.IMAGE_RAW) and key[: -len(topics.IMAGE_RAW) - 1] in raw:
                base, i, kind = key[: -len(topics.IMAGE_RAW) - 1], 0, Image
            elif key.endswith("/" + topics.CAMERA_INFO):
                base, i, kind = key[: -len(topics.CAMERA_INFO) - 1], 1, CameraInfo
            else:
                continue
            if base in first and first[base][i] is None:
                first[base][i] = kind.deserialize(payload)
            if framed_at is None and all(f[0] is not None for f in first.values()):
                framed_at = log_time
            if all(f[0] is not None and (f[1] is not None or b in clouds) for b, f in first.items()):
                break
        return {b: tuple(f) for b, f in first.items()}

    def _serve(self):
        """Publishers and info queryables for the recordings' channels; a CameraPublisher per image stream."""
        streams = {}  # image stream base -> its recorded info record
        types = message_types()
        channels = [(c, summary.schemas.get(c.schema_id)) for _, summary in self._summaries()
                    for c in summary.channels.values()]
        # a rosbag2's image streams (ros2 bag record's): <base>/image_raw, else <base>/image_raw/compressed, as a
        # camera of ours, so that every reader takes them as it takes a camera's (rosbag_streams)
        raw, compressed = rosbag_streams(channels, self._wanted)
        depth = rosbag_depth_streams(channels, self._wanted)
        rosbag_clouds = set()
        for base in sorted(raw & compressed):
            log.info(f"{base}: the rosbag2 has its image_raw and its image_raw/compressed; playing image_raw, "
                     "which the camera of the playback compresses for its compressed readers")
        for channel, schema in channels:
            key, encoding = channel_key(channel, schema)
            if key is None or not self._wanted(key) or key in self._publishers or key in self._types:
                continue
            if of_05(channel):
                self._v05.add(key)
            if encoding.startswith(CDR) and encoding[len(CDR):] not in ros.TYPE_HASHES:
                type_name = encoding[len(CDR):]  # another program's type: its hash from the schema's definitions
                try:
                    definitions = schema_definitions(type_name, schema)
                    ros.add_message_type(type_name, lambda name, d=definitions: _definition(name, d))
                except (ValueError, ros.RosError) as error:
                    self._unplayable[key] = str(error)
                    log.warning(f"{channel.topic}: not played, its type cannot be published: {error}")
                    continue
            rosbag = "zenoh_key" not in channel.metadata and "xblick_info" not in channel.metadata
            if rosbag and key.endswith("/" + topics.COMPRESSED) and key[: -len(topics.COMPRESSED) - 1] in raw:
                continue  # its stream plays from image_raw
            if not key.endswith(topics.TF_STATIC):
                if channel.message_encoding == "json":
                    self._types[key] = None
                elif channel.message_encoding == "cdr" and schema is not None and schema.name in types:
                    self._types[key] = types[schema.name]
                else:
                    self._unmovable[key] = (f"channel {channel.topic} ({channel.message_encoding}, "
                                            f"{schema.name if schema else 'no schema'}): its stamps cannot be moved on")
            info = channel.metadata.get("xblick_info")
            if key.endswith("/" + topics.COMPRESSED) and info is not None:
                streams[key[: -len(topics.COMPRESSED) - 1]] = json.loads(info)
                continue
            if key.endswith("/" + COMPRESSED_DEPTH) and info is not None:  # a 0.6 recording's RVL stream
                streams[key[: -len(COMPRESSED_DEPTH) - 1]] = json.loads(info)
                continue
            if rosbag and (key[: -len(topics.COMPRESSED) - 1] in compressed and key.endswith("/" + topics.COMPRESSED)
                           or key[: -len(topics.IMAGE_RAW) - 1] in raw and key.endswith("/" + topics.IMAGE_RAW)
                           or key[: -len(COMPRESSED_DEPTH) - 1] in depth and key.endswith("/" + COMPRESSED_DEPTH)):
                self._encodings[key] = encoding
                continue  # played by its stream's CameraPublisher
            if rosbag and encoding == CDR + PointCloud2.TYPE and key.endswith("/" + topics.CLOUD):
                rosbag_clouds.add(key)  # its info record from its first cloud, below
            self._encodings[key] = encoding
            if not key.endswith("/" + topics.CAMERA_INFO):  # those go with their stream's frames
                self._publishers[key] = self._publisher(key, encoding)
            if info is None:
                continue
            record = dict(json.loads(info), v=INFO_VERSION, host=self._host, cuda_device_uuid=None)  # spec 15.1.3
            if key.endswith("/" + topics.CLOUD):
                base = key[: -len(topics.CLOUD) - 1]
                record["transports"] = ["raw"]
            else:
                base = key  # detections
            self._serve_info(base, record)
        if self.loop:
            self._movable("looped")
            self._pass_ns = self._loop_length()
        for base, (frame, camera_info) in self._first_frames(set(streams) | raw | compressed | depth, raw,
                                                             rosbag_clouds, depth).items():
            if frame is None:
                continue  # no frame recorded
            if base in rosbag_clouds:
                self._serve_cloud_info(base, frame)
                continue
            if base in raw:  # a rosbag2's sensor_msgs/Image: the camera compresses as a live one
                self._raw_streams.add(base)
                encoding, codec, record = frame.encoding, raw_codec(frame.encoding), {"source": "play"}
            elif base in depth:  # ROS's compressedDepth only: decoded, the camera compresses as a live one
                self._depth_streams.add(base)
                encoding = decompress(frame)[1]
                codec, record = raw_codec(encoding), {"source": "play"}
            elif base in compressed and base not in streams:  # a rosbag2's compressed frames only
                original, codec = parse_format(frame.format)
                encoding, record = original or decompress(frame)[1], {"source": "play"}
            else:
                record = streams[base]
                encoding, (_, codec) = record["encoding"], parse_format(frame.format)
            self._cameras[base] = CameraPublisher(
                self.session, self._out(base), encoding=encoding, frame_id=frame.header.frame_id,
                camera_info=camera_info, source="play", codec=codec, cuda_device=self.cuda_device,
                labels=bool(record.get("labels")), blocking=self.pace != "wall")
        for key in [k for k in self._encodings if k.endswith("/" + topics.CAMERA_INFO)]:
            if key[: -len(topics.CAMERA_INFO) - 1] not in self._cameras:  # camera_info of a stream not played
                self._publishers[key] = self._publisher(key, self._encodings[key])

    def _serve_info(self, base: str, record: dict):
        """Answers our key ``<prefix>/<base>/info`` with ``record``."""
        key = topics.info(self._domain, self._out(base))
        payload = json.dumps(record, separators=(",", ":"))
        self._queryables.append(self.session.declare_queryable(key, lambda q, p=payload, k=key: q.reply(k, p)))

    def _serve_cloud_info(self, key: str, cloud):
        """The info record of a rosbag2's point cloud ``<base>/cloud``, from its first cloud: raw only."""
        base = key[: -len(topics.CLOUD) - 1]
        self._serve_info(base, {"v": INFO_VERSION, "kind": "points", "xblick": _core.__version__, "host": self._host,
                                "transports": ["raw"], "fields": [f.name for f in cloud.fields],
                                "frame_id": cloud.header.frame_id, "source": "play", "cuda_device_uuid": None})

    def _moved(self, key: str, payload: bytes, shift: int):
        """The sample with its stamps moved on by ``shift`` ns: a message, or JSON bytes."""
        kind = self._types[key]
        if kind is None:
            sample = json.loads(payload)
            if isinstance(sample, dict) and "stamp_ns" in sample:
                sample["stamp_ns"] += shift
            return json.dumps(sample, separators=(",", ":")).encode()
        message = kind.deserialize(payload)
        shift_stamps(message, shift)
        return message

    def _put(self, key: str, payload: bytes, shift: int = 0):
        """Publish a recorded sample, its stamps moved on by ``shift`` ns (a looped pass). A command channel's sample
        only while the command channels play, on time, to the pinned reader (the class's docstring)."""
        if key in self._played_commands:
            if self.commands_ended is not None:
                return
            late = time.monotonic() - self._due if self._due is not None else 0.0
            if late > self._late_s.get(key, COMMAND_LATE_S):
                self._end_commands(f"{key}: a command {late:.3f} s behind its recorded time (the player fell "
                                   "behind; it does not send the missed commands at once)")
                return
            if key in self._reader_gone:
                self._end_commands(f"{key}: {self._reader_gone[key]}; it does not go on with another reader")
                return
        self.sent += 1
        moved = self._moved(key, payload, shift) if shift and key in self._types else None
        if key.endswith("/" + topics.COMPRESSED) and key[: -len(topics.COMPRESSED) - 1] in self._cameras:
            message = moved if moved is not None else CompressedImage.deserialize(payload)
            self._cameras[key[: -len(topics.COMPRESSED) - 1]].publish_compressed(message)
            return
        if (key.endswith("/" + COMPRESSED_DEPTH) and key[: -len(COMPRESSED_DEPTH) - 1] in self._cameras
                and key[: -len(COMPRESSED_DEPTH) - 1] not in self._depth_streams):  # an RVL stream of 0.6
            message = moved if moved is not None else CompressedImage.deserialize(payload)
            self._cameras[key[: -len(COMPRESSED_DEPTH) - 1]].publish_compressed(message)
            return
        if key.endswith("/" + COMPRESSED_DEPTH) and key[: -len(COMPRESSED_DEPTH) - 1] in self._depth_streams:
            message = moved if moved is not None else CompressedImage.deserialize(payload)
            camera = self._cameras[key[: -len(COMPRESSED_DEPTH) - 1]]
            camera.frame_id = message.header.frame_id
            camera.publish(decompress(message)[0], message.header.stamp.to_ns())
            return
        if key.endswith("/" + topics.IMAGE_RAW) and key[: -len(topics.IMAGE_RAW) - 1] in self._raw_streams:
            message = moved if moved is not None else Image.deserialize(payload)
            camera = self._cameras[key[: -len(topics.IMAGE_RAW) - 1]]
            camera.frame_id = message.header.frame_id
            camera.publish(image_to_numpy(message), message.header.stamp.to_ns())
            return
        if key.endswith("/" + topics.CAMERA_INFO) and key[: -len(topics.CAMERA_INFO) - 1] in self._cameras:
            message = moved if moved is not None else CameraInfo.deserialize(payload)
            self._cameras[key[: -len(topics.CAMERA_INFO) - 1]].camera_info = message
            return  # goes with the stream's next frame
        if isinstance(moved, Message):
            payload = bytes(moved.serialize())
        elif moved is not None:
            payload = moved
        last = key.rpartition("/")[2]
        if key in self._v05 and last == topics.DIAGNOSTICS:  # 0.5's camera or controller into hardware_id (spec 9.3)
            array = DiagnosticArray.deserialize(payload)
            for status in array.status:
                status.hardware_id = status.hardware_id or key.rpartition("/")[0]
            payload = bytes(array.serialize())
        if key in self._senders:  # the recorded payload, a fresh command object (spec 15.1.2)
            sender = self._senders[key]
            if not sender.put(payload, source="play"):  # the pinned reader's clock stopped, it went, ...
                self.sent -= 1
                self._end_commands(f"{key}: a command not sent ({sender.last_unsent}); it does not go on with "
                                   "another reader")
            return
        if last == "status" and self._encodings.get(key) == CDR + DiagnosticArray.TYPE:
            payload = self._without_clock(payload)
        if self._topic(key) == ros.TF_STATIC_TOPIC:  # every static transform played so far, in one message
            for t in TFMessage.deserialize(payload).transforms:
                self._static[t.child_frame_id] = t
            payload = bytes(TFMessage(transforms=list(self._static.values())).serialize())
        seq = self._seq[key] = self._seq.get(key, 0) + 1
        publisher = self._publishers[key]
        if isinstance(publisher, JsonPublisher):
            publisher.put(payload)
        else:
            publisher.put(payload, lambda ns, seq=seq: _tail(seq, "play", ns))

    @staticmethod
    def _without_clock(payload: bytes) -> bytes:
        """A recorded controller status without the command reader's values (ros.is_reader_value): ``zid`` and
        ``clock_ns`` are the recorded reader's clock, which no live sender may follow (spec 9.10.7, 15.1.2), and
        ``refused/<gid hex>`` and ``commands_stopped`` are that reader's state, not a live one's (spec 9.10.6)."""
        array = DiagnosticArray.deserialize(payload)
        if not any(ros.is_reader_value(kv.key) for status in array.status for kv in status.values):
            return payload
        for status in array.status:
            status.values = [kv for kv in status.values if not ros.is_reader_value(kv.key)]
        return bytes(array.serialize())

    def _messages(self, from_ns: int | None = None):
        """(log time ns, key, payload) of all files in log-time order (from log time ``from_ns`` on). A rosbag2's
        ``<base>/image_raw/compressed`` is left out when its stream plays from ``<base>/image_raw`` (``_raw_streams``):
        the playback camera compresses those frames itself, and the bag's would go out a second time."""
        for path in self.files:
            self._file = str(path)
            with open(path, "rb") as stream:
                for _, channel, message in self.mcap.reader.make_reader(stream).iter_messages(
                        log_time_order=True, **({"starting_at": from_ns} if from_ns is not None else {})):
                    key = key_of(channel)
                    if key is None or not self._wanted(key):
                        continue
                    if (key.endswith("/" + topics.COMPRESSED) and "zenoh_key" not in channel.metadata
                            and key[: -len(topics.COMPRESSED) - 1] in self._raw_streams):
                        continue
                    yield message.log_time, key, message.data

    def run(self):
        """Play until the end of the files (with ``loop`` until :meth:`end`). An error ends it and stays in
        ``error``."""
        try:
            if not self._start_commands():  # the command readers first: the pace starts from the first message
                return
            shift = 0  # ns the stamps of this pass are moved on by (looped passes, seeks)
            frame = None  # the log time of the frame being played (lockstep)
            from_ns = None  # a seek's log time to go on from
            while not self._ended.is_set():
                start = self._start_ns
                epoch = self._epoch
                try:
                    for log_time, key, payload in self._messages(from_ns):
                        if start is None:
                            start = log_time
                        if epoch != self._epoch:
                            raise Seeked()
                        t = log_time + shift
                        if self.pace == "wall":
                            self._due = self._wait_for(t, epoch)
                            if self._due is None:
                                return
                        elif t != frame:
                            if not self._admit(t):
                                return
                            frame = t
                        self._put(key, payload, shift)
                        self.position_s = (log_time - start) / 1e9
                        self.log_time_ns = t
                        if self._key is not None and fnmatch.fnmatchcase(key, self._key):
                            with self._grant:
                                self._key_seen = True
                except Seeked:
                    with self._grant:
                        position, self._seek_s = self._seek_s, None
                    if position is None:
                        continue
                    from_ns = self._start_ns + round(position * 1e9)
                    # the message at the position comes one period after the last one played: the stamps grow
                    last = self.log_time_ns if self.log_time_ns is not None else from_ns + shift
                    shift = last - from_ns + self._period_ns()
                    self.position_s = position
                    continue
                from_ns = None
                if not self.loop:
                    return
                self.passes += 1
                shift += self._pass_ns
        except BaseException as error:  # noqa: BLE001 - raised in the node's thread by Recorder.check()
            self.error = error
        finally:
            self._finish()

    def close(self):
        self.end()
        if self._clock_subscriber is not None:
            self._clock_subscriber.close()
        for watch in self._reader_watch:
            watch.undeclare()
        self._reader_watch = []
        for closable in self._queryables:
            closable.undeclare()
        for publisher in {id(p): p for p in self._publishers.values()}.values():
            publisher.close()
        for camera in self._cameras.values():
            camera.close()
