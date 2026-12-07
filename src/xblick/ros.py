"""ROS 2 on Zenoh, the only wire format of xblick 0.6 (docs/project/one-wire-format-spec.md, "the spec"): the keys,
type names, type hashes, attachments, QoS strings and liveliness tokens of rmw_zenoh_cpp 0.10.6 or newer (ROS 2
Lyrical). Every program is one ROS node. Its payloads are CDR (protocol.md).

* key of a topic: ``<domain>/<topic without the leading />/<pkg>::msg::dds_::<Name>_/RIHS01_<type hash>``; of a
  service the same with the service's name, ``<pkg>::srv::dds_::<Name>_`` and the service type's hash (spec 3);
* readers of a topic subscribe with ``*`` in place of the hash (``data_pattern``) and check the hash of each
  sample (spec 12); services, clients and transient-local readers use the exact key;
* attachment of every sample, request and reply: ROS's 33 bytes (int64 sequence number, int64 source time, a
  length byte 16 and the gid), then on some samples our JSON object (``encode_attachment``, spec 5);
* liveliness token of a node: ``@ros2_lv/<domain>/<zid>/<node id>/<node id>/NN/<enclave>/<namespace>/<node>``; of a
  publisher (MP), subscription (MS), service (SS), client (SC): ``@ros2_lv/<domain>/<zid>/<node id>/<entity
  id>/<kind>/<enclave>/<namespace>/<node>/<topic>/<type>/RIHS01_<hash>/<qos>[/<backends>]``, every ``/`` inside a
  name written as ``%`` (spec 4);
* buffer types (``BUFFER_FIELDS``: a ``uint8[]`` field of their own or of a type they use): a volatile topic of such
  a type has the addresses ``K/_buf_cpu`` (the bytes), ``K/_buf_xblick_shm/<PC id>`` and ``K/_buf_xblick_cuda/<PC
  id>`` (our ring notes of one PC, ``ring_address``) and ``K/_buf/<gid>`` (one stock reader with a backend). Our
  publishers never put on ``K`` itself (spec 6);
* a transient-local publisher (``/tf_static``, a cloud's rays) is zenoh-ext's AdvancedPublisher with a cache of
  ``depth`` samples, a transient-local reader an AdvancedSubscriber (spec 13.4);
* a service is a queryable declared ``complete``; a client queries with target ALL_COMPLETE.

The gid: rmw_zenoh derives an entity's gid from its token key with XXH3-128 (low 64 bits, then high 64 bits, little
endian). ``gid`` does the same through ``_core.ros_gid`` (cpp/include/xblick/ros_gid.hpp).

Type hashes (RIHS01, REP 2011): ``TYPE_HASHES``. ROS's types take ROS's hashes; our types (``xblick_msgs``) and the
types of packages a base install lacks (``moveit_msgs``) take the hash of our definitions (``message_hash`` over
msgdefs.py, ``service_hash``), checked by tests/test_ros.py.
"""

from __future__ import annotations

import collections
import dataclasses
import hashlib
import itertools
import json
import logging
import math
import secrets
import os
import re
import struct
import sys
import threading
import time
from collections.abc import Callable

import zenoh

from ._core import protocol as _protocol  # the names both languages use (protocol.hpp)

log = logging.getLogger("xblick")

RMW_ZENOH = "0.10.8"           # the rmw_zenoh_cpp version this module follows (ROS 2 Lyrical; 0.10.6 or newer)
ADMIN_SPACE = "@ros2_lv"       # the liveliness tokens' prefix
DOMAIN_ENV = "ROS_DOMAIN_ID"   # ROS's variable for the domain id
DEFAULT_DOMAIN = 0             # ROS's default domain id
REMOVED_ENV = "XBLICK_ROS"     # 0.5's switch, removed in 0.6: a program that finds it set ends with one line
GID_SIZE = 16
_ATTACHMENT = struct.Struct(f"<qqB{GID_SIZE}s")  # seq, source timestamp, length byte, gid
ATTACHMENT_SIZE = _ATTACHMENT.size              # 33
TAIL_VERSION = 1   # "v" of our JSON object after the 33 bytes (spec 5.2: the attachment of 0.5, unchanged)
HEARTBEAT_S = 0.5  # sample-miss detection of a reliable transient-local publisher (rmw_zenoh: 500 ms, sporadic)

# rmw's QoS enums (rmw/types.h)
SYSTEM_DEFAULT, RELIABLE, BEST_EFFORT = 0, 1, 2
TRANSIENT_LOCAL, VOLATILE = 1, 2
KEEP_LAST, KEEP_ALL = 1, 2

# the addresses below a buffer type's key K (spec 6)
KEY = ""                        # K itself: a full message; our publishers never put there
CPU_GROUP = _protocol.BUF_CPU       # K/_buf_cpu: the bytes, for every byte reader
SHM_GROUP = _protocol.BUF_SHM       # K/_buf_xblick_shm/<PC id>: our host ring notes, for the readers of that PC
CUDA_GROUP = _protocol.BUF_CUDA     # K/_buf_xblick_cuda/<PC id>: our GPU ring notes, for the readers of that PC
BUFFER_GROUP = _protocol.BUF        # K/_buf/<gid>: one stock reader with a backend
ADDRESSES = (KEY, CPU_GROUP, SHM_GROUP, CUDA_GROUP)

BACKENDS = "backends:"          # the start of a token's 14th part
CPU_BACKENDS = "backends:cpu:"  # the 14th part of a reader of a buffer type that takes the bytes on K/_buf_cpu
# the 14th part of a reader that takes NVIDIA's CUDA descriptors (ros_cuda.GpuReceiver), as a stock one with
# acceptable_buffer_backends "any" says it; a stock publisher sends to it on K/_buf/<its gid>
CUDA_BACKENDS = "backends:cuda:"
XBLICK_BACKEND = "xblick"       # the backend that our publishers' tokens name, with their PC id as its metadata

NODE, PUBLISHER, SUBSCRIPTION, SERVICE, CLIENT = "NN", "MP", "MS", "SS", "SC"
KINDS = (NODE, PUBLISHER, SUBSCRIPTION, SERVICE, CLIENT)

MAX_NAME = 247  # rmw's RMW_TOPIC_MAX_NAME_LENGTH (spec 2.2)
_TOKEN_NAME = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
_TYPE_NAME = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*)/(msg|srv)/([A-Za-z_][A-Za-z0-9_]*)$")


class RosError(ValueError):
    """A name, a type or a value that ROS 2 does not take."""


# --------------------------------------------------------------------------------------------------- names and keys


def check_ros_name(name: str, what: str = "topic") -> str:
    """``name`` as a fully qualified ROS name (``/a/b``): a leading ``/``, tokens of letters, digits and ``_`` that
    do not start with a digit, no empty token. RosError otherwise, saying why."""
    if not name.startswith("/") or name == "/":
        raise RosError(f"{what} {name!r} is no fully qualified ROS name (/a/b)")
    if len(name) > MAX_NAME:
        raise RosError(f"{what} {name[:60]!r}...: {len(name)} characters, ROS takes at most {MAX_NAME} "
                       "(RMW_TOPIC_MAX_NAME_LENGTH)")
    for token in name[1:].split("/"):
        if not _TOKEN_NAME.match(token):
            raise RosError(f"{what} {name!r} is no ROS name: {token!r} is not letters, digits and _ (not starting "
                           "with a digit), as ROS requires of each part")
    return name


def topic_of(key: str) -> str:
    """The ROS topic of a Durchblick key: ``test/camera/color/image_raw`` -> ``/test/camera/color/image_raw``
    (one rule, no namespace of its own; RosError for a key that is no ROS name, e.g. one with ``-``)."""
    return check_ros_name("/" + key.strip("/"), "the ROS topic of key")


def check_node_name(name: str) -> str:
    if not _TOKEN_NAME.match(name):
        raise RosError(f"ROS node name {name!r}: letters, digits and _, not starting with a digit")
    return name


def node_name_of(program: str) -> str:
    """The ROS node name of a program by default: its name with every character other than a letter, digit or ``_``
    written as ``_`` (``xblick cam`` -> ``xblick_cam``, ``xblick-yolox`` -> ``xblick_yolox``)."""
    name = re.sub(r"[^A-Za-z0-9_]", "_", program) or "xblick"
    return name if not name[0].isdigit() else "_" + name


def split_node(fully_qualified: str) -> tuple[str, str]:
    """``/a/b/c`` -> (``/a/b``, ``c``); ``/c`` -> (``/``, ``c``)."""
    check_ros_name(fully_qualified, "node")
    namespace, _, name = fully_qualified.rpartition("/")
    return namespace or "/", name


def namespace_of(name: str) -> str:
    """A Durchblick name (a camera, ``test/cam-1``) as a ROS namespace: each part as ``node_name_of`` writes it
    (``/test/cam_1``); ``/`` for an empty name."""
    parts = [node_name_of(p) for p in str(name).strip("/").split("/") if p]
    return "/" + "/".join(parts) if parts else "/"


def node_of(name: str) -> tuple[str, str]:
    """(namespace, node) of a Durchblick name as a ROS node, each part as ``node_name_of`` writes it:
    ``test/cam-1/probe`` -> (``/test/cam_1``, ``probe``). RosError for an empty name."""
    namespace, _, last = str(name).strip("/").rpartition("/")
    if not last:
        raise RosError(f"{name!r}: no node name")
    return namespace_of(namespace), node_name_of(last)


def check_environment():
    """RosError when ``XBLICK_ROS`` is set: 0.5's switch is gone, every program of 0.6 is a ROS node."""
    value = os.environ.get(REMOVED_ENV)
    if value is not None:
        raise RosError(f"{REMOVED_ENV}={value!r}: removed in xblick 0.6, where every program is a ROS 2 node; unset it")


NEEDS_SESSION = ("a session of session.open_session or session.open_from_args (a plain zenoh.open has no ROS node, "
                 "which every publisher and reader of xblick 0.6 needs)")


def of(session) -> Ros:
    """The ROS part (Ros) of a session of ours; RosError naming NEEDS_SESSION for another one."""
    taking_part = getattr(session, "ros", None)
    if taking_part is None:
        raise RosError(f"this needs {NEEDS_SESSION}")
    return taking_part


def dds_type(type_name: str) -> str:
    """``sensor_msgs/msg/Image`` -> ``sensor_msgs::msg::dds_::Image_`` (a service: ``pkg/srv/Name`` ->
    ``pkg::srv::dds_::Name_``), as rmw_zenoh writes types into keys and tokens."""
    m = _TYPE_NAME.match(type_name)
    if not m:
        raise RosError(f"type {type_name!r}: <package>/msg/<Name> or <package>/srv/<Name> expected")
    return f"{m[1]}::{m[2]}::dds_::{m[3]}_"


def type_of_dds(dds: str) -> str:
    """``sensor_msgs::msg::dds_::Image_`` -> ``sensor_msgs/msg/Image``."""
    m = re.match(r"^([A-Za-z0-9_]+)::(msg|srv)::dds_::([A-Za-z0-9_]+)_$", dds)
    if not m:
        raise RosError(f"{dds!r} is no rmw_zenoh type name")
    return f"{m[1]}/{m[2]}/{m[3]}"


def data_key(domain: int, name: str, type_name: str, type_hash: str) -> str:
    """The Zenoh key of a topic or service (``name`` fully qualified, at most MAX_NAME characters; spec 3.1)."""
    check_ros_name(name)
    return f"{domain}/{name.strip('/')}/{dds_type(type_name)}/{type_hash}"


def data_pattern(domain: int, name: str, type_name: str) -> str:
    """The key expression of a topic with ``*`` in place of the hash: a reader's (spec 3.6)."""
    return data_key(domain, name, type_name, "*")


def address(key: str, group: str, pc_id: str | None = None) -> str:
    """The address ``group`` (KEY, CPU_GROUP, SHM_GROUP, CUDA_GROUP) below a key or key expression (spec 6); a ring
    address names the PC ``pc_id`` (``ring_address``), which it needs."""
    if group in RING_GROUPS:
        if pc_id is None:
            raise RosError(f"the ring address {group} names a PC: give its pc_id")
        return ring_address(key, group, pc_id)
    return f"{key}/{group}" if group else key


def address_pattern(session, topic: str, type_name: str, group: str | None = None) -> str:
    """The key expression of a topic's address on the session's domain, every type hash (``*``), for a plain Zenoh
    subscriber (a tool, a test): ``group`` (CPU_GROUP, SHM_GROUP, CUDA_GROUP, KEY; a ring address of this PC), or
    None for the address of the bytes from our publishers (``K/_buf_cpu`` for a buffer type, else ``K``; spec 6)."""
    taking_part = of(session)
    pattern = data_pattern(taking_part.domain, topic, type_name)
    if group is None:
        group = CPU_GROUP if is_buffer(type_name, STREAM_QOS) else KEY
    return address(pattern, group, taking_part.pc_id)


def cpu_group_key(key: str) -> str:
    """``K/_buf_cpu``: the bytes of a buffer type, for every byte reader."""
    return address(key, CPU_GROUP)


RING_GROUPS = (SHM_GROUP, CUDA_GROUP)
# a PC id as a key chunk (spec 6.5): rule 4.8's escapes, and Zenoh's special characters of a chunk; % first
_CHUNK_ESCAPES = (("%", "%25"), (";", "%3B"), (":", "%3A"), ("/", "%2F"), ("*", "%2A"), ("$", "%24"), ("#", "%23"),
                  ("?", "%3F"))


def pc_chunk(pc_id: str) -> str:
    """A PC id as one key chunk of a ring address (spec 6.5): ``%``, ``;``, ``:``, ``/``, ``*``, ``$``, ``#`` and
    ``?`` written as ``%25``, ``%3B``, ``%3A``, ``%2F``, ``%2A``, ``%24``, ``%23`` and ``%3F``; a boot id stays as it
    is. RosError for an empty one."""
    if not pc_id:
        raise RosError("a ring address needs a PC id, not an empty one")
    for raw, escaped in _CHUNK_ESCAPES:
        pc_id = pc_id.replace(raw, escaped)
    return pc_id


def pc_of_chunk(chunk: str) -> str:
    for raw, escaped in reversed(_CHUNK_ESCAPES):
        chunk = chunk.replace(escaped, raw)
    return chunk


def ring_address(key: str, group: str, pc_id: str) -> str:
    """The ring address ``group`` (SHM_GROUP, CUDA_GROUP) of the PC ``pc_id`` below a key or key expression:
    ``K/_buf_xblick_shm/<PC id>``, ``K/_buf_xblick_cuda/<PC id>`` (spec 6.6). A publisher puts its notes on the
    address of its own PC, a reader subscribes to the address of its own PC."""
    if group not in RING_GROUPS:
        raise RosError(f"{group!r} is no ring address ({', '.join(RING_GROUPS)})")
    return f"{key}/{group}/{pc_chunk(pc_id)}"


def shm_group_key(key: str, pc_id: str) -> str:
    """``K/_buf_xblick_shm/<PC id>``: our host ring notes of that PC."""
    return ring_address(key, SHM_GROUP, pc_id)


def cuda_group_key(key: str, pc_id: str) -> str:
    """``K/_buf_xblick_cuda/<PC id>``: our GPU ring notes of that PC."""
    return ring_address(key, CUDA_GROUP, pc_id)


def buffer_key(key: str, gid_: bytes) -> str:
    """``K/_buf/<gid>``: the private address of one stock reader with a backend (its gid, 32 hex digits)."""
    return f"{key}/{BUFFER_GROUP}/{gid_.hex()}"


def hash_of_key(key: str) -> str | None:
    """The type hash in a sample's key: the chunk right after the only chunk with ``::`` (spec 12.2); None for a
    key without one."""
    parts = str(key).split("/")
    for i, part in enumerate(parts[:-1]):
        if "::" in part:
            return parts[i + 1]
    return None


@dataclasses.dataclass(frozen=True)
class KeyParts:
    """The parts of a sample's key on ROS's keys (``parse_key``)."""

    domain: int
    topic: str
    type_name: str
    type_hash: str
    group: str  # KEY, CPU_GROUP, SHM_GROUP, CUDA_GROUP, or "_buf/<gid>"
    pc_id: str | None = None  # the PC of a ring address (SHM_GROUP, CUDA_GROUP), unescaped


def parse_key(key: str) -> KeyParts | None:
    """The parts of a key ``<domain>/<topic>/<DDS type>/<hash>[/<address>]`` (spec 3, 6); None for another key. A
    ring address's PC id is ``pc_id``, its group SHM_GROUP or CUDA_GROUP."""
    parts = str(key).split("/")
    at = next((i for i, part in enumerate(parts) if "::" in part), None)
    if at is None or at < 2 or not parts[0].isdigit() or len(parts) < at + 2:
        return None
    try:
        type_name = type_of_dds(parts[at])
    except RosError:
        return None
    rest = parts[at + 2:]
    pc_id = None
    if len(rest) == 2 and rest[0] in RING_GROUPS:
        rest, pc_id = rest[:1], pc_of_chunk(rest[1])
    return KeyParts(int(parts[0]), "/" + "/".join(parts[1:at]), type_name, parts[at + 1], "/".join(rest), pc_id)


def mangle(name: str) -> str:
    return name.replace("/", "%")


def demangle(name: str) -> str:
    return name.replace("%", "/")


def domain_from(value) -> int:
    """A domain id given as an option, else ``ROS_DOMAIN_ID``, else 0. RosError for one that is no integer >= 0."""
    if value is None:
        value = os.environ.get(DOMAIN_ENV, "").strip() or DEFAULT_DOMAIN
        where = f"{DOMAIN_ENV}={value!r}"
    else:
        where = f"--ros-domain {value!r}"
    try:
        domain = int(value)
    except (TypeError, ValueError):
        raise RosError(f"{where}: a ROS domain id is an integer from 0") from None
    if not 0 <= domain <= DOMAIN_MAX:
        raise RosError(f"{where}: a ROS domain id is an integer from 0 to {DOMAIN_MAX}")
    return domain


DOMAIN_MAX = 2**31 - 1  # as C++'s domain_from (an int)


# ------------------------------------------------------------------------------------------------------ attachment


def encode_attachment(seq: int, source_ns: int, gid: bytes, tail: dict | bytes | None = None) -> bytes:
    """The one function that writes every attachment (spec 5): ROS's 33 bytes (zenoh-ext serializes int64, int64 and
    std::array<uint8_t, 16>: a length byte 16, then the bytes), then ``tail``, our JSON object (a dict, written as
    compact JSON, or its bytes), when given."""
    if len(gid) != GID_SIZE:
        raise RosError(f"a gid has {GID_SIZE} bytes, not {len(gid)}")
    head = _ATTACHMENT.pack(seq, source_ns, GID_SIZE, bytes(gid))
    if tail is None:
        return head
    if isinstance(tail, dict):
        tail = json.dumps(tail, separators=(",", ":")).encode()
    return head + bytes(tail)


@dataclasses.dataclass(frozen=True)
class Attachment:
    """A decoded attachment: ROS's fields and the bytes after them (``tail``, empty for 33 bytes)."""

    seq: int
    source_ns: int
    gid: bytes
    tail: bytes = b""

    def __iter__(self):  # (seq, source_ns, gid), as 0.5's decode_attachment returned
        return iter((self.seq, self.source_ns, self.gid))

    def tail_object(self) -> dict | None:
        """The tail as a JSON object; None when it is empty or no JSON object."""
        if not self.tail:
            return None
        try:
            value = json.loads(self.tail)
        except ValueError:
            return None
        return value if isinstance(value, dict) else None


def decode_attachment(data) -> Attachment:
    """ROS's 33 bytes and the tail of an attachment; RosError when it is missing, shorter than 33 bytes or its byte 16
    is not 16 (spec 5.3.1, 5.3.2: such a sample is dropped)."""
    data = bytes(data) if data is not None else b""
    if len(data) < ATTACHMENT_SIZE or data[16] != GID_SIZE:
        raise RosError(f"no rmw_zenoh attachment ({len(data)} bytes; at least {ATTACHMENT_SIZE} expected, length "
                       "byte 16)")
    seq, stamp, _, gid_ = _ATTACHMENT.unpack_from(data)
    return Attachment(seq, stamp, gid_, data[ATTACHMENT_SIZE:])


def frame_meta(attachment: Attachment) -> dict | None:
    """Our fields of a topic's sample (spec 5.3.3 to 5.3.5): {} for 33 bytes, the object for a tail that is a JSON
    object with ``v`` TAIL_VERSION, None for any other tail (the sample is kept, as 33 bytes; the caller says it)."""
    if not attachment.tail:
        return {}
    if attachment.tail[:1] != b"{":  # as C++'s tail_is_frame: the object from the first byte on
        return None
    value = attachment.tail_object()
    if value is None or type(value.get("v")) is not int:  # not True, not 1.0 (C++ reads an int64)
        return None
    return value if value["v"] == TAIL_VERSION else None


def gid(token_key: str) -> bytes:
    """The gid of an entity, as rmw_zenoh makes it: XXH3-128 of its token key (module docstring)."""
    from . import _core
    return _core.ros_gid(token_key)


# ------------------------------------------------------------------------------------------------------------- QoS

_INFINITE = ("9223372036", "854775807")  # RMW_DURATION_INFINITE (sec, nsec): rmw_zenoh's default deadline and others


@dataclasses.dataclass(frozen=True)
class Qos:
    """The QoS of a ROS entity as rmw_zenoh writes it into the token (qos_to_keyexpr): each field empty when it is
    rmw_zenoh's default (reliable, volatile, keep last, depth 42, deadline, lifespan and lease infinite, liveliness
    automatic). Durations as (sec, nsec) text, empty for the default."""

    reliability: int = RELIABLE
    durability: int = VOLATILE
    history: int = KEEP_LAST
    depth: int = 42
    deadline: tuple = ("", "")
    lifespan: tuple = ("", "")
    liveliness: str = ""
    lease: tuple = ("", "")

    def key(self) -> str:
        d = Qos()
        r = "" if self.reliability == d.reliability else str(self.reliability)
        u = "" if self.durability == d.durability else str(self.durability)
        h = "" if self.history == d.history else str(self.history)
        n = "" if self.depth == d.depth else str(self.depth)
        return (f"{r}:{u}:{h},{n}:{self.deadline[0]},{self.deadline[1]}:{self.lifespan[0]},{self.lifespan[1]}:"
                f"{self.liveliness},{self.lease[0]},{self.lease[1]}")

    @classmethod
    def parse(cls, text: str) -> Qos:
        """The QoS of a token's last part; RosError for one rmw_zenoh would not read."""
        parts = text.split(":")
        try:
            history, depth = parts[2].split(",")
            deadline = tuple(parts[3].split(","))
            lifespan = tuple(parts[4].split(","))
            liveliness, *lease = parts[5].split(",")
            if len(parts) != 6 or len(deadline) != 2 or len(lifespan) != 2 or len(lease) != 2:
                raise ValueError
            d = cls()
            return cls(int(parts[0]) if parts[0] else d.reliability, int(parts[1]) if parts[1] else d.durability,
                       int(history) if history else d.history, int(depth) if depth else d.depth, deadline, lifespan,
                       liveliness, tuple(lease))
        except (ValueError, IndexError):
            raise RosError(f"{text!r} is no rmw_zenoh QoS") from None


STREAM_QOS = Qos(depth=1)                                    # our streams: reliable, volatile, the latest only
TF_QOS = Qos(depth=100)                                      # /tf, as tf2's broadcaster and listener
TF_STATIC_QOS = Qos(durability=TRANSIENT_LOCAL, depth=1)     # /tf_static, as tf2's static broadcaster
TF_STATIC_READ_QOS = Qos(durability=TRANSIENT_LOCAL, depth=100)  # tf2's static listener
PARAMETERS_QOS = Qos(depth=1000)                             # rmw_qos_profile_parameters: services, events


def check_queue_depth(depth, what: str = "reader") -> int:
    """A reader's queue depth (spec 13.3.1): an integer of at least 1, at most C++'s int (its token's depth);
    RosError otherwise. A bool is no depth."""
    if isinstance(depth, bool) or not isinstance(depth, int) or not 1 <= depth <= 2**31 - 1:
        raise RosError(f"{what}: queue_depth {depth!r}: a reader keeps at least 1 sample (an integer of 1 or more)")
    return depth


def stream_qos(queue_depth: int = 1) -> Qos:
    """The QoS of a stream reader of ``queue_depth`` (spec 13.2, 13.3.1): STREAM_QOS with that depth, which its token
    states. 1 is STREAM_QOS itself. As C++'s ``kStreamQos.with_depth``."""
    return dataclasses.replace(STREAM_QOS, depth=check_queue_depth(queue_depth))


class SampleQueue:
    """The samples of a stream reader not taken yet, for a queue depth above 1 (spec 13.3.1, C++'s
    ``detail::Latest::queue``): the newest ``depth`` of them, oldest first. ``put`` adds one and gives how many older
    ones it pushed out (the reader counts them as overwritten), ``take`` hands out the oldest one once, ``newest`` is
    the newest one put (taken or not; None before the first). Not locked: its reader holds its own lock around it."""

    def __init__(self, depth: int):
        self.depth = check_queue_depth(depth)
        self._queue: collections.deque = collections.deque()
        self.newest = None

    def put(self, item) -> int:
        self._queue.append(item)
        self.newest = item
        dropped = 0
        while len(self._queue) > self.depth:
            self._queue.popleft()
            dropped += 1
        return dropped

    def take(self):
        """The oldest sample not taken yet, or None."""
        return self._queue.popleft() if self._queue else None

    def __len__(self) -> int:
        return len(self._queue)

    def __bool__(self) -> bool:
        return bool(self._queue)


# ---------------------------------------------------------------------------------------------------------- tokens


@dataclasses.dataclass(frozen=True)
class Token:
    """A liveliness token of rmw_zenoh, its parts (names demangled)."""

    domain: int
    zid: str
    node_id: str
    entity_id: str
    kind: str
    enclave: str
    namespace: str
    node: str
    topic: str | None = None
    type_name: str | None = None  # pkg/msg/Name
    type_hash: str | None = None
    qos: Qos | None = None
    backends: str | None = None   # the optional 14th part (rmw_zenoh 0.10.5 and later), ``backends:...``

    @property
    def backend_map(self) -> dict[str, str] | None:
        """The 14th part's backends, name -> metadata, unescaped (``parse_backends``); None without the part."""
        return None if self.backends is None else parse_backends(self.backends)

    @property
    def pc(self) -> str | None:
        """The PC id that a publisher of ours names as its ``xblick`` backend; None for any other token."""
        backends = self.backend_map
        return None if backends is None else backends.get(XBLICK_BACKEND)

    def key(self) -> str:
        parts = [ADMIN_SPACE, str(self.domain), self.zid, self.node_id, self.entity_id, self.kind, mangle(self.enclave),
                 mangle(self.namespace), mangle(self.node)]
        if self.kind != NODE:
            parts += [mangle(self.topic), dds_type(self.type_name), self.type_hash, self.qos.key()]
            if self.backends is not None:
                parts.append(self.backends)
        return "/".join(parts)

    @property
    def fully_qualified_node(self) -> str:
        return self.namespace.rstrip("/") + "/" + self.node


def parse_token(key: str) -> Token:
    """The parts of a token key; RosError for one rmw_zenoh would refuse."""
    parts = str(key).split("/")
    if len(parts) < 9 or parts[0] != ADMIN_SPACE or any(not p for p in parts) or parts[5] not in KINDS:
        raise RosError(f"{key!r} is no rmw_zenoh liveliness token")
    try:
        domain = int(parts[1])
    except ValueError:
        raise RosError(f"{key!r}: domain {parts[1]!r}") from None
    base = (domain, parts[2], parts[3], parts[4], parts[5], demangle(parts[6]), demangle(parts[7]), demangle(parts[8]))
    if parts[5] == NODE:
        if len(parts) != 9:
            raise RosError(f"{key!r}: a node's token has 9 parts")
        return Token(*base)
    if len(parts) not in (13, 14):
        raise RosError(f"{key!r}: an entity's token has 13 parts, or 14 with backends")
    if len(parts) == 14:
        parse_backends(parts[13], key)
    return Token(*base, demangle(parts[9]), type_of_dds(parts[10]), parts[11], Qos.parse(parts[12]),
                 parts[13] if len(parts) == 14 else None)


_ESCAPES = (("%", "%25"), (";", "%3B"), (":", "%3A"), ("/", "%2F"))  # rmw_zenoh's, % first (spec 4.8)


def escape_backend_field(text: str) -> str:
    """A backend's name or metadata as a token's 14th part writes it (spec 4.8)."""
    for raw, escaped in _ESCAPES:
        text = text.replace(raw, escaped)
    return text


def unescape_backend_field(text: str) -> str:
    for raw, escaped in reversed(_ESCAPES):
        text = text.replace(escaped, raw)
    return text


def backends_part(backends: dict[str, str]) -> str:
    """The 14th part of a token: ``backends:`` and the ``<name>:<metadata>`` pairs sorted by name, joined by ``;``."""
    return BACKENDS + ";".join(f"{escape_backend_field(n)}:{escape_backend_field(m)}"
                               for n, m in sorted(backends.items()))


def parse_backends(part: str, key: str | None = None) -> dict[str, str]:
    """name -> metadata of a 14th part; RosError for one rmw_zenoh would not read."""
    where = key if key is not None else part
    if not part.startswith(BACKENDS):
        raise RosError(f"{where!r}: an entity's 14th token part starts with {BACKENDS!r}")
    found = {}
    for pair in filter(None, part[len(BACKENDS):].split(";")):
        name, sep, meta = pair.partition(":")
        if not sep or not name:
            raise RosError(f"{where!r}: backend {pair!r} is no <name>:<metadata> pair")
        found[unescape_backend_field(name)] = unescape_backend_field(meta)
    return found


def publisher_backends(pc_id: str) -> str:
    """The 14th part of every publisher of ours of a buffer type: ``backends:cpu:;xblick:<PC id>`` (spec 6.1.5). The
    one place that writes it."""
    return backends_part({"cpu": "", XBLICK_BACKEND: pc_id})


# ------------------------------------------------------------------------------------------- type hashes (RIHS01)

# ROS's types: from ROS 2 Jazzy's share/<package>/<msg|srv>/<Name>.json (a Lyrical install has the same for the types
# tests/test_ros_lyrical.py compares), vision_msgs from ros-jazzy-vision-msgs 4.1.1 (not part of a base install).
# xblick_msgs, moveit_msgs and controller_manager_msgs: message_hash and service_hash over our definitions
# (msgdefs.py; spec 8). tests/test_ros.py checks every value.
TYPE_HASHES = {
    "controller_manager_msgs/srv/ListControllers":
        "RIHS01_4f8e36bb1fa5afdeba45c2d56ae6a2097b1493a253f961dd6290c085033bd189",
    "controller_manager_msgs/srv/SwitchController":
        "RIHS01_d4ad10aa5da7808bc522d55d4123d8ef79de73d049d165639d7663ac37cc9895",
    "controller_manager_msgs/srv/UnloadController":
        "RIHS01_4055728e84c041348648d7f808c6681562000e3a9ce9fbb42c3350df25773f16",
    "moveit_msgs/msg/RobotState": "RIHS01_7c516dc15713e545cb2836c5ca745fbdcfcc10de4855a41c83e6b4bf1afc3f83",
    "builtin_interfaces/msg/Time": "RIHS01_b106235e25a4c5ed35098aa0a61a3ee9c9b18d197f398b0e4206cea9acf9c197",
    "diagnostic_msgs/msg/DiagnosticArray": "RIHS01_5a8a36efb05fb25070fa0fb3810290c0e6cd4862b54a8fb975a1ee8dc55a333e",
    "geometry_msgs/msg/WrenchStamped": "RIHS01_8dc3deaf06b2ab281f9f9a742a8961c328ca7cec16e3fd6586d3a5c83fa78f77",
    "nav_msgs/msg/Odometry": "RIHS01_3cc97dc7fb7502f8714462c526d369e35b603cfc34d946e3f2eda2766dfec6e0",
    "rcl_interfaces/msg/ParameterEvent": "RIHS01_043e627780fcad87a22d225bc2a037361dba713fca6a6b9f4b869a5aa0393204",
    "rcl_interfaces/srv/DescribeParameters": "RIHS01_845b484d71eb0673dae682f2e3ba3c4851a65a3dcfb97bddd82c5b57e91e4cff",
    "rcl_interfaces/srv/GetParameterTypes": "RIHS01_da199c878688b3e530bdfe3ca8f74cb9fa0c303101e980a9e8f260e25e1c80ca",
    "rcl_interfaces/srv/GetParameters": "RIHS01_bf9803d5c74cf989a5de3e0c2e99444599a627c7ff75f97b8c05b01003675cbc",
    "rcl_interfaces/srv/ListParameters": "RIHS01_3e6062bfbb27bfb8730d4cef2558221f51a11646d78e7bb30a1e83afac3aad9d",
    "rcl_interfaces/srv/SetParameters": "RIHS01_56eed9a67e169f9cb6c1f987bc88f868c14a8fc9f743a263bc734c154015d7e0",
    "rcl_interfaces/srv/SetParametersAtomically":
        "RIHS01_0e192ef259c07fc3c07a13191d27002222e65e00ccec653ca05e856f79285fcd",
    "rosgraph_msgs/msg/Clock": "RIHS01_692f7a66e93a3c83e71765d033b60349ba68023a8c689a79e48078bcb5c58564",
    "sensor_msgs/msg/CameraInfo": "RIHS01_b3dfd68ff46c9d56c80fd3bd4ed22c7a4ddce8c8348f2f59c299e73118e7e275",
    "sensor_msgs/msg/CompressedImage": "RIHS01_15640771531571185e2efc8a100baf923961a4d15d5569652e6cb6691e8e371a",
    "sensor_msgs/msg/Image": "RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47",
    "sensor_msgs/msg/Imu": "RIHS01_7d9a00ff131080897a5ec7e26e315954b8eae3353c3f995c55faf71574000b5b",
    "sensor_msgs/msg/JointState": "RIHS01_a13ee3a330e346c9d87b5aa18d24e11690752bd33a0350f11c5882bc9179260e",
    "sensor_msgs/msg/PointCloud2": "RIHS01_9198cabf7da3796ae6fe19c4cb3bdd3525492988c70522628af5daa124bae2b5",
    "std_msgs/msg/Float64MultiArray": "RIHS01_1025ddc6b9552d191f89ef1a8d2f60f3d373e28b283d8891ddcc974e8c55397f",
    "std_msgs/msg/String": "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18",
    "tf2_msgs/msg/TFMessage": "RIHS01_e369d0f05a23ae52508854b66f6aa0437f3449d652e8cbf22d5abe85d020f087",
    "vision_msgs/msg/Classification": "RIHS01_f74db28d0eaef3afb78f48bf2161cd709a1383a0309d3454383b25be11345143",
    "vision_msgs/msg/Detection2DArray": "RIHS01_214274120007f4a683866481336b70310268cfa107aebe9d594a6acf75bda968",
    "vision_msgs/msg/Detection3DArray": "RIHS01_793f5eab9595ac1c0da07873cc859db42eae51f0ee76056db8562515d830e018",
    "xblick_msgs/msg/CompressedPointCloud2": "RIHS01_4bf028eda97b77d5ecfa61321c5552fb02a6eb3bcf1845998d9227c5748007b1",
    "xblick_msgs/msg/CudaImage": "RIHS01_f3bb3377002180bbe17396199728a4cf519b140ce721067c35b0f8b1c69563f6",
    "xblick_msgs/msg/CudaPointCloud2": "RIHS01_93413df7997edec69a7b4c292ca88af30e38381f9fb30cfb5e887e59c2b78654",
    "xblick_msgs/msg/Rays": "RIHS01_fb27c0a96089442b3cf85289402b194a7a3bd300800eca6ba0be0c8dcf904ddb",
    "xblick_msgs/msg/ShmImage": "RIHS01_1bb0d18e6867c519bba51bbdcb6c37aa98b4b73d8040e2cf95e30fa315796b1e",
    "xblick_msgs/msg/ShmPointCloud2": "RIHS01_7416bea9a82942ee441c5bd24374104387c2ba9e85ac11cd69d567b934677ba2",
    "xblick_msgs/srv/CreateController": "RIHS01_a35cb2f8fc1e2892a653c74e83be36d9995ff9cc54adba79c87271f518cfbd27",
    "xblick_msgs/srv/GetConfigFile": "RIHS01_f72d342dc0d297c924ad249fc0dee0315aab43b39c09ef0fd91cf626e9a8eb7e",
    "xblick_msgs/srv/GetControllerConfig": "RIHS01_5e93a401067be8f1b67f6bffaba5189d62a727933f619978e2973ea3e3bbf8f1",
    "xblick_msgs/srv/TorqueStep": "RIHS01_bec2df1879558c3293f3c801ee3a4b743a51e70f408a9daa9045092616248908",
}


# Every message type of TYPE_HASHES: True when it has Buffer fields (rosidl has_buffer_fields_<pkg>__msg__<Name>(): an
# unbounded uint8[] field of its own or of a type it uses). ROS's: asked of a Lyrical install (rmw_zenoh_cpp 0.10.6,
# vision_msgs 4.2.0); ours by the same rule (spec 6.4). tests/test_ros.py checks every message type over msgdefs.py
BUFFER_FIELDS = {
    "moveit_msgs/msg/RobotState": False,
    "builtin_interfaces/msg/Time": False,
    "diagnostic_msgs/msg/DiagnosticArray": False,
    "geometry_msgs/msg/WrenchStamped": False,
    "nav_msgs/msg/Odometry": False,
    "rcl_interfaces/msg/ParameterEvent": False,
    "rosgraph_msgs/msg/Clock": False,
    "sensor_msgs/msg/CameraInfo": False,
    "sensor_msgs/msg/CompressedImage": True,
    "sensor_msgs/msg/Image": True,
    "sensor_msgs/msg/Imu": False,
    "sensor_msgs/msg/JointState": False,
    "sensor_msgs/msg/PointCloud2": True,
    "std_msgs/msg/Float64MultiArray": False,
    "std_msgs/msg/String": False,
    "tf2_msgs/msg/TFMessage": False,
    "vision_msgs/msg/Classification": False,
    "vision_msgs/msg/Detection2DArray": False,
    "vision_msgs/msg/Detection3DArray": False,
    "xblick_msgs/msg/CompressedPointCloud2": True,
    "xblick_msgs/msg/CudaImage": False,
    "xblick_msgs/msg/CudaPointCloud2": False,
    "xblick_msgs/msg/Rays": True,
    "xblick_msgs/msg/ShmImage": False,
    "xblick_msgs/msg/ShmPointCloud2": False,
}


def only_cpu(token: Token) -> bool:
    """A reader whose backend names are exactly {cpu} (spec 6.1.4, 6.2.5), as rmw_zenoh decides it
    (buffer_endpoint_helpers.hpp): it takes the bytes on ``K/_buf_cpu``. RosError for a backends part that does not
    parse."""
    return token.backends is not None and set(parse_backends(token.backends, token.key())) == {"cpu"}


def is_buffer(type_name: str, qos: Qos) -> bool:
    """True for a volatile entity of a buffer type: it has the addresses of spec 6. RosError for a message type of
    unknown buffer status (not in ``BUFFER_FIELDS``)."""
    if type_name not in BUFFER_FIELDS:
        raise RosError(f"{type_name}: not known whether it is a buffer type (ros.BUFFER_FIELDS)")
    return BUFFER_FIELDS[type_name] and qos.durability != TRANSIENT_LOCAL


def backends_of(kind: str, type_name: str, qos: Qos, pc_id: str | None = None) -> str | None:
    """The 14th token part of an entity of ours (spec 6): ``publisher_backends(pc_id)`` for a publisher of a buffer
    type, exactly ``CPU_BACKENDS`` for a subscription of one (ring readers too: a reader token of ours never names
    ``xblick``), None for a transient-local entity, another type, a service or a client."""
    if kind not in (PUBLISHER, SUBSCRIPTION) or not is_buffer(type_name, qos):
        return None
    if kind == SUBSCRIPTION:
        return CPU_BACKENDS
    if not pc_id:
        raise RosError(f"{type_name}: a publisher of a buffer type names its PC id in its token")
    return publisher_backends(pc_id)


def hash_of(type_name: str) -> str:
    """The RIHS01 hash of a type Durchblick carries to ROS (``TYPE_HASHES``); RosError for another."""
    try:
        return TYPE_HASHES[type_name]
    except KeyError:
        raise RosError(f"{type_name}: no type hash known for it (ros.TYPE_HASHES)") from None


def add_message_type(type_name: str, lookup: Callable[[str], str]):
    """Makes a message type that TYPE_HASHES lacks known for this process (a channel of another program's recording
    that ``xblick play`` plays, from the definitions in its MCAP schema): its hash ``message_hash`` over ``lookup``
    and its buffer status (an unbounded ``uint8[]`` field of its own or of a type it uses, spec 6.4) from the same
    definitions. RosError for a definition it cannot read, or for a type that is known with another hash."""
    dds_type(type_name)
    found = message_hash(type_name, lookup)
    known = TYPE_HASHES.get(type_name)
    if known is not None and known != found:
        raise RosError(f"{type_name}: its definition gives the hash {found}, this program knows it as {known}")
    seen, queue, buffer = set(), [type_name], False
    while queue:
        name = queue.pop()
        if name in seen:
            continue
        seen.add(name)
        for field in parse_fields(lookup(name), name.split("/")[0]):
            kind = field["type"]
            buffer = buffer or kind["type_id"] == _PRIMITIVE_IDS["uint8"] + _UNBOUNDED_SEQUENCE
            if kind["nested_type_name"]:
                queue.append(kind["nested_type_name"])
    TYPE_HASHES.setdefault(type_name, found)
    BUFFER_FIELDS.setdefault(type_name, buffer)


# rosidl's type ids (type_description_interfaces/msg/FieldType.msg); a .msg's char is uint8, byte is octet
_PRIMITIVE_IDS = {"int8": 2, "uint8": 3, "char": 3, "int16": 4, "uint16": 5, "int32": 6, "uint32": 7, "int64": 8,
                  "uint64": 9, "float32": 10, "float64": 11, "bool": 15, "byte": 16, "string": 17, "wstring": 18}
_NESTED, _BOUNDED_STRING, _BOUNDED_WSTRING = 1, 21, 22
_ARRAY, _BOUNDED_SEQUENCE, _UNBOUNDED_SEQUENCE = 48, 96, 144  # added to the element's id
_FIELD_TYPE = re.compile(r"^(?P<base>[A-Za-z_][A-Za-z0-9_/]*)(<=(?P<string_bound>\d+))?"
                         r"(\[(?P<bounded><=)?(?P<size>\d*)\])?$")


def _field_type(spec: str, package: str) -> dict:
    m = _FIELD_TYPE.match(spec)
    if not m:
        raise RosError(f"field type {spec!r}")
    base, string_bound = m["base"], m["string_bound"]
    nested = ""
    if base in _PRIMITIVE_IDS:
        type_id = _PRIMITIVE_IDS[base]
        if string_bound is not None:
            if base not in ("string", "wstring"):
                raise RosError(f"field type {spec!r}: a bound on a non-string")
            type_id = _BOUNDED_STRING if base == "string" else _BOUNDED_WSTRING
    else:
        type_id = _NESTED
        if "/" in base:
            pkg, _, name = base.partition("/")
            nested = f"{pkg}/msg/{name.split('/')[-1]}"
        elif base == "Header":
            nested = "std_msgs/msg/Header"
        else:
            nested = f"{package}/msg/{base}"
    capacity = 0
    if m.group(5) is not None or "[" in spec:
        if m["size"] == "":
            type_id += _UNBOUNDED_SEQUENCE
        elif m["bounded"]:
            type_id, capacity = type_id + _BOUNDED_SEQUENCE, int(m["size"])
        else:
            type_id, capacity = type_id + _ARRAY, int(m["size"])
    return {"type_id": type_id, "capacity": capacity, "string_capacity": int(string_bound or 0),
            "nested_type_name": nested}


def parse_fields(text: str, package: str) -> list[dict]:
    """The fields of a .msg text (constants and comments left out), as rosidl's type description has them (without
    default values, which the hash leaves out). A message without fields gets rosidl's one uint8 field."""
    fields = []
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        tokens = line.split()
        if len(tokens) < 2:
            raise RosError(f"definition line {line!r}")
        if "=" in tokens[1] or (len(tokens) > 2 and tokens[2].startswith("=")):
            continue  # a constant
        fields.append({"name": tokens[1].split("#")[0], "type": _field_type(tokens[0], package)})
    if not fields:
        fields.append({"name": "structure_needs_at_least_one_member", "type": _field_type("uint8", package)})
    return fields


def _individual(type_name: str, text: str) -> dict:
    return {"type_name": type_name, "fields": parse_fields(text, type_name.split("/")[0])}


def _full(top: dict, lookup: Callable[[str], str], extra: dict | None = None) -> dict:
    """``top`` with every type it refers to (sorted by name), read by ``lookup(type_name) -> .msg text`` unless in
    ``extra`` (descriptions at hand)."""
    known = dict(extra or {})
    referenced, queue = {}, [f["type"]["nested_type_name"] for f in top["fields"] if f["type"]["nested_type_name"]]
    while queue:
        name = queue.pop()
        if name in referenced:
            continue
        referenced[name] = known.get(name) or _individual(name, lookup(name))
        queue.extend(f["type"]["nested_type_name"] for f in referenced[name]["fields"]
                     if f["type"]["nested_type_name"])
    return {"type_description": top, "referenced_type_descriptions": [referenced[n] for n in sorted(referenced)]}


def rihs01(full_description: dict) -> str:
    """The hash of a full type description (rosidl_generator_type_description.calculate_type_hash)."""
    text = json.dumps(full_description, ensure_ascii=True, separators=(", ", ": "), sort_keys=False)
    return "RIHS01_" + hashlib.sha256(text.encode("utf-8")).hexdigest()


def message_hash(type_name: str, lookup: Callable[[str], str]) -> str:
    """The RIHS01 hash of a message type (``pkg/msg/Name``) from its definition and those it uses
    (``lookup(type_name) -> .msg text``)."""
    return rihs01(_full(_individual(type_name, lookup(type_name)), lookup))


def service_hash(type_name: str, request: str, response: str, lookup: Callable[[str], str]) -> str:
    """The RIHS01 hash of a service type (``pkg/srv/Name``) from the request's and the response's definitions (the
    two halves of its .srv) and ``lookup`` for the types they use (service_msgs/msg/ServiceEventInfo among them)."""
    parts = {f"{type_name}_Request": _individual(f"{type_name}_Request", request),
             f"{type_name}_Response": _individual(f"{type_name}_Response", response)}
    pkg = type_name.split("/")[0]
    event = {"type_name": f"{type_name}_Event", "fields": [
        {"name": "info", "type": _field_type("service_msgs/ServiceEventInfo", pkg)},
        {"name": "request", "type": {**_field_type("uint8[<=1]", pkg), "type_id": _NESTED + _BOUNDED_SEQUENCE,
                                     "nested_type_name": f"{type_name}_Request"}},
        {"name": "response", "type": {**_field_type("uint8[<=1]", pkg), "type_id": _NESTED + _BOUNDED_SEQUENCE,
                                      "nested_type_name": f"{type_name}_Response"}}]}
    parts[f"{type_name}_Event"] = event
    top = {"type_name": type_name, "fields": [
        {"name": f"{role}_message", "type": {"type_id": _NESTED, "capacity": 0, "string_capacity": 0,
                                             "nested_type_name": f"{type_name}_{suffix}"}}
        for role, suffix in (("request", "Request"), ("response", "Response"), ("event", "Event"))]}
    return rihs01(_full(top, lookup, parts))


def msgdefs_lookup(type_name: str, text: str) -> Callable[[str], str]:
    """``lookup`` for a ros2msg definition as rosbags and MCAP write it (msgdefs.py): the type's own text, then each
    used type after a line of ``=`` and ``MSG: pkg/Name``."""
    texts = {}
    blocks = re.split(r"^=+\s*$", text, flags=re.M)
    texts[type_name] = blocks[0]
    for block in blocks[1:]:
        head, _, body = block.strip("\n").partition("\n")
        m = re.match(r"^MSG: ([A-Za-z0-9_]+)/(?:msg/)?([A-Za-z0-9_]+)$", head.strip())
        if not m:
            raise RosError(f"{type_name}: definition block {head!r}")
        texts[f"{m[1]}/msg/{m[2]}"] = body

    def lookup(name: str) -> str:
        try:
            return texts[name]
        except KeyError:
            raise RosError(f"{type_name}: its definition lacks {name}") from None
    return lookup


# ---------------------------------------------------------------------------------------- taking part on the wire


def _raw(session):
    """The zenoh.Session inside session.Session (zenoh-ext's functions take only Zenoh's own)."""
    return getattr(session, "_session", session)


POLL_PERIOD_S = 0.05  # how often a _Polled subscriber looks for samples
HISTORY_TIMEOUT_S = 2.0  # Graph: the query of the declarations there are, which the publishers' tokens wait for


class _Polled:
    """A declared subscriber's channel, read by a daemon thread of its own (``try_recv`` every POLL_PERIOD_S), for a
    subscription the program did not ask for: zenoh-python's callback thread is no daemon and would keep a program
    alive that ends without closing its session, and a channel cannot be undeclared during a blocking ``recv``.
    ``undeclare`` ends the thread first."""

    def __init__(self, declared, take: Callable, name: str):
        self.declared = declared
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, args=(take,), name=name, daemon=True)
        self._thread.start()

    def _run(self, take: Callable):
        while not self._stop.is_set():
            try:
                while (sample := self.declared.try_recv()) is not None:
                    try:
                        take(sample)
                    except Exception:  # noqa: BLE001 - a bad sample must not end the subscription
                        log.exception("a ROS sample its reader could not take")
            except zenoh.ZError:  # closed with its session
                return
            self._stop.wait(POLL_PERIOD_S)

    def undeclare(self):
        self._stop.set()
        if self._thread is not threading.current_thread():
            self._thread.join(timeout=2.0)
        self.declared.undeclare()


# ------------------------------------------------------------------------------------ ROS cameras as ROS names them

COMPRESSED = "compressed"  # image_transport's compressed transport: the topic <image topic>/compressed
COMPRESSED_DEPTH = "compressedDepth"  # image_transport's compressedDepth transport: <image topic>/compressedDepth
CAMERA_INFO = "camera_info"  # image_transport's camera_info: the topic camera_info beside the image topic
IMAGE_TYPE, COMPRESSED_TYPE = "sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"
CLOUD_TYPE, CAMERA_INFO_TYPE = "sensor_msgs/msg/PointCloud2", "sensor_msgs/msg/CameraInfo"
CAMERA_TYPES = (IMAGE_TYPE, COMPRESSED_TYPE, CLOUD_TYPE, CAMERA_INFO_TYPE)  # what xblick list shows of ROS's topics


def is_topic(name: str) -> bool:
    """True for a ROS topic as ROS's tools write it (``/image_raw``, ``/resize/image``): a name with a leading ``/``.
    A name without one is one of our stream bases (``test/camera/color``)."""
    return str(name).startswith("/")


def compressed_topic(image_topic: str) -> str:
    """image_transport's compressed topic of an image topic: ``/cam/image_raw`` -> ``/cam/image_raw/compressed``."""
    return f"{image_topic}/{COMPRESSED}"


def compressed_depth_topic(image_topic: str) -> str:
    """image_transport's compressedDepth topic of an image topic: ``/cam/depth`` -> ``/cam/depth/compressedDepth``."""
    return f"{image_topic}/{COMPRESSED_DEPTH}"


def camera_info_topic(image_topic: str) -> str:
    """image_transport's camera_info topic of an image topic: ``camera_info`` in the image topic's namespace
    (``/cam/image_raw`` -> ``/cam/camera_info``, ``/image_raw`` -> ``/camera_info``, ``/resize/image`` ->
    ``/resize/camera_info``)."""
    return f"{image_topic.rpartition('/')[0]}/{CAMERA_INFO}"


def publisher_pattern(domain: int, topic: str | None = None) -> str:
    """The liveliness key expression of the publishers' tokens on ``domain``, of one ``topic`` or of all."""
    return "/".join([ADMIN_SPACE, str(domain), "*", "*", "*", PUBLISHER, "*", "*", "*"]
                    + ([mangle(topic), "**"] if topic is not None else ["**"]))


def publishers(session, timeout: float = 1.0, topic: str | None = None) -> list[Token]:
    """The publishers in ROS's graph (their tokens) on the domain of ``session`` (one in ROS 2), of ``topic`` or of
    every topic, asked once (a session just opened knows none yet: ``ask``'s loop is the caller's)."""
    from .session import replies
    found = []
    for reply in replies(session, publisher_pattern(session.ros.domain, topic), timeout, liveliness=True):
        if reply.ok is not None:
            try:
                found.append(parse_token(str(reply.ok.key_expr)))
            except RosError:
                continue
    return found


class Graph:
    """The publishers in ROS's graph on a session's domain, as a liveliness subscriber with history keeps their tokens
    (made at its first use, ``Ros.graph``, closed with the session's part in ROS). ``listen(callback)``: called in its
    thread when a publisher came or went, or a program of ours appeared. ``by_xblick(zid)``: whether a publisher's
    session is a program of ours: the ROS topics such a program publishes are the copies of its own keys.

    Which sessions are ours comes from a second liveliness subscriber with history, of every program's declaration
    token (declaration.py), not from a query per session: such a query, ended by its timeout under load, said "not
    ours" of a program of ours for good. A program declares itself before it takes part in ROS (session.open_session),
    and its tokens reach this session one after the other on the same way, so its declaration arrives before its ROS
    tokens. One thread reads both subscribers: each round it takes the publishers' samples first and the declarations'
    after, and applies the declarations first, so that a publisher it looks at has its program's declaration known.
    That order holds for tokens that come live, not for the two subscribers' histories (each one a query of its own,
    whose replies come in no fixed order): the publishers' tokens are held until a liveliness query of every
    declaration, asked after both subscribers were declared, has its replies (at most ``HISTORY_TIMEOUT_S`` and the
    deadline of session.replies). A publisher in the history had its program's declaration before it, so that query
    has it. A query ended by its deadline under load gives the tokens as before: the declarations' subscriber still
    brings what it missed, and the listeners are told then. A zid once declared stays ours (a session's zid is its own for its life): the tokens of a program that ends go in
    no fixed order. A declaration that arrives tells the listeners as a publisher does, so that a choice made before
    it (a program whose ROS tokens came another way first) is made again."""

    def __init__(self, ros_: Ros):
        from . import declaration
        self._ros = ros_
        self._lock = threading.Lock()
        self._tokens: dict[str, Token] = {}
        self._listeners: list[Callable] = []
        self._xblick: set[str] = set()  # the zids that declared a program of ours
        raw = _raw(ros_.session)
        self._declarations = raw.liveliness().declare_subscriber(declaration.all_key(ros_.domain), history=True)
        self._publishers = raw.liveliness().declare_subscriber(publisher_pattern(ros_.domain), history=True)
        # the declarations there now, asked after both subscribers exist: the publishers' tokens are held until it
        # has its replies (the class's docstring)
        self._history: list[str] | None = None
        self._history_done = threading.Event()
        threading.Thread(target=self._ask_history, args=(raw,), name=f"ros graph {ros_.domain} history",
                         daemon=True).start()
        self._held: list = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name=f"ros graph {ros_.domain}", daemon=True)
        self._thread.start()

    def _ask_history(self, raw):
        from . import declaration
        from .session import replies
        try:
            self._history = [str(r.ok.key_expr) for r in replies(raw, declaration.all_key(self._ros.domain), HISTORY_TIMEOUT_S,
                                                                 liveliness=True) if r.ok is not None]
        except zenoh.ZError:  # closed with its session
            self._history = []
        finally:
            self._history_done.set()

    @staticmethod
    def _drain(subscriber) -> list:
        samples = []
        while (sample := subscriber.try_recv()) is not None:
            samples.append(sample)
        return samples

    def _run(self):
        """The thread (polled as _Polled's): the publishers' samples taken, then the declarations'; the declarations
        applied first."""
        from . import declaration
        while not self._stop.is_set():
            try:
                tokens = self._drain(self._publishers)
                declared = self._drain(self._declarations)
            except zenoh.ZError:  # closed with its session
                return
            keys = [str(s.key_expr) for s in declared if s.kind == zenoh.SampleKind.PUT]
            if self._held is not None:  # the publishers' tokens held until the declarations there are known
                self._held += tokens
                tokens = []
                if self._history_done.is_set():
                    keys += self._history or []
                    tokens, self._held = self._held, None
            changed = False
            with self._lock:
                for key in keys:
                    zid = declaration.zid_of(key)
                    if zid is not None and zid not in self._xblick:
                        self._xblick.add(zid)
                        changed = True
                for sample in tokens:
                    changed = self._seen(sample) or changed
                listeners = list(self._listeners) if changed else []
            for callback in listeners:
                try:
                    callback()
                except Exception:  # a listener's error must not end the graph
                    log.exception("a listener of ROS's graph failed")
            self._stop.wait(POLL_PERIOD_S)

    def _seen(self, sample) -> bool:
        """A publisher's token came or went (called with the lock); True when that changed what is known."""
        key = str(sample.key_expr)
        if sample.kind == zenoh.SampleKind.PUT:
            try:
                self._tokens[key] = parse_token(key)
            except RosError:
                return False
            return True
        return self._tokens.pop(key, None) is not None

    def listen(self, callback: Callable):
        with self._lock:
            self._listeners.append(callback)

    def unlisten(self, callback: Callable):
        with self._lock:
            if callback in self._listeners:
                self._listeners.remove(callback)

    def publishers(self, topic: str | None = None) -> list[Token]:
        """The publishers known now, of ``topic`` or of all, this session's own left out."""
        with self._lock:
            return [t for t in self._tokens.values() if (topic is None or t.topic == topic) and t.zid != self._ros.zid]

    def by_xblick(self, zid: str) -> bool:
        """True when the session ``zid`` declared a program of ours (its declaration's token came; the class's
        docstring says why that is known before its ROS tokens are)."""
        with self._lock:
            return zid in self._xblick

    def close(self):
        self._stop.set()
        if self._thread is not threading.current_thread():
            self._thread.join(timeout=2.0)
        self._publishers.undeclare()
        self._declarations.undeclare()
        with self._lock:
            self._listeners = []


def subscription_pattern(domain: int) -> str:
    """The liveliness key expression of the subscriptions' tokens on ``domain``."""
    return "/".join([ADMIN_SPACE, str(domain), "*", "*", "*", SUBSCRIPTION, "**"])


def _below(topic: str, prefix: str) -> bool:
    """``topic`` is ``/<prefix>`` or below it (every topic for an empty prefix)."""
    below = "/" + prefix.strip("/") if prefix.strip("/") else ""
    return not below or topic == below or topic.startswith(below + "/")


def camera_topics(graph: Graph, prefix: str = "") -> list[tuple[str, str, list[str]]]:
    """(topic, its types' names, its publishers' nodes) of the ROS topics of image, compressed image, point cloud and
    camera info types (CAMERA_TYPES) below ``prefix``, sorted, as ``graph`` knows them now. Only stock publishers: a
    program of ours (Graph.by_xblick) publishes streams, which find_streams lists by their info records."""
    found: dict[str, tuple[set, set]] = {}
    for token in graph.publishers():
        if token.type_name not in CAMERA_TYPES or graph.by_xblick(token.zid) or not _below(token.topic, prefix):
            continue
        kinds, nodes = found.setdefault(token.topic, (set(), set()))
        kinds.add(token.type_name.rpartition("/")[2])
        nodes.add(token.fully_qualified_node)
    return [(t, ",".join(sorted(k)), sorted(n)) for t, (k, n) in sorted(found.items())]


def camera_streams(graph: Graph, prefix: str = "") -> dict[str, list[str]]:
    """The cameras that exist only as ROS topics (``camera_topics``), named as their subscribers take them:
    ``images``, the image topics (an Image topic ``T``; ``T`` too where only image_transport's ``T/compressed`` or
    ``T/compressedDepth`` is published, which ``auto`` then reads), and ``clouds``, the PointCloud2 topics; each sorted.
    A CompressedImage topic of another name is none of them (no subscriber of ours reads it)."""
    images, clouds = set(), set()
    for topic, kinds, _ in camera_topics(graph, prefix):
        kinds = kinds.split(",")
        if IMAGE_TYPE.rpartition("/")[2] in kinds:
            images.add(topic)
        if CLOUD_TYPE.rpartition("/")[2] in kinds:
            clouds.add(topic)
        if COMPRESSED_TYPE.rpartition("/")[2] in kinds:
            base, _, last = topic.rpartition("/")
            if last in (COMPRESSED, COMPRESSED_DEPTH) and base:
                images.add(base)
    return {"images": sorted(images), "clouds": sorted(clouds)}


TF_TOPIC = "/tf"  # ROS's global transforms
CLOCK_TOPIC = "/clock"  # ROS's global clock, which a node with use_sim_time reads
TF_STATIC_TOPIC = "/tf_static"  # ROS's global static transforms (tf2's static broadcaster and listener)
CLOCK_WAIT_S = 1.0  # --ros-clock: a program that has made no publisher of its clock topic by then is told (C++ too)
TF_TOLERANCE = 1e-6     # m and quaternion units: two static transforms of one frame that differ less are the same


def _static_of(t) -> tuple:
    """(parent, translation, rotation) of a TransformStamped, for comparing static transforms."""
    tr, q = t.transform.translation, t.transform.rotation
    return t.header.frame_id, (tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w)


def _static_differs(a: tuple, b: tuple) -> str:
    """Why two static transforms of one frame (``_static_of``) clash, or empty when they are the same (q and -q are
    the same rotation)."""
    if a[0] != b[0]:
        return f"parent {b[0]!r} there, {a[0]!r} here"
    same_t = all(abs(x - y) <= TF_TOLERANCE for x, y in zip(a[1], b[1]))
    same_q = (all(abs(x - y) <= TF_TOLERANCE for x, y in zip(a[2], b[2]))
              or all(abs(x + y) <= TF_TOLERANCE for x, y in zip(a[2], b[2])))
    return "" if same_t and same_q else f"parent {a[0]!r} in both, another transform"


class Ros:
    """A session's part in ROS 2 (every session's): ``domain``, and the nodes it shows ROS: its own
    ``node``, made at the start, which carries its publishers, subscribers and its first parameters' services
    (``parameters_node``; until then six services without parameters, Parameters.none_on), and those ``add_node``
    adds (further parameters of one program). Entity ids count up per
    session, as rmw_zenoh's per context. ``params_writable`` (``--ros-params-writable``): ROS clients may set the
    parameters of this session's nodes; by default the ROS parameter services answer reads only and refuse sets.
    ``follow_parameters``: the node's name is a default, and the program's first parameters give it theirs.
    ``clock`` (``--ros-clock``): a clock topic of ours (``/<world>/clock``) that also goes to ROS's ``/clock``
    (RosNode.publisher makes the second publisher). ``strict_hash`` (``--strict-hash``): every reader of the session
    stops at a sample of another type hash (spec 12.7). ``pc_id``: this PC's id (``_core.host_id``), in the tokens
    of its publishers of buffer types.

    Another node of the node's fully qualified name in ROS's graph (at the start or later) is said in one warning
    line, as ROS's tools only warn. A static transform of ours whose frame another program sends on ``/tf_static``
    with another parent or transform is said in one error line (``check_tf``)."""

    def __init__(self, session, domain: int, node: str, namespace: str = "/", params_writable: bool = False,
                 follow_parameters: bool = False, clock: str | None = None, strict_hash: bool = False):
        from . import _core
        self.session = session
        self.strict_hash = strict_hash
        self.pc_id = _core.host_id()
        self.domain = domain
        self.params_writable = params_writable
        self.follow_parameters = follow_parameters
        self.clock = "/" + clock.strip("/") if clock else None
        self.prog: str | None = None  # set by session.open_from_args: a rename of the node is said as "<prog>: ..."
        self.zid = str(_raw(session).info.zid())
        self._ids = itertools.count()
        self._lock = threading.Lock()
        self._nodes: list[RosNode] = []
        self._tf_parents: dict[str, str] = {}  # child frame -> parent, of what this program sent to /tf, /tf_static
        self._tf_clashes: set[str] = set()     # frames said already
        self._parameters_taken = False         # the node serves a Parameters' services
        self._own_gids: set[bytes] = set()     # every gid an entity of this session had: its own samples
        self._static_mine: dict[str, tuple] = {}    # child -> _static_of, sent by this program on /tf_static
        self._static_others: dict[str, tuple] = {}  # child -> (_static_of, the sender's gid), of other programs
        self._static_said: set[str] = set()
        self._static_reader: RosSubscriber | None = None
        self._duplicates = None
        self._duplicates_said: set[str] = set()
        self._no_parameters = None
        self._closed = False
        self._graph: Graph | None = None
        self._clock_published = False
        self._clock_check = None
        self._command_readers: dict[str, list] = {}  # command topic -> its RosSubscribers in this session (9.10.6)
        self.node = self.add_node(node, namespace)
        self._watch_duplicates()
        from .parameters import Parameters
        self._no_parameters = Parameters.none_on(self.node)  # until the program's first Parameters
        if self.clock is not None:
            self._clock_check = threading.Timer(CLOCK_WAIT_S, self._check_clock)
            self._clock_check.name, self._clock_check.daemon = f"ros clock {self.clock}", True
            self._clock_check.start()

    def next_id(self) -> str:
        with self._lock:
            return str(next(self._ids))

    def check_command_reader(self, topic: str):
        """A second command reader of ``topic`` in this session (controller.CommandSubscriber: ``executes``) while one
        takes commands (spec 9.10.5): RosError, said in one line. Both would run every command (they share the
        session, the commands' ``node``); a reader that stopped and is still open does not count, nor a plain
        RosSubscriber of the topic (a tap that looks at the commands)."""
        with self._lock:
            readers = list(self._command_readers.get(topic, ()))
        if any(reader.executes and reader.stopped is None for reader in readers):
            line = (f"{topic}: a second command reader in this session is refused: one of this session takes its "
                    "commands already (close it first; two would both run every command)")
            log.error(line)
            raise RosError(line)

    def _enter_command_reader(self, reader: RosSubscriber, entered: bool):
        with self._lock:
            readers = self._command_readers.setdefault(reader.topic, [])
            if entered:
                readers.append(reader)
            elif reader in readers:
                readers.remove(reader)
            if not readers:
                del self._command_readers[reader.topic]

    def command_status(self, topic: str) -> dict:
        """The values that this session's command readers of ``topic`` give their controller's status (spec 9.10.6):
        per publisher gid its refusals (``refused/<gid hex>``: "<count> <last case>") and, once a reader stopped
        taking commands, ``commands_stopped`` with its error; {} without a reader. ControllerPublisher.status adds
        them, as the clock (clock_values). Only command readers count (``executes``, as check_command_reader): a
        plain RosSubscriber of the topic, a tap, gives nothing. While a reader of the topic takes commands, only the
        readers that take them give values: a reader that stopped and was not closed does not mark a working one as
        stopped. Only when every reader stopped do their values, ``commands_stopped`` among them, go into the
        status."""
        with self._lock:
            readers = [r for r in self._command_readers.get(topic, ()) if r.executes]
        taking = [r for r in readers if r.stopped is None]
        values: dict = {}
        for reader in taking or readers:
            values.update(reader.status_values())
        return values

    def takes_commands(self, topic: str) -> bool:
        """Whether a command reader of ``topic`` in this session takes commands: one is open and has not stopped
        (spec 9.10.7: only then does its controller's status carry the clock). Only command readers count
        (``executes``): a plain RosSubscriber of the topic, a tap, keeps no clock."""
        with self._lock:
            readers = list(self._command_readers.get(topic, ()))
        return any(reader.executes and reader.stopped is None for reader in readers)

    def add_node(self, name: str, namespace: str = "/") -> RosNode:
        node = RosNode(self, check_node_name(name), namespace)
        with self._lock:
            self._nodes.append(node)
        return node

    def _watch_duplicates(self):
        """A liveliness subscriber (with the tokens there now) on node tokens of the node's fully qualified name: one
        warning line for the first one that is not ours. Declared anew when the node is renamed."""
        if self._duplicates is not None:
            self._duplicates.undeclare()
        own, name = self.node.token.key(), self.node.fully_qualified
        pattern = "/".join([ADMIN_SPACE, str(self.domain), "*", "*", "*", NODE, "*", mangle(self.node.namespace),
                            mangle(self.node.name)])

        def seen(sample):
            if sample.kind != zenoh.SampleKind.PUT or str(sample.key_expr) == own:
                return
            with self._lock:
                if name in self._duplicates_said:
                    return
                self._duplicates_said.add(name)
            log.warning(f"ROS node {name} is in ROS's graph already (another program, or another session of this "
                        f"one, on domain {self.domain}): ROS's tools then show two nodes of one name and reach one of "
                        "them; give each program a node name of its own (--ros-node)")

        self._duplicates = _Polled(_raw(self.session).liveliness().declare_subscriber(pattern, history=True), seen,
                                   f"ros node {name}")

    def parameters_node(self, name: str) -> tuple[RosNode, bool]:
        """The ROS node that serves the parameters ``name`` (their Durchblick name, ``test/camera/probe``), and True
        when it is a node of their own. The program's first parameters: its node, which takes their name
        (``node_of``) when its own is a default (``follow_parameters``); its publishers and subscribers made before
        are declared anew under it. Further parameters of the program: a node of their own of their name."""
        namespace, node = node_of(name)
        with self._lock:
            first, self._parameters_taken = not self._parameters_taken, True
            no_parameters, self._no_parameters = self._no_parameters, None
        if not first:
            return self.add_node(node, namespace), True
        if no_parameters is not None:
            no_parameters.close()
        if self.follow_parameters and (namespace, node) != (self.node.namespace, self.node.name):
            self.node.rename(node, namespace)
            self._watch_duplicates()
            if self.prog is not None:
                print(f"{self.prog}: in ROS 2 as node {self.node.fully_qualified} (the name of its parameters)",
                      file=sys.stderr, flush=True)
        return self.node, False

    def release_parameters(self):
        """The node's parameters closed: the next Parameters serve on it again, and until then its six services
        without parameters (Parameters.none_on), so that ROS's parameter tools still get an answer. Not after
        ``close``, and not at the end of the program (session.exit_began: no thread can be started then, and the node
        closes with its session right after)."""
        from .parameters import Parameters
        from .session import exit_began
        with self._lock:
            self._parameters_taken = False
            if self._closed or self._no_parameters is not None or exit_began():
                return
        try:
            none = Parameters.none_on(self.node)
        except zenoh.ZError:  # its session closed already
            return
        with self._lock:
            if self._closed or self._parameters_taken or self._no_parameters is not None:
                taken = True
            else:
                self._no_parameters, taken = none, False
        if taken:  # closed, or the next Parameters came meanwhile
            none.close()

    def own(self, gid_: bytes):
        with self._lock:
            self._own_gids.add(gid_)

    def _check_clock(self):
        """``--ros-clock``: one warning line when the program has made no publisher of the clock key within
        CLOCK_WAIT_S (RosNode.publisher notes it). A warning, not an error: a program may make it later (a simulation that
        loads its scene first), and ROS nodes with use_sim_time wait for /clock meanwhile."""
        if not self._clock_published and not self._closed:
            log.warning(f"--ros-clock {self.clock}: this program has made no publisher of {self.clock} within "
                        f"{CLOCK_WAIT_S:g} s, so ROS's /clock stays empty until it does (ROS nodes with use_sim_time "
                        "wait for it); check the topic")

    @property
    def graph(self) -> Graph:
        """ROS's publishers on the domain (Graph), made at the first use: a program that reads no ROS topic keeps
        none."""
        with self._lock:
            if self._graph is None:
                self._graph = Graph(self)
            return self._graph

    def close(self):
        """Closes every part (the graph, the services without parameters, the duplicate watch, the nodes), each also
        when one before it raised (their threads stop); the first error is raised after the last part."""
        if self._clock_check is not None:
            self._clock_check.cancel()
        with self._lock:
            self._closed = True
            graph, self._graph = self._graph, None
            no_parameters, self._no_parameters = self._no_parameters, None
            duplicates, self._duplicates = self._duplicates, None
            nodes, self._nodes = self._nodes, []
        steps = ([graph.close] if graph is not None else []) \
            + ([no_parameters.close] if no_parameters is not None else []) \
            + ([duplicates.undeclare] if duplicates is not None else []) + [node.close for node in nodes]
        first = None
        for step in steps:
            try:
                step()
            except Exception as error:  # noqa: BLE001 - raised after the other parts are closed
                first = first or error
        if first is not None:
            raise first

    def _read_static(self):
        """The subscription to ROS's /tf_static that compares other programs' static transforms with this program's
        (``check_tf``), made with this program's first static transform: a program that sends none reads none."""
        with self._lock:
            if self._static_reader is not None:
                return
            self._static_reader = True  # being made
        from .msg import TFMessage
        self._static_reader = self.node.subscriber("/tf_static", TFMessage.TYPE, self._on_static, TF_STATIC_READ_QOS,
                                                   daemon=True)

    def _on_static(self, payload: bytes, sample: Sample):
        from .msg import TFMessage
        with self._lock:
            if sample.gid in self._own_gids:
                return
        for t in TFMessage.deserialize(payload).transforms:
            theirs = (_static_of(t), sample.gid)
            with self._lock:
                self._static_others[t.child_frame_id] = theirs
                mine = self._static_mine.get(t.child_frame_id)
            if mine is not None:
                self._say_static(t.child_frame_id, mine, theirs)

    def _sender(self, gid_: bytes) -> str:
        """The node of the /tf_static publisher of another program with the gid ``gid_``, from the publishers' tokens
        (asked when a clash is said, once per frame); ``a node not found`` if its token is gone."""
        from .session import replies
        pattern = "/".join([ADMIN_SPACE, str(self.domain), "*", "*", "*", PUBLISHER, "*", "*", "*",
                            mangle(TF_STATIC_TOPIC), "**"])
        for reply in replies(self.session, pattern, 1.0, liveliness=True):
            if reply.ok is not None and gid(str(reply.ok.key_expr)) == gid_:
                return parse_token(str(reply.ok.key_expr)).fully_qualified_node
        return "a node not found"

    def _say_static(self, child: str, mine: tuple, theirs: tuple):
        """The error line of a frame that another program sends on /tf_static with another parent or transform: both
        parents and both sending nodes (spec 9.3: a frame has one parent; each camera owns its frame names)."""
        (theirs, sender) = theirs
        why = _static_differs(mine, theirs)
        with self._lock:
            if not why or child in self._static_said:
                return
            self._static_said.add(child)
        log.error(f"ROS /tf_static: frame {child!r} has parent {mine[0]!r} from node {self.node.fully_qualified} "
                  f"and parent {theirs[0]!r} from node {self._sender(sender)}"
                  + ("" if mine[0] != theirs[0] else ", with another transform")
                  + "; tf2 keeps one of them: a frame has one parent, each camera owns its frame names and a robot "
                  "sends one link to a camera's base frame (--frame-id)")

    def check_tf(self, payload, static: bool):
        """One error line per frame that this program gives two parents on ROS's /tf and /tf_static (tf2 takes one
        parent per frame: frame names must be unique across cameras and robots). Static ones are also compared with
        what other programs send on /tf_static (``_read_static``): one error line per frame another program sends
        with another parent or transform. The transforms still go out: a consumer sees the clash too."""
        from .msg import TFMessage
        try:
            transforms = TFMessage.deserialize(bytes(payload)).transforms
        except Exception as error:  # noqa: BLE001 - a payload of ours that does not decode: said, not raised
            log.error(f"/tf{'_static' if static else ''}: a message that is no TFMessage ({error})")
            return
        compare = []
        with self._lock:
            for t in transforms:
                child, parent = t.child_frame_id, t.header.frame_id
                known = self._tf_parents.setdefault(child, parent)
                if known != parent and child not in self._tf_clashes:
                    self._tf_clashes.add(child)
                    node = self.node.fully_qualified
                    log.error(f"ROS tf: frame {child!r} has parent {known!r} from node {node} and parent "
                              f"{parent!r} from node {node} (this program); tf2 takes one parent per frame: each "
                              "camera owns its frame names and a robot sends one link to a camera's base frame "
                              "(--frame-id)")
                if static:
                    self._static_mine[child] = _static_of(t)
                    if child in self._static_others:
                        compare.append((child, self._static_mine[child], self._static_others[child]))
        for clash in compare:
            self._say_static(*clash)
        if static:
            self._read_static()


def commanding(name: str) -> bool:
    """True for a command topic (spec 9.9, 12.8): a part ``command`` (a controller's
    ``/<robot>/controller/<instance>/command``). Its readers are always strict on the type hash, and they refuse a
    sample without our part of the attachment (``accepts_plain_command``). A simulated robot's echo
    ``/<robot>/commanded/joints`` is none."""
    from .topics import COMMAND
    return COMMAND in str(name).strip("/").split("/")


def accepts_plain_command() -> bool:
    """Whether a command (a sample of a command topic, a request of a command service) without our part of the
    attachment is taken. The one place of this rule: False in 0.6, such a command is refused with one line (spec
    9.9.3). An option to accept them is issue #52 (github.com/xblick/xblick/issues/52)."""
    return False


class RosNode:
    """A ROS node of a session: its token, and the entities below it."""

    def __init__(self, ros: Ros, name: str, namespace: str = "/"):
        if namespace != "/":
            check_ros_name(namespace, "namespace")
        self.ros, self.name, self.namespace = ros, name, namespace
        self.id = ros.next_id()
        self.token = Token(ros.domain, ros.zid, self.id, self.id, NODE, "/", namespace, name)
        self._token = _raw(ros.session).liveliness().declare_token(self.token.key())
        self._entities: list = []
        self._lock = threading.Lock()

    @property
    def fully_qualified(self) -> str:
        return self.token.fully_qualified_node

    def rename(self, name: str, namespace: str = "/"):
        """The node under another name (its id kept): its token and those of its entities declared anew (their gids
        follow the token). Their keys stay as they are."""
        check_node_name(name)
        if namespace != "/":
            check_ros_name(namespace, "namespace")
        with self._lock:
            self.name, self.namespace = name, namespace
            self.token = Token(self.ros.domain, self.ros.zid, self.id, self.id, NODE, "/", namespace, name)
            if self._token is not None:
                self._token.undeclare()
                self._token = _raw(self.ros.session).liveliness().declare_token(self.token.key())
            entities = list(self._entities)
        for entity in entities:
            entity._rename()

    def entity_token(self, kind: str, name: str, type_name: str, qos: Qos, backends: str | None = None) -> Token:
        """An entity's token; ``backends``: its 14th part in place of ``backends_of``'s."""
        default = backends_of(kind, type_name, qos, self.ros.pc_id)
        return Token(self.ros.domain, self.ros.zid, self.id, self.ros.next_id(), kind, "/", self.namespace, self.name,
                     check_ros_name(name), type_name, hash_of(type_name), qos,
                     backends if backends is not None else default)

    def _add(self, entity):
        with self._lock:
            self._entities.append(entity)
            stale = (entity.token.namespace, entity.token.node) != (self.namespace, self.name)
        if stale:  # made while the node was renamed
            entity._rename()
        return entity

    def _forget(self, entity):
        with self._lock:
            if entity in self._entities:
                self._entities.remove(entity)

    def publisher(self, topic: str, type_name: str, qos: Qos = STREAM_QOS, rings: tuple = ()) -> RosPublisher:
        """A publisher of ``topic``; ``rings``: the ring addresses it puts notes on (SHM_GROUP, CUDA_GROUP), those of
        this PC. The
        session's ``--ros-clock`` topic gets a second publisher on ROS's ``/clock`` (``RosPublisher.twin``)."""
        publisher = self._add(RosPublisher(self, topic, type_name, qos, rings))
        if self.ros.clock is not None and topic == self.ros.clock:
            if type_name != "rosgraph_msgs/msg/Clock":
                publisher.close()
                raise RosError(f"--ros-clock {topic}: its type is {type_name}, not rosgraph_msgs/msg/Clock")
            publisher.twin = self._add(RosPublisher(self, CLOCK_TOPIC, type_name, qos))
            self.ros._clock_published = True
        return publisher

    def subscriber(self, topic: str, type_name: str, callback: Callable, qos: Qos = STREAM_QOS,
                     daemon: bool = False, cuda_device: int | None = None, form: str = "bytes",
                   strict_hash: bool | None = None, on_refused: Callable | None = None) -> RosSubscriber:
        return self._add(RosSubscriber(self, topic, type_name, callback, qos, daemon, cuda_device, form,
                                       strict_hash, on_refused))

    def service(self, name: str, type_name: str, qos: Qos = PARAMETERS_QOS) -> RosService:
        return self._add(RosService(self, name, type_name, qos))

    def client(self, name: str, type_name: str, qos: Qos = PARAMETERS_QOS) -> RosClient:
        return self._add(RosClient(self, name, type_name, qos))

    def close(self):
        """Closes its entities and its token, each also when one before it raised (the first error is raised after
        the token), and leaves the session's nodes (Ros._nodes): a program that makes and closes further parameters
        keeps no node."""
        with self.ros._lock:
            if self in self.ros._nodes:
                self.ros._nodes.remove(self)
        with self._lock:
            entities, self._entities = self._entities, []
            token, self._token = self._token, None
        first = None
        for step in [entity.close for entity in entities] + ([token.undeclare] if token is not None else []):
            try:
                step()
            except Exception as error:  # noqa: BLE001 - raised after the other parts are closed
                first = first or error
        if first is not None:
            raise first


def _reliability(qos: Qos) -> zenoh.Reliability:
    return zenoh.Reliability.BEST_EFFORT if qos.reliability == BEST_EFFORT else zenoh.Reliability.RELIABLE


def _congestion(qos: Qos) -> zenoh.CongestionControl:
    # rmw_zenoh: blocking only for reliable keep-all
    blocking = qos.reliability != BEST_EFFORT and qos.history == KEEP_ALL
    return zenoh.CongestionControl.BLOCK if blocking else zenoh.CongestionControl.DROP


class _Entity:
    def __init__(self, node: RosNode, kind: str, name: str, type_name: str, qos: Qos, backends: str | None = None):
        self.node = node
        self.topic = name
        self.type_name = type_name
        self.qos = qos
        self.token = node.entity_token(kind, name, type_name, qos, backends)
        self.key = data_key(node.ros.domain, name, type_name, self.token.type_hash)
        if not re.match(r"\d+/", self.key):  # a ROS key starts with the domain: no key of ours does (topics.check_name)
            raise RosError(f"{self.key!r} is no rmw_zenoh key")
        self.gid = gid(self.token.key())
        node.ros.own(self.gid)
        self._raw = _raw(node.ros.session)
        self._declared = None
        self._live = None
        # a rename (its node's, in another thread) and close one after the other: a rename after close declares no
        # token again for an entity that is gone
        self._entity_lock = threading.Lock()
        self._closed = False

    def _announce(self):
        self._live = self._raw.liveliness().declare_token(self.token.key())

    def _rename(self):
        """Its node renamed (RosNode.rename): its token and gid of the node's new name; nothing once it is closed."""
        with self._entity_lock:
            if self._closed:
                return
            node = self.node
            token = dataclasses.replace(self.token, namespace=node.namespace, node=node.name)
            self.token, self.gid = token, gid(token.key())
            node.ros.own(self.gid)
            if self._live is not None:
                self._live.undeclare()
                self._announce()

    def close(self):
        """Undeclares it and its token (again: nothing)."""
        self.node._forget(self)
        with self._entity_lock:
            self._closed = True
            live, self._live = self._live, None
            declared, self._declared = self._declared, None
        try:
            if live is not None:
                live.undeclare()
        finally:
            if declared is not None:
                declared.undeclare()


class ProtocolError(RuntimeError):
    """A sample of another type or type hash than the reader reads (spec 12), or of a stream of another kind."""


@dataclasses.dataclass(frozen=True)
class Sample:
    """What a reader's callback gets beside the payload: ROS's fields of the attachment, our fields (``meta``, {}
    without them), the sample's key and its type hash (``foreign``: another hash than the reader's)."""

    seq: int
    source_ns: int
    gid: bytes
    meta: dict
    key: str
    type_hash: str | None
    foreign: bool = False
    command: dict | None = None  # a command topic's: the command object's fields (session.parse_command_bytes)


class Outgoing:
    """One message of a publisher (spec 5.1.7): it takes the next sequence number at its first put, and every
    address it is put on gets that number. Each put reads the clock right before it (``publish_ns``)."""

    __slots__ = ("publisher", "seq")

    def __init__(self, publisher: RosPublisher):
        self.publisher, self.seq = publisher, None

    def attachment(self, tail=None) -> bytes:
        """The attachment of a put now: ``tail`` None, a dict, or a callable of the source time that gives one."""
        if self.seq is None:
            self.seq = self.publisher._next_seq()
        ns = time.time_ns()
        return encode_attachment(self.seq, ns, self.publisher.gid, tail(ns) if callable(tail) else tail)

    def put(self, group: str, payload, tail=None):
        """The message on the address ``group`` (KEY, CPU_GROUP, SHM_GROUP or CUDA_GROUP)."""
        self.publisher._outs[group].put(payload, attachment=self.attachment(tail))


class RosPublisher(_Entity):
    """A ROS publisher (spec 6.1). A volatile publisher of a buffer type puts the bytes on ``K/_buf_cpu`` and its
    ring notes on the ring addresses it was made with (``rings``), never on ``K``; any other one puts on ``K``.
    Transient local (``/tf_static``, a cloud's rays): zenoh-ext's AdvancedPublisher with a cache, so that a late
    reader gets the last ``depth`` samples. ``matched``: a subscriber of the bytes' address exists (Zenoh's matching
    status, any subscriber counts); ``matches(group)`` of another address. ``put(payload, tail)`` is one message on
    the bytes' address and on the private addresses (``private``); ``message()`` one message on several addresses.
    ``twin``: a second publisher that gets every payload too (``--ros-clock``).

    ``private``: the gids of the readers of the topic whose token's backends part is not exactly ``backends:cpu:``
    (a stock reader with a backend, such as ``backends:cuda:``). Such a reader listens on ``K`` and on
    ``K/_buf/<gid>`` only, so the publisher puts the bytes there for it (spec 6.1.4; ros_cuda.GpuLink sends a CUDA
    descriptor in their place where it can). A reader without a backends part (13 parts) gets nothing."""

    def __init__(self, node: RosNode, topic: str, type_name: str, qos: Qos = STREAM_QOS, rings: tuple = ()):
        super().__init__(node, PUBLISHER, topic, type_name, qos)
        self.pc_id = node.ros.pc_id  # the PC of its ring addresses, as at its start
        self.check = None  # called with each payload before it goes out (the transforms' parents: Ros.check_tf)
        self.twin: RosPublisher | None = None
        self._seq = itertools.count(1)
        self._seq_lock = threading.Lock()
        self.buffer = is_buffer(type_name, qos)
        if rings and not self.buffer:
            raise RosError(f"{topic}: ring notes go below a volatile topic of a buffer type, not {type_name}")
        self.bytes_group = CPU_GROUP if self.buffer else KEY
        options = dict(reliability=_reliability(qos), congestion_control=_congestion(qos))
        if qos.durability == TRANSIENT_LOCAL:
            import zenoh.ext as ext
            miss = ext.MissDetectionConfig(heartbeat=None, sporadic_heartbeat=HEARTBEAT_S) \
                if qos.reliability != BEST_EFFORT else None
            self._declared = ext.declare_advanced_publisher(
                self._raw, self.key, cache=ext.CacheConfig(qos.depth), publisher_detection=True,
                sample_miss_detection=miss, **options)
            self._outs = {KEY: self._declared}
        else:
            self._outs = {self.bytes_group: self._raw.declare_publisher(address(self.key, self.bytes_group), **options)}
            for group in rings:
                # the ring address of this PC only: the publisher sees the ring readers of its PC only (spec 6.1.6);
                # a camera never waits for a slow ring reader (spec 13.3.4)
                self._outs[group] = self._raw.declare_publisher(
                    self.address_of(group), reliability=_reliability(qos),
                    congestion_control=zenoh.CongestionControl.DROP)
            self._declared = self._outs[self.bytes_group]
        self._private: dict[bytes, object] = {}  # gid -> its private address's publisher
        self._private_tokens: dict[str, bytes] = {}  # token key -> gid
        self._private_lock = threading.Lock()
        self._readers = None
        if self.buffer:
            pattern = "/".join([ADMIN_SPACE, str(node.ros.domain), "*", "*", "*", SUBSCRIPTION, "*", "*", "*",
                                mangle(topic), dds_type(type_name), "**"])
            self._readers = _Polled(self._raw.liveliness().declare_subscriber(pattern, history=True),
                                    self._on_reader, f"ros readers {topic}")
        self._announce()

    def _on_reader(self, sample):
        """A reader's token came or went: one with a backends part other than exactly cpu gets a private address."""
        key = str(sample.key_expr)
        if sample.kind != zenoh.SampleKind.PUT:
            with self._private_lock:
                gid_ = self._private_tokens.pop(key, None)
                out = self._private.pop(gid_, None) if gid_ is not None else None
            if out is not None:
                out.undeclare()
            return
        try:
            token = parse_token(key)
        except RosError:
            return
        if token.backends is None or only_cpu(token):  # a reader of this session too (spec 6.1.4)
            return
        gid_ = gid(key)
        out = self._raw.declare_publisher(buffer_key(self.key, gid_), reliability=_reliability(self.qos),
                                          congestion_control=_congestion(self.qos))
        with self._private_lock:
            old = self._private.get(gid_)
            self._private_tokens[key], self._private[gid_] = gid_, out
        if old is not None:
            old.undeclare()

    @property
    def private(self) -> list[bytes]:
        """The gids of the readers that get this topic on their private addresses (the class's docstring)."""
        with self._private_lock:
            return list(self._private)

    def put_private(self, outgoing: Outgoing, gid_: bytes, payload, tail=None) -> bool:
        """The message on one reader's private address; False when that reader is gone."""
        with self._private_lock:
            out = self._private.get(gid_)
        if out is None:
            return False
        out.put(payload, attachment=outgoing.attachment(tail))
        return True

    def _next_seq(self) -> int:
        with self._seq_lock:
            return next(self._seq)

    @property
    def matched(self) -> bool:
        """A subscriber of the bytes' address is known (Zenoh's matching status). Always True for a transient-local
        publisher: zenoh-ext's AdvancedPublisher has no matching status, and its cache keeps the samples for later
        readers anyway."""
        return self.matches(self.bytes_group)

    @property
    def matching_status(self):
        """Zenoh's matching status of the bytes' address (as a zenoh.Publisher's)."""
        return self._outs[self.bytes_group].matching_status

    @property
    def wanted(self) -> bool:
        """``matched``, or a reader on a private address (``private``): the bytes have somebody to go to."""
        return self.matched or bool(self._private)

    def address_of(self, group: str) -> str:
        """The key it puts on for the address ``group``: a ring address is that of its own PC (spec 6.6)."""
        return address(self.key, group, self.pc_id)

    def matches(self, group: str) -> bool:
        if self.qos.durability == TRANSIENT_LOCAL:
            return True
        return self._outs[group].matching_status.matching

    def message(self) -> Outgoing:
        return Outgoing(self)

    def attachment(self, tail=None) -> bytes:
        """The attachment of a new message (its own sequence number)."""
        return Outgoing(self).attachment(tail)

    def put(self, payload, tail=None) -> bool:
        """One message on the bytes' address (``tail``: our JSON object, a dict or a callable of the source time).
        True when it went to somebody: the bytes' address was matched, or a private reader got it."""
        if self.check is not None:
            self.check(payload)
        outgoing = Outgoing(self)
        went = self.matched
        if went:
            outgoing.put(self.bytes_group, payload, tail)
        for gid_ in self.private:
            went = self.put_private(outgoing, gid_, payload, tail) or went
        if self.twin is not None:
            self.twin.put(payload, tail)
        return went

    def close(self):
        twin, self.twin = self.twin, None
        readers, self._readers = getattr(self, "_readers", None), None
        if readers is not None:
            readers.undeclare()
        with self._private_lock:
            private, self._private = list(self._private.values()), {}
        outs, self._outs = list(getattr(self, "_outs", {}).values()) + private, {}
        self.node._forget(self)
        with self._entity_lock:
            self._closed = True
            live, self._live = self._live, None
            self._declared = None
        try:
            if live is not None:
                live.undeclare()
        finally:
            for out in outs:
                out.undeclare()
            if twin is not None:
                twin.close()


CLOCK_FRESH_S = 2.0  # a command reader's clock from a status at most this old (spec 9.10.7)
UNSENT_LINE_S = 5.0  # the line about unsent commands at most this often (spec 9.10.8)
CLOCK_KEYS = ("zid", "clock_ns")  # a command reader's clock in its controller's status (spec 9.10.7)
BUSY_CASE = "busy"  # session.BUSY (ros imports session only inside functions): the reader holds another publisher


def status_topic_of(command_topic: str) -> str:
    """The status topic whose clock a sender of ``command_topic`` follows (spec 9.10.7): ``/<X>/command`` ->
    ``/<X>/status``; RosError for a command topic without one (such as ``/<robot>/command/joints``)."""
    base, _, last = command_topic.rpartition("/")
    if last != "command" or not base:
        raise RosError(f"{command_topic}: no status topic carries the clock of its readers (only /<X>/command has "
                       "one, /<X>/status)")
    return f"{base}/status"


def clock_values(zid: str) -> dict:
    """The two values that a command reader's program puts into its controller's status (spec 9.10.7): ``zid``,
    the command reader's session, and ``clock_ns``, this PC's command clock now (session.command_clock_ns)."""
    from .session import command_clock_ns
    return {"zid": zid, "clock_ns": str(command_clock_ns())}


class CommandClock:
    """The clocks of a command topic's readers, from the status that their programs publish (spec 9.10.7): per
    reader session (``zid``) the offsets ``clock_ns`` minus this PC's command clock when the status came, kept for
    CLOCK_FRESH_S. Each is at most the true offset (the status was stamped before it came), so a deadline made with the
    largest of them is early, never late, but for the clocks' rate difference over CLOCK_FRESH_S (0.05 % with NTP:
    1 ms).

    A status counts only when its publisher is announced in ROS's graph on the status topic with the session that the
    status names (its token's zid equals the status's ``zid``): a status of a publisher no token names (a raw put, a
    playback of a recorded status) or of another session is ignored, counted (``ignored``) and said in one line per
    publisher. ``own_gid()``: the sender's gid; the reader's refusals of it (``refused/<gid>`` in the status, spec
    9.10.6) are kept per reader (``refused_by``) and said in one warning line per reader and case. A status of an
    announced publisher without a clock (a reader that stopped, or one whose program holds back every command) gives
    no clock, but its ``commands_stopped`` and ``refused/<own gid>`` count, so the sender learns them at once.

    Times are CLOCK_BOOTTIME (session.command_clock_ns), the deadline's clock: a status from before a suspend is
    not fresh after it. ``several``: the sessions of the first two or more readers' clocks that were fresh at once,
    kept for good (None before). ``on_reader_state(zid, commands_stopped or None, refused/<own gid> or None)``: each
    status of a reader, in Zenoh's thread."""

    def __init__(self, node: RosNode, status_topic: str, own_gid: Callable[[], bytes] | None = None,
                 is_target: Callable[[str], bool] = lambda zid: True, on_reader_state: Callable | None = None):
        from .msg import DiagnosticArray
        self.topic = status_topic
        self._own_gid = own_gid
        self._is_target = is_target
        self._on_reader_state = on_reader_state
        self.several: tuple[str, ...] | None = None
        self._stopped: dict[str, tuple[float, str]] = {}  # reader zid -> (when, why), its commands_stopped
        self._refused: dict[str, str] = {}  # reader zid -> "<count> <case>" of this sender's gid
        self._unannounced: dict[str, str] = {}  # reader zid -> its refused/unannounced
        # reader zid -> the gids its last status names in command_publishers, None: its status has no such value
        self._publishers_of: dict[str, frozenset | None] = {}
        self._lock = threading.Lock()
        self._offsets: dict[str, collections.deque] = {}
        self._announced: dict[bytes, str] = {}  # status publisher gid -> its token's zid
        self._announced_keys: dict[str, bytes] = {}
        self._said: set = set()
        self.ignored = 0
        self.last_ignored = ""
        self._refusal_said: set = set()
        pattern = "/".join([ADMIN_SPACE, str(node.ros.domain), "*", "*", "*", PUBLISHER, "*", "*", "*",
                            mangle(status_topic), "**"])
        # before the status reader, in Zenoh's thread (a token is known when it comes, before the status it puts)
        self._publishers = _raw(node.ros.session).liveliness().declare_subscriber(pattern, self._on_publisher,
                                                                                  history=True)
        self._reader = node.subscriber(status_topic, DiagnosticArray.TYPE, self._on_status)

    def _on_publisher(self, sample):
        key = str(sample.key_expr)
        with self._lock:
            if sample.kind != zenoh.SampleKind.PUT:
                gid_ = self._announced_keys.pop(key, None)
                if gid_ is not None and gid_ not in self._announced_keys.values():
                    self._announced.pop(gid_, None)
                return
        try:
            token = parse_token(key)
        except RosError:
            return
        with self._lock:
            self._announced_keys[key] = gid(key)
            self._announced[self._announced_keys[key]] = token.zid

    def _ignore(self, gid_: bytes, reason: str):
        with self._lock:
            self.ignored += 1
            self.last_ignored = reason
            say = gid_ not in self._said and len(self._said) < MAX_SAID
            if say:
                self._said.add(gid_)
        if say:
            log.warning(f"{self.topic}: a status of publisher {gid_.hex()} ignored as a command clock: {reason}; its "
                        "later ones are ignored without a line")

    def _on_status(self, payload: bytes, sample: Sample):
        from .msg import DiagnosticArray
        from .session import command_clock_ns
        # the freshness on the deadline's clock, CLOCK_BOOTTIME: a status from before a suspend is not fresh after it
        now_ns = command_clock_ns()
        at = now_ns * 1e-9
        with self._lock:
            token_zid = self._announced.get(sample.gid)
        mine = f"{REFUSED_PREFIX}{self._own_gid().hex()}" if self._own_gid is not None else None
        for status in DiagnosticArray.deserialize(payload).status:
            values = {kv.key: kv.value for kv in status.values}
            zid, clock = values.get("zid"), values.get("clock_ns", "")
            if not zid or not re.fullmatch(r"[0-9]{1,18}", clock):
                # no clock: a reader that stopped, or one whose program holds back every command (spec 9.10.7). Its
                # stop and its refusals of this sender count; a clock is never taken from it
                if token_zid is not None and (STOPPED_KEY in values or mine in values):
                    self._reader_state(token_zid, values)
                continue
            if token_zid is None:
                self._ignore(sample.gid, "no publisher token of the status topic in ROS's graph has its gid (a raw "
                             "Zenoh put, a playback of a recorded status, or a publisher not announced yet)")
                continue
            if token_zid != zid:
                self._ignore(sample.gid, f"it names session {zid}, its publisher's token session {token_zid}")
                continue
            with self._lock:
                kept = self._offsets.setdefault(zid, collections.deque())
                kept.append((at, int(clock) - now_ns))
                for z in list(self._offsets):  # every clock: one that stopped is forgotten
                    old = self._offsets[z]
                    while old and old[0][0] < at - CLOCK_FRESH_S:
                        old.popleft()
                    if not old:
                        del self._offsets[z]
                if len(self._offsets) > 1 and self.several is None:  # kept for good (CommandSender.reader)
                    self.several = tuple(sorted(self._offsets))
            self._reader_state(zid, values)

    def _reader_state(self, zid: str, values: dict):
        """A status of the reader of session ``zid``: whether it stopped taking commands (``commands_stopped``: its
        clock is forgotten at once, and target() names the reason), its refusals of this sender (``refused/<own
        gid>``) and of publishers it does not know (``refused/unannounced``), and the publishers it knows
        (``command_publishers``), kept per reader (spec 9.10.6)."""
        from .session import command_clock_ns
        stopped = values.get(STOPPED_KEY)
        with self._lock:
            if stopped is not None:
                self._stopped[zid] = (command_clock_ns() * 1e-9, stopped)
                self._offsets.pop(zid, None)
            else:
                self._stopped.pop(zid, None)
            self._unannounced[zid] = values.get(REFUSED_UNANNOUNCED_KEY, "")
            known = values.get(PUBLISHERS_KEY)
            self._publishers_of[zid] = frozenset(known.split()) if known is not None else None
        refused = None
        if self._own_gid is not None:
            refused = values.get(f"{REFUSED_PREFIX}{self._own_gid().hex()}")
            self._refusals_of(zid, refused)
        if self._on_reader_state is not None:
            self._on_reader_state(zid, stopped, refused)

    def _refusals_of(self, zid: str, value: str | None):
        """The reader of session ``zid`` refused commands of this sender: kept per reader and said (one line per
        reader and case). A ``not_target`` of a reader that is not this sender's target (``is_target``) is the normal
        case beside a second controller: kept, but not said."""
        if value is None:
            return
        count, _, case = value.partition(" ")
        with self._lock:
            self._refused[zid] = value
            say = ((zid, case) not in self._refusal_said and len(self._refusal_said) < MAX_SAID
                   and (case != "not_target" or self._is_target(zid)))
            if say:
                self._refusal_said.add((zid, case))
        if say and case == BUSY_CASE:
            log.warning(f"{self.topic.rpartition('/')[0]}/command: the reader of session {zid} refused {count} "
                        "command(s) of this sender as busy: it takes the commands of another sender (spec 9.10.4); "
                        "this sender sends it no more commands (rebind() on purpose, or a new sender)")
        elif say:
            log.warning(f"{self.topic.rpartition('/')[0]}/command: the reader of session {zid} refused {count} "
                        f"command(s) of this sender, the last as {case} (its status, spec 9.10.6)")

    def refused_by(self, zid: str | None) -> str:
        """The last refusals of this sender that the reader of session ``zid`` stated: "<count> <case> (reader
        session <zid>)", or ""."""
        with self._lock:
            value = self._refused.get(zid) if zid is not None else None
        return f"{value} (reader session {zid})" if value else ""

    def refused_value(self, zid: str | None) -> str | None:
        """The last ``refused/<own gid>`` value of the reader of session ``zid``, or None."""
        with self._lock:
            return self._refused.get(zid) if zid is not None else None

    def unannounced_of(self, zid: str | None) -> str:
        """The reader's count of refused commands of publishers that it does not know (``refused/unannounced``,
        "<count> <last case>"), or "": a sender whose token the reader has not seen sees its refusals there."""
        with self._lock:
            return self._unannounced.get(zid, "") if zid is not None else ""

    def forget_publishers(self, zid: str):
        """The reader of session ``zid`` came or went (a subscription token of the command topic, CommandSender): the
        publishers its last status named are no longer known to be its, until its next status (a reader made again
        in the same session may not have this sender's token yet)."""
        with self._lock:
            self._publishers_of.pop(zid, None)

    def knows(self, zid: str, gid_: bytes) -> bool | None:
        """Whether the last status of the reader of session ``zid`` names publisher ``gid_`` in
        ``command_publishers`` (the reader has its token and takes its commands); None when that status has no such
        value (a reader that does not say it, such as C++'s ros::CommandReader so far); False before a status of the
        reader came."""
        with self._lock:
            if zid not in self._publishers_of:
                return False
            known = self._publishers_of[zid]
        return None if known is None else gid_.hex() in known

    def target(self, node: str | None = None) -> tuple[str, int] | str:
        """``(zid, offset_ns)`` of the reader that a command goes to: ``node``, or the one reader whose clock came
        within CLOCK_FRESH_S; else why there is none (no clock, a stale one, a reader that stopped taking commands,
        or several readers and no ``node``)."""
        from .session import command_clock_ns
        at = command_clock_ns() * 1e-9
        with self._lock:
            fresh = {z: max(o for _, o in kept) for z, kept in self._offsets.items()
                     if kept and kept[-1][0] >= at - CLOCK_FRESH_S}
            stopped = {z: why for z, (when, why) in self._stopped.items() if when >= at - CLOCK_FRESH_S}
        if node is not None and node in stopped:
            return f"the reader of session {node} stopped taking commands: {stopped[node]}"
        if node is not None:
            if node in fresh:
                return node, fresh[node]
            return (f"no clock of the reader of session {node} on {self.topic} within {CLOCK_FRESH_S:g} s (its status "
                    "stopped, or it is not up)")
        if not fresh and len(stopped) == 1:
            (z, why), = stopped.items()
            return f"the reader of session {z} stopped taking commands: {why}"
        if len(fresh) == 1:
            return next(iter(fresh.items()))
        if not fresh:
            return (f"no clock of a reader on {self.topic} within {CLOCK_FRESH_S:g} s (no controller status with "
                    "zid and clock_ns: the controller is not up, or its status stopped)")
        return (f"{len(fresh)} readers' clocks on {self.topic} (sessions {', '.join(sorted(fresh))}): name the one "
                "the commands are meant for (node)")

    def close(self):
        self._reader.close()
        self._publishers.undeclare()


def new_start() -> str:
    """A sender's start (spec 9.10.1): 64 random bits as START_DIGITS lowercase hex digits."""
    return secrets.token_hex(8)


class CommandSender:
    """The sending side of a command topic (spec 9.10): a publisher of the newest value that drops when the network
    is full (STREAM_QOS, as 0.5), whose every sample carries the command object, meant for the reader whose clock
    ``CommandClock`` follows on ``status_topic``, with a deadline ``lead_s`` ahead on that reader's clock, this
    sender's ``start`` (random, new_start) and the next count. ``put`` puts nothing, returns False and counts it in
    ``unsent`` with one warning line at most every UNSENT_LINE_S, when no subscriber is matched, no reader's clock is
    known, several readers' clocks are and none is named, the deadline is out of range or the put finds no
    subscriber; ``last_unsent`` says why. One warning line names the readers' nodes when more than one announces a
    subscription (their tokens in ROS's graph). It never raises for these: a high-rate stream goes on. Thread-safe:
    the count and the put of one command go together, so that counts go out in order.

    The binding (spec 9.10.8): the sender is bound to one reader session, ``target``, from the start when it is
    named, else from its first command that went out (the one reader whose clock was fresh). It never moves to
    another session by itself. Once its first command went out, the binding ends for good when that reader's
    subscription token goes, when its status says ``commands_stopped``, or when it refuses this sender's commands as
    busy (another sender holds it): every later command is not sent, with a reason that names the bound session and
    how to go on (name the node in a new sender, or :meth:`rebind` on purpose). A clock that is not fresh only holds
    the commands back while it lasts. A sender that names no node and has seen two readers' clocks fresh at once
    (``CommandClock.several``) never binds by itself, also when one of them goes later.
    TODO(David): whether a softer rule is added (move to a reader of the same node name after the old token went,
    with a warning line); it would go into :meth:`_successor`, the one place for it."""

    def __init__(self, node: RosNode, topic: str, type_name: str, status_topic: str, lead_s: float,
                 target: str | None = None):
        from .session import TOPIC_MAX_AHEAD_NS
        if not 0 < lead_s * 1e9 <= TOPIC_MAX_AHEAD_NS:
            raise ValueError(f"{topic}: a command's lead is above 0 and at most {TOPIC_MAX_AHEAD_NS / 1e9:g} s (a "
                             f"reader refuses a deadline further ahead), not {lead_s:g} s")
        self.topic, self.target, self.lead_ns = topic, target, round(lead_s * 1e9)
        self.start = new_start()
        self.count = self.sent = self.unsent = 0
        self.last_unsent = ""
        self._zid = node.ros.zid
        self._lock = threading.Lock()
        self._put_lock = threading.Lock()  # count and put of one command
        self._line_at = -math.inf
        self._unsent_since_line = 0
        self._tokens: dict[str, Token] = {}
        self._warned_readers: frozenset = frozenset()
        self._no_publishers_said: set[str] = set()  # reader sessions whose status has no command_publishers (ready)
        # the publisher first: its token comes before the first command (the reader refuses an unknown gid)
        self.publisher = node.publisher(topic, type_name, STREAM_QOS)
        pattern = "/".join([ADMIN_SPACE, str(node.ros.domain), "*", "*", "*", SUBSCRIPTION, "*", "*", "*",
                            mangle(topic), "**"])
        # in Zenoh's thread (no thread of its own: it ends with the session, as the publisher)
        self._session = node.ros.session
        # the binding (the class's docstring): the reader's subscription token keys of the bound session when the
        # first command went out (None before), why the binding ended (None while it holds), and the reader's
        # refused/<own gid> value when the sender was bound (a busy before it does not end the new binding)
        self._bound_keys: set[str] | None = None
        self._bound_node = ""
        self._ended: str | None = None
        self._refused_at_bind: str | None = None
        # the clock first: a reader's token (_on_reader) tells it that the reader came or went
        self.clock = CommandClock(node, status_topic, lambda: self.publisher.gid, self._is_target,
                                  self._on_reader_state)
        self._readers = self.publisher._raw.liveliness().declare_subscriber(pattern, self._on_reader, history=True)

    def _is_target(self, zid: str) -> bool:
        return zid == self.target

    def pin(self, node: str):
        """From now on only the reader of session ``node`` gets commands (a playback's first reader, spec 15.1.2);
        ValueError when another session is named already: a pinned sender never moves to another reader."""
        with self._lock:
            if self.target is not None and self.target != node:
                raise ValueError(f"{self.topic}: the sender is meant for session {self.target}, not {node}")
            self._bind(node)

    def _bind(self, node: str):
        """The reader session the sender is bound to (pin, rebind, its first command). Under self._lock."""
        self.target = node  # the sender's reader session, not a Zenoh query's target

    def rebind(self, node: str):
        """Binds the sender to the reader of session ``node`` on purpose (the class's docstring), also after its
        binding ended; the next command that goes out binds it to that reader's subscription. Said in one line."""
        with self._lock:
            old = self.target
            self._bind(node)
            self._bound_keys, self._ended, self._bound_node = None, None, ""
            self._refused_at_bind = self.clock.refused_value(node)
        log.warning(f"{self.topic}: the sender is bound to the reader of session {node} on purpose (rebind; it was "
                    f"{old or 'not bound'})")

    def _successor(self, ended: str) -> str | None:
        """The session that a sender whose binding ended (``ended`` says why) moves to by itself: none.
        TODO(David): a softer rule (a reader of the same fully qualified node name, after the old token went, with a
        warning line) would return that reader's session here; reader() then binds the sender to it."""
        return None

    def _bound_reason(self, why: str) -> str:
        """A not-sent reason of a bound sender: the session, its node, why, and how to go on. Under no lock."""
        with self._lock:
            node, name = self.target, self._bound_node
        return (f"the sender is bound to the reader of session {node}{f' (node {name})' if name else ''}: {why}; it "
                "never moves to another reader by itself: name the node meant in a new sender, or rebind(node) on "
                "purpose")

    def _end(self, why: str):
        """The binding ends for good (the class's docstring), said in one line. Under self._lock."""
        if self._ended is None and self._bound_keys is not None:
            self._ended = why
            log.warning(f"{self.topic}: the binding of this sender to the reader of session {self.target} ended: "
                        f"{why}; its later commands are not sent (a new sender, or rebind(node) on purpose)")

    def _on_reader_state(self, zid: str, stopped: str | None, refused: str | None):
        """A status of the reader of session ``zid`` (CommandClock): a stop or a busy refusal of the bound reader
        ends the binding."""
        with self._lock:
            if zid != self.target or self._bound_keys is None:
                return
            if stopped is not None:
                self._end(f"it stopped taking commands: {stopped}")
            elif (refused is not None and refused.partition(" ")[2] == BUSY_CASE
                  and refused != self._refused_at_bind):
                self._end("it refuses this sender's commands as busy: it takes the commands of another sender")

    @property
    def matched(self) -> bool:
        """A subscriber of the command topic is known (Zenoh's matching status; any subscriber counts)."""
        return self.publisher.matched

    @property
    def readers(self) -> list[str]:
        """The nodes of the readers that announce a subscription to the topic (their tokens), sorted."""
        with self._lock:
            return sorted(t.fully_qualified_node for t in self._tokens.values())

    def _on_reader(self, sample):
        key = str(sample.key_expr)
        with self._lock:
            if sample.kind == zenoh.SampleKind.PUT:
                try:
                    token = parse_token(key)
                except RosError:
                    return
                if key not in self._tokens:  # a reader came: what an earlier status named is not its word
                    self.clock.forget_publishers(token.zid)
                self._tokens[key] = token
            else:
                token = self._tokens.pop(key, None)
                if token is not None:  # a reader went: its session's list is not that of a later reader
                    self.clock.forget_publishers(token.zid)
                if self._bound_keys is not None and key in self._bound_keys:
                    self._bound_keys.discard(key)
                    if not self._bound_keys:
                        self._end("its subscription token went (the reader closed, or its program ended or "
                                  "restarted)")
            nodes = frozenset(f"{t.fully_qualified_node} (session {t.zid})" for t in self._tokens.values())
            say = len(nodes) > 1 and nodes != self._warned_readers
            if say:
                self._warned_readers = nodes
        if say:
            log.warning(f"{self.topic}: {len(nodes)} readers announce a subscription to this command topic: "
                        f"{', '.join(sorted(nodes))}; each command goes to the one whose clock it follows, and the "
                        "others refuse it (spec 9.10)")

    def _not_sent(self, reason: str) -> bool:
        with self._lock:
            self.unsent += 1
            self._unsent_since_line += 1
            self.last_unsent = reason
            now = time.monotonic()
            say = now - self._line_at >= UNSENT_LINE_S
            if say:
                self._line_at, count, self._unsent_since_line = now, self._unsent_since_line, 0
        if say:
            log.warning(f"{self.topic}: {count} command(s) not sent: {reason} ({self.unsent} unsent in all)")
        return False

    def reader(self) -> tuple[str, int] | str:
        """``(zid, offset_ns)`` of the reader that a command would go to now, else why none (spec 9.10.8): a
        subscriber is matched, the reader's clock is fresh and its reader takes commands (CommandClock.target), and
        that reader's session announces a subscription to the command topic in ROS's graph. Zenoh's matching counts any
        subscriber (a recorder, a tap, ``ros2 topic echo``), so it alone sends nothing; when the reader's token goes,
        the next command is not sent."""
        with self._lock:
            ended, bound = self._ended, self.target
        if ended is not None:
            successor = self._successor(ended)  # None: the binding stays ended (TODO(David) in _successor)
            if successor is None:
                return self._bound_reason(ended)
            self.rebind(successor)
            bound = successor
        if not self.matched:
            return self._unmatched()
        target = self.clock.target(bound)
        if isinstance(target, str):
            return self._bound_reason(target) if self._sent_once() else target
        if bound is None and self.clock.several is not None:  # one fresh clock now, two were fresh at once before
            return (f"readers' clocks of {len(self.clock.several)} sessions were fresh at once on {self.clock.topic} "
                    f"({', '.join(self.clock.several)}): a sender that names no node then never binds by itself, "
                    "also when one of them goes; name the one the commands are meant for (node)")
        with self._lock:
            visible = any(t.zid == target[0] for t in self._tokens.values())
        if not visible:
            why = (f"no subscription token of session {target[0]} on the command topic in ROS's graph (its command "
                   "reader is closed or not made; another subscriber does not count)")
            return self._bound_reason(why) if self._sent_once() else why
        return target

    def known_by_reader(self) -> bool | None:
        """Whether the reader this sender is bound to, before its binding the one reader whose clock is fresh, names
        this sender's publisher gid in its status's ``command_publishers`` (spec 9.10.6): True, False (also when
        there is no such reader), or None when that reader's status does not say which publishers it knows. Without
        side effects (no rebind, no look at the session's links)."""
        with self._lock:
            zid = self.target
        if zid is None:
            target = self.clock.target()
            zid = target[0] if isinstance(target, tuple) else None
        return False if zid is None else self.clock.knows(zid, self.publisher.gid)

    def ready(self, timeout: float) -> bool:
        """Waits up to ``timeout`` s until a command can go out (:meth:`reader`) and that reader knows this sender's
        publisher, its gid in the reader's status (``command_publishers``, spec 9.10.6): before, the reader refuses
        its commands ``unknown_publisher``. True then, False at the timeout (``status()`` says what is missing). A
        wait once at the start, no acknowledgement per command: the commands stay fire-and-forget. A reader whose
        status does not say which publishers it knows: True as soon as a command can go out, said in one warning
        line per reader session (its first commands may then be refused ``unknown_publisher``). The reader names at
        most MAX_STATUS_PUBLISHERS publishers, the last announced first: when that many publisher tokens came after
        this sender's, ``ready()`` times out although the reader knows it (fails safe)."""
        end = time.monotonic() + timeout
        while True:
            target = self.reader()
            if isinstance(target, tuple):
                known = self.clock.knows(target[0], self.publisher.gid)
                if known is None:
                    self._say_no_publishers(target[0])
                    return True
                if known:
                    return True
            if time.monotonic() >= end:
                return False
            time.sleep(0.01)

    def _say_no_publishers(self, zid: str):
        with self._lock:
            say = zid not in self._no_publishers_said
            self._no_publishers_said.add(zid)
        if say:
            log.warning(f"{self.topic}: the status of the reader of session {zid} does not say which publishers it "
                        f"knows ({PUBLISHERS_KEY}; a reader such as C++'s ros::CommandReader so far): ready() cannot "
                        "wait until it knows this sender, and its first commands may be refused unknown_publisher")

    def _sent_once(self) -> bool:
        with self._lock:
            return self._bound_keys is not None

    def _unmatched(self) -> str:
        """Why no subscriber is matched, as far as this session knows (spec 9.10.8): it has no router and no peer
        (its link is down: a router restart, the network), or it has and no reader on its ROS domain is reachable."""
        info = _raw(self._session).info
        if not list(info.routers_zid()) and not list(info.peers_zid()):
            return ("no reader of the command topic is matched: this session is connected to no router and no peer "
                    "now (its link or its router is down)")
        return ("no reader of the command topic is matched: none on this ROS domain is reachable from this session "
                "(the controller is not up, or it runs with another ROS_DOMAIN_ID)")

    def put(self, payload: bytes, source: str = "") -> bool:
        """One command: True when it went out (to the network: whether a reader took it, only the reader's status
        says, ``status()["refused_by_reader"]``); False when it was not sent (``last_unsent`` says why)."""
        from .session import COMMAND_FIELD, COMMAND_VERSION, command_clock_ns
        target = self.reader()
        if isinstance(target, str):
            return self._not_sent(target)
        node, offset = target
        deadline = command_clock_ns() + self.lead_ns + offset
        if not 0 <= deadline < 2**63:
            return self._not_sent(f"the deadline on the reader of session {node} is out of range (its clock reading "
                                  "cannot be right)")
        with self._put_lock:  # two threads' commands: their counts go out in order
            count = self.count + 1

            def tail(ns: int) -> dict:
                return {"v": TAIL_VERSION, "seq": count, "publish_ns": ns, "source": source,
                        COMMAND_FIELD: COMMAND_VERSION, "node": node, "deadline_ns": deadline, "count": count,
                        "start": self.start, "zid": self._zid}

            if not self.publisher.put(payload, tail):
                return self._not_sent("no subscriber at the put (the reader went just then)")
            bound = None
            with self._lock:
                self.count = count
                self.sent += 1
                if self._bound_keys is None:  # the first command to this reader: the sender is bound to it
                    first = self.target is None
                    self._bind(node)
                    self._bound_keys = {k for k, t in self._tokens.items() if t.zid == node}
                    self._bound_node = ", ".join(sorted({t.fully_qualified_node for t in self._tokens.values()
                                                         if t.zid == node}))
                    if not self._bound_keys:  # the token went between reader() and here
                        self._ended = "its subscription token went (the reader closed, or its program ended)"
                    bound = first
        if bound:
            log.info(f"{self.topic}: the sender is bound to the reader of session {node} ({self._bound_node}), the "
                     "one whose clock was fresh at its first command; it never moves to another by itself")
        return True

    def status(self) -> dict:
        """What the sender knows: matched, the readers' nodes, the commands sent and not sent, the last reason a
        command was not sent, its start, the statuses ignored as clocks (CommandClock) and the reader's last word on
        this sender's refused commands (``refused_by_reader``: "<count> <case> (reader session <zid>)", or ""), of
        its bound reader (``bound``); a second reader's ``not_target`` is not its word. ``refused_unannounced``: that
        reader's count of commands of publishers it does not know. ``known_by_reader``: whether the reader a command
        would go to now knows this sender's publisher (:meth:`known_by_reader`, None: it does not say). ``bound``: the
        reader session the sender is bound to (None before), ``bound_node`` its node, ``binding_ended`` why the
        binding ended ("" while it holds)."""
        known = self.known_by_reader()
        with self._lock:
            sent, unsent, last = self.sent, self.unsent, self.last_unsent
            reader, node, ended = self.target, self._bound_node, self._ended
        return {"matched": self.matched, "readers": self.readers, "sent": sent, "unsent": unsent,
                "known_by_reader": known,
                "last_unsent": last, "start": self.start, "ignored_statuses": self.clock.ignored,
                "refused_by_reader": self.clock.refused_by(reader),
                "refused_unannounced": self.clock.unannounced_of(reader),
                "bound": reader, "bound_node": node, "binding_ended": ended or ""}

    def close(self):
        self.clock.close()
        self._readers.undeclare()
        self.publisher.close()


MAX_SAID = 256  # a reader's "said once" entries, at most (a line each; later ones counted without a line)
MAX_STARTS = 4  # a command reader's chains (starts) per publisher gid, at most
MAX_STATUS_PUBLISHERS = 16  # the publishers whose refusals a command reader puts into its controller's status
REFUSED_PREFIX = "refused/"  # a status value per publisher: refused/<gid hex> = "<count> <last case>" (spec 9.10.6)
REFUSED_UNANNOUNCED_KEY = "refused/unannounced"  # "<count> <last case>" of the gids no publisher token names
# a status value: the gids (32 hex digits, space-separated, the last announced first, MAX_STATUS_PUBLISHERS at most)
# whose publisher tokens the reader knows, so that a sender waits until it is known (spec 9.10.6, ready())
PUBLISHERS_KEY = "command_publishers"
RECENT_TAKEN_S = 2.0  # a gid that had a command taken this recently keeps its refused/<gid> entry first (spec 9.10.6)
STOPPED_KEY = "commands_stopped"  # a status value once the reader stopped taking commands: why (spec 9.10.6)
FORMS = ("bytes", "shm", "cuda")  # what a reader reads: the bytes, or our host or GPU ring notes (spec 6.2)


def is_reader_value(key: str) -> bool:
    """Whether a controller status value is the command reader's (spec 9.10.6, 9.10.7): its clock (CLOCK_KEYS), its
    refusals per publisher (``refused/<gid hex>``), the publishers it knows (``command_publishers``) or
    ``commands_stopped``. Only the reader sets them, and a playback leaves them out of a recorded status (spec
    15.1.2)."""
    return key in CLOCK_KEYS or key in (STOPPED_KEY, PUBLISHERS_KEY) or str(key).startswith(REFUSED_PREFIX)


class RosSubscriber(_Entity):
    """A ROS reader (spec 6.2, 12): ``callback(payload: bytes, sample: Sample)`` for each sample (in Zenoh's thread).
    It subscribes with ``*`` in place of the hash and checks each sample's hash: another hash is said once per
    publisher and the sample decoded; a sample of another hash that does not decode, and with ``strict_hash`` the
    first sample of another hash, stop the reader (``error``, ``check``). A command topic (``commanding``) is always
    strict, and a sample on it without our part of the attachment is refused (``accepts_plain_command``). A sample
    without ROS's attachment is dropped with one warning line per topic.

    ``form``: ``bytes`` (``K*``, and ``K*/_buf_cpu`` for a buffer type), ``shm`` or ``cuda``
    (``K*/_buf_xblick_shm/<PC id>``, ``K*/_buf_xblick_cuda/<PC id>`` only, of this PC). Transient local: zenoh-ext's
    AdvancedSubscriber on the exact key, which asks publishers it detects for their cache. ``daemon``: the samples in a daemon thread of its own (a subscription the
    program did not ask for: zenoh-python's callback thread is no daemon and would keep a program alive that ends
    without closing its session). ``on_refused(reason)``: called for each command refused (for its attachment, or
    from a publisher of another type hash); ``refused`` counts them.

    ``cuda_device`` (a CUDA ordinal; sensor_msgs/msg/Image, volatile): it takes frames that stock publishers have as
    CUDA buffers on that GPU (ros_cuda.GpuReceiver): its token says ``backends:cuda:`` and it reads ``K*`` and
    ``K*/_buf/<its gid>``; the payload of a sample in the buffer form is a ``ros_cuda.Received``."""

    def __init__(self, node: RosNode, topic: str, type_name: str, callback: Callable, qos: Qos = STREAM_QOS,
                 daemon: bool = False, cuda_device: int | None = None, form: str = "bytes",
                 strict_hash: bool | None = None, on_refused: Callable | None = None):
        if form not in FORMS:
            raise RosError(f"{topic}: form {form!r}, one of {', '.join(FORMS)}")
        if cuda_device is not None and (daemon or qos.durability == TRANSIENT_LOCAL or form != "bytes"):
            raise RosError(f"{topic}: CUDA buffers come to volatile byte readers in the program's own threads only")
        super().__init__(node, SUBSCRIPTION, topic, type_name, qos,
                         CUDA_BACKENDS if cuda_device is not None else None)
        buffer = is_buffer(type_name, qos)
        if form != "bytes" and not buffer:
            raise RosError(f"{topic}: ring notes come below a volatile topic of a buffer type, not {type_name}")
        self.form = form
        self.command = commanding(topic)
        self.executes = False  # a reader whose commands take effect (CommandSubscriber): one per session and topic
        self.strict = self.command or (node.ros.strict_hash if strict_hash is None else strict_hash)
        self._callback = callback
        self._on_refused = on_refused  # called with the reason of a refused command (spec 9.9.3)
        self._refused = 0  # commands refused (another hash, no object of ours, a rule of 9.10), under _command_lock
        # what was said once (per topic, or per publisher gid and case): at most MAX_SAID entries, those of a gid
        # forgotten with its token (spec 9.10.4)
        self._said: set = set()
        self._said_full = False
        # a command topic (spec 9.10): the deadline's limit ahead, per publisher gid its chains (start -> the last
        # count taken, at most MAX_STARTS, the least recently taken dropped first) and its refusals (count, last case),
        # and the topic's publishers as their tokens say (gid -> Token): a sample of a gid no token names is refused.
        # All of a gid's state goes with its token.
        from .session import TOPIC_MAX_AHEAD_NS
        self.max_ahead_ns = TOPIC_MAX_AHEAD_NS
        self._counts: dict[bytes, collections.OrderedDict] = {}
        self._refusals: dict[bytes, list] = {}  # gid -> [count, last case], announced gids only, last refused last
        self._unannounced = [0, ""]  # [count, last case] of the refusals of gids that no publisher token names
        self._taken_at: dict[bytes, float] = {}  # gid -> when a command of it was last taken (time.monotonic)
        # the publisher this reader holds (spec 9.10.3, hold()): its gid and when a command of it last took effect
        # (command_clock_ns); the commands of every other publisher are refused busy meanwhile
        self._holder: bytes | None = None
        self._held_ns = 0
        self._announced: dict[bytes, Token] = {}
        self._announced_keys: dict[str, bytes] = {}
        self._gone_listeners: list[Callable[[bytes], None]] = []  # told a gid whose token went
        self._stopped: str | None = None  # why the reader takes no more commands (stop_commands)
        self._command_lock = threading.Lock()
        self._publishers = None
        self._error: BaseException | None = None
        self._gpu = None
        self._buffer = None  # K*/_buf/<gid>, with cuda_device
        self._pattern = data_pattern(node.ros.domain, topic, type_name)
        handler = None if daemon else self._on_sample  # None: zenoh's channel, read by _Polled
        if self.command:  # before the data: a publisher's token comes before its first command (spec 4.11)
            node.ros._enter_command_reader(self, True)
            pattern = "/".join([ADMIN_SPACE, str(node.ros.domain), "*", "*", "*", PUBLISHER, "*", "*", "*",
                                mangle(topic), "**"])
            # in Zenoh's thread, as the samples: a token is known when it comes (_Polled would look 50 ms later)
            self._publishers = self._raw.liveliness().declare_subscriber(pattern, self._on_publisher, history=True)
        self._subscribers = []
        if qos.durability == TRANSIENT_LOCAL:
            import zenoh.ext as ext
            recovery = ext.RecoveryConfig(periodic_queries=None, heartbeat=True) \
                if qos.reliability != BEST_EFFORT else None
            self._subscribers.append(ext.declare_advanced_subscriber(
                self._raw, self.key, handler,
                history=ext.HistoryConfig(detect_late_publishers=True, max_samples=qos.depth), recovery=recovery,
                subscriber_detection=True))
        else:
            groups = {"bytes": [KEY] + ([CPU_GROUP] if buffer and cuda_device is None else []),
                      "shm": [SHM_GROUP], "cuda": [CUDA_GROUP]}[form]
            for group in groups:  # a ring address of this PC only (spec 6.2.3)
                self._subscribers.append(self._raw.declare_subscriber(
                    address(self._pattern, group, node.ros.pc_id), handler))
        if daemon:
            self._subscribers = [_Polled(d, self._on_sample, f"ros {topic}") for d in self._subscribers]
        self._declared = None
        if cuda_device is not None:
            from . import ros_cuda
            # entered in the backend's registry before the token (a publisher decides when it discovers it)
            self._gpu = ros_cuda.GpuReceiver(self, cuda_device)
            self._buffer = self._raw.declare_subscriber(buffer_key(self._pattern, self.gid), self._on_sample)
        self._announce()

    def _rename(self):
        if self._gpu is None:
            super()._rename()
            return
        # the gid follows the token: the registry entry (before the new token) and the private address too
        with self._entity_lock:  # as _Entity._rename: nothing once it is closed
            if self._closed:
                return
            node = self.node
            self.token = dataclasses.replace(self.token, namespace=node.namespace, node=node.name)
            self.gid = gid(self.token.key())
            node.ros.own(self.gid)
            self._gpu.set_gid(self.gid)
            old, self._buffer = self._buffer, self._raw.declare_subscriber(buffer_key(self._pattern, self.gid),
                                                                          self._on_sample)
            old.undeclare()
            if self._live is not None:
                self._live.undeclare()
                self._announce()

    @property
    def gpu(self):
        """The ros_cuda.GpuReceiver of a subscription with cuda_device, else None."""
        return self._gpu

    @property
    def error(self) -> BaseException | None:
        """What stopped the reader (a ProtocolError of spec 12.5 or 12.6); None while it reads."""
        return self._error

    def check(self):
        """Raises what stopped the reader (``error``)."""
        if self._error is not None:
            raise self._error

    def close(self):
        super().close()
        if self.command:
            self.node.ros._enter_command_reader(self, False)
        subscribers, self._subscribers = self._subscribers, []
        publishers, self._publishers = self._publishers, None
        if publishers is not None:
            publishers.undeclare()
        for subscriber in subscribers:
            subscriber.undeclare()
        if self._buffer is not None:
            self._buffer.undeclare()
            self._buffer = None
        if self._gpu is not None:
            self._gpu.close()

    @property
    def refused(self) -> int:
        """The commands refused (another hash, no object of ours, a rule of spec 9.10)."""
        with self._command_lock:
            return self._refused

    def _once(self, what, line: str, level=logging.WARNING):
        with self._command_lock:
            if what in self._said:
                return
            if len(self._said) >= MAX_SAID:  # many publishers (raw puts of made-up gids): no line each
                full, self._said_full = not self._said_full, True
                if not full:
                    return
                line = (f"{self.topic}: {MAX_SAID} publishers and cases were said once already; the refusals of "
                        "further ones are counted without a line")
            else:
                self._said.add(what)
        log.log(level, line)

    def _refuse(self, reason: str, gid_: bytes | None = None, case: str | None = None):
        with self._command_lock:
            self._refused += 1
            if case is not None and gid_ in self._announced:
                kept = self._refusals.pop(gid_, None) or [0, ""]
                kept[0] += 1
                kept[1] = case
                self._refusals[gid_] = kept  # the last refused last
            elif case is not None:  # a raw put, or a publisher whose token has not come: one total (spec 9.10.6)
                self._unannounced[0] += 1
                self._unannounced[1] = case
        if self._on_refused is not None:
            self._on_refused(reason)

    def note_refused(self, gid_: bytes, case: str):
        """A command of publisher ``gid_`` refused above this reader (CommandSubscriber: its payload, its age, its
        deadline right before the effect): counted in the publisher's refusals (``status_values``), not in
        ``refused`` (its owner counts it)."""
        with self._command_lock:
            if gid_ in self._announced:
                kept = self._refusals.pop(gid_, None) or [0, ""]
                kept[0] += 1
                kept[1] = case
                self._refusals[gid_] = kept

    def on_publisher_gone(self, listener: Callable[[bytes], None]):
        """``listener(gid)`` when a publisher's token of the command topic goes (state kept per gid goes with it)."""
        self._gone_listeners.append(listener)

    def stop_commands(self, why: str):
        """Takes no more commands (spec 9.10.5: a callback failed): each later sample is refused ``stopped``, and
        ``status_values`` says ``commands_stopped`` with ``why``. For good (a new reader takes commands again)."""
        with self._command_lock:
            if self._stopped is None:
                self._stopped = why
        log.error(f"{self.topic}: this reader takes no more commands: {why}")

    @property
    def stopped(self) -> str | None:
        """Why the reader takes no more commands (``stop_commands``), None while it takes them."""
        with self._command_lock:
            return self._stopped

    def status_values(self) -> dict:
        """What this command reader gives its controller's status (spec 9.10.6): ``refused/<gid hex>`` = "<count>
        <last case>" for at most MAX_STATUS_PUBLISHERS announced publishers, first those with a command taken within
        RECENT_TAKEN_S (a flood of other gids cannot push a working sender's entry out), then those refused last;
        ``refused/unannounced`` = "<count> <last case>" of the gids that no publisher token names, once there is one;
        ``command_publishers`` = the gids whose publisher tokens it knows, space-separated, the last announced first,
        MAX_STATUS_PUBLISHERS at most ("" for none: a sender waits until its own gid is there, CommandSender.ready);
        and ``commands_stopped`` = why, once stopped."""
        now = time.monotonic()
        with self._command_lock:
            # the last announced first
            known = list(itertools.islice(reversed(self._announced), MAX_STATUS_PUBLISHERS))
            refused = list(self._refusals.items())  # the last refused last
            recent = [r for r in refused if now - self._taken_at.get(r[0], -math.inf) <= RECENT_TAKEN_S]
            others = [r for r in refused if now - self._taken_at.get(r[0], -math.inf) > RECENT_TAKEN_S]
            chosen = recent[-MAX_STATUS_PUBLISHERS:]
            room = MAX_STATUS_PUBLISHERS - len(chosen)
            chosen = (others[-room:] if room else []) + chosen
            values = {f"{REFUSED_PREFIX}{g.hex()}": f"{n} {case}" for g, (n, case) in chosen}
            values[PUBLISHERS_KEY] = " ".join(g.hex() for g in known)
            if self._unannounced[0]:
                values[REFUSED_UNANNOUNCED_KEY] = f"{self._unannounced[0]} {self._unannounced[1]}"
            if self._stopped is not None:
                values[STOPPED_KEY] = self._stopped
        return values

    def _on_publisher(self, sample):
        """A publisher token of the command topic came or went (spec 9.10.4): its gid known, or forgotten with its
        chains, its refusals and what was said of it."""
        key = str(sample.key_expr)
        if sample.kind != zenoh.SampleKind.PUT:
            with self._command_lock:
                gid_ = self._announced_keys.pop(key, None)
                if gid_ is None or gid_ in self._announced_keys.values():
                    return
                self._announced.pop(gid_, None)
                self._counts.pop(gid_, None)
                self._refusals.pop(gid_, None)
                self._taken_at.pop(gid_, None)
                if self._holder == gid_:  # the hold ends with the holder's token (spec 9.10.4 rule 3)
                    self._holder = None
                self._said = {w for w in self._said if not (isinstance(w, tuple) and len(w) == 2 and w[1] == gid_)}
            for listener in list(self._gone_listeners):
                listener(gid_)
            return
        try:
            token = parse_token(key)
        except RosError:
            return
        with self._command_lock:
            self._announced_keys[key] = gid(key)
            self._announced[self._announced_keys[key]] = token

    def _refuse_command(self, case: str, gid_: bytes, reason: str):
        """One line per publisher and case, every refusal counted (spec 9.10.4)."""
        with self._command_lock:
            token = self._announced.get(gid_)
        node = f", node {token.fully_qualified_node}" if token is not None else ""
        self._once((case, gid_), f"{self.topic}: a command of publisher {gid_.hex()}{node} refused ({case}): "
                   f"{reason}; its later ones of this case are refused without a line", logging.ERROR)
        self._refuse(f"{self.topic}: a command refused ({case}, publisher {gid_.hex()[:8]}): {reason}", gid_, case)

    def _command_of(self, attachment: Attachment) -> dict | None:
        """The checks of a command sample's object (spec 9.10.4) but the late one before the effect: its fields, or
        None when it was refused (said and counted)."""
        from . import session
        gid_ = attachment.gid
        stopped = self.stopped
        if stopped is not None:
            self._refuse_command(session.STOPPED, gid_, f"this reader takes no more commands: {stopped}")
            return None
        refusal, fields = session.check_topic_command(attachment.tail, self.node.ros.zid)
        if refusal is None:
            with self._command_lock:
                token = self._announced.get(gid_)
            if token is None:
                refusal = (session.UNKNOWN_PUBLISHER, "no publisher token of this topic in ROS's graph has its gid "
                           "(a raw Zenoh put, or a publisher not announced yet)")
            elif token.zid != fields["zid"]:
                refusal = (session.UNKNOWN_PUBLISHER, f"its object names session {fields['zid']}, its publisher's "
                           f"token session {token.zid}")
        if refusal is None:
            refusal = session.topic_command_late(fields["deadline_ns"], session.command_clock_ns(), self.max_ahead_ns)
        if refusal is None:
            refusal = self._take_count(gid_, fields["start"], fields["count"])
        if refusal is not None and refusal[0] == session.PLAIN:
            # an option to accept such commands: issue #52 (github.com/xblick/xblick/issues/52)
            self._once(("plain", gid_), f"{self.topic}: a command without xblick's part of the attachment (from "
                       f"{gid_.hex()}, a stock ROS node or ros2 topic pub?) is refused: commands come from xblick's "
                       "API (docs/integrations/ros2.md#commands)", logging.ERROR)
            self._refuse(f"{self.topic}: a command without xblick's part of the attachment", gid_, session.PLAIN)
            return None
        if refusal is not None:
            self._refuse_command(refusal[0], gid_, refusal[1])
            return None
        return fields

    def _busy(self, gid_: bytes, now: int) -> tuple[str, str] | None:
        """``busy`` while the reader holds another publisher (spec 9.10.3), else None. Under _command_lock."""
        from . import session
        holder = self._holder
        if holder is None or holder == gid_ or now - self._held_ns > session.COMMAND_HOLD_NS:
            return None
        token = self._announced.get(holder)
        node = f", node {token.fully_qualified_node}" if token is not None else ""
        return (session.BUSY, f"this reader takes the commands of publisher {holder.hex()}{node}: one publisher at "
                f"a time, until its token goes or no command of it takes effect for "
                f"{session.COMMAND_HOLD_NS / 1e9:g} s")

    def hold(self, gid_: bytes) -> bool:
        """The hold (spec 9.10.3), right before a command's effect, after every other check: False while another
        publisher holds the reader (the command refused busy: counted, said, on_refused), or when the publisher's
        token went since the command came (refused unknown_publisher: its commands could interleave with another
        sender's); else True, and publisher ``gid_`` holds the reader from now on (or again). A command reader
        (controller.CommandSubscriber) calls it before its callback; a program that acts on a plain subscriber of a
        command topic calls it before it acts, and sets ``executes = True`` on that subscriber, so that its status
        gives the clock and ``commands_stopped`` (spec 9.10.7; a plain subscriber without it gives neither). A
        publisher whose commands are all refused by this reader holds nothing; a command that the program refuses
        after ``hold`` (note_refused) holds it all the same.
        TODO(David): whether a reader option permits several named senders at once (now: one publisher at a time)."""
        from . import session
        took_over = None
        with self._command_lock:
            now = session.command_clock_ns()
            refusal = self._busy(gid_, now)
            if refusal is None and gid_ not in self._announced:
                refusal = (session.UNKNOWN_PUBLISHER, "its publisher's token went before its effect")
            if refusal is None:
                if self._holder != gid_:  # the first publisher, or one after a hold that ended
                    took_over, self._holder = self._holder, gid_
                self._held_ns = now
        if refusal is not None:
            self._refuse_command(refusal[0], gid_, refusal[1])
            return False
        if took_over is not None:
            log.warning(f"{self.topic}: this reader now takes the commands of publisher {gid_.hex()}; publisher "
                        f"{took_over.hex()}, which it held, had no command take effect for "
                        f"{session.COMMAND_HOLD_NS / 1e9:g} s, and its later commands are refused busy (spec 9.10.3)")
        return True

    def _take_count(self, gid_: bytes, start: str, count: int) -> tuple[str, str] | None:
        """The count check of spec 9.10.4, and the count stored when it passes, under one lock with the token check
        (a token that went in between leaves nothing behind): the first count of a chain (gid, start) is taken, a
        later one must be above the chain's last and at most MAX_COUNT_STEP above it. Before the count, ``busy``
        while the reader holds another publisher; the hold itself is given by :meth:`hold`, right before the
        effect."""
        from . import session
        with self._command_lock:
            if gid_ not in self._announced:  # its token went since the check above
                return (session.UNKNOWN_PUBLISHER, "its publisher's token went while it was checked")
            busy = self._busy(gid_, session.command_clock_ns())
            if busy is not None:
                return busy
            chains = self._counts.setdefault(gid_, collections.OrderedDict())
            last = chains.get(start)
            if last is not None and count <= last:
                return (session.COUNT, f"its count {count} does not advance (last taken {last}, start {start})")
            if last is not None and count - last > session.MAX_COUNT_STEP:
                return (session.COUNT, f"its count {count} jumps more than {session.MAX_COUNT_STEP} above the last "
                        f"taken, {last} (start {start}): no sender drops that many")
            chains[start] = count
            chains.move_to_end(start)
            self._taken_at[gid_] = time.monotonic()
            while len(chains) > MAX_STARTS:
                chains.popitem(last=False)
        return None

    def _stop(self, error: ProtocolError):
        if self._error is None:
            self._error = error
            log.error(str(error))

    def _hashes(self, theirs) -> str:
        return f"type hash {theirs} there, {self.token.type_hash} here"

    def _on_sample(self, sample: zenoh.Sample):
        if self._error is not None:
            return
        try:
            attachment = decode_attachment(sample.attachment.to_bytes() if sample.attachment is not None else None)
        except RosError as error:
            self._once("attachment", f"{self.topic}: a sample dropped, as ROS drops it: {error}")
            return
        key = str(sample.key_expr)
        theirs = hash_of_key(key)
        foreign = theirs != self.token.type_hash
        if foreign:
            if self.command:  # spec 12.8: that publisher's commands refused, the others' still taken
                self._once(("refused hash", attachment.gid), f"{self.topic}: a publisher ({attachment.gid.hex()}) "
                           f"sends {self.type_name} of another definition ({self._hashes(theirs)}): its commands are "
                           "refused, those of other publishers are taken", logging.ERROR)
                self._refuse(f"{self.topic}: a command of another type ({self._hashes(theirs)}, publisher "
                             f"{attachment.gid.hex()[:8]})", attachment.gid, "hash")
                return
            if self.strict:
                why = "a command topic" if self.command else "strict_hash"
                self._stop(ProtocolError(f"{self.topic}: a sample of another type ({self._hashes(theirs)}); this "
                                         f"reader stops ({why}): run the same message definitions on both sides"))
                return
            self._once(("hash", attachment.gid), f"{self.topic}: a publisher ({attachment.gid.hex()}) sends "
                       f"{self.type_name} of another definition ({self._hashes(theirs)}); its samples are decoded "
                       "as this reader's type")
        command = None
        if self.command and not accepts_plain_command():  # spec 9.9.3, 9.10: the one check of a command sample
            command = self._command_of(attachment)
            if command is None:
                return
            meta = frame_meta(attachment) or {}
        else:
            meta = frame_meta(attachment)
            if meta is None:
                self._once(("tail", attachment.gid), f"{self.topic}: a publisher ({attachment.gid.hex()}) sends "
                           "attachment bytes after ROS's 33 that are no object of ours; its samples are taken "
                           "without them")
                meta = {}
        try:
            payload = sample.payload.to_bytes()
            if self._gpu is not None:
                payload = self._gpu.received(payload)
            self._callback(payload, Sample(attachment.seq, attachment.source_ns, attachment.gid, meta, key, theirs,
                                           foreign, command))
        except Exception as error:  # noqa: BLE001 - a bad sample must not end the subscription
            if foreign:
                self._stop(ProtocolError(f"{self.topic}: a sample of another type ({self._hashes(theirs)}) does not "
                                         f"decode as {self.type_name}: {error}"))
            else:
                log.exception(f"{self.topic}: a sample its reader could not take")


class RosService(_Entity):
    """A ROS service: a queryable on ROS's key, declared complete (ROS clients ask with target ALL_COMPLETE), its
    queries in a channel (``try_recv``, as Parameters reads its own). ``request_of`` decodes a request's attachment
    (ROS's fields and our object after them), ``reply`` answers with ROS's attachment (the request's sequence number
    and client gid, the reply's time) and our object, when given."""

    def __init__(self, node: RosNode, name: str, type_name: str, qos: Qos = PARAMETERS_QOS):
        super().__init__(node, SERVICE, name, type_name, qos)
        self._declared = self._raw.declare_queryable(self.key, complete=True)
        self._announce()

    @property
    def closed(self) -> bool:
        """Closed (``close``): its queries end; a server stops reading it."""
        return self._declared is None

    def try_recv(self):
        return self._declared.try_recv()

    @staticmethod
    def request_of(query: zenoh.Query) -> Attachment:
        """The attachment of a ROS request; RosError when it has no ROS attachment."""
        return decode_attachment(query.attachment.to_bytes() if query.attachment is not None else None)

    def reply(self, query: zenoh.Query, payload, request: Attachment, tail: dict | bytes | None = None):
        query.reply(self.key, bytes(payload), attachment=encode_attachment(request.seq, time.time_ns(), request.gid,
                                                                             tail))


class RosClient(_Entity):
    """A ROS service client, as rmw_zenoh's: its token, and ``request_options(payload, tail)``, the options of one
    request's query (target ALL_COMPLETE, which reaches ROS's complete service queryables and no other, and ROS's
    attachment with a sequence number of its own and our object ``tail``), for session.replies or session.command.
    ``matched``: a service of the key is known."""

    def __init__(self, node: RosNode, name: str, type_name: str, qos: Qos = PARAMETERS_QOS):
        super().__init__(node, CLIENT, name, type_name, qos)
        self._seq = itertools.count(1)
        self._seq_lock = threading.Lock()
        self._declared = self._raw.declare_querier(self.key, target=zenoh.QueryTarget.ALL_COMPLETE)
        self._announce()

    @property
    def matched(self) -> bool:
        return self._declared.matching_status.matching

    def request_options(self, payload, tail: dict | bytes | None = None) -> dict:
        """A new request's options: each request its own sequence number (a ROS service refuses a second pending
        request of one client with the same number)."""
        with self._seq_lock:
            seq = next(self._seq)
        return {"payload": bytes(payload), "target": zenoh.QueryTarget.ALL_COMPLETE,
                "attachment": encode_attachment(seq, time.time_ns(), self.gid, tail)}
