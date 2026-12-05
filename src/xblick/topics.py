"""Topic names of xblick 0.6 (docs/project/one-wire-format-spec.md, section 9) and the keys of our own (section 11).

Every function that names a topic returns a fully qualified ROS name with a leading ``/``; ros.py makes its key in
ROS's format (domain, type and type hash). A camera stream ``<namespace>/<camera>/<stream>`` (a stream base, such as
``test/camera/color``) has the topics of image_transport below it:

* ``/<base>/image_raw``                  sensor_msgs/Image; its addresses below the key also carry the ring notes
  (xblick_msgs/ShmImage, CudaImage) of the host ring and the GPU ring (ros.SHM_GROUP, ros.CUDA_GROUP)
* ``/<base>/image_raw/compressed``       sensor_msgs/CompressedImage (JPEG or PNG)
* ``/<base>/image_raw/compressedDepth``  sensor_msgs/CompressedImage (RVL, image_transport's compressedDepth)
* ``/<base>/camera_info``                sensor_msgs/CameraInfo, one per published frame, with that frame's header

A point cloud stream has ``/<base>/cloud`` (sensor_msgs/PointCloud2, with ring notes as above),
``/<base>/cloud/compressed`` (xblick_msgs/CompressedPointCloud2) and ``/<base>/cloud/rays`` (xblick_msgs/Rays,
transient local). Transforms are ROS's global ``/tf`` and ``/tf_static``, diagnostics ``/diagnostics`` (the
camera or controller in each status's ``hardware_id``). A robot ``<robot>`` has ``/<robot>/joint_states``,
``/<robot>/odom``, ``/<robot>/wrench/<sensor>``; a simulated robot what its controller was told
``/<robot>/commanded/joints`` and ``/<robot>/commanded/tf`` (echoes, no command topics); a controller
``<robot>/controller/<instance>`` its reports below it and its commands on ``/<robot>/controller/<instance>/command``. A simulated world has ``/<world>/clock``.

Our own keys (JSON, no message type) start with ``xblick/<domain>/`` (``own``): a stream's info record
``<base>/info`` and its tokens, a reader's want token, a detections' info record, a blocking publisher's count
``<topic>/sent``, a world's ``events``, the program record ``sessions/<zid>/program``, and the record and play
node's ``control`` and ``status``.

The rings keep their names (``random_name`` in cpp/src/ring.cpp): ``/xblick-<16 hex digits>`` in /dev/shm, an
abstract socket ``xblick-<16 hex digits>`` for a GPU ring.
"""

from __future__ import annotations

import re
import secrets

from ._core import protocol as _protocol
from .ros import RosError, check_ros_name

# the names are the C++ core's (cpp/include/xblick/protocol.hpp), so both languages use the same
IMAGE_RAW = _protocol.IMAGE_RAW
COMPRESSED = _protocol.COMPRESSED
CAMERA_INFO = _protocol.CAMERA_INFO
COMPRESSED_DEPTH = _protocol.COMPRESSED_DEPTH  # image_transport's compressedDepth topic of image_raw (RVL)
INFO = _protocol.INFO
TF_STATIC = _protocol.TF_STATIC
TF = _protocol.TF
WORLD = "world"  # the parent frame of the cameras' poses on <camera>/tf
MAP = "map"  # the localisation's map frame (<robot>/tf: world -> map -> odom -> root)
ODOM_FRAME = "odom"  # the odometry's frame, whose drift the localisation corrects
IMU = _protocol.IMU
DIAGNOSTICS = _protocol.DIAGNOSTICS
JOINT_STATES = _protocol.JOINT_STATES
ODOM = _protocol.ODOM
WRENCH = _protocol.WRENCH
CLOUD = _protocol.CLOUD
CLOUD_COMPRESSED = _protocol.CLOUD_COMPRESSED
CLOUD_RAYS = _protocol.CLOUD_RAYS
SENT = _protocol.SENT
CLOCK = _protocol.CLOCK
EVENTS = _protocol.EVENTS
COMMAND = _protocol.COMMAND
COMMANDED = _protocol.COMMANDED
CONTROLLER = _protocol.CONTROLLER
RECORD = _protocol.RECORD
STATUS = _protocol.STATUS
OWN = _protocol.OWN  # the first chunk of every key of ours: xblick/<domain>/... (spec 11)
SESSIONS = _protocol.SESSIONS  # xblick/<domain>/sessions/<zid>/program: a program's declaration (declaration.py)
PROGRAM = _protocol.PROGRAM
PROGRAM_VERSION = _protocol.PROGRAM_VERSION
WORLD_NAMESPACE = "sim"  # a simulation's world, the namespace of <world>/tf, clock, events (SimPublisher's default)

# ROS 2 name rules for one token: letters, digits, underscores, not starting with a digit
_TOKEN = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")


class TopicError(ValueError):
    pass


def check_name(path: str) -> str:
    """A stream base or a name below one (``test/camera/color``), without the leading ``/``; TopicError naming the
    part that is no ROS name."""
    tokens = path.strip("/").split("/")
    for token in tokens:
        if not _TOKEN.match(token):
            raise TopicError(f"{path!r}: {token!r} is not a valid ROS name token ([A-Za-z_][A-Za-z0-9_]*)")
    return "/".join(tokens)


def topic(name: str) -> str:
    """The ROS topic of a name of ours: ``test/camera/color/image_raw`` -> ``/test/camera/color/image_raw``."""
    return "/" + check_name(name)


def ros_part(value) -> str:
    """One part of a ROS name made from a value (spec 14.4): an integer of 0 or more gives ``t_`` and its lowercase
    hex digits (16282 -> ``t_3f9a``); a string that is a valid part stays as it is; in any other string each
    character other than a letter, a digit or ``_`` becomes ``_``, and ``t_`` goes before it when it is empty or
    starts with a digit."""
    if isinstance(value, bool) or not isinstance(value, (int, str)):
        raise RosError(f"{value!r}: a ROS name part is made from an integer of 0 or more or a string")
    if isinstance(value, int):
        if value < 0:
            raise RosError(f"{value}: a ROS name part is made from an integer of 0 or more")
        return f"t_{value:x}"
    if _TOKEN.match(value):
        return value
    text = re.sub(r"[^A-Za-z0-9_]", "_", value)
    return "t_" + text if not text or text[0].isdigit() else text


def ros_topic(*parts) -> str:
    """``/`` and the parts, each through ``ros_part``, joined by ``/``; RosError when the result is no ROS name
    (spec 2.1, 2.2). ``ros_topic("track", 16282, "mask")`` is ``/track/t_3f9a/mask``."""
    if not parts:
        raise RosError("a ROS topic has at least one part")
    return check_ros_name("/" + "/".join(ros_part(p) for p in parts))


def own(domain: int, key: str) -> str:
    """A key of ours on ``domain``: ``xblick/<domain>/<key>`` (spec 11)."""
    return f"{OWN}/{int(domain)}/{key.strip('/')}"


def domain_of(session) -> int:
    """The ROS domain of a session of ours (ros.of)."""
    from . import ros
    return ros.of(session).domain


def stream_base(namespace: str, camera: str, stream: str) -> str:
    return check_name(f"{namespace}/{camera}/{stream}")


def image_raw(base: str) -> str:
    return topic(f"{base}/{IMAGE_RAW}")


def compressed(base: str) -> str:
    return topic(f"{base}/{COMPRESSED}")


def compressed_depth(base: str) -> str:
    return topic(f"{base}/{COMPRESSED_DEPTH}")


def camera_info(base: str) -> str:
    return topic(f"{base}/{CAMERA_INFO}")


def info(domain: int, base: str) -> str:
    """The key of a stream's info record (a queryable of each publisher)."""
    return own(domain, f"{check_name(base)}/{INFO}")


def info_all(domain: int, prefix: str = "") -> str:
    """The key expression of every info record below ``prefix``."""
    return own(domain, (prefix.strip("/") + "/**/" if prefix.strip("/") else "**/") + INFO)


def base_of_info(domain: int, key: str) -> str:
    """The stream base of an info record's key."""
    start, end = own(domain, "x")[:-1], "/" + INFO
    if not (key.startswith(start) and key.endswith(end)):
        raise TopicError(f"{key!r} is no info record's key on domain {domain}")
    return key[len(start):-len(end)]


def alive(domain: int, base: str, host: str, publisher: str) -> str:
    """The key of a stream publisher's liveliness token: ``xblick/<domain>/<base>/info/<host>/<publisher>``,
    ``publisher`` an id of its own (``new_publisher_id``). Each publisher has its own key: Zenoh reports a second
    token of a key that is held already to nobody."""
    return own(domain, f"{check_name(base)}/{INFO}/{host}/{publisher}")


def alive_all(domain: int, base: str) -> str:
    """The key expression of the liveliness tokens of every publisher of a stream."""
    return own(domain, f"{check_name(base)}/{INFO}/**")


def new_publisher_id() -> str:
    return secrets.token_hex(8)


WANT = _protocol.WANT


def want(domain: int, base: str, host: str, reader: str) -> str:
    """The key of a reader's liveliness token for a stream it reads on ``host`` without a ring of the stream's source
    there: ``xblick/<domain>/<base>/want/<host>/<reader>``. The relay of that host (xblick-relay) brings the streams
    wanted there into rings on it."""
    return own(domain, f"{check_name(base)}/{WANT}/{host}/{reader}")


def wanted_on(domain: int, host: str) -> str:
    """The key expression of the want tokens of every stream on ``host``."""
    return own(domain, f"**/{WANT}/{host}/*")


def wanted_stream(domain: int, key: str) -> str:
    """The stream of a want token's key."""
    start = own(domain, "x")[:-1]
    return "/".join(key[len(start):].split("/")[:-3]) if key.startswith(start) else ""


def tf_static(camera: str = "") -> str:
    """ROS's global ``/tf_static`` (``camera`` names no topic: spec 9.3)."""
    return "/" + TF_STATIC


def tf(camera: str = "") -> str:
    """ROS's global ``/tf``."""
    return "/" + TF


def imu(camera: str) -> str:
    return topic(f"{camera}/{IMU}")


def diagnostics(camera: str = "") -> str:
    """ROS's global ``/diagnostics``; a status names its camera or controller in ``hardware_id`` (spec 9.3)."""
    return "/" + DIAGNOSTICS


def joint_states(robot: str) -> str:
    return topic(f"{robot}/{JOINT_STATES}")


def odom(robot: str) -> str:
    return topic(f"{robot}/{ODOM}")


def wrench(robot: str, sensor: str) -> str:
    """A force-torque sensor of a robot, ``/<robot>/wrench/<sensor>``, e.g. ``/robot/wrench/left``."""
    return topic(f"{robot}/{WRENCH}/{sensor}")


def detections(camera: str, node: str, name: str) -> str:
    """A vision node's results about a camera's images, ``/<camera>/<node>/<name>``, e.g.
    ``/test/camera/boxer/boxes_3d``."""
    return topic(f"{camera}/{node}/{name}")


def detections_info(domain: int, camera: str, node: str, name: str) -> str:
    """The key of a detections' info record."""
    return own(domain, f"{check_name(f'{camera}/{node}/{name}')}/{INFO}")


def sent(domain: int, name: str, gid: str | None = None) -> str:
    """The key of a blocking publisher's count (spec 11): ``xblick/<domain>/<name>/sent`` for a key of ours,
    ``xblick/<domain>/<topic without />/sent/<gid>`` for a topic's publisher entity. ``gid``: 32 lowercase hex
    digits, or ``*`` for the pattern of every entity of the topic."""
    key = own(domain, f"{check_name(name)}/{SENT}")
    if gid is None:
        return key
    if gid != "*" and not re.fullmatch(r"[0-9a-f]{32}", gid):
        raise ValueError(f"a publisher's gid is 32 lowercase hex digits or *, not {gid!r}")
    return f"{key}/{gid}"


def clock(world: str) -> str:
    """A simulated world's clock, ``/<world>/clock`` (``--ros-clock`` also sends it on ``/clock``)."""
    return topic(f"{world}/{CLOCK}")


def events(domain: int, world: str) -> str:
    """The key of a world's task events (JSON)."""
    return own(domain, f"{check_name(world)}/{EVENTS}")


def commanded(robot: str, name: str) -> str:
    """What a simulated robot's controller was told, ``/<robot>/commanded/<name>`` (``joints``, ``tf``): an echo
    without a command object, no command topic (spec 9.6; it was ``/<robot>/command/<name>``). A controller takes its
    commands on :func:`controller_command`."""
    return topic(f"{robot}/{COMMANDED}/{name}")


def controller(robot: str, instance: str, name: str = "") -> str:
    """A controller's reports, ``/<robot>/controller/<instance>[/<name>]`` (``joint_states``, ``tf``,
    ``wrench/<arm>``, ``record``, ``status``); without ``name`` the controller's own name (its node, its services)."""
    return topic(f"{robot}/{CONTROLLER}/{instance}" + (f"/{name}" if name else ""))


def controller_command(robot: str, instance: str) -> str:
    """A controller's commands, ``/<robot>/controller/<instance>/command`` (moveit_msgs/RobotState)."""
    return controller(robot, instance, COMMAND)


def cloud(base: str) -> str:
    return topic(f"{base}/{CLOUD}")


def cloud_compressed(base: str) -> str:
    return topic(f"{base}/{CLOUD_COMPRESSED}")


def cloud_rays(base: str) -> str:
    """The transient-local topic of the rays of ``cloud/compressed`` (msg.Rays)."""
    return topic(f"{base}/{CLOUD_RAYS}")
