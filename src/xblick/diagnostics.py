"""A node's state on ROS's ``/diagnostics`` (diagnostic_msgs/DiagnosticArray), about once a second: one status named
after the node, its camera (or controller) in the status's ``hardware_id`` (spec 9.3), its level, a message and
numeric values. ``xblick diagnostics`` shows them, ``xblick rerun`` plots them. Our part of every sample's attachment
names the publishing session (``zid``, ``sender``): several nodes report on one camera.

    diagnostics = DiagnosticsPublisher(session, "test/camera", "nemo")
    diagnostics.publish(DiagnosticsPublisher.OK, "9.9 frames/s", {"frames/s": 9.9, "objects": 3})
"""

from __future__ import annotations

import time

import zenoh

from . import ros, topics
from .camera import _tail, parse_attachment
from .msg import DiagnosticArray, DiagnosticStatus, Header, KeyValue, Time

LEVEL_NAMES = {DiagnosticStatus.OK: "OK", DiagnosticStatus.WARN: "WARN", DiagnosticStatus.ERROR: "ERROR",
               DiagnosticStatus.STALE: "STALE"}


def level_name(level: int) -> str:
    return LEVEL_NAMES.get(level, str(level))


def pattern(session) -> str:
    """The key expression of ROS's ``/diagnostics`` on the session's domain, for a plain Zenoh subscriber (``read``
    decodes its samples)."""
    return ros.data_pattern(topics.domain_of(session), topics.diagnostics(), DiagnosticArray.TYPE)


def read(sample: zenoh.Sample) -> tuple[str, DiagnosticArray]:
    """(camera, its diagnostics) of a sample of ``/diagnostics`` (on ``pattern``): the camera is the first status's
    ``hardware_id``; a sample of another type raises ProtocolError."""
    key = str(sample.key_expr)
    if ros.dds_type(DiagnosticArray.TYPE) not in key.split("/"):
        raise ros.ProtocolError(f"{key}: no sample of {DiagnosticArray.TYPE}")
    array = DiagnosticArray.deserialize(sample.payload.to_bytes())
    return (array.status[0].hardware_id if array.status else ""), array


def sender(sample: zenoh.Sample) -> str | None:
    """The zid of the session that published a diagnostics sample (our part of its attachment's ``zid``); None from
    a stock publisher."""
    attachment = sample.attachment
    return parse_attachment(attachment.to_bytes() if attachment is not None else None).get("zid")


class DiagnosticsPublisher:
    """One node's status on ROS's ``/diagnostics``, ``hardware_id`` the camera (by default; spec 9.3)."""

    OK, WARN, ERROR, STALE = DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR, DiagnosticStatus.STALE

    def __init__(self, session, camera: str, name: str, hardware_id: str = ""):
        taking_part = ros.of(session)
        self.name = name
        self.camera = topics.check_name(camera)
        self.hardware_id = hardware_id or self.camera
        self.seq = 0
        self._zid = taking_part.zid  # in every sample: several sessions publish on /diagnostics
        self._publisher = taking_part.node.publisher(topics.diagnostics(), DiagnosticArray.TYPE)

    def publish(self, level: int, message: str, values: dict):
        status = DiagnosticStatus(level, self.name, message, self.hardware_id,
                                  [KeyValue(k, f"{v:.2f}" if isinstance(v, float) else str(v)) for k, v in values.items()])
        self.seq += 1
        seq = self.seq
        payload = bytes(DiagnosticArray(Header(Time.from_ns(time.time_ns()), ""), [status]).serialize())
        self._publisher.put(payload, lambda ns: _tail(seq, "", ns, zid=self._zid))

    def close(self):
        self._publisher.close()
