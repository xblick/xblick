"""Results of vision nodes: ROS's vision_msgs/Detection2DArray (objects in an image, boxes in pixels), Detection3DArray
(objects in 3D, box poses in a camera frame) and Classification (classes without a place, e.g. the actions in a
clip), each sample one message, on the topic ``/<camera>/<node>/<name>`` (topics.detections), stamped as the image it
is about. The publisher answers our key ``<camera>/<node>/<name>/info`` (kind ``detections``, the message type), so
that ``xblick list`` and ``xblick rerun`` find it as they find streams; ``xblick rerun`` draws them.

    boxes = DetectionPublisher(session, "test/camera/boxer/boxes_3d", Detection3DArray)
    boxes.publish(Detection3DArray(header=Header(Time.from_ns(image_stamp_ns), "AzureKinectCamera"), detections=[...]))

    reader = DetectionSubscriber(session, "test/camera/boxer/boxes_3d", callback)  # callback(message)
"""

from __future__ import annotations

import json
from typing import Callable

import zenoh

from . import _core, ros, topics
from .camera import INFO_VERSION, _tail
from .msg import Classification, Detection2DArray, Detection3DArray

DETECTION_TYPES = (Detection2DArray, Detection3DArray, Classification)


class DetectionPublisher:
    """Publishes the messages of one type on one topic (``/<key>``); every message is sent (they are small). Answers
    our key ``<key>/info`` until :meth:`close`."""

    def __init__(self, session, key: str, message_type: type):
        if message_type not in DETECTION_TYPES:
            raise TypeError(f"{message_type.__name__}: one of " + ", ".join(t.__name__ for t in DETECTION_TYPES))
        taking_part = ros.of(session)
        self.key = topics.check_name(key)
        self.topic = topics.topic(self.key)
        self.message_type = message_type
        self.seq = 0
        self._publisher = taking_part.node.publisher(self.topic, message_type.TYPE)
        self._info = json.dumps({"v": INFO_VERSION, "kind": "detections", "xblick": _core.__version__,
                                 "host": taking_part.pc_id, "type": message_type.TYPE}, separators=(",", ":"))
        self._info_key = topics.own(taking_part.domain, f"{self.key}/{topics.INFO}")
        self._info_queryable = session.declare_queryable(self._info_key, self._answer_info)

    def _answer_info(self, query: zenoh.Query):
        query.reply(self._info_key, self._info)

    def publish(self, message):
        if not isinstance(message, self.message_type):
            raise TypeError(f"{self.key} carries {self.message_type.__name__}, not {type(message).__name__}")
        self.seq += 1  # our part of the attachment: publish_ns, so that the age at send of a result is known
        seq = self.seq
        if self._publisher.wanted:
            self._publisher.put(bytes(message.serialize()), lambda ns: _tail(seq, "", ns))

    def close(self):
        self._info_queryable.undeclare()
        self._publisher.close()


class DetectionSubscriber:
    """Calls ``callback(message)`` with every message on the topic ``/<key>``, in Zenoh's thread; ``age_at_send_ns``
    is the message's then (stamps.py; None from a stock publisher). ``ros_type`` (one of DETECTION_TYPES): the
    message type read; None reads each of DETECTION_TYPES (one reader per type, the type taken from the key of each
    sample). A sample that does not decode stops the deliveries; :meth:`check` raises it."""

    def __init__(self, session, key: str, callback: Callable, ros_type: type | None = None,
                 strict_hash: bool | None = None):
        taking_part = ros.of(session)
        self.key = topics.check_name(key.lstrip("/"))
        self._callback = callback
        self._error: BaseException | None = None
        self.received = 0
        self.age_at_send_ns: int | None = None
        self.seq: int | None = None  # the newest message's seq (our part of the attachment)
        if ros_type is not None and ros_type not in DETECTION_TYPES:
            raise TypeError(f"{ros_type.__name__}: one of " + ", ".join(t.__name__ for t in DETECTION_TYPES))
        types = (ros_type,) if ros_type is not None else DETECTION_TYPES
        self._subscribers = [taking_part.node.subscriber(topics.topic(self.key), t.TYPE,
                                                         lambda payload, sample, t=t: self._take(t, payload, sample),
                                                         strict_hash=strict_hash) for t in types]

    def _take(self, message_type: type, payload: bytes, sample):
        if self._error is not None:
            return
        try:
            message = message_type.deserialize(payload)
            meta = sample.meta
            self.seq = meta.get("seq")
            self.age_at_send_ns = (meta["publish_ns"] - message.header.stamp.to_ns()
                                   if meta.get("publish_ns") is not None and message.header.stamp.to_ns() else None)
            self._callback(message)
            self.received += 1
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            self._error = error

    def describe(self) -> str:
        """Its state in a few words, for a node's log."""
        if self._error is not None:
            return f"failed: {self._error}"
        return f"{self.received} messages" if self.received else "no message yet"

    def check(self):
        for subscriber in self._subscribers:
            subscriber.check()
        if self._error is not None:
            raise self._error

    def close(self):
        for subscriber in self._subscribers:
            subscriber.close()
        self._subscribers = []
