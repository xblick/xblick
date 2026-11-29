"""A robot's state over Durchblick, on ROS topics below its namespace (topics.py): ``/<robot>/joint_states``
(sensor_msgs/JointState), ROS's ``/tf`` (tf2_msgs/TFMessage: world -> map -> odom -> root and every robot frame
relative to the root), ``/<robot>/odom`` (nav_msgs/Odometry) and ``/<robot>/wrench/<sensor>``
(geometry_msgs/WrenchStamped), one message per state sample, stamped with the robot's time. On the robot its own software, or a bridge to
it, is the source, in the simulation the simulator.

    state = RobotStatePublisher(session, "robot")
    state.joint_states(JointState(header=Header(Time.from_ns(stamp_ns)), name=[...], position=[...]))
    state.tf(TFMessage(transforms=[...]))

    reader = RobotStateSubscriber(session, topics.joint_states("robot"), JointState, callback)  # callback(message)
"""

from __future__ import annotations

from typing import Callable


from . import ros, topics
from .camera import CountedPublisher, cdr_encoding, topic_name
from .msg import JointState, Odometry, TFMessage, WrenchStamped

ROBOT_TYPES = (JointState, TFMessage, Odometry, WrenchStamped)


class RobotStatePublisher:
    """Publishes one robot's state; every message is sent (with the attachment and its seq, camera.CountedPublisher).
    A force-torque sensor's key is declared with its first measurement. ``blocking``: blocking congestion control and
    the counts on ``<key>/sent``, for recordings that must have every sample (recording.py); the default drops."""

    def __init__(self, session, robot: str, blocking: bool = False, source: str = "", tf_topic: str | None = None):
        self.robot = topics.check_name(robot)
        self.blocking = blocking
        self.source = source
        self._session = session
        self._joint_states = self._publisher(topics.joint_states(robot), JointState)
        # ROS's /tf, or a topic of its own (a controller's /<ctl>/tf: its frames would clash with the robot's)
        self._tf = (self._publisher(tf_topic, TFMessage) if tf_topic is not None
                    else self._publisher(topics.tf(robot), TFMessage, ros_tf=True))
        self._odom = self._publisher(topics.odom(robot), Odometry)
        self._wrenches: dict[str, CountedPublisher] = {}

    def _publisher(self, key: str, message_type: type, ros_tf: bool = False) -> CountedPublisher:
        return CountedPublisher(self._session, key, cdr_encoding(message_type), blocking=self.blocking,
                                source=self.source, ros_tf=ros_tf)

    @property
    def keys(self) -> list[str]:
        """The topics declared so far (a sensor's wrench from its first measurement on)."""
        return [p.topic for p in (self._joint_states, self._tf, self._odom, *self._wrenches.values())]

    def joint_states(self, message: JointState):
        self._joint_states.put(bytes(_typed(message, JointState).serialize()))

    def tf(self, message: TFMessage):
        self._tf.put(bytes(_typed(message, TFMessage).serialize()))

    def odom(self, message: Odometry):
        self._odom.put(bytes(_typed(message, Odometry).serialize()))

    def wrench(self, sensor: str, message: WrenchStamped):
        if sensor not in self._wrenches:
            self._wrenches[sensor] = self._publisher(topics.wrench(self.robot, sensor), WrenchStamped)
        self._wrenches[sensor].put(bytes(_typed(message, WrenchStamped).serialize()))

    def close(self):
        for publisher in (self._joint_states, self._tf, self._odom, *self._wrenches.values()):
            publisher.close()


class RobotStateSubscriber:
    """Calls ``callback(message)`` with every message of ``message_type`` on one topic of a robot's state (a topic,
    or a name of ours: ``robot/joint_states`` is ``/robot/joint_states``; ROS's ``/tf`` with tf's QoS), in Zenoh's
    thread. A sample that does not decode stops the deliveries; :meth:`check` raises it. ``strict_hash`` as
    ros.RosSubscriber's."""

    def __init__(self, session, key: str, message_type: type, callback: Callable, strict_hash: bool | None = None):
        if message_type not in ROBOT_TYPES:
            raise TypeError(f"{message_type.__name__}: one of {', '.join(t.__name__ for t in ROBOT_TYPES)}")
        self.topic = topic_name(key)
        self.key = self.topic.lstrip("/")
        self.message_type = message_type
        self._callback = callback
        self._error: BaseException | None = None
        qos = ros.TF_QOS if self.topic == ros.TF_TOPIC else ros.STREAM_QOS
        self._subscriber = ros.of(session).node.subscriber(self.topic, message_type.TYPE, self._take, qos,
                                                           strict_hash=strict_hash)

    def _take(self, payload: bytes, sample):
        if self._error is not None:
            return
        try:
            self._callback(self.message_type.deserialize(payload))
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            self._error = error

    def check(self):
        self._subscriber.check()
        if self._error is not None:
            raise self._error

    def close(self):
        self._subscriber.close()


def _typed(message, message_type: type):
    if not isinstance(message, message_type):
        raise TypeError(f"{message_type.__name__} expected, not {type(message).__name__}")
    return message
