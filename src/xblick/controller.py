"""A robot's controller over Durchblick (topics.py): what it is told on the command topic
``/<robot>/controller/<instance>/command`` and what it reports on the topics below ``/<robot>/controller/<instance>``
(its diagnostics on ROS's ``/diagnostics``, ``hardware_id`` the controller). A command reader refuses a publisher of
another type hash and a command without xblick's part of the attachment and its command object (ros.RosSubscriber,
spec 9.9, 9.10); a client follows the controller's clock in its status for each command's deadline.

The sides, each usable on its own: a client sends commands (CommandPublisher) and reads the state
(ControllerSubscriber); a controller, or a simulation in its place, takes the commands (CommandSubscriber) and
publishes its state (ControllerPublisher). A controller in C++ (protocol.hpp, ros2_cdr_msgs.hpp) follows the same
rules.

    commands = CommandPublisher(session, "robot", "arms", root_frame="base_link")
    commands.send({"left_tcp": (position, quaternion_wxyz)}, {"left_shoulder_1": 0.1, ...})

    def take(command: Command): ...                              # command.poses, command.joints, command.stamp_ns
    reader = CommandSubscriber(session, "robot", "arms", take)  # in a thread of its own

    state = ControllerPublisher(session, "robot", "arms", fields, arms, root_frame="base_link")
    state.records(records)                                       # records: count x len(fields)
    state.status({"active": "true", ...})                        # at the controller's status rate

    controller = ControllerSubscriber(session, "robot", "arms", on_records, on_status=...)

**Commands.** One message per command, moveit_msgs/RobotState: ``joint_state`` holds the joint targets (an arm's
posture, a hand's closure) and ``multi_dof_joint_state`` the controlled frames' pose targets (``joint_names`` the
frames, e.g. a TCP, ``header.frame_id`` the robot's root frame), both with the command's stamp. Addressed to one
controller, so that two clients of two controllers do not mix. A command whose stamp is not newer than the last one
taken is refused (stale), so an older command never follows a newer one; a command with poses but no frame too.

**Records.** ``<controller>/record`` (std_msgs/Float64MultiArray) carries every value of every recorded control cycle,
a batch per message (``layout.dim``: "record" x "value"); the values' names are the controller's parameter
``record_fields``. Per record also ``joint_states``, ``tf`` (per arm
``<tcp>/measured``, ``/reference``, ``/target``) and ``wrench/<arm>``; ``hands/joint_states`` and ``diagnostics``
besides.

**Status.** ``<controller>/status`` (diagnostic_msgs/DiagnosticArray with one status) at the controller's status rate
(for example 50 Hz): whether it is active, its level, the commands it accepted and refused with the last reason
(the controller's and its link's, e.g. a stale or misaddressed command), so that a client reacts within a status
period, not a diagnostics period (``diagnostics``: about once a second).
"""

from __future__ import annotations

import collections
import logging
import threading
import time
from dataclasses import dataclass, field
from typing import Callable

import numpy as np
import zenoh

from . import ros, topics
from .camera import CountedPublisher, cdr_encoding
from .diagnostics import DiagnosticsPublisher
from .msg import (DiagnosticArray, DiagnosticStatus, Float64MultiArray, Header, JointState, KeyValue,
                  MultiArrayDimension, MultiArrayLayout, MultiDOFJointState, Quaternion, RobotState, TFMessage, Time,
                  Transform, TransformStamped, Vector3, Wrench, WrenchStamped)
from .parameters import ParameterClient
from .robot import RobotStatePublisher, RobotStateSubscriber
from .session import AGE, CLOSED, LATE, OVERRUN, PAYLOAD, STALE, STOPPED, close_at_exit, forget_at_exit

log = logging.getLogger("xblick")

MAX_COMMAND_AGE = 0.25  # s: a command stamped further off the controller's clock is refused
COMMAND_QUEUE_DEPTH = 64  # a command reader's commands waiting for its callback, at most (C++ kCommandQueueDepth)
WALL_CLOCK_NS = 1_000_000_000 * 10**9  # a stamp after this (2001) is a wall-clock time, checked against the clock


@dataclass
class Command:
    """One command: ``poses`` by controlled frame: (position [m], quaternion [w, x, y, z]) in ``frame`` (the robot's
    root frame); ``joints`` by name; its stamp."""

    stamp_ns: int
    frame: str = ""
    poses: dict = field(default_factory=dict)
    joints: dict = field(default_factory=dict)


def command_message(command: Command) -> RobotState:
    """The RobotState of a command (module docstring)."""
    stamp = Time.from_ns(command.stamp_ns)
    names = list(command.joints)
    frames = list(command.poses)
    transforms = []
    for child in frames:
        position, q = command.poses[child]
        p = np.asarray(position, dtype=float)
        w, x, y, z = (float(v) for v in q)
        transforms.append(Transform(Vector3(*p), Quaternion(x, y, z, w)))
    return RobotState(JointState(Header(stamp, ""), names, np.array([float(command.joints[n]) for n in names])),
                      MultiDOFJointState(Header(stamp, command.frame), frames, transforms))


def command_of(message: RobotState) -> Command:
    """The command of a RobotState; ValueError if its two parts do not have one stamp, or a joint has no position."""
    j, d = message.joint_state, message.multi_dof_joint_state
    if j.header.stamp != d.header.stamp:
        raise ValueError(f"command: joint_state stamped {j.header.stamp.to_ns()}, multi_dof_joint_state "
                         f"{d.header.stamp.to_ns()} (one command, one stamp)")
    if len(j.position) != len(j.name):
        raise ValueError("command: joint_state needs a position per joint")
    for names, what in ((j.name, "joint"), (d.joint_names, "frame")):
        if len(set(names)) != len(names):
            raise ValueError(f"command: a {what} twice ({sorted(n for n in set(names) if names.count(n) > 1)})")
    command = Command(j.header.stamp.to_ns(), d.header.frame_id,
                      joints={n: float(v) for n, v in zip(j.name, j.position, strict=True)})
    for name, t in zip(d.joint_names, d.transforms, strict=True):
        r, v = t.rotation, t.translation
        command.poses[name] = (np.array([v.x, v.y, v.z]), np.array([r.w, r.x, r.y, r.z]))
    return command


class CommandPublisher:
    """A client's commands to one controller, ``<robot>/controller/<controller>/command`` (module docstring). Stamps
    must increase: ValueError otherwise, as the controller's side would refuse the command as stale.

    Each command carries xblick's command object (spec 9.10, ros.CommandSender): meant for the controller whose clock
    its status (``<controller>/status``, ``ControllerPublisher.status``) gives, with a deadline ``lead`` s ahead on
    that clock and a count. ``node``: the controller's session when several controllers' statuses come on the topic
    (else such a command is not sent). The newest command goes out, one the network cannot take is dropped, as in 0.5.
    A command is not sent while no reader is matched, no controller's clock is known, the controller's session announces
    no subscription to the command topic (another subscriber, a recorder or a tap, does not count), its reader stopped
    taking commands, or while two controllers' clocks are and ``node`` names neither (the safer rule); :meth:`send` then
    returns None, ``unsent`` counts them, ``status()["last_unsent"]`` says why, and a warning line says it at most every
    ros.UNSENT_LINE_S s; :meth:`ready` waits until commands can go out and the reader knows this client. A clock
    counts only from a status whose publisher ROS's graph announces with the status's session (spec 9.10.7). The
    controller's refusals of this client's commands, which its status carries, show in
    ``status()["refused_by_reader"]`` and in one warning line per case.

    A client is bound to one controller (spec 9.10.8, ros.CommandSender): to ``node`` from the start, else to the
    controller its first command went to. It never moves to another by itself. When that controller's command reader
    goes (its subscription token), stops taking commands, or refuses this client as busy (a controller takes the
    commands of one client at a time), every later command is not sent, with a reason that names the controller's
    session and how to go on: a new client that names the controller meant (``node``), or :meth:`rebind` on purpose.
    A client without ``node`` that has seen two controllers' clocks at once never binds by itself."""

    def __init__(self, session: zenoh.Session, robot: str, controller: str, root_frame: str,
                 lead: float = MAX_COMMAND_AGE, node: str | None = None):
        self.root_frame = root_frame
        self.key = topics.controller_command(robot, controller)
        self._sender = ros.CommandSender(ros.of(session).node, self.key, RobotState.TYPE,
                                         ros.status_topic_of(self.key), lead, node)
        self._publisher = self._sender.publisher
        self._last_ns = -1

    @property
    def matched(self) -> bool:
        return self._sender.matched

    @property
    def unsent(self) -> int:
        return self._sender.unsent

    def status(self) -> dict:
        """matched, readers (their nodes), sent, unsent, the last reason and the binding (ros.CommandSender.status)."""
        return self._sender.status()

    def rebind(self, node: str):
        """Binds the client to the controller of session ``node`` on purpose (ros.CommandSender.rebind)."""
        self._sender.rebind(node)

    def ready(self, timeout: float) -> bool:
        """Waits up to ``timeout`` s until a command can go out and the controller's command reader knows this client
        (ros.CommandSender.ready): True then. Once at the start; the commands themselves are not acknowledged."""
        return self._sender.ready(timeout)

    def send(self, poses: dict | None = None, joints: dict | None = None, stamp_ns: int | None = None) -> int | None:
        """``poses``: {controlled frame: (position, quaternion [w, x, y, z])} in the root frame; ``joints``:
        {name: position}. ``stamp_ns``: the command's time (default: now, the wall clock, which gives the controller
        its latency), newer than the last one given. Returns the stamp when the command went out, None when it was not
        sent (the class's docstring; ``status()["last_unsent"]`` says why). It does not raise for that."""
        stamp_ns = time.time_ns() if stamp_ns is None else int(stamp_ns)
        if stamp_ns <= self._last_ns:
            raise ValueError(f"command stamp {stamp_ns} is not newer than the last one given, {self._last_ns}")
        message = command_message(Command(stamp_ns, self.root_frame, dict(poses or {}), dict(joints or {})))
        self._last_ns = stamp_ns
        return stamp_ns if self._sender.put(bytes(message.serialize())) else None

    def close(self):
        self._sender.close()


class CommandSubscriber:
    """Calls ``callback(command)`` once per command of ``<robot>/controller/<controller>/command``, in arrival order, in
    a thread of its own (not Zenoh's: a callback may take its time). A command whose stamp is not newer than the last
    one taken from its publisher (by gid) is refused as stale, one whose stamp is a wall-clock time (after 2001) more
    than ``max_age`` s off this PC's clock as too old or from the future (the clocks of client and controller
    disagree), checked when it arrives and again right before its callback, one with poses without a frame, a joint
    or frame twice or an unreadable one as malformed: ``on_refused(reason)`` is called (in the same thread) and
    :attr:`refused` counts them. A publisher of another type hash has its commands refused the same way, one line
    per publisher (spec 12.8); the commands of other publishers are still taken. :meth:`check` raises an error of
    the callbacks.

    Before the payload's checks, the command object (spec 9.10, ros.RosSubscriber): a command without it, one meant
    for another session's reader, one from a publisher that ROS's graph does not name, one whose deadline has passed
    or lies more than ``max_ahead`` s ahead, and one whose count does not advance from its publisher's last are
    refused the same way; the deadline is checked again right before the callback. A sender learns this reader's
    clock from the controller's status: publish it with ``ControllerPublisher.status`` on this session, else no client
    sends (ros.CommandSender); the status then also carries this reader's refusals per publisher and whether it
    stopped (spec 9.10.6), which the senders read.

    A callback that raises stops the reader for good, visibly (spec 9.10.5): :meth:`check` raises the error, the
    commands still queued and every later one are refused (``stopped``, counted in :attr:`refused`, not given to
    ``on_refused``), nothing is queued any more, and the controller's status says ``commands_stopped`` with the
    error. A new CommandSubscriber takes commands again. An exception of ``on_refused`` does not stop it: it is
    caught, counted (:attr:`on_refused_errors`) and said in one line.

    At most ``depth`` commands wait for the callback (spec 9.10.5, as C++ ``ros::CommandReader``): a command that
    finds ``depth`` waiting drops the oldest one, which is refused ``overrun``, and waits itself, so that a slow
    controller acts on the newest target, never on a stale one while newer ones are refused. Each refusal's reason
    names its case and publisher, ``(<case>, publisher <8 hex digits>)``; the payload's cases are ``payload``,
    ``age``, ``stale`` on receipt and ``late``, ``age`` and ``busy`` right before the callback. A publisher holds the
    reader (one at a time, spec 9.10.3) only from a command that passed every check, right before its callback
    (ros.RosSubscriber.hold): one whose commands are all refused holds nothing. :meth:`close` refuses the
    commands still waiting as ``closed`` (counted, one line, not given to ``on_refused``)."""

    def __init__(self, session: zenoh.Session, robot: str, controller: str, callback: Callable[[Command], None],
                 on_refused: Callable[[str], None] | None = None, max_age: float = MAX_COMMAND_AGE,
                 max_ahead: float | None = None, depth: int = COMMAND_QUEUE_DEPTH):
        if isinstance(depth, bool) or not isinstance(depth, int) or depth < 1:
            raise ValueError(f"depth {depth!r}: the commands that may wait, 1 or more")
        self._callback = callback
        self.max_age = max_age
        self.depth = depth
        self._on_refused = on_refused
        self.refused = 0
        self.on_refused_errors = 0  # exceptions of on_refused, caught (the first one said in a line)
        self._lock = threading.Condition()
        # (command, its deadline, gid), or refusal reasons (str), in arrival order; _waiting counts the commands
        self._queue: collections.deque = collections.deque()
        self._waiting = 0
        self._last_ns: dict[bytes, int] = {}  # publisher gid -> the stamp of its last command taken
        self._closed = False
        self._error: BaseException | None = None
        self._topic = topics.controller_command(robot, controller)
        ros.of(session).check_command_reader(self._topic)  # one per session and topic (spec 9.10.5)
        # a command topic: strict on the type hash, and a command without our part of the attachment is refused
        # (ros.RosSubscriber, spec 9.9, 9.10)
        self._subscriber = ros.of(session).node.subscriber(topics.controller_command(robot, controller),
                                                           RobotState.TYPE, self._on_sample,
                                                           on_refused=self._refuse)
        self._subscriber.executes = True
        self._subscriber.on_publisher_gone(self._forget)
        if max_ahead is not None:
            self._subscriber.max_ahead_ns = round(max_ahead * 1e9)
        self._thread = threading.Thread(target=self._run, name="xblick-commands", daemon=True)
        self._thread.start()
        close_at_exit(self, f"the command subscriber of {robot}/{controller}")  # its thread runs the callback

    def check(self):
        """Raises an error of the callbacks, or what stopped the command reader."""
        self._subscriber.check()
        if self._error is not None:
            raise self._error

    def _age(self, command: Command) -> str | None:
        """Why a command is too old or from the future, None when it is not (or not on the wall clock)."""
        if command.stamp_ns <= WALL_CLOCK_NS:
            return None
        off = (time.time_ns() - command.stamp_ns) * 1e-9
        if abs(off) <= self.max_age:
            return None
        return (f"stamped {off:+.3f} s from now (more than {self.max_age} s: too old, or the clocks of "
                "client and controller disagree)")

    def _forget(self, gid: bytes):
        """A publisher's token went (ros.RosSubscriber.on_publisher_gone): its last stamp goes with it."""
        with self._lock:
            self._last_ns.pop(gid, None)

    def _refuse(self, reason: str):
        with self._lock:
            if self._error is not None or self._closed:  # stopped or closed: counted, nothing queued
                self.refused += 1
                return
            self._queue.append(f"command: {reason}")
            self._lock.notify_all()

    @staticmethod
    def _reason(case: str, gid: bytes, text: str) -> str:
        return f"command: refused ({case}, publisher {gid.hex()[:8]}): {text}"

    def _on_sample(self, payload: bytes, sample):
        case = PAYLOAD  # the case of a refusal here, in the publisher's refusals (RosSubscriber.note_refused)
        try:
            command = command_of(RobotState.deserialize(payload))
            item = command
            if command.poses and not command.frame:
                item = "poses without their frame (multi_dof_joint_state.header.frame_id)"
        except Exception as error:  # noqa: BLE001 - any payload that does not decode is refused, the reader goes on
            item = (str(error).removeprefix("command: ") if isinstance(error, ValueError)
                    else f"{type(error).__name__}: {error}")
        with self._lock:
            if self._error is not None or self._closed:  # stopped (the class's docstring): refused, nothing queued
                self.refused += 1
                if self._error is not None:
                    self._subscriber.note_refused(sample.gid, STOPPED)
                return
            if isinstance(item, Command):
                item = self._age(item) or item
                case = AGE
            if isinstance(item, Command):
                last = self._last_ns.get(sample.gid, -1)
                if item.stamp_ns <= last:
                    item = f"stamp {item.stamp_ns} is not newer than the last one taken from its publisher, {last}"
                    case = STALE
                else:
                    self._last_ns[sample.gid] = item.stamp_ns
            if isinstance(item, Command):
                if sample.command is None:  # the reader takes no command without its object (ros.RosSubscriber)
                    raise ros.RosError(f"{self._subscriber.topic}: a command without its object reached the reader")
                if self._waiting >= self.depth:  # the oldest waiting command goes, the newest stays
                    self._drop_oldest()
                item = (item, sample.command["deadline_ns"], sample.gid)
                self._waiting += 1
            else:
                self._subscriber.note_refused(sample.gid, case)
                item = self._reason(case, sample.gid, item)
            self._queue.append(item)
            self._lock.notify_all()

    def _drop_oldest(self):
        """A full queue (the class's docstring): its oldest command refused ``overrun``. Under the lock."""
        for k, item in enumerate(self._queue):
            if isinstance(item, tuple):
                self._queue[k] = self._reason(OVERRUN, item[2], f"{self.depth} commands waited for the callback (it "
                                              "takes them too slowly): the oldest is dropped, the newest kept")
                self._subscriber.note_refused(item[2], OVERRUN)
                self._waiting -= 1
                return

    def _late(self, deadline_ns: int, gid: bytes) -> str | None:
        """Why a command's deadline forbids its effect now (spec 9.10.5), None when it does not."""
        from .session import command_clock_ns, topic_command_late
        late = topic_command_late(deadline_ns, command_clock_ns(), self._subscriber.max_ahead_ns)
        return (self._reason(LATE, gid, f"({late[0]}) right before its effect: {late[1]}") if late is not None
                else None)

    def _tell(self, reason: str):
        """``on_refused(reason)``; its exception is caught, counted and said once (the class's docstring)."""
        if self._on_refused is None:
            return
        try:
            self._on_refused(reason)
        except BaseException as error:  # noqa: BLE001 - a refusal's handler never stops the reader
            with self._lock:
                self.on_refused_errors += 1
                first = self.on_refused_errors == 1
            if first:
                log.warning(f"{self._topic}: on_refused raised {type(error).__name__}: {error}; the reader goes on, "
                            "later exceptions of on_refused are counted without a line (on_refused_errors)")

    def _run(self):
        while True:
            with self._lock:
                while not self._queue and not self._closed:
                    self._lock.wait(timeout=0.1)
                if self._closed:
                    return
                item = self._queue.popleft()
                if isinstance(item, tuple):
                    self._waiting -= 1
            if isinstance(item, tuple):  # it may have waited behind a slow callback
                command, deadline_ns, gid = item
                late = self._late(deadline_ns, gid)
                age = None if late else self._age(command)
                if late or age:
                    self._subscriber.note_refused(gid, LATE if late else AGE)
                    item = late or self._reason(AGE, gid, age)
                elif not self._subscriber.hold(gid):  # busy: refused there, its reason comes through _refuse
                    continue
                else:
                    item = command
            if isinstance(item, str):
                with self._lock:
                    self.refused += 1
                self._tell(item)
                continue
            try:
                self._callback(item)
            except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
                self._stop(error)
                return

    def _stop(self, error: BaseException):
        """A callback raised (the class's docstring): no more commands, the queued ones refused as stopped."""
        why = f"its callback raised {type(error).__name__}: {error}"
        with self._lock:
            self._error = error
            left, self._queue, self._waiting = list(self._queue), collections.deque(), 0
            self.refused += len(left)
            for item in left:
                if isinstance(item, tuple):
                    self._subscriber.note_refused(item[2], STOPPED)
        self._subscriber.stop_commands(why)

    def close(self):
        forget_at_exit(self)
        with self._lock:
            self._closed = True
            self._lock.notify_all()
        self._thread.join(timeout=2.0)
        self._subscriber.close()
        with self._lock:  # the commands still waiting: refused as closed (the class's docstring)
            left, self._queue, self._waiting = list(self._queue), collections.deque(), 0
            self.refused += len(left)
            commands = sum(isinstance(item, tuple) for item in left)
        if commands:
            log.warning(f"{self._topic}: closed with {commands} command(s) waiting: refused ({CLOSED}), not called")


def _typed_reader(session, topic: str, message_type: type, callback: Callable, failed: Callable):
    """A reader of ``topic`` that calls ``callback(message)``; ``failed(error)`` for one that does not decode."""
    def take(payload: bytes, sample):
        try:
            callback(message_type.deserialize(payload))
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            failed(error)
    return ros.of(session).node.subscriber(topic, message_type.TYPE, take)


def _status_array(name: str, hardware_id: str, values: dict) -> DiagnosticArray:
    return DiagnosticArray(Header(Time.from_ns(time.time_ns()), ""),
                           [DiagnosticStatus(0, name, "", hardware_id,
                                             [KeyValue(str(k), str(v)) for k, v in values.items()])])


@dataclass
class ArmFields:
    """Where an arm's values are in a record (StateRecord.h's names): ``name``, its controlled frame ``tcp``, its
    ``joints``."""

    name: str
    tcp: str
    joints: list


class ControllerPublisher:
    """A controller's state below ``<robot>/controller/<instance>`` (module docstring), from its records (rows of
    ``fields``' values). Not thread-safe: call it from one thread."""

    def __init__(self, session: zenoh.Session, robot: str, instance: str, fields: list[str], arms: list[ArmFields],
                 root_frame: str, typed: bool = True):
        self.key = topics.controller(robot, instance)
        self.fields = list(fields)
        self.root_frame = root_frame
        self.typed = typed
        index = {n: i for i, n in enumerate(self.fields)}
        self._time = index["time"]
        self._arms = [(a, [index[f"{a.name}/q/{j}"] for j in a.joints], [index[f"{a.name}/dq/{j}"] for j in a.joints],
                       [index[f"{a.name}/torque/{j}"] for j in a.joints], index[f"{a.name}/measured_pose/x"],
                       index[f"{a.name}/reference_pose/x"], index[f"{a.name}/target_pose/x"],
                       index[f"{a.name}/commanded_wrench/fx"]) for a in arms]
        self._names = [j for a in arms for j in a.joints]
        self._state = RobotStatePublisher(session, self.key, tf_topic=topics.controller(robot, instance, topics.TF))
        self._hands = RobotStatePublisher(session, f"{self.key}/hands")
        self._records = CountedPublisher(session, topics.controller(robot, instance, topics.RECORD),
                                         cdr_encoding(Float64MultiArray))
        self._diagnostics = DiagnosticsPublisher(session, self.key, "controller")  # hardware_id: <ctl>
        self._status = CountedPublisher(session, topics.controller(robot, instance, topics.STATUS),
                                        cdr_encoding(DiagnosticArray))
        self._instance = instance
        self._zid = ros.of(session).zid
        self._ros = ros.of(session)
        self._command_topic = topics.controller_command(robot, instance)

    def records(self, records: np.ndarray):
        """Publish recorded cycles (count x len(fields)): the batch on record, per record joint_states, tf, wrench."""
        records = np.atleast_2d(np.asarray(records, dtype=np.float64))
        count, stride = records.shape
        if stride != len(self.fields):
            raise ValueError(f"records of {stride} values, the fields name {len(self.fields)}")
        self._records.put(bytes(Float64MultiArray(MultiArrayLayout([
            MultiArrayDimension("record", count, count * stride), MultiArrayDimension("value", stride, stride)]),
            records.reshape(-1)).serialize()))
        if not self.typed:
            return
        for row in records:
            stamp = Time.from_ns(int(round(row[self._time] * 1e9)))
            q, dq, tau, transforms = [], [], [], []
            for arm, qi, dqi, ti, measured, reference, target, wrench in self._arms:
                q += list(row[qi])
                dq += list(row[dqi])
                tau += list(row[ti])
                for suffix, first in (("measured", measured), ("reference", reference), ("target", target)):
                    x, y, z, qw, qx, qy, qz = row[first:first + 7]
                    transforms.append(TransformStamped(Header(stamp, self.root_frame), f"{arm.tcp}/{suffix}",
                                                       Transform(Vector3(x, y, z), Quaternion(qx, qy, qz, qw))))
                w = row[wrench:wrench + 6]
                self._state.wrench(arm.name, WrenchStamped(Header(stamp, self.root_frame),
                                                           Wrench(Vector3(*w[:3]), Vector3(*w[3:]))))
            self._state.joint_states(JointState(Header(stamp, ""), self._names, np.array(q), np.array(dq),
                                                np.array(tau)))
            self._state.tf(TFMessage(transforms))

    def hands(self, positions: dict, stamp_ns: int | None = None):
        """The relayed hands' measured positions by joint name (NaN: unknown)."""
        names = list(positions)
        self._hands.joint_states(JointState(Header(Time.from_ns(time.time_ns() if stamp_ns is None else stamp_ns), ""),
                                            names, np.array([float(positions[n]) for n in names])))

    def diagnostics(self, level: int, message: str, values: dict):
        self._diagnostics.publish(level, message, values)

    def status(self, values: dict):
        """The status at the controller's status rate (module docstring): e.g. active, level, commands_accepted,
        commands_rejected, last_reject_reason. While a command reader of its command topic in this session takes
        commands (Ros.takes_commands), it also carries ``zid`` and ``clock_ns`` (ros.clock_values): the clock of that
        reader, which senders follow for the deadline (spec 9.10.7); without one no sender sends. It carries the
        reader's values (``refused/<gid hex>`` per publisher, the publishers it knows ``command_publishers``,
        ``commands_stopped``; Ros.command_status, spec 9.10.6).
        The status must come from the reader's own session: a status of another session makes every command
        ``not_target``."""
        taken = [k for k in values if ros.is_reader_value(k)]
        if taken:
            raise ValueError(f"status: {', '.join(taken)} are the command clock's and command reader's values (spec "
                             "9.10.6, 9.10.7), set by status()")
        clock = ros.clock_values(self._zid) if self._ros.takes_commands(self._command_topic) else {}
        self._status.put(bytes(_status_array("status", self._instance,
                                             {**values, **clock,
                                              **self._ros.command_status(self._command_topic)}).serialize()))

    def close(self):
        for p in (self._state, self._hands, self._records, self._diagnostics, self._status):
            p.close()


class ControllerSubscriber:
    """A client's view of a controller: ``on_records(records, fields)`` with every batch of records (count x
    len(fields), the names from the controller's parameter ``record_fields``), in Zenoh's thread; ``on_hands(names,
    positions)``, ``on_status(status)`` (the status at the controller's status rate) and ``on_diagnostics(status)``
    (about once a second; both diagnostic_msgs/DiagnosticStatus) likewise, if given. The fields are read when the
    controller answers (``timeout``); ConnectionError if it does not. Between two controllers of one name (a
    controller deleted and created again) the fields may change: a batch of another width raises (:meth:`check`)."""

    def __init__(self, session: zenoh.Session, robot: str, instance: str,
                 on_records: Callable[[np.ndarray, list[str]], None], on_hands: Callable | None = None,
                 on_diagnostics: Callable | None = None, timeout: float = 5.0, on_status: Callable | None = None):
        self.key = topics.controller(robot, instance)
        deadline = time.monotonic() + timeout
        while True:
            try:
                self.fields = list(ParameterClient(session, self.key, timeout=1.0).get(["record_fields"])[0]
                                   .string_array_value)
                break
            except Exception as error:  # noqa: BLE001 - it may not be up yet
                if time.monotonic() >= deadline:
                    raise ConnectionError(f"controller {self.key}: no record_fields within {timeout} s "
                                          f"({error})") from error
                time.sleep(0.2)
        self._on_records = on_records
        self._error: BaseException | None = None
        self._records = _typed_reader(session, topics.controller(robot, instance, topics.RECORD), Float64MultiArray,
                                      self._on_record, self._fail)
        self._hands = (RobotStateSubscriber(session, topics.joint_states(f"{self.key}/hands"), JointState,
                                            lambda m: on_hands(list(m.name), np.asarray(m.position)))
                       if on_hands is not None else None)
        self._on_diagnostics = on_diagnostics
        hardware_id = self.key.lstrip("/")
        # /diagnostics carries every program's; this controller's statuses name it in hardware_id (spec 9.7)
        self._diagnostics = (_typed_reader(
            session, topics.diagnostics(), DiagnosticArray,
            lambda m: [on_diagnostics(st) for st in m.status if st.hardware_id == hardware_id], self._fail)
            if on_diagnostics is not None else None)
        self._status = (_typed_reader(session, topics.controller(robot, instance, topics.STATUS), DiagnosticArray,
                                      lambda m: [on_status(st) for st in m.status], self._fail)
                        if on_status is not None else None)

    def _fail(self, error: BaseException):
        if self._error is None:
            self._error = error

    def index(self, name: str) -> int:
        return self.fields.index(name)

    def _on_record(self, m: Float64MultiArray):
        if self._error is not None:
            return
        try:
            count, stride = (m.layout.dim[0].size, m.layout.dim[1].size) if len(m.layout.dim) == 2 else (0, 0)
            if stride != len(self.fields) or len(m.data) != count * stride:
                raise ValueError(f"{self.key}/record: {count} x {stride} values, the fields name {len(self.fields)}")
            self._on_records(np.asarray(m.data).reshape(count, stride), self.fields)
        except BaseException as error:  # noqa: BLE001 - raised in the caller's thread by check()
            self._error = error

    def check(self):
        if self._error is not None:
            raise self._error
        if self._hands is not None:
            self._hands.check()

    def close(self):
        self._records.close()
        if self._hands is not None:
            self._hands.close()
        for s in (self._diagnostics, self._status):
            if s is not None:
                s.close()


class JointPositionSubscriber:
    """A client's view of a joint position controller (control's ZenohJointPosition, below
    ``<robot>/controller/<instance>``): ``on_measured(message)`` with each ``joint_states`` (the measured positions,
    velocities and efforts; NaN where a joint senses none), ``on_target(message)`` with each ``target/joint_states``
    (the setpoints it holds, moving towards the commanded targets at its speed limit), ``on_status(status)`` (its
    status, diagnostic_msgs/DiagnosticStatus) if given; all in Zenoh's thread. Commands go through
    :class:`CommandPublisher` (``send(joints=...)``). Errors are raised by :meth:`check`."""

    def __init__(self, session: zenoh.Session, robot: str, instance: str, on_measured: Callable,
                 on_target: Callable | None = None, on_status: Callable | None = None):
        self.key = topics.controller(robot, instance)
        self._error: BaseException | None = None
        self._measured = RobotStateSubscriber(session, topics.joint_states(self.key), JointState, on_measured)
        self._target = (RobotStateSubscriber(session, topics.joint_states(f"{self.key}/target"), JointState, on_target)
                        if on_target is not None else None)
        self._status = (_typed_reader(session, topics.controller(robot, instance, topics.STATUS), DiagnosticArray,
                                      lambda m: [on_status(st) for st in m.status], self._fail)
                        if on_status is not None else None)

    def _fail(self, error: BaseException):
        if self._error is None:
            self._error = error

    def check(self):
        if self._error is not None:
            raise self._error
        self._measured.check()
        if self._target is not None:
            self._target.check()

    def close(self):
        self._measured.close()
        if self._target is not None:
            self._target.close()
        if self._status is not None:
            self._status.close()
