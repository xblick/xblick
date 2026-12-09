"""ROS 2's actions over xblick: a client sends a goal, gets feedback while it runs and its result at the end, and may
cancel it. An action is made of services and topics (services.py), as ROS 2 makes it (rcl_action).
docs/guides/services-and-actions.md shows its use.

    PICK = ActionTypes.of("my_msgs/action/Pick", PickGoal, PickResult, PickFeedback)   # dataclasses, ROS fields
    services = ServiceServer(session, "robot/picker")
    action = ActionServer(services, "pick", PICK, on_goal=start, on_cancel=stop)         # start(goal_id, goal) -> bool
    action.set_executing(goal_id); action.publish_feedback(goal_id, feedback); action.finish(goal_id, SUCCEEDED, result)

    client = ActionClient(session, "robot/picker", "pick", PICK)
    goal_id = client.send_goal(PickGoal(...))
    status, result = client.result(goal_id)

Keys of action ``<node>/<action>`` (ROS 2's ``<action>/_action/<part>``), and the message types of action type
``<package>/action/<Action>``:

* ``<node>/<action>/_action/send_goal``: a command, ``<Action>_SendGoal_Request {goal_id, goal}`` ->
  ``<Action>_SendGoal_Response {accepted, stamp}``.
* ``<node>/<action>/_action/cancel_goal``: a command, action_msgs/srv/CancelGoal, ROS 2's cancel rules.
* ``<node>/<action>/_action/get_result``: a read that the server answers once the goal has ended,
  ``<Action>_GetResult_Request {goal_id}`` -> ``<Action>_GetResult_Response {status, result}``. A goal the server
  does not know gets STATUS_UNKNOWN and an empty result at once.
* ``<node>/<action>/_action/feedback``: a topic, ``<Action>_FeedbackMessage {goal_id, feedback}``.
* ``<node>/<action>/_action/status``: a latched topic, action_msgs/msg/GoalStatusArray, after each change.

Python only, as services.py.
"""

from __future__ import annotations

import collections
import dataclasses
import logging
import threading
import time
import typing
from collections.abc import Callable

import zenoh

from . import topics
from .camera import cdr_encoding
from .cdr import Writer
from .msg import (CancelGoalRequest, CancelGoalResponse, GoalInfo, GoalStatus, GoalStatusArray, PythonMessage, Time,
                  UUID)
from .services import Call, LatchedPublisher, LatchedSubscriber, ServiceClient, ServiceServer, decode
from .session import replies, timed_out

log = logging.getLogger(__name__)
KEEP_ENDED = 32  # ActionServer: the ended goals it keeps for a late get_result
MAX_WAITING = 16  # ActionServer: the get_result calls it holds per goal (a client that asks again drops its older one)
_ACTIONS: dict[str, ActionTypes] = {}  # every action type by its name (ActionTypes): action_types


def action_key(node_key: str, action: str, part: str) -> str:
    """``<node>/<action>/_action/<part>`` (ROS 2's ``<action>/_action/<part>``)."""
    return f"{node_key}/{action}/_action/{part}"


class ActionTypes:
    """The message types of one action type: the SendGoal request and response, the GetResult request and response,
    the feedback message, and the result type (an unknown goal's empty result). ``name`` is the action type's name
    (``<package>/action/<Action>``, from the SendGoal request's type), ``goal`` the goal type; ``action_types(name)``
    finds it. ``of`` makes the five messages from the goal, result and feedback types."""

    def __init__(self, send_goal_request: type, send_goal_response: type, get_result_request: type,
                 get_result_response: type, feedback_message: type, result: type):
        self.send_goal_request, self.send_goal_response = send_goal_request, send_goal_response
        self.get_result_request, self.get_result_response = get_result_request, get_result_response
        self.feedback_message, self.result = feedback_message, result
        suffix = "_SendGoal_Request"
        if not send_goal_request.TYPE.endswith(suffix) or "/action/" not in send_goal_request.TYPE:
            raise TypeError(f"{send_goal_request.TYPE!r}: an action's SendGoal request type is "
                            "<package>/action/<Action>_SendGoal_Request")
        self.name = send_goal_request.TYPE[:-len(suffix)]
        self.goal = typing.get_type_hints(send_goal_request).get("goal")
        known = _ACTIONS.get(self.name)
        if known is not None and known.send_goal_request is not send_goal_request:
            same = (known.send_goal_request.__module__, known.send_goal_request.__qualname__) == (
                send_goal_request.__module__, send_goal_request.__qualname__)
            if not same:  # the same module loaded again is not a second definition
                raise TypeError(f"{self.name}: defined twice")
        _ACTIONS[self.name] = self

    @classmethod
    def of(cls, name: str, goal: type, result: type, feedback: type) -> ActionTypes:
        """The types of action ``name`` (``<package>/action/<Action>``) with ROS 2's five messages around the goal,
        result and feedback types: dataclasses with ``write(w)`` and ``read(r)`` (cdr.py), the fields of the
        action file's three parts."""
        module = _caller_module()

        def message(suffix: str, fields: list, write: Callable, read: Callable) -> type:
            made = dataclasses.make_dataclass(
                f"{name.rsplit('/', 1)[1]}{suffix.replace('_', '')}",
                [(n, t, dataclasses.field(default_factory=t)) for n, t in fields], bases=(PythonMessage,),
                namespace={"TYPE": f"{name}{suffix}", "write": write, "read": classmethod(read),
                           "__module__": module})
            return made

        def write_goal(self, w: Writer):
            self.goal_id.write(w)
            self.goal.write(w)

        def write_accepted(self, w: Writer):
            w.bool(self.accepted)
            self.stamp.write(w)

        def write_id(self, w: Writer):
            self.goal_id.write(w)

        def write_result(self, w: Writer):
            w.i8(self.status)
            self.result.write(w)

        def write_feedback(self, w: Writer):
            self.goal_id.write(w)
            self.feedback.write(w)

        send_goal_request = message("_SendGoal_Request", [("goal_id", UUID), ("goal", goal)], write_goal,
                                    lambda c, r: c(UUID.read(r), goal.read(r)))
        send_goal_response = message("_SendGoal_Response", [("accepted", bool), ("stamp", Time)], write_accepted,
                                     lambda c, r: c(r.bool(), Time.read(r)))
        get_result_request = message("_GetResult_Request", [("goal_id", UUID)], write_id, lambda c, r: c(UUID.read(r)))
        get_result_response = message("_GetResult_Response", [("status", int), ("result", result)], write_result,
                                      lambda c, r: c(r.i8(), result.read(r)))
        feedback_message = message("_FeedbackMessage", [("goal_id", UUID), ("feedback", feedback)], write_feedback,
                                   lambda c, r: c(UUID.read(r), feedback.read(r)))
        return cls(send_goal_request, send_goal_response, get_result_request, get_result_response, feedback_message,
                   result)


def _caller_module() -> str:
    """The module that called ActionTypes.of: the made types belong to it (their names in errors, a module loaded
    again)."""
    import sys

    return sys._getframe(2).f_globals.get("__name__", __name__)


def action_types(name: str) -> ActionTypes:
    """The types of action type ``<package>/action/<Action>``. KeyError when no loaded module defines it."""
    try:
        return _ACTIONS[name]
    except KeyError:
        raise KeyError(f"{name}: no loaded module defines this action type (load its module: the option --types "
                       "<module>, or the entry point group xblick.msgs of its distribution)") from None


# ------------------------------------------------------------------------------------------------------- server


class _Goal:
    def __init__(self, info: GoalInfo):
        self.info = info
        self.status = GoalStatus.STATUS_ACCEPTED
        self.result = None
        self.waiting: list[Call] = []


class ActionServer:
    """The server of action ``name`` of the node of ``services`` (module docstring).

    ``on_goal(goal_id, goal)`` returns True to accept the goal: it is then ACCEPTED (ROS's accept and execute), and
    ``set_executing`` and ``finish`` move it on. ``on_cancel(goal_id)`` returns True when the goal will end: it is then
    CANCELING, and ``finish`` with STATUS_CANCELED ends it. Both run in the services' thread: they return at once and
    leave long work to a thread of their own. The last KEEP_ENDED ended goals stay known for a late get_result."""

    def __init__(self, services: ServiceServer, name: str, types: ActionTypes, on_goal: Callable,
                 on_cancel: Callable, keep: int = KEEP_ENDED):
        self.name, self.types = topics.check_name(name), types
        self._on_goal, self._on_cancel = on_goal, on_cancel
        self._goals: collections.OrderedDict[str, _Goal] = collections.OrderedDict()
        self._keep = keep
        self._lock = threading.Lock()
        session, key = services.session, services.key
        self._feedback = session.declare_publisher(action_key(key, self.name, "feedback"),
                                                   encoding=cdr_encoding(types.feedback_message))
        self._status = LatchedPublisher(session, action_key(key, self.name, "status"), GoalStatusArray)
        services.add(f"{self.name}/_action/send_goal", types.send_goal_request, self._send_goal, command=True)
        services.add(f"{self.name}/_action/cancel_goal", CancelGoalRequest, self._cancel_goal, command=True)
        services.add_deferred(f"{self.name}/_action/get_result", types.get_result_request, self._get_result)
        self._publish_status()

    def _send_goal(self, request):
        stamp = Time.from_ns(time.time_ns())
        with self._lock:
            if request.goal_id.hex in self._goals:
                return self.types.send_goal_response(False, stamp)  # a goal id is used once
            # known before on_goal: a goal that starts (and even ends) inside on_goal finds itself
            self._goals[request.goal_id.hex] = _Goal(GoalInfo(request.goal_id, stamp))
        accepted = False
        try:
            accepted = bool(self._on_goal(request.goal_id, request.goal))
        finally:
            if not accepted:
                with self._lock:
                    self._goals.pop(request.goal_id.hex, None)
        if accepted:
            self._publish_status()
        return self.types.send_goal_response(accepted, stamp)

    def knows(self, goal_id: UUID) -> bool:
        with self._lock:
            return goal_id.hex in self._goals

    def _cancel_goal(self, request: CancelGoalRequest) -> CancelGoalResponse:
        """ROS 2's rules (CancelGoalRequest); ERROR_NONE with no goals when a cancel of all finds none, as rclcpp."""
        wanted = request.goal_info
        every = wanted.goal_id.zero
        before_ns = wanted.stamp.to_ns()
        with self._lock:
            known = not every and wanted.goal_id.hex in self._goals
            candidates = [g for h, g in self._goals.items()
                          if (every and (before_ns == 0 or g.info.stamp.to_ns() <= before_ns))
                          or (not every and h == wanted.goal_id.hex)
                          or (not every and before_ns and g.info.stamp.to_ns() <= before_ns)]
            active = [g for g in candidates if g.status not in GoalStatus.TERMINAL]
        if not every and not known and not active:
            return CancelGoalResponse(CancelGoalResponse.ERROR_UNKNOWN_GOAL_ID)
        if not active:
            return CancelGoalResponse(CancelGoalResponse.ERROR_GOAL_TERMINATED if candidates
                                      else CancelGoalResponse.ERROR_NONE)
        canceling = []
        for g in active:
            if self._on_cancel(g.info.goal_id):
                with self._lock:
                    if g.status not in GoalStatus.TERMINAL:
                        g.status = GoalStatus.STATUS_CANCELING
                        canceling.append(g.info)
                    elif g.status == GoalStatus.STATUS_CANCELED:  # on_cancel ended it at once (issue #59)
                        canceling.append(g.info)
        self._publish_status()
        return CancelGoalResponse(CancelGoalResponse.ERROR_NONE if canceling else CancelGoalResponse.ERROR_REJECTED,
                                  canceling)

    def _get_result(self, call: Call):
        with self._lock:
            goal = self._goals.get(call.request.goal_id.hex)
            if goal is not None and goal.result is None:
                goal.waiting = [c for c in goal.waiting if not c.answered][-(MAX_WAITING - 1):] + [call]
                return
        if goal is None:
            call.reply(self.types.get_result_response(GoalStatus.STATUS_UNKNOWN, self.types.result()))
        else:
            call.reply(self.types.get_result_response(goal.status, goal.result))

    def set_executing(self, goal_id: UUID):
        """ACCEPTED -> EXECUTING (nothing for an ended or unknown goal)."""
        self._set(goal_id, GoalStatus.STATUS_EXECUTING)

    def publish_feedback(self, goal_id: UUID, feedback):
        self._feedback.put(bytes(self.types.feedback_message(goal_id, feedback).serialize()))

    def finish(self, goal_id: UUID, status: int, result):
        """Ends the goal with a terminal ``status`` (STATUS_SUCCEEDED, STATUS_CANCELED, STATUS_ABORTED) and its result,
        and answers each waiting get_result. KeyError for an unknown goal, ValueError for an ended one."""
        if status not in GoalStatus.TERMINAL:
            raise ValueError(f"{status} is no terminal goal status")
        with self._lock:
            goal = self._goals.get(goal_id.hex)
            if goal is None:
                raise KeyError(f"goal {goal_id.hex} is unknown")
            if goal.result is not None:
                raise ValueError(f"goal {goal_id.hex} has ended already")
            goal.status, goal.result = status, result
            waiting, goal.waiting = goal.waiting, []
            ended = [h for h, g in self._goals.items() if g.result is not None]
            for h in ended[:max(0, len(ended) - self._keep)]:
                del self._goals[h]
        self._publish_status()
        for call in waiting:
            call.reply(self.types.get_result_response(status, result))

    def _set(self, goal_id: UUID, status: int):
        with self._lock:
            goal = self._goals.get(goal_id.hex)
            if goal is None or goal.status in GoalStatus.TERMINAL:
                return
            goal.status = status
        self._publish_status()

    def status_of(self, goal_id: UUID) -> int:
        with self._lock:
            goal = self._goals.get(goal_id.hex)
            return GoalStatus.STATUS_UNKNOWN if goal is None else goal.status

    def _publish_status(self):
        with self._lock:
            statuses = [GoalStatus(g.info, g.status) for g in self._goals.values()]
            self._status.publish(GoalStatusArray(statuses))  # under the lock: in the order of the changes

    def close(self):
        """Ends feedback and status; the services end with their ServiceServer."""
        try:
            self._feedback.undeclare()
        except zenoh.ZError:  # its session closed first
            pass
        self._status.close()


# ------------------------------------------------------------------------------------------------------- client


class GoalRejected(RuntimeError):
    """The server did not accept the goal."""


class ActionClient:
    """The client of action ``name`` of node ``node_key``: ``send_goal`` (a command), ``result`` (waits until the goal
    has ended), ``cancel`` (a command), feedback and status by callback."""

    def __init__(self, session: zenoh.Session, node_key: str, name: str, types: ActionTypes, timeout: float = 2.0):
        self.session, self.types, self.name = session, types, topics.check_name(name)
        self.node_key = topics.check_name(node_key.strip("/"))
        self.services = ServiceClient(session, self.node_key, timeout)
        self._subscribers: list = []

    def send_goal(self, goal, timeout: float | None = None, goal_id: UUID | None = None) -> UUID:
        """The goal's id (new unless given) once the server accepted it. GoalRejected when it did not; as
        ServiceClient.command when the goal was not sent or not answered."""
        goal_id = goal_id or UUID.new()
        response = self.services.command(f"{self.name}/_action/send_goal", self.types.send_goal_request(goal_id, goal),
                                         self.types.send_goal_response, timeout)
        if not response.accepted:
            raise GoalRejected(f"{self.node_key}/{self.name}: goal rejected")
        return goal_id

    def result(self, goal_id: UUID, timeout: float | None = None, ask_every: float = 30.0):
        """``(status, result)`` once the goal has ended. ``timeout`` None: no limit. TimeoutError when it has not ended
        by then; the goal goes on. The server holds each request until the goal ends; this asks again every
        ``ask_every`` seconds, so that a server that went away and came back is reached."""
        key = action_key(self.node_key, self.name, "get_result")
        payload = bytes(self.types.get_result_request(goal_id).serialize())
        end = None if timeout is None else time.monotonic() + timeout
        while True:
            wait = ask_every if end is None else max(0.01, min(ask_every, end - time.monotonic()))
            answers = replies(self.session, key, wait, payload=payload)
            ok = [r.ok for r in answers if r.ok is not None]
            errors = [r.err.payload.to_string() for r in answers if r.err is not None and not timed_out(r)]
            if errors:
                raise RuntimeError(errors[0])
            if len(ok) > 1:
                raise RuntimeError(f"{len(ok)} nodes answer {key}: one name, one node")
            if ok:
                response = decode(ok[0], self.types.get_result_response, key)
                return response.status, response.result
            if end is not None and time.monotonic() >= end:
                raise TimeoutError(f"{key}: goal {goal_id.hex} has not ended within {timeout:g} s")
            if not answers:  # no server known yet, or it went away: the query ended at once
                time.sleep(0.25)

    def cancel(self, goal_id: UUID | None = None, timeout: float | None = None) -> CancelGoalResponse:
        """Cancels one goal, or each goal (``goal_id`` None: ROS's zero id)."""
        info = GoalInfo(goal_id if goal_id is not None else UUID(), Time())
        return self.services.command(f"{self.name}/_action/cancel_goal", CancelGoalRequest(info), CancelGoalResponse,
                                     timeout)

    def on_feedback(self, callback: Callable):
        """``callback(feedback_message)`` for each feedback of each goal, in Zenoh's thread."""
        def receive(sample):
            try:
                callback(self.types.feedback_message.deserialize(sample.payload.to_bytes()))
            except Exception:  # noqa: BLE001 - a broken sample or callback must not end Zenoh's thread
                log.exception("feedback not delivered")

        self._subscribers.append(self.session.declare_subscriber(action_key(self.node_key, self.name, "feedback"),
                                                                 receive))

    def on_status(self, callback: Callable):
        """``callback(GoalStatusArray)``: the last one at once (a latched topic), then each change."""
        self._subscribers.append(LatchedSubscriber(self.session, action_key(self.node_key, self.name, "status"),
                                                   GoalStatusArray, callback))

    def close(self):
        for s in self._subscribers:
            if isinstance(s, LatchedSubscriber):
                s.close()
            else:
                try:
                    s.undeclare()
                except zenoh.ZError:  # its session closed first
                    pass
        self._subscribers = []

